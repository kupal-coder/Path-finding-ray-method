#include "Pathfinder.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace beambot {

Pathfinder::Pathfinder(const SpatialGrid& grid)
    : m_grid(grid), m_sim(grid), m_rateWindowStart(std::chrono::steady_clock::now()) {}

Pathfinder::~Pathfinder() {
    stopPreCompute();
}

void Pathfinder::setConfig(const SolverConfig& cfg) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_cfg = cfg;
}

SolverConfig Pathfinder::getConfig() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_cfg;
}

StateKey Pathfinder::makeKey(const SimState& s) const noexcept {
    StateKey k;
    k.tick = s.tick;
    k.qY = static_cast<int32_t>(std::lround(s.y * 4.0f));       // 0.25-unit precision for 1-frame 240 TPS
    k.qYVel = static_cast<int32_t>(std::lround(s.yVel * 0.5f));  // 2.0 u/s velocity precision
    const bool trackHold = (s.mode == GameMode::Ship || s.mode == GameMode::Wave || s.mode == GameMode::Robot);
    k.flags = ((trackHold && s.isHolding) ? 1u : 0u) |
              (s.upsideDown ? 2u : 0u) |
              ((static_cast<uint8_t>(s.mode) & 0x7u) << 2) |
              (s.isMini ? 32u : 0u) |
              (s.ship22Physics ? 64u : 0u);
    return k;
}

void Pathfinder::reset(const SimState& startState) {
    stopPreCompute();
    std::lock_guard<std::mutex> lock(m_mutex);

    m_arena.clear();
    m_arena.reserve(std::min(m_cfg.maxNodes, 65536));
    m_openSet = decltype(m_openSet){};
    m_deque.clear();
    m_bestClicks.clear();
    m_deadBranches.clear();
    m_anchors.clear();
    m_bestSchedule.clear();
    m_recentRays.clear();

    m_bestGoalNode = -1;
    m_bestGoalClicks = std::numeric_limits<uint32_t>::max();
    m_consecutiveDeadTicks = 0;
    m_rateTicksAccum = 0;
    m_rateWindowStart = std::chrono::steady_clock::now();

    m_stats = SolverStats{};
    m_stats.levelEndX = m_grid.levelEndX();
    m_stats.statusText = "Ready";

    SearchNode root;
    root.state = startState;
    root.clicks = 0;
    root.parent = -1;
    root.inputHold = startState.isHolding;
    m_arena.push_back(root);
    m_openSet.push({ 1.0f, 0u, startState.x, 0 });
    m_bestClicks[makeKey(startState)] = 0;

    SafeAnchor rootAnchor;
    rootAnchor.nodeIndex = 0;
    rootAnchor.tick = startState.tick;
    rootAnchor.clicks = 0;
    m_anchors.push_back(rootAnchor);
}

void Pathfinder::startPreCompute(const SimState& startState) {
    reset(startState);
    m_stopRequested.store(false);
    m_workerRunning.store(true);

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_stats.optimizing = true;
        m_stats.statusText = "Pre-computing min-click path...";
    }

    m_workerThread = std::thread([this]() {
        while (!m_stopRequested.load()) {
            // Run aggressive chunks on background thread so Pre-Compute easily exceeds 2,400 TPS
            runSearchSlice(2400);

            SolverConfig cfgCopy;
            bool done = false;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                cfgCopy = m_cfg;
                if (m_stats.solutionFound && !cfgCopy.continuousOptimize) {
                    done = true;
                }
                if (m_openSet.empty() && m_anchors.empty()) {
                    done = true;
                }
            }

            if (done) break;
            std::this_thread::yield();
        }

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stats.optimizing = false;
            if (m_stats.solutionFound) {
                m_stats.statusText = "Solved (" + std::to_string(m_stats.bestClicks) + " clicks)";
            } else {
                m_stats.statusText = "Stopped";
            }
        }
        m_workerRunning.store(false);
    });
}

void Pathfinder::stopPreCompute() {
    m_stopRequested.store(true);
    if (m_workerThread.joinable()) {
        m_workerThread.join();
    }
    m_workerRunning.store(false);
}

void Pathfinder::reconstructScheduleLocked(int32_t goalNode) {
    if (goalNode < 0 || goalNode >= static_cast<int32_t>(m_arena.size())) return;

    std::vector<std::pair<uint32_t, bool>> raw;
    int32_t cur = goalNode;
    while (cur >= 0) {
        const auto& n = m_arena[cur];
        raw.emplace_back(n.state.tick, n.inputHold);
        cur = n.parent;
    }
    std::reverse(raw.begin(), raw.end());

    // Compress into transition events (press / release)
    m_bestSchedule.clear();
    bool prevHold = false;
    for (const auto& [tick, hold] : raw) {
        if (hold != prevHold) {
            m_bestSchedule.push_back({ tick, hold });
            prevHold = hold;
        }
    }
}

bool Pathfinder::performRollbackLocked(SimState* outSafeState) {
    // Walk back through saved known-safe anchors and re-branch from the newest anchor
    // that still has an unexplored input alternative.
    while (!m_anchors.empty()) {
        SafeAnchor& anchor = m_anchors.back();
        if (anchor.nodeIndex < 0 || anchor.nodeIndex >= static_cast<int32_t>(m_arena.size())) {
            m_anchors.pop_back();
            continue;
        }

        const SearchNode node = m_arena[anchor.nodeIndex];
        if (!anchor.triedAltRelease) {
            anchor.triedAltRelease = true;
            SimState alt = node.state;
            if (m_sim.step(alt, false)) {
                SearchNode next;
                next.state = alt;
                next.clicks = node.clicks;
                next.parent = anchor.nodeIndex;
                next.inputHold = false;
                int32_t nextIdx = static_cast<int32_t>(m_arena.size());
                if (nextIdx < m_cfg.maxNodes) {
                    m_arena.push_back(next);
                    const float rem = std::max(0.0f, m_grid.levelEndX() - alt.x) / std::max(1.0f, m_grid.levelEndX());
                    m_openSet.push({ next.clicks * 0.08f + rem, next.clicks, alt.x, nextIdx });
                } else {
                    m_anchors.pop_back();
                    return false;
                }
            }
            m_stats.rollbacks++;
            m_stats.deadEndRollback = true;
            m_stats.statusText = "Rollback -> T" + std::to_string(anchor.tick);
            m_consecutiveDeadTicks = 0;
            if (outSafeState) *outSafeState = node.state;
            return true;
        }

        if (!anchor.triedAltHold) {
            anchor.triedAltHold = true;
            SimState alt = node.state;
            if (m_sim.step(alt, true)) {
                SearchNode next;
                next.state = alt;
                next.clicks = node.clicks + (node.state.isHolding ? 0u : 1u);
                next.parent = anchor.nodeIndex;
                next.inputHold = true;
                int32_t nextIdx = static_cast<int32_t>(m_arena.size());
                if (nextIdx < m_cfg.maxNodes) {
                    m_arena.push_back(next);
                    const float rem = std::max(0.0f, m_grid.levelEndX() - alt.x) / std::max(1.0f, m_grid.levelEndX());
                    m_openSet.push({ next.clicks * 0.08f + rem, next.clicks, alt.x, nextIdx });
                } else {
                    m_anchors.pop_back();
                    return false;
                }
            }
            m_stats.rollbacks++;
            m_stats.deadEndRollback = true;
            m_stats.statusText = "Rollback (alt hold) -> T" + std::to_string(anchor.tick);
            m_consecutiveDeadTicks = 0;
            if (outSafeState) *outSafeState = node.state;
            return true;
        }

        // Anchor exhausted; step further back
        m_anchors.pop_back();
    }
    return false;
}

void Pathfinder::updateRateStatsLocked(uint64_t ticksAdded) {
    m_rateTicksAccum += ticksAdded;
    auto now = std::chrono::steady_clock::now();
    float elapsed = std::chrono::duration<float>(now - m_rateWindowStart).count();
    if (elapsed >= 0.25f) {
        m_stats.measuredTicksPerSec = static_cast<float>(m_rateTicksAccum) / elapsed;
        m_rateTicksAccum = 0;
        m_rateWindowStart = now;
    }
}

void Pathfinder::runSearchSlice(int tickBudget) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (tickBudget <= 0) return;

    uint64_t ticksUsed = 0;
    const int horizon = std::max(8, m_cfg.beamHorizonTicks);
    const int rollbackLimit = std::max(30, m_cfg.rollbackWindowTicks);

    while (ticksUsed < static_cast<uint64_t>(tickBudget)) {
        while (m_openSet.empty()) {
            // Try rolling back to the latest known-safe anchor
            if (!performRollbackLocked(nullptr)) {
                break;
            }
        }
        if (m_openSet.empty()) break;

        // Pop best A* state: f(n) = clicks * clickWeight + remainingDist / levelEndX
        const int32_t curIdx = m_openSet.top().nodeIndex;
        m_openSet.pop();
        if (curIdx < 0 || curIdx >= static_cast<int32_t>(m_arena.size())) continue;
        const SearchNode cur = m_arena[curIdx];

        // Prune branches that already cannot beat our best solved click count
        if (m_bestGoalNode >= 0 && cur.clicks >= m_bestGoalClicks) {
            continue;
        }

        if (m_arena.size() + 4 >= static_cast<size_t>(m_cfg.maxNodes)) {
            m_stats.statusText = "Node cap reached (optimizing)";
            break;
        }

        m_stats.nodesExpanded++;

        // Save periodic known-safe anchor for rollback backtracking
        if (cur.state.tick > 0 &&
            (cur.state.tick % static_cast<uint32_t>(std::max(15, m_cfg.anchorIntervalTicks))) == 0) {
            if (m_anchors.empty() || m_anchors.back().tick < cur.state.tick) {
                SafeAnchor a;
                a.nodeIndex = curIdx;
                a.tick = cur.state.tick;
                a.clicks = cur.clicks;
                m_anchors.push_back(a);
            }
        }

        // Goal check
        if (cur.state.reachedGoal) {
            if (cur.clicks < m_bestGoalClicks) {
                m_bestGoalClicks = cur.clicks;
                m_bestGoalNode = curIdx;
                m_stats.solutionFound = true;
                m_stats.bestClicks = cur.clicks;
                reconstructScheduleLocked(curIdx);
                m_stats.statusText = "Solved: " + std::to_string(cur.clicks) + " clicks";
            }
            if (!m_cfg.continuousOptimize) break;
            continue;
        }

        bool anyAlive = false;

        // Physics-aware branch pruning: in discrete modes (Cube/Ball/Spider),
        // clicking mid-air without an orb does nothing. Only branch `true` when
        // on ground, already holding in a hold mode, or in an air-jump mode (Ship/UFO/Wave/Robot/Swing).
        const bool airHoldMode = (cur.state.mode == GameMode::Ship ||
                                  cur.state.mode == GameMode::Wave ||
                                  cur.state.mode == GameMode::UFO ||
                                  cur.state.mode == GameMode::Swing);
        const bool robotHoldActive = (cur.state.mode == GameMode::Robot && cur.state.robotHoldTicks > 0 && cur.state.robotHoldTicks < 60);
        const bool allowHold = airHoldMode || cur.state.onGround || robotHoldActive;

        // Beam-guided click suppression: in discrete ground modes (Cube/Ball/Spider),
        // never spam useless clicks on flat empty ground where the longer no-click beam
        // is completely clear! Only branch `click=true` when danger is ahead within the beam horizon.
        bool dangerAhead = true;
        if (!airHoldMode && cur.state.onGround) {
            dangerAhead = !m_sim.probeBeam(
                cur.state,
                false,
                false,
                std::max(horizon, 72),
                ticksUsed,
                nullptr
            );
        }

        // Evaluate 0-cost branch FIRST (release if released, or continue holding),
        // then 1-cost branch (start a new click press).
        const bool order[2] = { false, true };
        for (bool wantHold : order) {
            if (wantHold && (!allowHold || !dangerAhead)) {
                continue;
            }
            const uint32_t clickCost = (wantHold && !cur.state.isHolding) ? 1u : 0u;
            const uint32_t nextClicks = cur.clicks + clickCost;

            if (m_bestGoalNode >= 0 && nextClicks >= m_bestGoalClicks) {
                continue;
            }

            // Invisible beam check:
            // - For CLICK branches: project forward to prune guaranteed death clicks immediately.
            // - For NO-CLICK branches: allow walking closer to a hazard (only 1-tick death check)
            //   so late 1-frame (240 TPS) jump windows are NEVER prematurely pruned!
            if (wantHold) {
                BeamRay ray;
                BeamRay* rayPtr = (m_cfg.showDebugBeam && m_recentRays.size() < 6) ? &ray : nullptr;
                bool beamAlive = m_sim.probeBeam(
                    cur.state,
                    true,
                    (cur.state.mode == GameMode::Ship || cur.state.mode == GameMode::Wave || cur.state.mode == GameMode::Robot),
                    std::min(horizon, 24),
                    ticksUsed,
                    rayPtr
                );

                if (rayPtr && !rayPtr->points.empty()) {
                    m_recentRays.push_back(std::move(*rayPtr));
                }

                if (!beamAlive) {
                    m_stats.beamsPruned++;
                    continue;
                }
            }

            // Exact tick step (with 4-tick macro-step for Ship to prevent 240 TPS micro-jitter explosion)
            SimState nextState = cur.state;
            int subSteps = 1;
            if (cur.state.mode == GameMode::Ship) subSteps = 8;
            else if (cur.state.mode == GameMode::UFO) subSteps = 4;
            bool stepAlive = true;
            for (int ss = 0; ss < subSteps; ++ss) {
                if (!m_sim.step(nextState, wantHold)) {
                    stepAlive = false;
                    break;
                }
                ++ticksUsed;
                if (nextState.reachedGoal) break;
            }
            if (!stepAlive) {
                m_stats.beamsPruned++;
                continue;
            }

            StateKey key = makeKey(nextState);
            if (m_deadBranches.find(key) != m_deadBranches.end()) {
                continue;
            }

            auto it = m_bestClicks.find(key);
            if (it != m_bestClicks.end() && it->second <= nextClicks) {
                continue;
            }
            m_bestClicks[key] = nextClicks;

            SearchNode nextNode;
            nextNode.state = nextState;
            nextNode.clicks = nextClicks;
            nextNode.parent = curIdx;
            nextNode.inputHold = wantHold;

            if (m_arena.size() >= static_cast<size_t>(m_cfg.maxNodes)) {
                break;
            }
            int32_t nextIdx = static_cast<int32_t>(m_arena.size());
            m_arena.push_back(nextNode);

            // A* open-set push: guides search straight toward known levelEndX
            // while still penalizing extra clicks so equal-progress paths pick fewer clicks.
            const float invEnd = 1.0f / std::max(1.0f, m_grid.levelEndX());
            const float remH = std::max(0.0f, m_grid.levelEndX() - nextState.x) * invEnd;
            float clickWeight = 0.08f;
            if (nextState.mode == GameMode::Wave) {
                clickWeight = 0.008f;
            } else if (nextState.mode == GameMode::Ship) {
                clickWeight = 0.002f;
            }
            const float fScore = static_cast<float>(nextClicks) * clickWeight + remH;
            m_openSet.push({ fScore, nextClicks, nextState.x, nextIdx });

            anyAlive = true;

            if (nextState.x > m_stats.bestProgressX) {
                m_stats.bestProgressX = nextState.x;
                m_stats.bestTickReached = nextState.tick;
                m_stats.bestClicks = m_stats.solutionFound ? m_bestGoalClicks : nextClicks;
            }
        }

        if (!anyAlive) {
            m_deadBranches.insert(makeKey(cur.state));
            ++m_consecutiveDeadTicks;

            // If all 240 ticks (1 full second) fail, roll back to a known-safe anchor
            if (m_consecutiveDeadTicks >= static_cast<uint32_t>(rollbackLimit)) {
                performRollbackLocked(nullptr);
            }
        } else {
            m_consecutiveDeadTicks = 0;
        }
    }

    m_stats.ticksSimulated += ticksUsed;
    updateRateStatsLocked(ticksUsed);
}

bool Pathfinder::liveStep(
    const SimState& liveState,
    int tickBudget,
    bool& outHold,
    bool& outTriggerRollback,
    SimState& outSafeRollbackState,
    std::vector<BeamRay>& outDebugRays
) {
    outTriggerRollback = false;
    outDebugRays.clear();

    // Advance background/min-click search slice within this frame's budget
    runSearchSlice(tickBudget);

    std::lock_guard<std::mutex> lock(m_mutex);
    uint64_t liveProbeTicks = 0;

    // 1. Shoot invisible NO-CLICK beam first (cost = 0 clicks -> always preferred if alive!)
    BeamRay noClickRay;
    const bool noClickAlive = m_sim.probeBeam(
        liveState,
        false,
        false,
        m_cfg.beamHorizonTicks,
        liveProbeTicks,
        m_cfg.showDebugBeam ? &noClickRay : nullptr
    );

    if (m_cfg.showDebugBeam) {
        outDebugRays.push_back(std::move(noClickRay));
    }

    if (noClickAlive) {
        outHold = false;
        m_consecutiveDeadTicks = 0;
        m_stats.ticksSimulated += liveProbeTicks;
        updateRateStatsLocked(liveProbeTicks);
        return true;
    }

    // 2. No-click dies within beam horizon -> shoot invisible CLICK beam
    BeamRay clickRay;
    const bool sustain = (liveState.mode == GameMode::Ship ||
                          liveState.mode == GameMode::Wave ||
                          liveState.mode == GameMode::Robot);
    const bool clickAlive = m_sim.probeBeam(
        liveState,
        true,
        sustain,
        m_cfg.beamHorizonTicks,
        liveProbeTicks,
        m_cfg.showDebugBeam ? &clickRay : nullptr
    );

    if (m_cfg.showDebugBeam) {
        outDebugRays.push_back(std::move(clickRay));
    }

    m_stats.ticksSimulated += liveProbeTicks;
    updateRateStatsLocked(liveProbeTicks);

    if (clickAlive) {
        outHold = true;
        m_consecutiveDeadTicks = 0;
        return true;
    }

    // 3. Both beams died on this tick -> increment dead-tick counter.
    // Don't fire the click on this tick; test next tick until alive or 240-tick rollback triggers!
    outHold = false;
    m_stats.beamsPruned += 2;
    ++m_consecutiveDeadTicks;

    if (m_consecutiveDeadTicks >= static_cast<uint32_t>(std::max(30, m_cfg.rollbackWindowTicks))) {
        if (performRollbackLocked(&outSafeRollbackState)) {
            outTriggerRollback = true;
        }
    }

    return false;
}

std::vector<InputEvent> Pathfinder::getBestSchedule() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_bestSchedule;
}

bool Pathfinder::sampleScheduleHold(uint32_t tick) const {
    std::lock_guard<std::mutex> lock(m_mutex);
    bool hold = false;
    for (const auto& ev : m_bestSchedule) {
        if (ev.tick <= tick) {
            hold = ev.press;
        } else {
            break;
        }
    }
    return hold;
}

SolverStats Pathfinder::getStats() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_stats;
}

} // namespace beambot
