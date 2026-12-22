#include "Pathfinder.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdio>

namespace beambot {

namespace {
bool hasOrbNearby(const SimState& s, const SpatialGrid& grid) {
    std::vector<uint32_t> hits;
    const AABB pbox = s.getAABB();
    AABB probe{ pbox.minX - 4.0f, pbox.minY - 4.0f, pbox.maxX + 6.0f, pbox.maxY + 4.0f };
    grid.queryXRange(probe.minX, probe.maxX, hits);
    for (uint32_t idx : hits) {
        const auto& o = grid.objects()[idx];
        if (o.kind == ObjKind::JumpOrb &&
            static_cast<uint32_t>(o.id) != s.lastOrbObjId &&
            probe.overlaps(o.box)) {
            return true;
        }
    }
    return false;
}
} // namespace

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
              (s.ship22Physics ? 64u : 0u) |
              (s.dashing ? 128u : 0u);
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
    m_robotTargetHold = 0;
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
                m_stats.statusText = "Ready! " + std::to_string(m_stats.bestClicks) + " clicks (Press Play)";
            } else if (!m_stopRequested.load() && m_openSet.empty() && m_anchors.empty()) {
                const float pct = (m_stats.levelEndX > 1.0f)
                    ? std::min(100.0f, 100.0f * (m_stats.bestProgressX / m_stats.levelEndX))
                    : 0.0f;
                char buf[64];
                std::snprintf(buf, sizeof(buf), "No path found (%.1f%%)", pct);
                m_stats.statusText = buf;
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

    struct RawEv { uint32_t tick; bool hold; float x; };
    std::vector<RawEv> raw;
    int32_t cur = goalNode;
    while (cur >= 0) {
        const auto& n = m_arena[cur];
        // Record X right before this step executed so playback triggers on the exact position
        const float triggerX = std::max(0.0f, n.state.x - n.state.speed * kSimDt);
        raw.push_back({ n.state.tick, n.inputHold, triggerX });
        cur = n.parent;
    }
    std::reverse(raw.begin(), raw.end());

    m_bestSchedule.clear();
    bool prevHold = false;
    for (const auto& r : raw) {
        if (r.hold != prevHold) {
            m_bestSchedule.push_back({ r.tick, r.hold, r.x });
            prevHold = r.hold;
        }
    }
}

bool Pathfinder::performRollbackLocked(SimState* outSafeState) {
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
    const int horizon = std::max(24, m_cfg.beamHorizonTicks);
    const int rollbackLimit = std::max(30, m_cfg.rollbackWindowTicks);

    while (ticksUsed < static_cast<uint64_t>(tickBudget)) {
        while (m_openSet.empty()) {
            if (!performRollbackLocked(nullptr)) {
                break;
            }
        }
        if (m_openSet.empty()) break;

        const int32_t curIdx = m_openSet.top().nodeIndex;
        m_openSet.pop();
        if (curIdx < 0 || curIdx >= static_cast<int32_t>(m_arena.size())) continue;
        const SearchNode cur = m_arena[curIdx];

        if (m_bestGoalNode >= 0 && cur.clicks >= m_bestGoalClicks) {
            continue;
        }

        if (m_arena.size() + 4 >= static_cast<size_t>(m_cfg.maxNodes)) {
            m_stats.statusText = "Node cap reached (optimizing)";
            break;
        }

        m_stats.nodesExpanded++;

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

        if (cur.state.reachedGoal) {
            if (cur.clicks < m_bestGoalClicks) {
                m_bestGoalClicks = cur.clicks;
                m_bestGoalNode = curIdx;
                m_stats.solutionFound = true;
                m_stats.bestClicks = cur.clicks;
                reconstructScheduleLocked(curIdx);
                m_stats.statusText = "Ready! " + std::to_string(cur.clicks) + " clicks (Press Play)";
            }
            if (!m_cfg.continuousOptimize) break;
            continue;
        }

        bool anyAlive = false;

        const bool airHoldMode = (cur.state.mode == GameMode::Ship ||
                                  cur.state.mode == GameMode::Wave ||
                                  cur.state.mode == GameMode::UFO ||
                                  cur.state.mode == GameMode::Swing);
        const bool robotHoldActive = (cur.state.mode == GameMode::Robot && cur.state.robotHoldTicks > 0 && cur.state.robotHoldTicks < 60);
        const bool orbInRange = !airHoldMode && hasOrbNearby(cur.state, m_grid);
        const bool allowHold = airHoldMode || cur.state.onGround || robotHoldActive || orbInRange;

        bool dangerAhead = true;
        if (!airHoldMode && cur.state.onGround) {
            dangerAhead = !m_sim.probeBeam(
                cur.state,
                false,
                false,
                std::max(horizon, 96),
                ticksUsed,
                nullptr
            );
        }

        const bool order[2] = { false, true };
        for (bool wantHold : order) {
            if (wantHold && (!allowHold || (!dangerAhead && !orbInRange))) {
                continue;
            }
            const uint32_t clickCost = (wantHold && !cur.state.isHolding) ? 1u : 0u;
            const uint32_t nextClicks = cur.clicks + clickCost;

            if (m_bestGoalNode >= 0 && nextClicks >= m_bestGoalClicks) {
                continue;
            }

            if (wantHold) {
                BeamRay ray;
                BeamRay* rayPtr = (m_cfg.showDebugBeam && m_recentRays.size() < 6) ? &ray : nullptr;
                bool beamAlive = false;

                if (!airHoldMode && cur.state.onGround) {
                    const int maxFlight = (cur.state.mode == GameMode::Ball || cur.state.mode == GameMode::Spider) ? 480 : 240;
                    BeamResult jumpRes = m_sim.probeJumpToLanding(
                        cur.state,
                        1,
                        maxFlight,
                        18,
                        ticksUsed,
                        rayPtr
                    );
                    beamAlive = jumpRes.survived;

                    if (!beamAlive && cur.state.mode == GameMode::Robot) {
                        BeamResult holdRes = m_sim.probeJumpToLanding(
                            cur.state,
                            30,
                            maxFlight,
                            18,
                            ticksUsed,
                            nullptr
                        );
                        beamAlive = holdRes.survived;
                    }
                } else {
                    const bool sustain = (cur.state.mode == GameMode::Ship ||
                                          cur.state.mode == GameMode::Wave ||
                                          cur.state.mode == GameMode::Robot);
                    if (cur.state.mode == GameMode::Wave || cur.state.mode == GameMode::Ship) {
                        const int shortH = (cur.state.mode == GameMode::Wave) ? 6 : 12;
                        beamAlive = m_sim.probeBeamDetailed(
                            cur.state, true, true, shortH, ticksUsed, rayPtr, -1
                        ).survived;
                    } else {
                        beamAlive = m_sim.probeBeamDetailed(
                            cur.state, true, sustain, std::min(horizon, 48), ticksUsed, rayPtr, -1
                        ).survived;
                    }
                }

                if (rayPtr && !rayPtr->points.empty()) {
                    m_recentRays.push_back(std::move(*rayPtr));
                }

                if (!beamAlive) {
                    m_stats.beamsPruned++;
                    continue;
                }
            }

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

    if (tickBudget > 0) {
        runSearchSlice(tickBudget);
    }

    std::lock_guard<std::mutex> lock(m_mutex);
    uint64_t liveProbeTicks = 0;
    const int baseHorizon = std::max(48, m_cfg.beamHorizonTicks);
    const bool airHoldMode = (liveState.mode == GameMode::Ship ||
                              liveState.mode == GameMode::Wave ||
                              liveState.mode == GameMode::UFO ||
                              liveState.mode == GameMode::Swing);

    // -------------------------------------------------------------------------
    // DISCRETE GROUND MODES (Cube, Ball, Spider, Robot)
    // Every tick:
    //  1. Ray-simulate NOT clicking forward.
    //  2. If NOT clicking survives, do NOT click (keep re-checking next tick).
    //  3. If NOT clicking dies ahead, ray-simulate JUMPING all the way until
    //     landing + post-landing safety buffer (18 ticks).
    //     - If jumping and landing dies -> do NOT jump! (Keep checking next tick.)
    //     - If jumping and landing survives -> FIRE JUMP!
    // -------------------------------------------------------------------------
    if (!airHoldMode) {
        if (!liveState.onGround) {
            // Proactively probe mid-air JumpOrbs (Yellow/Pink/Red/Blue/Green/Black/Dash/Spider)
            if (hasOrbNearby(liveState, m_grid)) {
                BeamRay skipRay, orbRay;
                const int orbHorizon = 180;
                BeamResult skipRes = m_sim.probeBeamDetailed(
                    liveState, false, false, orbHorizon, liveProbeTicks,
                    m_cfg.showDebugBeam ? &skipRay : nullptr
                );
                if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(skipRay));
                if (skipRes.survived) {
                    outHold = false;
                    m_consecutiveDeadTicks = 0;
                    m_stats.ticksSimulated += liveProbeTicks;
                    updateRateStatsLocked(liveProbeTicks);
                    return true;
                }
                const int maxOrbFlight = 480;
                BeamResult orbRes = m_sim.probeJumpToLanding(
                    liveState, 1, maxOrbFlight, 24, liveProbeTicks,
                    m_cfg.showDebugBeam ? &orbRay : nullptr
                );
                if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(orbRay));
                m_stats.ticksSimulated += liveProbeTicks;
                updateRateStatsLocked(liveProbeTicks);
                if (orbRes.survived || (skipRes.ticksSurvived <= 4 && orbRes.ticksSurvived > skipRes.ticksSurvived)) {
                    outHold = !liveState.isHolding; // fresh edge click if already holding
                    m_consecutiveDeadTicks = 0;
                    return true;
                }
            }
            if (liveState.mode == GameMode::Robot && liveState.robotHoldTicks > 0 && liveState.isHolding) {
                if (m_robotTargetHold > 0) {
                    outHold = (liveState.robotHoldTicks < m_robotTargetHold);
                    m_consecutiveDeadTicks = 0;
                    m_stats.ticksSimulated += liveProbeTicks;
                    updateRateStatsLocked(liveProbeTicks);
                    return true;
                }
                // Check full arc to landing before releasing Robot hold!
                BeamRay releaseRay, holdRay;
                const int fullHorizon = 180;
                BeamResult relRes = m_sim.probeBeamDetailed(
                    liveState, false, false, fullHorizon, liveProbeTicks,
                    m_cfg.showDebugBeam ? &releaseRay : nullptr
                );
                if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(releaseRay));
                if (relRes.survived) {
                    outHold = false;
                    m_consecutiveDeadTicks = 0;
                } else {
                    BeamResult hRes = m_sim.probeBeamDetailed(
                        liveState, true, true, fullHorizon, liveProbeTicks,
                        m_cfg.showDebugBeam ? &holdRay : nullptr, 24
                    );
                    if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(holdRay));
                    outHold = hRes.survived || (hRes.ticksSurvived > relRes.ticksSurvived);
                }
            } else {
                outHold = false;
            }
            m_stats.ticksSimulated += liveProbeTicks;
            updateRateStatsLocked(liveProbeTicks);
            return true;
        }

        // Grounded: check NO-CLICK ray first (0 clicks)
        BeamRay noClickRay;
        const int noClickHorizon = std::max(baseHorizon, 120);
        BeamResult noClickRes = m_sim.probeBeamDetailed(
            liveState, false, false, noClickHorizon, liveProbeTicks,
            m_cfg.showDebugBeam ? &noClickRay : nullptr
        );
        if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(noClickRay));

        if (noClickRes.survived) {
            outHold = false;
            m_consecutiveDeadTicks = 0;
            m_stats.ticksSimulated += liveProbeTicks;
            updateRateStatsLocked(liveProbeTicks);
            return true;
        }

        // NO-CLICK dies ahead -> ray-simulate JUMP all the way until LANDING + buffer!
        const int maxFlightTicks = (liveState.mode == GameMode::Ball || liveState.mode == GameMode::Spider) ? 480 : 240;
        const int postLandBuffer = 24;
        BeamRay jumpRay;
        BeamResult jumpRes = m_sim.probeJumpToLanding(
            liveState,
            1,
            maxFlightTicks,
            postLandBuffer,
            liveProbeTicks,
            m_cfg.showDebugBeam ? &jumpRay : nullptr
        );

        int chosenRobotHold = 1;
        if (!jumpRes.survived && liveState.mode == GameMode::Robot) {
            const int robotHolds[4] = { 14, 28, 44, 60 };
            for (int rh : robotHolds) {
                BeamRay holdJumpRay;
                BeamResult holdJumpRes = m_sim.probeJumpToLanding(
                    liveState,
                    rh,
                    maxFlightTicks,
                    postLandBuffer,
                    liveProbeTicks,
                    m_cfg.showDebugBeam ? &holdJumpRay : nullptr
                );
                if (holdJumpRes.survived || holdJumpRes.ticksSurvived > jumpRes.ticksSurvived) {
                    jumpRes = holdJumpRes;
                    jumpRay = std::move(holdJumpRay);
                    chosenRobotHold = rh;
                }
                if (jumpRes.survived) break;
            }
        }

        if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(jumpRay));

        m_stats.ticksSimulated += liveProbeTicks;
        updateRateStatsLocked(liveProbeTicks);

        if (jumpRes.survived) {
            if (liveState.mode == GameMode::Robot) m_robotTargetHold = static_cast<uint32_t>(chosenRobotHold);
            outHold = true;
            m_consecutiveDeadTicks = 0;
            return true;
        }

        if (noClickRes.ticksSurvived <= 3 && jumpRes.ticksSurvived > noClickRes.ticksSurvived) {
            outHold = true;
            m_consecutiveDeadTicks = 0;
            return true;
        }

        // Portal-transition escape: if a mode/gravity portal is ahead and jumping/flipping
        // buys significantly more survival time toward the portal corridor, take it.
        if (jumpRes.ticksSurvived > noClickRes.ticksSurvived + 18) {
            std::vector<uint32_t> ahead;
            m_grid.queryXRange(liveState.x, std::max(noClickRes.endX, jumpRes.endX), ahead);
            for (uint32_t idx : ahead) {
                const auto kind = m_grid.objects()[idx].kind;
                if (kind == ObjKind::PortalMode || kind == ObjKind::PortalGravity) {
                    outHold = true;
                    m_consecutiveDeadTicks = 0;
                    return true;
                }
            }
        }

        outHold = false;
        m_stats.beamsPruned += 1;
        ++m_consecutiveDeadTicks;

        if (m_consecutiveDeadTicks >= static_cast<uint32_t>(std::max(30, m_cfg.rollbackWindowTicks))) {
            if (performRollbackLocked(&outSafeRollbackState)) {
                outTriggerRollback = true;
            }
        }
        return false;
    }

    // -------------------------------------------------------------------------
    // AIR / CONTINUOUS MODES (Ship, Wave, UFO, Swing) — Corridor-Centering MPC
    // Never hug the floor/ceiling waiting to die! Ray-simulate both no-click and
    // click branches ahead, maximize survival first, then steer smoothly toward
    // the midpoint of the upcoming safe corridor.
    // -------------------------------------------------------------------------
    int airHorizon = std::max(baseHorizon, 120);
    if (liveState.mode == GameMode::Ship || liveState.mode == GameMode::Swing) {
        airHorizon = std::max(baseHorizon, 240);
    } else if (liveState.mode == GameMode::UFO) {
        airHorizon = std::max(baseHorizon, 300);
    } else if (liveState.mode == GameMode::Wave) {
        airHorizon = std::max(baseHorizon, 144);
    }

    // Find the upcoming safe corridor midpoint from local SpatialGrid hazards
    std::vector<uint32_t> nearObjs;
    const float lookDist = liveState.speed * (static_cast<float>(airHorizon + 180) * kSimDt);
    m_grid.queryXRange(liveState.x - 10.0f, liveState.x + lookDist, nearObjs);

    float targetY = 745.0f; // default safe mid-arena altitude
    bool foundGap = false;
    float bestX = 1e30f;
    float gapLo = 90.0f + liveState.halfH;
    float gapHi = 1400.0f - liveState.halfH;
    for (uint32_t idx : nearObjs) {
        const auto& o = m_grid.objects()[idx];
        if (o.kind != ObjKind::Hazard) continue;
        if (o.box.maxX < liveState.x) continue;
        if (o.box.minX < bestX - 10.0f) {
            bestX = o.box.minX;
            gapLo = 90.0f + liveState.halfH;
            gapHi = 1400.0f - liveState.halfH;
            foundGap = true;
        }
        if (std::fabs(o.box.minX - bestX) <= 10.0f) {
            if (o.box.minY <= 110.0f) gapLo = std::max(gapLo, o.box.maxY);
            if (o.box.maxY >= 1380.0f) gapHi = std::min(gapHi, o.box.minY);
        }
    }
    if (foundGap && gapHi > gapLo + 20.0f) {
        targetY = 0.5f * (gapLo + gapHi);
    } else {
        targetY = std::clamp(liveState.y, 260.0f, 1200.0f);
    }

    // Score a candidate trajectory: survival dominates, then corridor centering + damping
    auto scoreRay = [&](const BeamResult& r, bool isHold) -> float {
        float s = r.survived ? 100000.0f : static_cast<float>(r.ticksSurvived) * 200.0f;
        const float distToCenter = std::fabs(r.endY - targetY);
        s -= distToCenter * 1.5f;
        // Slight preference for releasing when scores tie (saves clicks)
        if (!isHold) s += 16.0f;
        return s;
    };

    const bool isHoldFlight = (liveState.mode == GameMode::Ship || liveState.mode == GameMode::Wave);

    BeamRay noClickRay;
    BeamResult noClickRes = m_sim.probeBeamDetailed(
        liveState, false, false, airHorizon, liveProbeTicks,
        m_cfg.showDebugBeam ? &noClickRay : nullptr
    );
    if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(noClickRay));

    // Wait-Then-Act MPC: if pure coasting dies late, also check releasing for 16 ticks
    // and THEN tapping/holding. Prevents premature hops/climbs into upper pillar lips!
    if (!noClickRes.survived && noClickRes.ticksSurvived >= 20) {
        const int delays[3] = { 16, 36, 60 };
        const bool isHoldFlightD = (liveState.mode == GameMode::Ship || liveState.mode == GameMode::Wave);
        for (int delay : delays) {
            if (noClickRes.survived) break;
            if (delay >= noClickRes.ticksSurvived - 4) break;
            SimState delayed = liveState;
            bool dAlive = true;
            int dTicks = 0;
            for (int i = 0; i < delay; ++i) {
                if (!m_sim.step(delayed, false)) { dAlive = false; dTicks = i + 1; break; }
                ++liveProbeTicks; dTicks = i + 1;
                if (delayed.reachedGoal) break;
            }
            if (dAlive && !delayed.reachedGoal) {
                delayed.isHolding = false;
                const int remH = std::max(24, airHorizon - dTicks);
                if (liveState.mode == GameMode::UFO) {
                    const int dCads[3] = { 1, 22, 36 };
                    for (int dc : dCads) {
                        SimState dsim = delayed;
                        BeamResult dRes;
                        dRes.survived = true;
                        dRes.endX = dsim.x; dRes.endY = dsim.y;
                        for (int k = 0; k < remH; ++k) {
                            const bool dh = (dc == 1) ? (k == 0) : ((k % dc) == 0);
                            if (!m_sim.step(dsim, dh)) {
                                dRes.survived = false;
                                dRes.ticksSurvived = k + 1;
                                break;
                            }
                            ++liveProbeTicks;
                            dRes.ticksSurvived = k + 1;
                            dRes.endX = dsim.x; dRes.endY = dsim.y;
                            if (dsim.reachedGoal) break;
                        }
                        dRes.ticksSurvived += dTicks;
                        if (scoreRay(dRes, false) > scoreRay(noClickRes, false)) {
                            noClickRes = dRes;
                        }
                        if (noClickRes.survived) break;
                    }
                } else {
                    BeamResult dRes = m_sim.probeBeamDetailed(
                        delayed, true, isHoldFlightD, remH, liveProbeTicks, nullptr,
                        isHoldFlightD ? 20 : 1
                    );
                    dRes.ticksSurvived += dTicks;
                    if (scoreRay(dRes, false) > scoreRay(noClickRes, false)) {
                        noClickRes = dRes;
                    }
                }
            }
        }
    }

    SimState clickStart = liveState;
    if (liveState.mode == GameMode::UFO || liveState.mode == GameMode::Swing) {
        clickStart.isHolding = false;
    }

    BeamRay clickRay;
    BeamResult clickRes;
    bool clickReady = false;

    if (isHoldFlight) {
        const int evalHorizon = (liveState.mode == GameMode::Wave) ? 36 : 48;
        // Compare short immediate hold vs release for MPC steering, verified against airHorizon
        const int pulses[3] = { 12, 28, -1 };
        for (int p : pulses) {
            BeamRay candRay;
            BeamResult candRes = m_sim.probeBeamDetailed(
                clickStart,
                true,
                (p < 0),
                airHorizon,
                liveProbeTicks,
                (!clickReady && m_cfg.showDebugBeam) ? &candRay : nullptr,
                p
            );
            if (!clickReady || scoreRay(candRes, true) > scoreRay(clickRes, true)) {
                clickRes = candRes;
                if (m_cfg.showDebugBeam && !clickReady) clickRay = std::move(candRay);
                clickReady = true;
            }
        }
        (void)evalHorizon;
    } else if (liveState.mode == GameMode::UFO) {
        // Check tap now vs multi-hop cadence vs release
        const int cadences[4] = { 1, 36, 22, 12 };
        for (int cad : cadences) {
            SimState sim = clickStart;
            BeamResult candRes;
            candRes.survived = true;
            candRes.endX = sim.x;
            candRes.endY = sim.y;
            for (int i = 0; i < airHorizon; ++i) {
                const bool h = (cad == 1) ? (i == 0) : ((i % cad) == 0);
                if (!m_sim.step(sim, h)) {
                    candRes.survived = false;
                    candRes.ticksSurvived = i + 1;
                    break;
                }
                ++liveProbeTicks;
                candRes.ticksSurvived = i + 1;
                candRes.endX = sim.x;
                candRes.endY = sim.y;
                if (sim.reachedGoal) break;
            }
            if (!clickReady || scoreRay(candRes, true) > scoreRay(clickRes, true)) {
                clickRes = candRes;
                clickReady = true;
            }
        }
        if (m_cfg.showDebugBeam) {
            clickRay.alive = clickRes.survived;
            clickRay.isClickBranch = true;
            clickRay.points.emplace_back(liveState.x, liveState.y);
            clickRay.points.emplace_back(clickRes.endX, clickRes.endY);
        }
    } else {
        // Swing: test flipping gravity now (1-tick press)
        clickRes = m_sim.probeBeamDetailed(
            clickStart,
            true,
            false,
            airHorizon,
            liveProbeTicks,
            m_cfg.showDebugBeam ? &clickRay : nullptr,
            1
        );
        clickReady = true;
    }

    if (m_cfg.showDebugBeam) outDebugRays.push_back(std::move(clickRay));

    m_stats.ticksSimulated += liveProbeTicks;
    updateRateStatsLocked(liveProbeTicks);

    // Choose the higher-scoring action (survival first, then corridor centering!)
    const bool wantClick = (scoreRay(clickRes, true) > scoreRay(noClickRes, false));

    if (wantClick) {
        if (!isHoldFlight && liveState.isHolding) {
            outHold = false; // release for 1 tick to re-arm discrete edge
        } else {
            outHold = true;
        }
        m_consecutiveDeadTicks = 0;
        return true;
    }

    if (noClickRes.survived) {
        outHold = false;
        m_consecutiveDeadTicks = 0;
        return true;
    }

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
