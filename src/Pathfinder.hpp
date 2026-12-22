#pragma once

#include "PhysicsSim.hpp"
#include <atomic>
#include <chrono>
#include <deque>
#include <queue>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace beambot {

// Compact state deduplication key for 0-1 BFS / Dijkstra min-click search
struct StateKey {
    uint32_t tick = 0;
    int32_t qY = 0;       // Quantized to 2.0 GD units
    int32_t qYVel = 0;    // Quantized to 12.0 units/s
    uint8_t flags = 0;    // bit 0: holding, bit 1: upsideDown, bits 2-4: mode

    bool operator==(const StateKey& o) const noexcept {
        return tick == o.tick && qY == o.qY && qYVel == o.qYVel && flags == o.flags;
    }
};

struct StateKeyHash {
    size_t operator()(const StateKey& k) const noexcept {
        uint64_t h = static_cast<uint64_t>(k.tick) * 0x9e3779b97f4a7c15ULL;
        h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.qY)) * 0xbf58476d1ce4e5b9ULL;
        h ^= static_cast<uint64_t>(static_cast<uint32_t>(k.qYVel)) * 0x94d049bb133111ebULL;
        h ^= static_cast<uint64_t>(k.flags) * 0x517cc1b727220a95ULL;
        return static_cast<size_t>(h ^ (h >> 30));
    }
};

struct SearchNode {
    SimState state;
    uint32_t clicks = 0;
    int32_t parent = -1;
    bool inputHold = false;
    bool dead = false;
};

struct SafeAnchor {
    int32_t nodeIndex = -1;
    uint32_t tick = 0;
    uint32_t clicks = 0;
    bool triedAltHold = false;
    bool triedAltRelease = false;
};

class Pathfinder {
public:
    explicit Pathfinder(const SpatialGrid& grid);
    ~Pathfinder();

    Pathfinder(const Pathfinder&) = delete;
    Pathfinder& operator=(const Pathfinder&) = delete;

    void setConfig(const SolverConfig& cfg);
    SolverConfig getConfig() const;

    // Resets search from a starting player state
    void reset(const SimState& startState);

    // Pre-Compute mode: launches background worker thread targeting >= targetTicksPerSec
    void startPreCompute(const SimState& startState);
    void stopPreCompute();
    bool isPreComputeRunning() const noexcept { return m_workerRunning.load(); }

    // Live Compute mode: executes a fast bounded search slice during gameplay
    // Returns the recommended hold state for `currentTick` using the best known path
    // or immediate invisible beam probing. Sets `outTriggerRollback` if 240 ticks all died.
    bool liveStep(
        const SimState& liveState,
        int tickBudget,
        bool& outHold,
        bool& outTriggerRollback,
        SimState& outSafeRollbackState,
        std::vector<BeamRay>& outDebugRays
    );

    // Returns a thread-safe copy of the best input event schedule found so far
    std::vector<InputEvent> getBestSchedule() const;

    // Looks up the desired hold state at `tick` from the best pre-computed schedule
    bool sampleScheduleHold(uint32_t tick) const;

    // Thread-safe stats snapshot
    SolverStats getStats() const;

    // Runs a single search chunk of up to `tickBudget` simulated ticks.
    // Exposed for both background worker and live slices.
    void runSearchSlice(int tickBudget);

private:
    const SpatialGrid& m_grid;
    PhysicsSim m_sim;

    mutable std::mutex m_mutex;
    SolverConfig m_cfg;
    SolverStats m_stats;

    // Flat arena for zero-allocation node expansion in the hot loop
    std::vector<SearchNode> m_arena;
    struct PQEntry {
        float fScore = 0.0f;
        uint32_t clicks = 0;
        float progressX = 0.0f;
        int32_t nodeIndex = -1;
        bool operator>(const PQEntry& o) const noexcept {
            if (fScore != o.fScore) return fScore > o.fScore;
            if (clicks != o.clicks) return clicks > o.clicks;
            return progressX < o.progressX;
        }
    };
    std::priority_queue<PQEntry, std::vector<PQEntry>, std::greater<PQEntry>> m_openSet; // A* min-heap
    std::deque<int32_t> m_deque; // Kept for rollback tracking
    std::unordered_map<StateKey, uint32_t, StateKeyHash> m_bestClicks;
    std::unordered_set<StateKey, StateKeyHash> m_deadBranches;
    std::vector<SafeAnchor> m_anchors;

    int32_t m_bestGoalNode = -1;
    uint32_t m_bestGoalClicks = UINT32_MAX;
    uint32_t m_consecutiveDeadTicks = 0;
    uint32_t m_robotTargetHold = 0;

    std::vector<InputEvent> m_bestSchedule;
    std::vector<BeamRay> m_recentRays;

    // Throughput tracking
    uint64_t m_rateTicksAccum = 0;
    std::chrono::steady_clock::time_point m_rateWindowStart;

    // Background Pre-Compute worker
    std::atomic<bool> m_stopRequested{false};
    std::atomic<bool> m_workerRunning{false};
    std::thread m_workerThread;

    StateKey makeKey(const SimState& s) const noexcept;
    void reconstructScheduleLocked(int32_t goalNode);
    bool performRollbackLocked(SimState* outSafeState = nullptr);
    void updateRateStatsLocked(uint64_t ticksAdded);
};

} // namespace beambot
