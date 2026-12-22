#pragma once

#include "Types.hpp"
#include <unordered_map>
#include <vector>

namespace beambot {

// Lightweight spatial hash grid so invisible beam ticks query only local hitboxes.
// Avoids scanning the entire level object vector on every 240 Hz step.
class SpatialGrid {
public:
    static constexpr float kCellWidth = 120.0f;

    void clear();
    void build(const std::vector<GameObjectLite>& objects);

    // Populates outIndices with candidate object indices intersecting [minX, maxX].
    void queryXRange(float minX, float maxX, std::vector<uint32_t>& outIndices) const;

    const std::vector<GameObjectLite>& objects() const noexcept { return m_objects; }
    float levelEndX() const noexcept { return m_levelEndX; }
    void setLevelEndX(float x) noexcept { m_levelEndX = x; }

private:
    std::vector<GameObjectLite> m_objects;
    std::unordered_map<int, std::vector<uint32_t>> m_buckets;
    float m_levelEndX = 10000.0f;
};

class PhysicsSim {
public:
    explicit PhysicsSim(const SpatialGrid& grid) : m_grid(grid) {}

    // Advances a single 240 TPS tick in-place. Returns true if still alive.
    bool step(SimState& state, bool inputHold) const;

    // Fires an invisible beam forward for `horizonTicks` ticks holding or releasing
    // according to `clickNow` (tick 0) and `sustainHold` (ticks 1..holdDurationTicks-1).
    // Returns true if the player survives the entire beam horizon.
    bool probeBeam(
        const SimState& start,
        bool clickNow,
        bool sustainHold,
        int horizonTicks,
        uint64_t& ticksCounter,
        BeamRay* debugRay = nullptr
    ) const;

    // Detailed beam probe returning survival flag, exact ticks survived, and landing state.
    // `holdDurationTicks`: if >= 0 and `clickNow` is true, holds for that many ticks then releases.
    BeamResult probeBeamDetailed(
        const SimState& start,
        bool clickNow,
        bool sustainHold,
        int horizonTicks,
        uint64_t& ticksCounter,
        BeamRay* debugRay = nullptr,
        int holdDurationTicks = -1
    ) const;

    // Discrete-mode landing ray: fires a jump/flip click on tick 0 (holding for `holdTicks`
    // in Robot mode) and simulates all the way until the player LANDS (`onGround == true`)
    // PLUS `postLandBufferTicks` ticks of safe running afterwards.
    // Prevents jumping early into a spike or landing directly onto a hazard.
    BeamResult probeJumpToLanding(
        const SimState& start,
        int holdTicks,
        int maxFlightTicks,
        int postLandBufferTicks,
        uint64_t& ticksCounter,
        BeamRay* debugRay = nullptr
    ) const;

    const SpatialGrid& grid() const noexcept { return m_grid; }

private:
    const SpatialGrid& m_grid;
    mutable std::vector<uint32_t> m_queryScratch;

    void applyModePhysics(SimState& s, bool pressedEdge, bool holding) const;
    void resolveCollisions(SimState& s, bool pressedEdge, bool holding) const;
};

} // namespace beambot
