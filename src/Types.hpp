#pragma once

#include <cstdint>
#include <vector>
#include <string>

namespace beambot {

constexpr int kSimTPS = 240;
constexpr float kSimDt = 1.0f / static_cast<float>(kSimTPS);

enum class SolverMode : uint8_t {
    PreCompute = 0,
    LiveCompute = 1
};

enum class GameMode : uint8_t {
    Cube = 0,
    Ship,
    Ball,
    UFO,
    Wave,
    Robot,
    Spider,
    Swing
};

enum class ObjKind : uint8_t {
    Solid = 0,
    Hazard,
    PortalMode,
    PortalGravity,
    PortalSpeed,
    PortalSize,
    JumpPad,
    JumpOrb,
    SpecialBlock
};

enum class PadType : uint8_t {
    Jump    = 0, // Yellow / Pink / Red velocity pad
    Gravity = 1, // Blue gravity-flip pad
    Spider  = 2  // Spider snap-flip pad
};

enum class BlockMod : uint8_t {
    DBlock = 0, // Wave can slide on solids without dying
    HBlock = 1, // Cube/Robot won't crash on ceilings
    JBlock = 2, // Prevents jumping on landing
    SBlock = 3  // Stops Dash orbs
};

enum class OrbType : uint8_t {
    Yellow = 0, // upward jump (590)
    Pink   = 1, // low jump (430)
    Red    = 2, // high jump (790)
    Blue   = 3, // gravity flip + gentle kick
    Green  = 4, // gravity flip + strong jump
    Black  = 5, // fast slam toward current floor
    Dash   = 6, // straight horizontal dash
    Spider = 7  // gravity flip + instant snap
};

struct AABB {
    float minX = 0.0f;
    float minY = 0.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;

    inline bool overlaps(const AABB& o) const noexcept {
        return !(maxX <= o.minX || minX >= o.maxX || maxY <= o.minY || minY >= o.maxY);
    }
};

struct GameObjectLite {
    int id = 0;
    ObjKind kind = ObjKind::Solid;
    AABB box;
    float cx = 0.0f;
    float cy = 0.0f;
    // Payload: target GameMode, gravity sign (1=upsideDown), size (1=mini), or speed multiplier
    uint8_t paramU8 = 0;
    float paramF = 0.0f;
};

struct SimState {
    uint32_t tick = 0;
    float x = 0.0f;
    float y = 105.0f;
    float yVel = 0.0f;
    float speed = 311.58f; // Normal 1x GD horizontal speed (units/sec)
    float halfW = 15.0f;
    float halfH = 15.0f;
    GameMode mode = GameMode::Cube;
    bool upsideDown = false;
    bool isMini = false;
    bool ship22Physics = true; // true = GD 2.2 ship physics, false = classic GD 2.1 ship physics
    bool onGround = true;
    bool isHolding = false;
    bool isDead = false;
    bool reachedGoal = false;
    uint32_t robotHoldTicks = 0;
    uint32_t lastOrbObjId = 0;
    uint32_t lastPadObjId = 0;
    bool dashing = false;
    bool dBlockActive = false;
    bool hBlockActive = false;
    bool jBlockActive = false;

    inline void syncHitboxSize() noexcept {
        // Big player = 30x30 (half 15); Mini player = 18x18 (half 9, 0.6x scale)
        const float h = isMini ? 9.0f : 15.0f;
        halfW = h;
        halfH = h;
    }

    inline AABB getAABB() const noexcept {
        return { x - halfW, y - halfH, x + halfW, y + halfH };
    }

    inline AABB getHazardAABB() const noexcept {
        // GD inner hurtbox is smaller than solid collision box (approx 35% radius)
        const float hx = halfW * 0.35f;
        const float hy = halfH * 0.35f;
        return { x - hx, y - hy, x + hx, y + hy };
    }
};

struct InputEvent {
    uint32_t tick = 0;
    bool press = false;
    float x = 0.0f;
};

struct BeamRay {
    bool alive = false;
    bool isClickBranch = false;
    std::vector<std::pair<float, float>> points;
};

struct BeamResult {
    bool survived = false;
    bool landed = false;
    int ticksSurvived = 0;
    float endX = 0.0f;
    float endY = 0.0f;
};

struct SolverConfig {
    bool enabled = true;
    SolverMode mode = SolverMode::LiveCompute;
    bool ship22Physics = true;      // false = Ship 2.1, true = Ship 2.2
    int beamHorizonTicks = 72;      // Base lookahead length per invisible beam (0.3s @ 240 TPS)
    int rollbackWindowTicks = 240;  // 1 full second at 240 TPS
    int targetTicksPerSec = 2400;   // 10s of game time per 1s real time
    int anchorIntervalTicks = 60;   // Save a known-safe anchor every 0.25s
    int maxNodes = 250000;          // Flat arena cap for Android RAM safety
    bool showDebugBeam = true;
    bool continuousOptimize = true;
};

struct SolverStats {
    uint64_t ticksSimulated = 0;
    uint64_t nodesExpanded = 0;
    uint64_t beamsPruned = 0;
    uint64_t rollbacks = 0;
    uint32_t bestClicks = 0;
    uint32_t bestTickReached = 0;
    float bestProgressX = 0.0f;
    float levelEndX = 10000.0f;
    float measuredTicksPerSec = 0.0f;
    bool solutionFound = false;
    bool optimizing = false;
    bool deadEndRollback = false;
    std::string statusText = "Idle";
};

} // namespace beambot
