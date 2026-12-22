#include "PhysicsSim.hpp"
#include <algorithm>
#include <cmath>

namespace beambot {

void SpatialGrid::clear() {
    m_objects.clear();
    m_buckets.clear();
    m_levelEndX = 10000.0f;
}

void SpatialGrid::build(const std::vector<GameObjectLite>& objects) {
    m_objects = objects;
    m_buckets.clear();
    m_levelEndX = 1000.0f;

    for (uint32_t i = 0; i < static_cast<uint32_t>(m_objects.size()); ++i) {
        const auto& obj = m_objects[i];
        m_levelEndX = std::max(m_levelEndX, obj.box.maxX + 300.0f);

        int c0 = static_cast<int>(std::floor(obj.box.minX / kCellWidth));
        int c1 = static_cast<int>(std::floor(obj.box.maxX / kCellWidth));
        for (int c = c0; c <= c1; ++c) {
            m_buckets[c].push_back(i);
        }
    }
}

void SpatialGrid::queryXRange(float minX, float maxX, std::vector<uint32_t>& outIndices) const {
    outIndices.clear();
    int c0 = static_cast<int>(std::floor(minX / kCellWidth));
    int c1 = static_cast<int>(std::floor(maxX / kCellWidth));
    for (int c = c0; c <= c1; ++c) {
        auto it = m_buckets.find(c);
        if (it != m_buckets.end()) {
            const auto& vec = it->second;
            outIndices.insert(outIndices.end(), vec.begin(), vec.end());
        }
    }
}

void PhysicsSim::applyModePhysics(SimState& s, bool pressedEdge, bool holding) const {
    if (s.dashing) {
        if (holding) {
            s.yVel = 0.0f;
            s.onGround = false;
            return;
        }
        s.dashing = false;
    }

    const float gSign = s.upsideDown ? -1.0f : 1.0f;
    const bool mini = s.isMini;
    const bool canJump = !s.jBlockActive;

    switch (s.mode) {
        case GameMode::Cube: {
            // Real GD 2.2 Cube physics (11.18 * 60 = 670.8 u/s, 0.958 * 3600 = 3448.8 u/s^2)
            const float jumpV = mini ? 548.0f : 670.8f;
            const float grav = mini ? 4260.0f : 3448.8f;
            const float maxV = mini ? 840.0f : 900.0f;
            if (pressedEdge && s.onGround && canJump) {
                s.yVel = jumpV * gSign;
                s.onGround = false;
            }
            s.yVel -= grav * gSign * kSimDt;
            s.yVel = std::clamp(s.yVel, -maxV, maxV);
            break;
        }
        case GameMode::Ship: {
            if (s.ship22Physics) {
                // GD 2.2 ship physics: symmetric, responsive, tighter vertical cap
                const float sizeScale = mini ? 1.20f : 1.0f;
                const float thrust = (holding ? 1650.0f : -1400.0f) * sizeScale;
                const float maxV = mini ? 540.0f : 468.0f;
                s.yVel += thrust * gSign * kSimDt;
                s.yVel = std::clamp(s.yVel, -maxV, maxV);
            } else {
                // Classic GD 2.1 ship physics: heavier, classic upside-down asymmetry
                const float sizeScale = mini ? 1.18f : 1.0f;
                float accel = holding ? 1380.0f : -1180.0f;
                if (s.upsideDown) {
                    accel = holding ? 1310.0f : -1240.0f; // Classic 2.1 upside-down feel
                }
                const float maxV = mini ? 504.0f : 432.0f;
                s.yVel += accel * sizeScale * gSign * kSimDt;
                s.yVel = std::clamp(s.yVel, -maxV, maxV);
            }
            s.onGround = false;
            break;
        }
        case GameMode::Ball: {
            const float grav = mini ? 3150.0f : 2400.0f;
            const float flipKick = mini ? 105.0f : 120.0f;
            const float maxV = mini ? 800.0f : 850.0f;
            if (pressedEdge && s.onGround) {
                s.upsideDown = !s.upsideDown;
                s.onGround = false;
                // Push Ball toward the NEW gravity surface (up when upsideDown=true, down when false)
                s.yVel = (s.upsideDown ? flipKick : -flipKick);
            }
            const float ngSign = s.upsideDown ? -1.0f : 1.0f;
            s.yVel -= grav * ngSign * kSimDt;
            s.yVel = std::clamp(s.yVel, -maxV, maxV);
            break;
        }
        case GameMode::UFO: {
            const float hopV = mini ? 380.0f : 430.0f;
            const float grav = mini ? 2750.0f : 2100.0f;
            const float maxV = mini ? 720.0f : 750.0f;
            if (pressedEdge) {
                s.yVel = hopV * gSign;
                s.onGround = false;
            }
            s.yVel -= grav * gSign * kSimDt;
            s.yVel = std::clamp(s.yVel, -maxV, maxV);
            break;
        }
        case GameMode::Wave: {
            // Big wave = 45° (±1.0x speed); Mini wave = steep 63.4° (±2.0x speed)
            const float slope = (holding ? 1.0f : -1.0f) * (mini ? 2.0f : 1.0f);
            s.yVel = slope * gSign * s.speed;
            s.onGround = false;
            break;
        }
        case GameMode::Robot: {
            const float jumpV = mini ? 410.0f : 460.0f;
            const float holdBoost = mini ? 1300.0f : 1100.0f;
            const float grav = mini ? 3500.0f : 2650.0f;
            const uint32_t maxHoldTicks = mini ? 48u : 60u;
            if (pressedEdge && s.onGround && canJump) {
                s.yVel = jumpV * gSign;
                s.onGround = false;
                s.robotHoldTicks = 1;
            } else if (holding && s.robotHoldTicks > 0 && s.robotHoldTicks < maxHoldTicks) {
                s.yVel += holdBoost * gSign * kSimDt;
                ++s.robotHoldTicks;
            } else {
                s.robotHoldTicks = 0;
            }
            s.yVel -= grav * gSign * kSimDt;
            s.yVel = std::clamp(s.yVel, -900.0f, 900.0f);
            break;
        }
        case GameMode::Spider: {
            const float snapV = mini ? 2800.0f : 2400.0f;
            if (pressedEdge && s.onGround) {
                s.upsideDown = !s.upsideDown;
                s.yVel = s.upsideDown ? snapV : -snapV;
                s.onGround = false;
            }
            const float ngSign = s.upsideDown ? -1.0f : 1.0f;
            s.yVel -= snapV * ngSign * kSimDt;
            s.yVel = std::clamp(s.yVel, -snapV, snapV);
            break;
        }
        case GameMode::Swing: {
            const float grav = mini ? 2450.0f : 1900.0f;
            const float maxV = mini ? 590.0f : 540.0f;
            if (pressedEdge) {
                s.upsideDown = !s.upsideDown;
            }
            const float ngSign = s.upsideDown ? -1.0f : 1.0f;
            s.yVel -= grav * ngSign * kSimDt;
            s.yVel = std::clamp(s.yVel, -maxV, maxV);
            s.onGround = false;
            break;
        }
    }
}

void PhysicsSim::resolveCollisions(SimState& s, bool pressedEdge, bool holding) const {
    s.syncHitboxSize();
    const float prevGroundY = 90.0f + s.halfH;
    const float ceilingY = 1400.0f - s.halfH;

    s.onGround = false;

    // Default floor
    if (s.y <= prevGroundY) {
        s.y = prevGroundY;
        if (!s.upsideDown && s.yVel < 0.0f) s.yVel = 0.0f;
        if (!s.upsideDown) s.onGround = true;
        if (s.mode == GameMode::Wave) s.isDead = true;
    }
    if (s.y >= ceilingY) {
        s.y = ceilingY;
        if (s.upsideDown && s.yVel > 0.0f) s.yVel = 0.0f;
        if (s.upsideDown) s.onGround = true;
        if (s.mode == GameMode::Wave) s.isDead = true;
    }

    const AABB playerBox = s.getAABB();
    const AABB hazardBox = s.getHazardAABB();

    m_grid.queryXRange(playerBox.minX - 2.0f, playerBox.maxX + 2.0f, m_queryScratch);

    s.dBlockActive = false;
    s.hBlockActive = false;
    s.jBlockActive = false;
    for (uint32_t idx : m_queryScratch) {
        const GameObjectLite& obj = m_grid.objects()[idx];
        if (obj.kind == ObjKind::SpecialBlock && playerBox.overlaps(obj.box)) {
            const auto mod = static_cast<BlockMod>(obj.paramU8);
            if (mod == BlockMod::DBlock) s.dBlockActive = true;
            else if (mod == BlockMod::HBlock) s.hBlockActive = true;
            else if (mod == BlockMod::JBlock) s.jBlockActive = true;
            else if (mod == BlockMod::SBlock) s.dashing = false;
        }
    }

    auto snapToSurface = [&](bool up) {
        const float targetFloor = 90.0f + s.halfH;
        const float targetCeil  = 1400.0f - s.halfH;
        float bestY = up ? targetCeil : targetFloor;
        for (uint32_t si : m_queryScratch) {
            const GameObjectLite& so = m_grid.objects()[si];
            if (so.kind != ObjKind::Solid) continue;
            if (playerBox.maxX <= so.box.minX + 1.0f || playerBox.minX >= so.box.maxX - 1.0f) continue;
            if (up && so.box.minY >= s.y && so.box.minY - s.halfH < bestY) {
                bestY = so.box.minY - s.halfH;
            } else if (!up && so.box.maxY <= s.y && so.box.maxY + s.halfH > bestY) {
                bestY = so.box.maxY + s.halfH;
            }
        }
        s.y = bestY;
        s.yVel = 0.0f;
        s.onGround = true;
    };

    for (uint32_t idx : m_queryScratch) {
        const GameObjectLite& obj = m_grid.objects()[idx];
        switch (obj.kind) {
            case ObjKind::Hazard: {
                if (hazardBox.overlaps(obj.box)) {
                    s.isDead = true;
                    return;
                }
                break;
            }
            case ObjKind::Solid: {
                if (s.mode == GameMode::Wave) {
                    // GD Wave uses a smaller centered hitbox against solid geometry; D-blocks allow sliding
                    if (hazardBox.overlaps(obj.box)) {
                        if (s.dBlockActive) {
                            const float penTop = obj.box.maxY - playerBox.minY;
                            const float penBottom = playerBox.maxY - obj.box.minY;
                            if (penTop < penBottom) s.y = obj.box.maxY + s.halfH;
                            else s.y = obj.box.minY - s.halfH;
                            s.yVel = 0.0f;
                        } else {
                            s.isDead = true;
                            return;
                        }
                    }
                    break;
                }
                if (!playerBox.overlaps(obj.box)) break;

                // Vertical landing vs side crash
                const float penTop = obj.box.maxY - playerBox.minY;
                const float penBottom = playerBox.maxY - obj.box.minY;
                const float penLeft = playerBox.maxX - obj.box.minX;

                if (!s.upsideDown && s.yVel <= 0.0f && penTop > 0.0f && penTop < 12.0f) {
                    s.y = obj.box.maxY + s.halfH;
                    s.yVel = 0.0f;
                    s.onGround = true;
                } else if (s.upsideDown && s.yVel >= 0.0f && penBottom > 0.0f && penBottom < 18.0f) {
                    s.y = obj.box.minY - s.halfH;
                    s.yVel = 0.0f;
                    s.onGround = true;
                } else if (s.mode == GameMode::Ship || s.mode == GameMode::UFO || s.mode == GameMode::Swing) {
                    if (penTop < penBottom && penTop < 14.0f) {
                        s.y = obj.box.maxY + s.halfH;
                        if (s.yVel < 0.0f) s.yVel = 0.0f;
                    } else if (penBottom < 14.0f) {
                        s.y = obj.box.minY - s.halfH;
                        if (s.yVel > 0.0f) s.yVel = 0.0f;
                    } else if (penLeft > 4.0f) {
                        s.isDead = true;
                        return;
                    }
                } else if (s.hBlockActive && penBottom > 0.0f && penBottom < 18.0f && !s.upsideDown) {
                    s.y = obj.box.minY - s.halfH;
                    if (s.yVel > 0.0f) s.yVel = 0.0f;
                } else if (penLeft > 3.5f) {
                    s.isDead = true;
                    return;
                }
                break;
            }
            case ObjKind::JumpPad: {
                if (playerBox.overlaps(obj.box)) {
                    const auto ptype = static_cast<PadType>(obj.paramU8);
                    const float scale = s.isMini ? 0.85f : 1.0f;
                    if (ptype == PadType::Gravity) {
                        if (s.lastPadObjId != static_cast<uint32_t>(obj.id)) {
                            s.upsideDown = !s.upsideDown;
                            s.yVel = s.upsideDown ? (260.0f * scale) : (-260.0f * scale);
                            s.lastPadObjId = static_cast<uint32_t>(obj.id);
                        }
                    } else if (ptype == PadType::Spider) {
                        if (s.lastPadObjId != static_cast<uint32_t>(obj.id)) {
                            s.upsideDown = !s.upsideDown;
                            snapToSurface(s.upsideDown);
                            s.lastPadObjId = static_cast<uint32_t>(obj.id);
                            continue;
                        }
                    } else {
                        const float gSign = s.upsideDown ? -1.0f : 1.0f;
                        s.yVel = (obj.paramF > 0.0f ? obj.paramF : 760.0f) * scale * gSign;
                    }
                    s.onGround = false;
                }
                break;
            }
            case ObjKind::JumpOrb: {
                if ((pressedEdge || holding) && s.lastOrbObjId != static_cast<uint32_t>(obj.id) && playerBox.overlaps(obj.box)) {
                    const float gSign = s.upsideDown ? -1.0f : 1.0f;
                    const float scale = s.isMini ? 0.85f : 1.0f;
                    const auto otype = static_cast<OrbType>(obj.paramU8);
                    switch (otype) {
                        case OrbType::Blue: {
                            s.upsideDown = !s.upsideDown;
                            const float kick = (obj.paramF > 0.0f ? obj.paramF : 260.0f) * scale;
                            s.yVel = s.upsideDown ? kick : -kick;
                            break;
                        }
                        case OrbType::Green: {
                            s.upsideDown = !s.upsideDown;
                            const float kick = (obj.paramF > 0.0f ? obj.paramF : 590.0f) * scale;
                            s.yVel = s.upsideDown ? kick : -kick;
                            break;
                        }
                        case OrbType::Black: {
                            const float slam = (obj.paramF < 0.0f ? -obj.paramF : 900.0f);
                            s.yVel = -slam * gSign;
                            break;
                        }
                        case OrbType::Dash: {
                            s.dashing = true;
                            s.yVel = 0.0f;
                            break;
                        }
                        case OrbType::Spider: {
                            s.upsideDown = !s.upsideDown;
                            snapToSurface(s.upsideDown);
                            break;
                        }
                        case OrbType::Yellow:
                        case OrbType::Pink:
                        case OrbType::Red:
                        default: {
                            s.yVel = (obj.paramF > 0.0f ? obj.paramF : 590.0f) * scale * gSign;
                            break;
                        }
                    }
                    s.onGround = false;
                    s.lastOrbObjId = static_cast<uint32_t>(obj.id);
                }
                break;
            }
            case ObjKind::PortalMode: {
                if (playerBox.overlaps(obj.box)) {
                    s.mode = static_cast<GameMode>(obj.paramU8);
                }
                break;
            }
            case ObjKind::PortalGravity: {
                if (playerBox.overlaps(obj.box)) {
                    s.upsideDown = (obj.paramU8 != 0);
                }
                break;
            }
            case ObjKind::PortalSize: {
                if (playerBox.overlaps(obj.box)) {
                    s.isMini = (obj.paramU8 != 0);
                    s.syncHitboxSize();
                }
                break;
            }
            case ObjKind::PortalSpeed: {
                if (playerBox.overlaps(obj.box) && obj.paramF > 10.0f) {
                    s.speed = obj.paramF;
                }
                break;
            }
            case ObjKind::SpecialBlock:
                break;
        }
    }

    if (s.x >= m_grid.levelEndX()) {
        s.reachedGoal = true;
    }
}

bool PhysicsSim::step(SimState& state, bool inputHold) const {
    if (state.isDead || state.reachedGoal) return !state.isDead;

    const bool pressedEdge = inputHold && !state.isHolding;
    state.isHolding = inputHold;

    applyModePhysics(state, pressedEdge, inputHold);
    state.x += state.speed * kSimDt;
    state.y += state.yVel * kSimDt;
    resolveCollisions(state, pressedEdge, inputHold);
    ++state.tick;

    return !state.isDead;
}

bool PhysicsSim::probeBeam(
    const SimState& start,
    bool clickNow,
    bool sustainHold,
    int horizonTicks,
    uint64_t& ticksCounter,
    BeamRay* debugRay
) const {
    return probeBeamDetailed(start, clickNow, sustainHold, horizonTicks, ticksCounter, debugRay, -1).survived;
}

BeamResult PhysicsSim::probeBeamDetailed(
    const SimState& start,
    bool clickNow,
    bool sustainHold,
    int horizonTicks,
    uint64_t& ticksCounter,
    BeamRay* debugRay,
    int holdDurationTicks
) const {
    SimState sim = start;
    BeamResult res;
    res.survived = true;
    res.endX = sim.x;
    res.endY = sim.y;

    if (debugRay) {
        debugRay->alive = true;
        debugRay->isClickBranch = clickNow;
        debugRay->points.clear();
        debugRay->points.reserve(static_cast<size_t>(horizonTicks / 2 + 2));
        debugRay->points.emplace_back(sim.x, sim.y);
    }

    for (int i = 0; i < horizonTicks; ++i) {
        bool hold = false;
        if (i == 0) {
            hold = clickNow;
        } else if (holdDurationTicks >= 0) {
            hold = clickNow && (i < holdDurationTicks);
        } else {
            hold = sustainHold;
        }

        const bool alive = step(sim, hold);
        ++ticksCounter;
        res.ticksSurvived = i + 1;
        res.endX = sim.x;
        res.endY = sim.y;
        if (i > 0 && sim.onGround) {
            res.landed = true;
        }

        if (debugRay && (i % 2 == 0 || !alive || i == horizonTicks - 1)) {
            debugRay->points.emplace_back(sim.x, sim.y);
        }

        if (!alive) {
            res.survived = false;
            if (debugRay) debugRay->alive = false;
            return res;
        }
        if (sim.reachedGoal) {
            res.survived = true;
            return res;
        }
    }
    return res;
}

BeamResult PhysicsSim::probeJumpToLanding(
    const SimState& start,
    int holdTicks,
    int maxFlightTicks,
    int postLandBufferTicks,
    uint64_t& ticksCounter,
    BeamRay* debugRay
) const {
    SimState sim = start;
    // Ensure fresh click edge when testing a jump ray from grounded state
    sim.isHolding = false;

    BeamResult res;
    res.survived = true;
    res.landed = false;
    res.endX = sim.x;
    res.endY = sim.y;

    if (debugRay) {
        debugRay->alive = true;
        debugRay->isClickBranch = true;
        debugRay->points.clear();
        debugRay->points.reserve(static_cast<size_t>(maxFlightTicks / 2 + 8));
        debugRay->points.emplace_back(sim.x, sim.y);
    }

    bool leftGround = false;
    int postLandTicksRemaining = -1;
    const int totalCap = std::max(16, maxFlightTicks) + std::max(0, postLandBufferTicks);

    for (int i = 0; i < totalCap; ++i) {
        const bool hold = (i == 0) || (holdTicks > 1 && i < holdTicks && !res.landed);
        const bool alive = step(sim, hold);
        ++ticksCounter;
        res.ticksSurvived = i + 1;
        res.endX = sim.x;
        res.endY = sim.y;

        if (debugRay && (i % 3 == 0 || !alive || i == totalCap - 1)) {
            debugRay->points.emplace_back(sim.x, sim.y);
        }

        if (!alive) {
            res.survived = false;
            if (debugRay) debugRay->alive = false;
            return res;
        }
        if (sim.reachedGoal) {
            res.survived = true;
            return res;
        }

        if (!sim.onGround) {
            leftGround = true;
        } else if (leftGround && !res.landed) {
            res.landed = true;
            postLandTicksRemaining = std::max(0, postLandBufferTicks);
            if (postLandTicksRemaining == 0) {
                return res;
            }
            continue;
        }

        if (postLandTicksRemaining > 0) {
            --postLandTicksRemaining;
            if (postLandTicksRemaining == 0) {
                return res;
            }
        } else if (!res.landed && i + 1 >= maxFlightTicks) {
            // Exceeded max flight ticks without landing (e.g., mode portal mid-air)
            return res;
        }
    }

    return res;
}

} // namespace beambot
