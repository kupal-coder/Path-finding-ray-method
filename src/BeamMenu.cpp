#include "BeamMenu.hpp"
#include <array>
#include <cmath>
#include <sstream>
#include <iomanip>

using namespace geode::prelude;

namespace {

float mapPlayerSpeedToUnits(float playerSpeed) {
    if (playerSpeed <= 0.75f) return 251.16f;  // 0.5x
    if (playerSpeed <= 0.98f) return 311.58f;  // 1x
    if (playerSpeed <= 1.20f) return 387.42f;  // 2x
    if (playerSpeed <= 1.45f) return 468.00f;  // 3x
    return 576.00f;                            // 4x
}

beambot::GameObjectLite classifyObject(GameObject* obj) {
    beambot::GameObjectLite lite;
    lite.id = obj->m_objectID;

    auto rect = obj->getObjectRect();
    lite.box = {
        rect.getMinX(),
        rect.getMinY(),
        rect.getMaxX(),
        rect.getMaxY()
    };
    lite.cx = rect.getMidX();
    lite.cy = rect.getMidY();

    switch (obj->m_objectType) {
        case GameObjectType::Solid:
            lite.kind = beambot::ObjKind::Solid;
            break;
        case GameObjectType::Slope:
            // Skip slopes until diagonal plane collision is modeled;
            // treating a slope as a full axis-aligned Solid AABB seals Wave corridors.
            lite.id = -1;
            break;
        case GameObjectType::Hazard:
        case GameObjectType::AnimatedHazard: {
            lite.kind = beambot::ObjKind::Hazard;
            const float w = lite.box.maxX - lite.box.minX;
            const float h = lite.box.maxY - lite.box.minY;
            // Circular saws / large square hazards: inset slightly so corners don't over-block
            if (w >= 45.0f && std::fabs(w - h) < 10.0f) {
                const float inset = w * 0.15f;
                lite.box.minX += inset;
                lite.box.maxX -= inset;
                lite.box.minY += inset;
                lite.box.maxY -= inset;
            }
            break;
        }
        case GameObjectType::YellowJumpPad:
            lite.kind = beambot::ObjKind::JumpPad;
            lite.paramF = 760.0f;
            break;
        case GameObjectType::PinkJumpPad:
            lite.kind = beambot::ObjKind::JumpPad;
            lite.paramF = 530.0f;
            break;
        case GameObjectType::RedJumpPad:
            lite.kind = beambot::ObjKind::JumpPad;
            lite.paramF = 980.0f;
            break;
        case GameObjectType::YellowJumpRing:
            lite.kind = beambot::ObjKind::JumpOrb;
            lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Yellow);
            lite.paramF = 590.0f;
            break;
        case GameObjectType::PinkJumpRing:
            lite.kind = beambot::ObjKind::JumpOrb;
            lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Pink);
            lite.paramF = 430.0f;
            break;
        case GameObjectType::RedJumpRing:
            lite.kind = beambot::ObjKind::JumpOrb;
            lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Red);
            lite.paramF = 790.0f;
            break;
        case GameObjectType::CubePortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Cube);
            break;
        case GameObjectType::ShipPortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Ship);
            break;
        case GameObjectType::BallPortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Ball);
            break;
        case GameObjectType::UfoPortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::UFO);
            break;
        case GameObjectType::WavePortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Wave);
            break;
        case GameObjectType::RobotPortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Robot);
            break;
        case GameObjectType::SpiderPortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Spider);
            break;
        case GameObjectType::SwingPortal:
            lite.kind = beambot::ObjKind::PortalMode;
            lite.paramU8 = static_cast<uint8_t>(beambot::GameMode::Swing);
            break;
        case GameObjectType::InverseGravityPortal:
            lite.kind = beambot::ObjKind::PortalGravity;
            lite.paramU8 = 1;
            break;
        case GameObjectType::NormalGravityPortal:
            lite.kind = beambot::ObjKind::PortalGravity;
            lite.paramU8 = 0;
            break;
        default:
            if (obj->m_objectID == 101) {
                lite.kind = beambot::ObjKind::PortalSize;
                lite.paramU8 = 1; // Mini
            } else if (obj->m_objectID == 99) {
                lite.kind = beambot::ObjKind::PortalSize;
                lite.paramU8 = 0; // Big
            } else if (obj->m_objectID == 200) {
                lite.kind = beambot::ObjKind::PortalSpeed;
                lite.paramF = 251.16f; // 0.5x
            } else if (obj->m_objectID == 201) {
                lite.kind = beambot::ObjKind::PortalSpeed;
                lite.paramF = 311.58f; // 1x
            } else if (obj->m_objectID == 202) {
                lite.kind = beambot::ObjKind::PortalSpeed;
                lite.paramF = 387.42f; // 2x
            } else if (obj->m_objectID == 203) {
                lite.kind = beambot::ObjKind::PortalSpeed;
                lite.paramF = 468.00f; // 3x
            } else if (obj->m_objectID == 1334) {
                lite.kind = beambot::ObjKind::PortalSpeed;
                lite.paramF = 576.00f; // 4x
            } else if (obj->m_objectID == 36) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Yellow);
                lite.paramF = 590.0f;
            } else if (obj->m_objectID == 141) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Pink);
                lite.paramF = 430.0f;
            } else if (obj->m_objectID == 1333) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Red);
                lite.paramF = 790.0f;
            } else if (obj->m_objectID == 84) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Blue);
                lite.paramF = 260.0f;
            } else if (obj->m_objectID == 1022) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Green);
                lite.paramF = 590.0f;
            } else if (obj->m_objectID == 1330) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Black);
                lite.paramF = -900.0f;
            } else if (obj->m_objectID == 1704 || obj->m_objectID == 1751) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Dash);
                lite.paramF = 0.0f;
            } else if (obj->m_objectID == 3004) {
                lite.kind = beambot::ObjKind::JumpOrb;
                lite.paramU8 = static_cast<uint8_t>(beambot::OrbType::Spider);
                lite.paramF = 2400.0f;
            } else if (obj->m_objectID == 67) {
                lite.kind = beambot::ObjKind::JumpPad;
                lite.paramU8 = static_cast<uint8_t>(beambot::PadType::Gravity);
                lite.paramF = 260.0f;
            } else if (obj->m_objectID == 3005) {
                lite.kind = beambot::ObjKind::JumpPad;
                lite.paramU8 = static_cast<uint8_t>(beambot::PadType::Spider);
                lite.paramF = 2400.0f;
            } else if (obj->m_objectID == 1755) {
                lite.kind = beambot::ObjKind::SpecialBlock;
                lite.paramU8 = static_cast<uint8_t>(beambot::BlockMod::DBlock);
            } else if (obj->m_objectID == 1859) {
                lite.kind = beambot::ObjKind::SpecialBlock;
                lite.paramU8 = static_cast<uint8_t>(beambot::BlockMod::HBlock);
            } else if (obj->m_objectID == 1813) {
                lite.kind = beambot::ObjKind::SpecialBlock;
                lite.paramU8 = static_cast<uint8_t>(beambot::BlockMod::JBlock);
            } else if (obj->m_objectID == 1829) {
                lite.kind = beambot::ObjKind::SpecialBlock;
                lite.paramU8 = static_cast<uint8_t>(beambot::BlockMod::SBlock);
            } else {
                lite.id = -1;
            }
            break;
    }

    return lite;
}

} // namespace

BeamBotController& BeamBotController::get() {
    static BeamBotController instance;
    return instance;
}

beambot::SolverConfig BeamBotController::loadConfigFromSettings() const {
    beambot::SolverConfig cfg;
    auto mod = Mod::get();
    cfg.enabled = mod->getSettingValue<bool>("enabled");
    auto modeStr = mod->getSettingValue<std::string>("mode");
    cfg.mode = (modeStr == "precompute") ? beambot::SolverMode::PreCompute : beambot::SolverMode::LiveCompute;
    auto shipStr = mod->getSettingValue<std::string>("ship-physics");
    cfg.ship22Physics = (shipStr != "2.1");
    cfg.beamHorizonTicks = static_cast<int>(mod->getSettingValue<int64_t>("beam-horizon"));
    cfg.rollbackWindowTicks = static_cast<int>(mod->getSettingValue<int64_t>("rollback-window"));
    cfg.targetTicksPerSec = static_cast<int>(mod->getSettingValue<int64_t>("target-tps-budget"));
    cfg.showDebugBeam = mod->getSettingValue<bool>("debug-beam");
    cfg.continuousOptimize = mod->getSettingValue<bool>("continuous-optimize");
    return cfg;
}

void BeamBotController::saveConfigToSettings(const beambot::SolverConfig& cfg) {
    auto mod = Mod::get();
    mod->setSettingValue<bool>("enabled", cfg.enabled);
    mod->setSettingValue<std::string>("mode", cfg.mode == beambot::SolverMode::PreCompute ? "precompute" : "live");
    mod->setSettingValue<std::string>("ship-physics", cfg.ship22Physics ? "2.2" : "2.1");
    mod->setSettingValue<int64_t>("beam-horizon", cfg.beamHorizonTicks);
    mod->setSettingValue<int64_t>("rollback-window", cfg.rollbackWindowTicks);
    mod->setSettingValue<int64_t>("target-tps-budget", cfg.targetTicksPerSec);
    mod->setSettingValue<bool>("debug-beam", cfg.showDebugBeam);
    mod->setSettingValue<bool>("continuous-optimize", cfg.continuousOptimize);
    m_pathfinder.setConfig(cfg);
}

void BeamBotController::extractLevelFromPlayLayer(PlayLayer* playLayer) {
    if (!playLayer || !playLayer->m_objects) return;

    std::vector<beambot::GameObjectLite> extracted;
    extracted.reserve(playLayer->m_objects->count());

    for (auto obj : CCArrayExt(playLayer->m_objects)) {
        if (auto gameObj = static_cast<GameObject*>(obj)) {
            auto lite = classifyObject(gameObj);
            if (lite.id >= 0) {
                // Assign unique IDs to orbs and pads so chained identical triggers each fire
                if (lite.kind == beambot::ObjKind::JumpOrb || lite.kind == beambot::ObjKind::JumpPad) {
                    lite.id = static_cast<int>(extracted.size()) + 1;
                }
                extracted.push_back(lite);
            }
        }
    }

    m_grid.build(extracted);
    if (playLayer->m_levelLength > 100.0f) {
        m_grid.setLevelEndX(playLayer->m_levelLength);
    }
    m_pathfinder.setConfig(loadConfigFromSettings());
}

void BeamBotController::preparePreComputeFromLevel(GJGameLevel* level) {
    if (!level) return;
    auto cfg = loadConfigFromSettings();
    m_pathfinder.setConfig(cfg);
}

beambot::SimState BeamBotController::makeStartState(PlayLayer* playLayer) const {
    beambot::SimState s;
    s.tick = 0;
    if (playLayer && playLayer->m_player1) {
        auto* p = playLayer->m_player1;
        s.x = p->getPositionX();
        s.y = p->getPositionY();
        s.yVel = static_cast<float>(p->m_yVelocity) * 60.0f;
        s.speed = mapPlayerSpeedToUnits(p->m_playerSpeed);
        s.upsideDown = p->m_isUpsideDown;
        s.isMini = (p->m_vehicleSize < 0.9f);
        s.ship22Physics = loadConfigFromSettings().ship22Physics;
        s.syncHitboxSize();
        s.onGround = p->m_isOnGround;
        if (s.x < 10.0f && s.y < 104.0f) {
            s.y = 90.0f + s.halfH;
            s.yVel = 0.0f;
            s.onGround = true;
        }
        s.isHolding = p->m_holdingButtons[0];
        if (p->m_isShip) s.mode = beambot::GameMode::Ship;
        else if (p->m_isBall) s.mode = beambot::GameMode::Ball;
        else if (p->m_isBird) s.mode = beambot::GameMode::UFO;
        else if (p->m_isDart) s.mode = beambot::GameMode::Wave;
        else if (p->m_isRobot) s.mode = beambot::GameMode::Robot;
        else if (p->m_isSpider) s.mode = beambot::GameMode::Spider;
        else if (p->m_isSwing) s.mode = beambot::GameMode::Swing;
        else s.mode = beambot::GameMode::Cube;
    }
    return s;
}

BeamMenuPopup* BeamMenuPopup::create() {
    auto ret = new BeamMenuPopup();
    if (ret && ret->init()) {
        ret->autorelease();
        return ret;
    }
    CC_SAFE_DELETE(ret);
    return nullptr;
}

bool BeamMenuPopup::init() {
    if (!Popup::init(360.f, 250.f)) return false;

    this->setTitle("BeamBot - Min-Click Auto-Play");

    auto cfg = BeamBotController::get().loadConfigFromSettings();
    auto winSize = m_mainLayer->getContentSize();
    auto menu = CCMenu::create();
    menu->setPosition({ 0.f, 0.f });
    m_mainLayer->addChild(menu);

    // Row 1: Enable toggle + Mode switch button
    auto enableToggle = CCMenuItemToggler::createWithStandardSprites(
        this, menu_selector(BeamMenuPopup::onToggleEnabled), 0.7f
    );
    enableToggle->toggle(cfg.enabled);
    enableToggle->setPosition({ 52.f, winSize.height - 54.f });
    menu->addChild(enableToggle);

    auto enableLbl = CCLabelBMFont::create("Auto-Play", "bigFont.fnt");
    enableLbl->setScale(0.35f);
    enableLbl->setAnchorPoint({ 0.f, 0.5f });
    enableLbl->setPosition({ 68.f, winSize.height - 54.f });
    m_mainLayer->addChild(enableLbl);

    auto modeSpr = ButtonSprite::create("Switch Mode", "goldFont.fnt", "GJ_button_04.png", 0.6f);
    modeSpr->setScale(0.68f);
    auto modeBtn = CCMenuItemSpriteExtra::create(modeSpr, this, menu_selector(BeamMenuPopup::onToggleMode));
    modeBtn->setPosition({ winSize.width - 78.f, winSize.height - 54.f });
    menu->addChild(modeBtn);

    m_modeLabel = CCLabelBMFont::create("", "chatFont.fnt");
    m_modeLabel->setScale(0.65f);
    m_modeLabel->setPosition({ winSize.width * 0.5f + 8.f, winSize.height - 74.f });
    m_mainLayer->addChild(m_modeLabel);

    // Row 2: Parameter cycle buttons
    auto makeCycleBtn = [&](const char* title, float x, float y, SEL_MenuHandler sel) {
        auto spr = ButtonSprite::create(title, "bigFont.fnt", "GJ_button_01.png", 0.5f);
        spr->setScale(0.6f);
        auto btn = CCMenuItemSpriteExtra::create(spr, this, sel);
        btn->setPosition({ x, y });
        menu->addChild(btn);
    };

    makeCycleBtn("Beam", 52.f, winSize.height - 102.f, menu_selector(BeamMenuPopup::onCycleHorizon));
    makeCycleBtn("Rollback", 136.f, winSize.height - 102.f, menu_selector(BeamMenuPopup::onCycleRollback));
    makeCycleBtn("Budget", 224.f, winSize.height - 102.f, menu_selector(BeamMenuPopup::onCycleBudget));
    makeCycleBtn("Ship", 308.f, winSize.height - 102.f, menu_selector(BeamMenuPopup::onToggleShipPhysics));

    m_horizonLabel = CCLabelBMFont::create("", "chatFont.fnt");
    m_horizonLabel->setScale(0.58f);
    m_horizonLabel->setPosition({ 52.f, winSize.height - 122.f });
    m_mainLayer->addChild(m_horizonLabel);

    m_rollbackLabel = CCLabelBMFont::create("", "chatFont.fnt");
    m_rollbackLabel->setScale(0.58f);
    m_rollbackLabel->setPosition({ 136.f, winSize.height - 122.f });
    m_mainLayer->addChild(m_rollbackLabel);

    m_budgetLabel = CCLabelBMFont::create("", "chatFont.fnt");
    m_budgetLabel->setScale(0.58f);
    m_budgetLabel->setPosition({ 224.f, winSize.height - 122.f });
    m_mainLayer->addChild(m_budgetLabel);

    m_shipPhysLabel = CCLabelBMFont::create("", "chatFont.fnt");
    m_shipPhysLabel->setScale(0.58f);
    m_shipPhysLabel->setPosition({ 308.f, winSize.height - 122.f });
    m_mainLayer->addChild(m_shipPhysLabel);

    // Row 3: Debug Beam + Continuous Optimize toggles
    auto beamToggle = CCMenuItemToggler::createWithStandardSprites(
        this, menu_selector(BeamMenuPopup::onToggleDebugBeam), 0.65f
    );
    beamToggle->toggle(cfg.showDebugBeam);
    beamToggle->setPosition({ 52.f, winSize.height - 148.f });
    menu->addChild(beamToggle);

    auto beamLbl = CCLabelBMFont::create("Debug Beam", "bigFont.fnt");
    beamLbl->setScale(0.32f);
    beamLbl->setAnchorPoint({ 0.f, 0.5f });
    beamLbl->setPosition({ 68.f, winSize.height - 148.f });
    m_mainLayer->addChild(beamLbl);

    auto optToggle = CCMenuItemToggler::createWithStandardSprites(
        this, menu_selector(BeamMenuPopup::onToggleContinuous), 0.65f
    );
    optToggle->toggle(cfg.continuousOptimize);
    optToggle->setPosition({ 196.f, winSize.height - 148.f });
    menu->addChild(optToggle);

    auto optLbl = CCLabelBMFont::create("Min-Click Loop", "bigFont.fnt");
    optLbl->setScale(0.32f);
    optLbl->setAnchorPoint({ 0.f, 0.5f });
    optLbl->setPosition({ 212.f, winSize.height - 148.f });
    m_mainLayer->addChild(optLbl);

    // Row 4: Action buttons (Pre-Compute | Play | Stop | Clear)
    auto solveSpr = ButtonSprite::create("Pre-Compute", "bigFont.fnt", "GJ_button_01.png", 0.5f);
    solveSpr->setScale(0.56f);
    auto solveBtn = CCMenuItemSpriteExtra::create(solveSpr, this, menu_selector(BeamMenuPopup::onPreCompute));
    solveBtn->setPosition({ 64.f, 66.f });
    menu->addChild(solveBtn);

    m_playPreComputeSpr = ButtonSprite::create("Play", "bigFont.fnt", "GJ_button_02.png", 0.5f);
    m_playPreComputeSpr->setScale(0.58f);
    m_playPreComputeBtn = CCMenuItemSpriteExtra::create(
        m_playPreComputeSpr, this, menu_selector(BeamMenuPopup::onPlayPreCompute)
    );
    m_playPreComputeBtn->setPosition({ 158.f, 66.f });
    menu->addChild(m_playPreComputeBtn);

    auto stopSpr = ButtonSprite::create("Stop", "bigFont.fnt", "GJ_button_06.png", 0.5f);
    stopSpr->setScale(0.56f);
    auto stopBtn = CCMenuItemSpriteExtra::create(stopSpr, this, menu_selector(BeamMenuPopup::onStop));
    stopBtn->setPosition({ 228.f, 66.f });
    menu->addChild(stopBtn);

    auto clearSpr = ButtonSprite::create("Clear", "bigFont.fnt", "GJ_button_05.png", 0.5f);
    clearSpr->setScale(0.56f);
    auto clearBtn = CCMenuItemSpriteExtra::create(clearSpr, this, menu_selector(BeamMenuPopup::onClear));
    clearBtn->setPosition({ 296.f, 66.f });
    menu->addChild(clearBtn);

    // Live telemetry footer
    m_statusLabel = CCLabelBMFont::create("Status: Idle", "goldFont.fnt");
    m_statusLabel->setScale(0.45f);
    m_statusLabel->setPosition({ winSize.width * 0.5f, 36.f });
    m_mainLayer->addChild(m_statusLabel);

    m_statsLabel = CCLabelBMFont::create("TPS: 0 | Clicks: 0 | Rollbacks: 0 | Pruned: 0", "chatFont.fnt");
    m_statsLabel->setScale(0.55f);
    m_statsLabel->setPosition({ winSize.width * 0.5f, 20.f });
    m_mainLayer->addChild(m_statsLabel);

    refreshLabels();
    this->updateStats(0.f);
    this->schedule(schedule_selector(BeamMenuPopup::updateStats), 0.15f);
    return true;
}

void BeamMenuPopup::refreshLabels() {
    auto cfg = BeamBotController::get().loadConfigFromSettings();

    m_modeLabel->setString(
        cfg.mode == beambot::SolverMode::PreCompute
            ? "Mode: Pre-Compute (Solve before / paused)"
            : "Mode: Live Compute (Play while searching)"
    );
    m_horizonLabel->setString(fmt::format("{}T beam", cfg.beamHorizonTicks).c_str());
    m_rollbackLabel->setString(fmt::format("{}T rollback", cfg.rollbackWindowTicks).c_str());
    m_budgetLabel->setString(fmt::format("{} TPS", cfg.targetTicksPerSec).c_str());
    if (m_shipPhysLabel) m_shipPhysLabel->setString(cfg.ship22Physics ? "Ship 2.2" : "Ship 2.1");
}

void BeamMenuPopup::updateStats(float) {
    auto stats = BeamBotController::get().pathfinder().getStats();
    m_statusLabel->setString(fmt::format("Status: {}", stats.statusText).c_str());
    m_statsLabel->setString(fmt::format(
        "TPS: {:.0f} | Clicks: {} | Rollbacks: {} | Pruned: {}",
        stats.measuredTicksPerSec,
        stats.bestClicks,
        stats.rollbacks,
        stats.beamsPruned
    ).c_str());

    if (m_playPreComputeBtn && m_playPreComputeSpr) {
        const bool ready = stats.solutionFound;
        m_playPreComputeBtn->setEnabled(ready);
        m_playPreComputeSpr->setCascadeOpacityEnabled(true);
        m_playPreComputeSpr->setOpacity(ready ? 255 : 105);
    }
}

void BeamMenuPopup::onToggleEnabled(CCObject* sender) {
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    cfg.enabled = !static_cast<CCMenuItemToggler*>(sender)->isToggled();
    BeamBotController::get().saveConfigToSettings(cfg);
}

void BeamMenuPopup::onToggleMode(CCObject*) {
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    cfg.mode = (cfg.mode == beambot::SolverMode::PreCompute)
        ? beambot::SolverMode::LiveCompute
        : beambot::SolverMode::PreCompute;
    BeamBotController::get().saveConfigToSettings(cfg);
    refreshLabels();
}

void BeamMenuPopup::onToggleShipPhysics(CCObject*) {
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    cfg.ship22Physics = !cfg.ship22Physics;
    BeamBotController::get().saveConfigToSettings(cfg);
    refreshLabels();
}

void BeamMenuPopup::onCycleHorizon(CCObject*) {
    static constexpr std::array<int, 4> kValues = { 48, 72, 96, 160 };
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    int next = kValues[1];
    for (size_t i = 0; i < kValues.size(); ++i) {
        if (kValues[i] == cfg.beamHorizonTicks) {
            next = kValues[(i + 1) % kValues.size()];
            break;
        }
    }
    cfg.beamHorizonTicks = next;
    BeamBotController::get().saveConfigToSettings(cfg);
    refreshLabels();
}

void BeamMenuPopup::onCycleRollback(CCObject*) {
    static constexpr std::array<int, 3> kValues = { 120, 240, 360 };
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    int next = kValues[1];
    for (size_t i = 0; i < kValues.size(); ++i) {
        if (kValues[i] == cfg.rollbackWindowTicks) {
            next = kValues[(i + 1) % kValues.size()];
            break;
        }
    }
    cfg.rollbackWindowTicks = next;
    BeamBotController::get().saveConfigToSettings(cfg);
    refreshLabels();
}

void BeamMenuPopup::onCycleBudget(CCObject*) {
    static constexpr std::array<int, 4> kValues = { 2400, 4800, 9600, 24000 };
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    int next = kValues[0];
    for (size_t i = 0; i < kValues.size(); ++i) {
        if (kValues[i] == cfg.targetTicksPerSec) {
            next = kValues[(i + 1) % kValues.size()];
            break;
        }
    }
    cfg.targetTicksPerSec = next;
    BeamBotController::get().saveConfigToSettings(cfg);
    refreshLabels();
}

void BeamMenuPopup::onToggleDebugBeam(CCObject* sender) {
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    cfg.showDebugBeam = !static_cast<CCMenuItemToggler*>(sender)->isToggled();
    BeamBotController::get().saveConfigToSettings(cfg);
}

void BeamMenuPopup::onToggleContinuous(CCObject* sender) {
    auto cfg = BeamBotController::get().loadConfigFromSettings();
    cfg.continuousOptimize = !static_cast<CCMenuItemToggler*>(sender)->isToggled();
    BeamBotController::get().saveConfigToSettings(cfg);
}

void BeamMenuPopup::onPreCompute(CCObject*) {
    auto& ctrl = BeamBotController::get();
    ctrl.m_playingPreCompute = false;

    auto cfg = ctrl.loadConfigFromSettings();
    cfg.mode = beambot::SolverMode::PreCompute;
    ctrl.saveConfigToSettings(cfg);
    refreshLabels();

    if (auto playLayer = PlayLayer::get()) {
        if (playLayer->m_player1 &&
            (playLayer->m_player1->m_isDead || playLayer->m_player1->getPositionX() > 200.0f)) {
            playLayer->resetLevel();
        }
        ctrl.extractLevelFromPlayLayer(playLayer);
        auto start = ctrl.makeStartState(playLayer);
        start.tick = 0;
        ctrl.pathfinder().startPreCompute(start);
    } else {
        m_statusLabel->setString("Status: Enter level to auto-precompute");
    }
}

void BeamMenuPopup::onPlayPreCompute(CCObject*) {
    auto& ctrl = BeamBotController::get();
    auto stats = ctrl.pathfinder().getStats();
    if (!stats.solutionFound) {
        m_statusLabel->setString("Status: Pre-compute not finished yet");
        return;
    }

    auto cfg = ctrl.loadConfigFromSettings();
    cfg.enabled = true;
    cfg.mode = beambot::SolverMode::PreCompute;
    ctrl.saveConfigToSettings(cfg);
    ctrl.m_playingPreCompute = true;

    this->onClose(nullptr);

    if (auto playLayer = PlayLayer::get()) {
        ctrl.m_currentTick = 0;
        ctrl.m_isBotHolding = false;
        ctrl.m_nextEventIdx = 0;
        ctrl.m_latchedReleaseNext = false;
        playLayer->resetLevel();
        if (playLayer->m_isPaused) {
            playLayer->resume();
        }
    }
}

void BeamMenuPopup::onStop(CCObject*) {
    auto& ctrl = BeamBotController::get();
    ctrl.m_playingPreCompute = false;
    ctrl.pathfinder().stopPreCompute();
}

void BeamMenuPopup::onClear(CCObject*) {
    auto& ctrl = BeamBotController::get();
    ctrl.m_playingPreCompute = false;
    auto playLayer = PlayLayer::get();
    auto start = ctrl.makeStartState(playLayer);
    ctrl.pathfinder().reset(start);
}
