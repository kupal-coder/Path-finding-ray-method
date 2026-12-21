#include <Geode/Geode.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <Geode/modify/PauseLayer.hpp>
#include <Geode/modify/LevelInfoLayer.hpp>
#include "BeamMenu.hpp"

using namespace geode::prelude;

namespace {

void applyBotInput(PlayLayer* playLayer, bool wantHold) {
    auto& ctrl = BeamBotController::get();
    if (wantHold == ctrl.m_isBotHolding) return;
    ctrl.m_isBotHolding = wantHold;

    if (wantHold) {
        playLayer->handleButton(true, 1, true);
    } else {
        playLayer->handleButton(false, 1, true);
    }
}

void drawBeamRays(CCDrawNode* node, const std::vector<beambot::BeamRay>& rays) {
    if (!node) return;
    node->clear();

    for (const auto& ray : rays) {
        if (ray.points.size() < 2) continue;

        ccColor4F col;
        if (!ray.alive) {
            col = { 1.0f, 0.22f, 0.22f, 0.65f }; // Red = dead/pruned beam
        } else if (ray.isClickBranch) {
            col = { 0.15f, 0.90f, 1.0f, 0.85f }; // Cyan = alive click beam
        } else {
            col = { 0.20f, 1.0f, 0.35f, 0.75f }; // Green = alive no-click (0 cost!)
        }

        for (size_t i = 1; i < ray.points.size(); ++i) {
            CCPoint a = { ray.points[i - 1].first, ray.points[i - 1].second };
            CCPoint b = { ray.points[i].first, ray.points[i].second };
            node->drawSegment(a, b, 1.5f, col);
        }
    }
}

} // namespace

class $modify(BeamLevelInfoLayer, LevelInfoLayer) {
    bool init(GJGameLevel* level, bool challenge) {
        if (!LevelInfoLayer::init(level, challenge)) return false;

        auto btnSpr = ButtonSprite::create("BB", "bigFont.fnt", "GJ_button_01.png", 0.5f);
        btnSpr->setScale(0.65f);
        auto btn = CCMenuItemSpriteExtra::create(
            btnSpr, this, menu_selector(BeamLevelInfoLayer::onOpenBeamMenu)
        );
        btn->setID("beambot-menu-btn"_spr);

        if (auto menu = this->getChildByID("left-side-menu")) {
            menu->addChild(btn);
            menu->updateLayout();
        } else {
            auto fallback = CCMenu::create();
            fallback->setPosition({ 36.f, 100.f });
            fallback->addChild(btn);
            this->addChild(fallback, 20);
        }

        BeamBotController::get().preparePreComputeFromLevel(level);
        return true;
    }

    void onOpenBeamMenu(CCObject*) {
        BeamMenuPopup::create()->show();
    }
};

class $modify(BeamPauseLayer, PauseLayer) {
    void customSetup() {
        PauseLayer::customSetup();

        auto btnSpr = ButtonSprite::create("BB", "bigFont.fnt", "GJ_button_01.png", 0.5f);
        btnSpr->setScale(0.65f);
        auto btn = CCMenuItemSpriteExtra::create(
            btnSpr, this, menu_selector(BeamPauseLayer::onOpenBeamMenu)
        );
        btn->setID("beambot-pause-btn"_spr);

        if (auto menu = this->getChildByID("right-button-menu")) {
            menu->addChild(btn);
            menu->updateLayout();
        } else {
            auto fallback = CCMenu::create();
            fallback->setPosition({ CCDirector::sharedDirector()->getWinSize().width - 36.f, 160.f });
            fallback->addChild(btn);
            this->addChild(fallback, 20);
        }
    }

    void onOpenBeamMenu(CCObject*) {
        BeamMenuPopup::create()->show();
    }
};

class $modify(BeamPlayLayer, PlayLayer) {
    struct Fields {
        CCDrawNode* m_beamNode = nullptr;
        float m_tickAccum = 0.0f;
        std::vector<beambot::BeamRay> m_lastRays;
    };

    bool init(GJGameLevel* level, bool useReplay, bool dontCreateObjects) {
        if (!PlayLayer::init(level, useReplay, dontCreateObjects)) return false;

        auto& ctrl = BeamBotController::get();
        ctrl.extractLevelFromPlayLayer(this);
        ctrl.m_currentTick = 0;
        ctrl.m_isBotHolding = false;

        auto startState = ctrl.makeStartState(this);
        auto cfg = ctrl.loadConfigFromSettings();

        if (cfg.mode == beambot::SolverMode::PreCompute) {
            ctrl.pathfinder().startPreCompute(startState);
        } else {
            ctrl.pathfinder().reset(startState);
        }

        if (m_objectLayer) {
            m_fields->m_beamNode = CCDrawNode::create();
            m_fields->m_beamNode->setID("beambot-beam-overlay"_spr);
            m_objectLayer->addChild(m_fields->m_beamNode, 1000);
        }

        return true;
    }

    void resetLevel() {
        PlayLayer::resetLevel();

        auto& ctrl = BeamBotController::get();
        ctrl.m_currentTick = 0;
        ctrl.m_isBotHolding = false;
        m_fields->m_tickAccum = 0.0f;
        m_fields->m_lastRays.clear();

        if (m_fields->m_beamNode) {
            m_fields->m_beamNode->clear();
        }
    }

    void postUpdate(float dt) {
        PlayLayer::postUpdate(dt);

        auto& ctrl = BeamBotController::get();
        auto cfg = ctrl.loadConfigFromSettings();
        if (!cfg.enabled || !m_player1 || m_player1->m_isDead || m_isPaused) {
            if (m_fields->m_beamNode && !cfg.showDebugBeam) {
                m_fields->m_beamNode->clear();
            }
            return;
        }

        // Track 240 TPS tick count relative to elapsed frame dt
        m_fields->m_tickAccum += dt * static_cast<float>(beambot::kSimTPS);
        int ticksThisFrame = static_cast<int>(m_fields->m_tickAccum);
        if (ticksThisFrame > 0) {
            m_fields->m_tickAccum -= static_cast<float>(ticksThisFrame);
            ctrl.m_currentTick += static_cast<uint32_t>(ticksThisFrame);
        }

        // Per-frame search budget derived from targetTicksPerSec (default 2400 TPS = 10x real-time)
        const int frameBudget = std::max(
            24,
            static_cast<int>(cfg.targetTicksPerSec * std::max(dt, 1.0f / 240.0f))
        );

        if (cfg.mode == beambot::SolverMode::PreCompute) {
            // Replay best minimum-click schedule discovered so far
            const bool wantHold = ctrl.pathfinder().sampleScheduleHold(ctrl.m_currentTick);
            applyBotInput(this, wantHold);

            if (m_fields->m_beamNode && !cfg.showDebugBeam) {
                m_fields->m_beamNode->clear();
            }
            return;
        }

        // Live Compute Mode: shoot invisible beams ahead of player & advance min-click search
        auto liveState = ctrl.makeStartState(this);
        liveState.tick = ctrl.m_currentTick;

        bool wantHold = false;
        bool triggerRollback = false;
        beambot::SimState safeRollback;

        ctrl.pathfinder().liveStep(
            liveState,
            frameBudget,
            wantHold,
            triggerRollback,
            safeRollback,
            m_fields->m_lastRays
        );

        if (triggerRollback) {
            // All 240 ticks in the 1s window died -> snap back to known-safe state and re-branch
            if (m_player1) {
                m_player1->setPosition({ safeRollback.x, safeRollback.y });
                m_player1->m_yVelocity = static_cast<double>(safeRollback.yVel) / 60.0;
                m_player1->m_isUpsideDown = safeRollback.upsideDown;
                m_player1->m_isOnGround = safeRollback.onGround;
                ctrl.m_currentTick = safeRollback.tick;
                applyBotInput(this, false);
            }
        } else {
            applyBotInput(this, wantHold);
        }

        if (m_fields->m_beamNode) {
            if (cfg.showDebugBeam) {
                drawBeamRays(m_fields->m_beamNode, m_fields->m_lastRays);
            } else {
                m_fields->m_beamNode->clear();
            }
        }
    }

    void onQuit() {
        BeamBotController::get().pathfinder().stopPreCompute();
        PlayLayer::onQuit();
    }
};
