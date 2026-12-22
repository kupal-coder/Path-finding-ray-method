#pragma once

#include "Pathfinder.hpp"
#include <Geode/Geode.hpp>
#include <Geode/ui/Popup.hpp>

using namespace geode::prelude;

class BeamBotController {
public:
    static BeamBotController& get();

    beambot::SpatialGrid& grid() { return m_grid; }
    beambot::Pathfinder& pathfinder() { return m_pathfinder; }

    beambot::SolverConfig loadConfigFromSettings() const;
    void saveConfigToSettings(const beambot::SolverConfig& cfg);

    // Extracts lightweight collision/hazard/portal objects from PlayLayer
    void extractLevelFromPlayLayer(PlayLayer* playLayer);

    // Extracts minimal metadata from GJGameLevel when pre-computing before entering a level
    void preparePreComputeFromLevel(GJGameLevel* level);

    // Current known-safe level start state
    beambot::SimState makeStartState(PlayLayer* playLayer = nullptr) const;

    // Live replay/compute state
    bool m_isBotHolding = false;
    bool m_playingPreCompute = false;
    uint32_t m_currentTick = 0;
    size_t m_nextEventIdx = 0;
    bool m_latchedReleaseNext = false;

private:
    BeamBotController() : m_pathfinder(m_grid) {}
    beambot::SpatialGrid m_grid;
    beambot::Pathfinder m_pathfinder;
};

class BeamMenuPopup : public geode::Popup {
protected:
    bool init() override;
    void updateStats(float dt);

    CCLabelBMFont* m_statusLabel = nullptr;
    CCLabelBMFont* m_statsLabel = nullptr;
    CCLabelBMFont* m_modeLabel = nullptr;
    CCLabelBMFont* m_horizonLabel = nullptr;
    CCLabelBMFont* m_budgetLabel = nullptr;
    CCLabelBMFont* m_rollbackLabel = nullptr;
    CCLabelBMFont* m_shipPhysLabel = nullptr;
    CCMenuItemSpriteExtra* m_playPreComputeBtn = nullptr;
    ButtonSprite* m_playPreComputeSpr = nullptr;

    void onToggleEnabled(CCObject* sender);
    void onToggleMode(CCObject* sender);
    void onToggleShipPhysics(CCObject* sender);
    void onCycleHorizon(CCObject* sender);
    void onCycleBudget(CCObject* sender);
    void onCycleRollback(CCObject* sender);
    void onToggleDebugBeam(CCObject* sender);
    void onToggleContinuous(CCObject* sender);
    void onPreCompute(CCObject* sender);
    void onPlayPreCompute(CCObject* sender);
    void onStop(CCObject* sender);
    void onClear(CCObject* sender);

    void refreshLabels();

public:
    static BeamMenuPopup* create();
};
