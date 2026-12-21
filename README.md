# BeamBot (`square3ang.beambot`)

Minimum-click auto-play bot for Geometry Dash (Geode v6.1.0 / GD 2.2091 Android64) combining:

- **Invisible Beam Lookahead (`PhysicsSim::probeBeam`)**: Fires a fast headless 240 TPS ray forward before every decision. Prefers `no-click` (`0` clicks) whenever alive; tests `click` only when `no-click` hits a hazard, and skips dead ticks until an alive tick is found.
- **0-1 BFS / Dijkstra Min-Click Pathfinder (`Pathfinder`)**: Uses a deque (`push_front` for cost `0`, `push_back` for cost `1` press transitions) with state deduplication `(tick, quantizedY, quantizedYVel, flags)` and continuous optimization after finding the first goal path.
- **240-Tick Rollback Backtracking**: Saves known-safe anchors every `60` ticks (`0.25s`). When all `240` ticks in a 1-second window result in death, rolls back to the latest unexplored safe anchor and branches differently.
- **Both Modes in Menu (`BB` button in `LevelInfoLayer` & `PauseLayer`)**:
  - **Pre-Compute**: Background thread solves and continuously optimizes minimum clicks (targeting `>= 2,400 TPS`, 10× real-time speed).
  - **Live Compute**: Plays in real time while executing a per-frame search budget slice with live debug beam rays (`CCDrawNode`).

## Build (Google Colab / Android64)

```bash
chmod +x colab_build.sh
./colab_build.sh
```

## Notes & Tuning

- `src/PhysicsSim.cpp` uses a fast `SpatialGrid` over extracted `GameObject` hitboxes so lookahead runs with zero `PlayLayer::update` cloning overhead.
- If a specific level uses custom triggers/move groups or tight slopes, tune `probeBeam` hazard inset (`getHazardAABB()`) or swap in a `CheckpointObject` snapshot hook for full-world accuracy.
