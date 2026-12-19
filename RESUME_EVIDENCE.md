# Resume evidence (only verified items)
| Claim | Source | Verification | Status |
|---|---|---|---|
| C++20 grid planners: Dijkstra, A*, space-time A*, prioritized MAPF, CBS | engine/src/planning.cpp | 8 GoogleTest tests incl. 300 random-grid cost-equivalence checks; ASan/UBSan clean | verified |
| Deterministic seeded fleet simulation, zero collisions over tested seeds | engine/src/sim.cpp | tests/test_sim.cpp (6 tests) | verified (small scale: ≤16 robots, 40x24 grid) |
| Diff-drive kinematics, PID waypoint controller, e-stop; measured overshoot/settling/cross-track | engine/include/ff/control.hpp, docs/CONTROL.md | 7 GoogleTest tests; simulation only | verified (sim only) |
| Scheduling: nearest/priority/EDF/Hungarian with seeded comparison | engine/src/sim.cpp, BENCHMARKS.md | Hungarian vs brute force; 5-seed runs | verified; Hungarian gain marginal |
| EKF localization (odometry+gyro+LiDAR) on known map, simulated | engine/src/localization.cpp, docs/LOCALIZATION.md | 8 tests; 30 seeded runs; optimistic same-model sensors, NEES overconfident | verified (sim only, limited realism) |
Everything else in the specification is unimplemented as of 2026-12-18; see PROGRESS.md. Developed with AI assistance (Claude).
