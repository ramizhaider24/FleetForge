# Resume evidence (only verified items)
| Claim | Source | Verification | Status |
|---|---|---|---|
| C++20 grid planners: Dijkstra, A*, space-time A*, prioritized MAPF, CBS | engine/src/planning.cpp | 8 GoogleTest tests incl. 300 random-grid cost-equivalence checks; ASan/UBSan clean | verified |
| Deterministic seeded fleet simulation, zero collisions over tested seeds | engine/src/sim.cpp | tests/test_sim.cpp (6 tests) | verified (small scale: ≤16 robots, 40x24 grid) |
| Diff-drive kinematics, PID waypoint controller, e-stop; measured overshoot/settling/cross-track | engine/include/ff/control.hpp, docs/CONTROL.md | 7 GoogleTest tests; simulation only | verified (sim only) |
| Scheduling: nearest/priority/EDF/Hungarian with seeded comparison | engine/src/sim.cpp, BENCHMARKS.md | Hungarian vs brute force; 5-seed runs | verified; Hungarian gain marginal |
| EKF localization (odometry+gyro+LiDAR) on known map, simulated | engine/src/localization.cpp, docs/LOCALIZATION.md | 8 tests; 30 seeded runs; optimistic same-model sensors, NEES overconfident | verified (sim only, limited realism) |
| Thread pool + deterministic parallel batch runner; ThreadSanitizer clean; 6.8x on 12 threads (5.2x on 6 cores) | engine/include/ff/threadpool.hpp, engine/src/batch.cpp, docs/CONCURRENCY.md | 5 tests, TSan, checksum equality at all thread counts | verified (batch-level only) |
| Profile-driven optimization: flat hash sets 2.2x (identical output); incremental replanning 17.9x@25 / 92.6x@50 robots vs baseline (different plans, 0 collisions) | engine/include/ff/flatset.hpp, engine/src/sim.cpp | sample profile, 3-seed wall-clock runs, results/bench_*.json | verified on this machine; fleet saturates at ≥50 robots |
| Diagnosed fleet throughput collapse with instrumentation + controlled experiments; root cause was my scheduler policy, fixed; burst makespan 94-101% of estimated ideal at 5-100 robots | docs/SATURATION.md, scripts/*_experiment.py | 3-seed experiments, regression tests | verified (simulation; ideal is an estimate) |
| Stuck/deadlock detection + recovery; profiled fix of a 1.26M ms planning blow-up to ~5 s | engine/src/sim.cpp, docs/DEADLOCK.md | 4 Deadlock tests; results/scenario_matrix.md | verified (heuristic detector) |
| ROS 2 Humble bridge: odom/scan/TF/URDF/services/action/params, ArUco node | ros2/, docs/ROS2.md | 18/18 integration checks in Docker, results/ros2_integration.txt | verified in Docker only; no Gazebo/RViz/hardware |
| OpenCV ArUco detection + PnP pose on synthetic frames | engine/src/perception.cpp, results/perception_eval.md | 7 tests; eval 60 frames/condition | verified (synthetic only) |
| FastAPI/WebSocket service with Prometheus metrics, 13 scenarios | python/fleetforge_api, scenarios/ | 13 pytest tests against the real engine | verified locally |
| React+TypeScript Canvas UI (7 views) | web/ | 4 vitest, 8 Playwright (Chromium) | verified locally; screenshots in docs/screenshots |
| 98.5% line / 72.6% branch coverage of engine core | results/coverage.txt | gcovr in Docker | verified; excludes perception/apps/Python/TS |
Developed with AI assistance (Claude Code); all data synthetic. Items not listed here (Gazebo, RViz, CI execution, compose monitoring stack) are not claimed.
