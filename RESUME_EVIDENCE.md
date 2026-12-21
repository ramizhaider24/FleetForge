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
Everything else in the specification is unimplemented as of 2026-12-18; see PROGRESS.md. Developed with AI assistance (Claude).
