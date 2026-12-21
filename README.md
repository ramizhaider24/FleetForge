# FleetForge

Autonomous warehouse-robot fleet simulation and fleet-management stack: a deterministic C++20 engine (MAPF planners, schedulers, control, EKF localization), a FastAPI/WebSocket service, a React + TypeScript Canvas UI, a ROS 2 Humble bridge, and OpenCV ArUco perception.

> **Disclosure.** This project was built with AI assistance (Claude Code) under the owner's direction. Everything is **simulation**: synthetic sensors, synthetic camera frames, no physical robots, no Gazebo physics, no production deployment. It costs $0 and runs locally. Nothing has been published.

![Live simulator](docs/screenshots/live-simulator.png)

## What exists (all verified; see PROGRESS.md and RESUME_EVIDENCE.md)
| Area | Status |
|---|---|
| Planners: Dijkstra, A*, space-time A*, prioritized planning, CBS | done, tested |
| Schedulers: nearest, priority, deadline (EDF), Hungarian | done, compared on seeded runs |
| Fleet sim with batteries, breakdowns, dynamic obstacles, runtime order API | done |
| Stuck/deadlock detection and recovery | done; heuristic detector (docs/DEADLOCK.md) |
| PID/diff-drive control, per-robot EKF (odometry+gyro+LiDAR), integrated `MotionLayer` | done; sim only |
| Thread pool, parallel batch runner, ASan/UBSan/TSan clean | done |
| ArUco perception (OpenCV, Docker only) | done on synthetic frames |
| ROS 2 Humble bridge (topics, services, action, TF, URDF, launch, params) | 18/18 integration checks in Docker |
| FastAPI + WebSocket backend, Prometheus `/metrics` | done, 13 pytest tests |
| React UI, 7 views, dark mode, keyboard nav | done; 4 vitest + 8 Playwright tests |
| Docker image, compose, Prometheus/Grafana, GitHub Actions workflow | written; compose stack **not run** (see below) |

Not done / not verified: Gazebo, RViz, Nav2, real hardware, GitHub Actions execution (workflow never ran), the app Docker image and docker-compose monitoring stack (never built or started in this session), video demo (see docs/screenshots and the showcase). Details: KNOWN_LIMITATIONS.md.

## Quick start
```bash
./ff setup        # venv, npm install, C++ build
./ff test         # C++ tests
./ff start        # builds UI, serves http://127.0.0.1:8000  (./ff stop)
./ff scenario     # list scenarios;  ./ff scenario intersection_conflicts
./ff pytest; ./ff web-test; ./ff e2e; ./ff asan; ./ff tsan
./ff ros2         # Docker: colcon build + integration test (slow first time)
```
Static recorded replay (no backend): `docs/showcase/index.html`.

## Headline measurements (this machine: i7-9750H, synthetic workloads)
- 53 C++ tests, 98.5% line / 72.6% branch coverage of `engine/` excluding perception (results/coverage.txt).
- Zero collisions across all library scenarios (results/scenario_matrix.md).
- Fleet planning 25 robots: ~3.0 s → 0.17 s after profile-driven optimization; thread scaling 6.8× on 12 threads (BENCHMARKS.md).
- EKF position RMSE 1-4 cm vs 1-11 m raw odometry — **optimistic** (same sensor model, perfect map).
- ArUco: recall ≈1.0 on most synthetic conditions, position error 1.9 cm at 1.5 m but 31.6 cm at 6 m (results/perception_eval.md).
- Negative results are kept: CBS is ~100-200× slower than prioritized planning in-sim with no throughput gain; continuous-motion minimum robot separation can drop to 0.098 m.

## Docs
SPECIFICATION · ARCHITECTURE · DECISIONS · TESTING · BENCHMARKS · KNOWN_LIMITATIONS · RESUME_EVIDENCE · docs/{ALGORITHMS, CONTROL, LOCALIZATION, CONCURRENCY, SATURATION, DEADLOCK, PERCEPTION, ROS2, PUBLISHING}.md
