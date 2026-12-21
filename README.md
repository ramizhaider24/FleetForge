# FleetForge

[![CI](https://github.com/ramizhaider24/FleetForge/actions/workflows/ci.yml/badge.svg)](https://github.com/ramizhaider24/FleetForge/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble%20(Docker)-22314E)
![Python](https://img.shields.io/badge/FastAPI-Python-009688)
![React](https://img.shields.io/badge/React-TypeScript-61DAFB)
![Simulation only](https://img.shields.io/badge/scope-simulation%20only-lightgrey)
![AI-assisted](https://img.shields.io/badge/built%20with-Claude%20Code-orange)


Autonomous warehouse-robot fleet simulation and fleet-management stack: a deterministic C++20 engine (MAPF planners, schedulers, control, EKF localization), a FastAPI/WebSocket service, a React + TypeScript Canvas UI, a ROS 2 Humble bridge, and OpenCV ArUco perception.

> **Disclosure.** This project was built with AI assistance (Claude Code) under the owner's direction. Everything is **simulation**: synthetic sensors, synthetic camera frames, no physical robots, no Gazebo physics, no production deployment. It costs $0 and runs locally. Nothing has been published.

**Links:** [Static showcase (recorded, no backend)](https://ramizhaider24.github.io/FleetForge/showcase/) · [Demo video (40 s recording of the real local app)](docs/demo/fleetforge-demo.webm) · [Screenshots](docs/screenshots/) · [Architecture](ARCHITECTURE.md) · [Docs](docs/) · [Benchmark audit](results/benchmark_audit.md)

The CI badge reflects the real GitHub Actions status. The other badges are static labels, not verification results.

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
| FastAPI + WebSocket backend, Prometheus `/metrics`, engine crash recovery | done, 16 pytest tests (92% line coverage) |
| React UI, 7 views, dark mode, keyboard nav, charts | done; 12 vitest + 8 Playwright tests |
| Docker app image, compose, Prometheus scrape, Grafana dashboard | built and run locally (healthy, restart tested) |
| GitHub Actions workflow (6 jobs: C++, ASan/UBSan, TSan, coverage, Python+web+Playwright, ROS 2) | passed on GitHub: run 50907193359 (first run failed one ROS check on slow DDS discovery; fixed with retries) |
| RViz2 headless (Xvfb) | starts and renders TF/scan/odom; one screenshot, unpolished |

Not done / not verified: Gazebo, Nav2, real hardware, branch protection and release automation. Details: KNOWN_LIMITATIONS.md.

## Quick start
```bash
./ff setup        # venv, npm install, C++ build
./ff test         # C++ tests
./ff start        # builds UI, serves http://127.0.0.1:8000  (./ff stop)
./ff scenario     # list scenarios;  ./ff scenario intersection_conflicts
./ff pytest; ./ff web-test; ./ff e2e; ./ff asan; ./ff tsan
./ff ros2         # Docker: colcon build + integration test (slow first time)
```
Static showcase (recorded replay, screenshots, 40 s demo video; no backend): `docs/showcase/index.html`. Demo video: `docs/demo/fleetforge-demo.webm` (recording of the real local app).

## Headline measurements (this machine: i7-9750H, synthetic workloads)
- 54 C++ tests (ASan/UBSan/TSan clean), 98.5% line / 72.6% branch coverage of `engine/` excluding perception (results/coverage.txt); Python 92%, frontend 90% line coverage.
- Zero collisions in all 14 library scenarios × 3 seeds (results/scenario_matrix.md) — a statement about those runs, not a proof.
- Planning speedups, separated by kind (results/benchmark_audit.md): equivalent-output optimizations 2.0-2.1×; incremental replanning (different plans) a further 8-40×. Thread scaling 6.8× on 12 threads (BENCHMARKS.md).
- EKF position RMSE 1-4 cm vs 1-11 m raw odometry — **optimistic** (same sensor model, perfect map).
- ArUco: recall ≈1.0 on most synthetic conditions, position error 1.9 cm at 1.5 m but 31.6 cm at 6 m (results/perception_eval.md).
- Negative results are kept: CBS is ~100-200× slower than prioritized planning in-sim with no throughput gain; continuous-motion minimum robot separation can drop to 0.098 m.

## License
MIT for original code (LICENSE); dependencies in THIRD_PARTY_NOTICES.md.

## Docs
SPECIFICATION · ARCHITECTURE · DECISIONS · TESTING · BENCHMARKS · KNOWN_LIMITATIONS · RESUME_EVIDENCE · docs/{ALGORITHMS, CONTROL, LOCALIZATION, CONCURRENCY, SATURATION, DEADLOCK, PERCEPTION, ROS2, PUBLISHING}.md
