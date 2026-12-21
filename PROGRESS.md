# PROGRESS (read first when resuming)

Last updated: 2026-12-21. Repo: local only, nothing published.

## Environment (inspected)
macOS 14.7.2, x86_64 Intel i7-9750H (6c/12t), 16 GB RAM, Apple clang 16, CMake 4.5, Node 20, Python 3.14,
Docker Desktop (running; image `fleetforge-dev` = ROS 2 Humble + OpenCV 4.5.4 + clang-tidy + gcovr). clang-tidy/gcovr run in Docker. Homebrew `ninja` present but not on PATH; build uses Makefiles.

## Done and verified (commands in parentheses)
- C++20 engine library `ff_engine`: grid + obstacle inflation, Dijkstra, A* (Manhattan/Euclidean/Chebyshev),
  reservation table (vertex, edge-swap, parking), space-time A*, prioritized planning, CBS, conflict detection.
- Deterministic tick-based fleet sim: seeded orders, nearest-robot assignment (A* distance), battery-aware
  assignment, charging at dock, dead robots as obstacles, joint replanning with priority reordering, collision counting.
- 14 GoogleTest tests pass, also clean under ASan+UBSan (`./ff test`, `./ff asan`).
- `ff_run` headless runner emits JSON metrics (`./ff run --robots 8 --seed 1 --rate 0.08`).

- Scheduling: nearest, priority, deadline (EDF), Hungarian (verified vs brute force), battery-aware feasibility; seeded comparison in BENCHMARKS.md (`python3 scripts/compare_schedulers.py`). 17 tests pass.

- Control: diff-drive kinematics w/ accel limits, PID + anti-windup, waypoint follower, e-stop, step/tracking metrics (docs/CONTROL.md). 24 tests pass. NOT yet wired into the grid sim or visualized.

- Localization: simulated odometry/gyro/LiDAR, 5-state EKF on known map (docs/LOCALIZATION.md, results/localization_*.jsonl). 32 tests pass. Not yet wired into the fleet sim/UI.

- Concurrency/perf: ThreadPool + parallel batch runner (TSan clean), profiling with `sample`, FlatSet optimization (identical output, 2.2x), incremental replanning (opt-in), Google Benchmark micro-suite, fleet-size (1-100 robots) and thread-scaling benchmarks (docs/CONCURRENCY.md, results/). 39 tests pass. Commands: `./ff tsan`, `./ff bench`.

- Saturation investigation (docs/SATURATION.md): root cause = exclusive-pickup assignment rule, fixed (default off); burst-drain makespan within 94-101% of single-robot-cycle ideal at 5-100 robots; 41 tests pass.

## First measured data (seed 1, 1500 ticks, rate 0.08, Release, this machine; single run, not a benchmark suite)
| planner | robots | completed/released | collisions | planning ms (total) |
|---|---|---|---|---|
| prioritized | 4/8/16 | 61/114/129 of 138 | 0 | 32 / 146 / 1427 |
| CBS (+prioritized fallback) | 4/8/16 | 60/115/129 of 138 | 0 | 5952 / 30864 / 70710 |
CBS is ~100-200x slower inside the sim for no meaningful throughput gain here (its 200 ms/replan cap is often hit, so
it is falling back to prioritized). Do not cite as a benchmark; proper suite is TODO.


- Runtime commands (submit/cancel order, fail/repair robot, set obstacle), event log, MotionLayer (continuous diff-drive + per-robot EKF in the fleet loop). 
- Perception (OpenCV ArUco, Docker): 7 tests, eval in results/perception_eval.md; NaN-confidence bug fixed (docs/PERCEPTION.md).
- ROS 2 Humble packages verified in Docker: 18/18 checks (results/ros2_integration.txt, docs/ROS2.md). No Gazebo/RViz.
- Stuck/deadlock detection + recovery, immovable dead robots, reachability pre-check, planner backoff and bounded horizon (docs/DEADLOCK.md). Fixed a 1.26M ms planning blow-up found by the scenario matrix.
- 13-scenario library (scenarios/, 2 flagged limitations), scenario matrix (results/scenario_matrix.md; 0 collisions in all runs).
- `ff_server` (JSON lines) + FastAPI/WebSocket backend (python/fleetforge_api): 13 pytest pass. Prometheus /metrics. Lab endpoint runs headless engine comparisons.
- React+TS Canvas UI (web/): 7 views, dark mode, keyboard canvas nav; 4 vitest + 8 Playwright pass. Screenshots in docs/screenshots; static recorded replay docs/showcase (labelled as recorded).
- Test status: 53 C++ (ASan+UBSan and TSan clean, rerun after the final planner changes), 7 perception, 13 pytest, 4 vitest, 8 Playwright, 18 ROS checks. Coverage engine/ 98.5% lines / 72.6% branches (results/coverage.txt).
- Docs: README, SPECIFICATION, ARCHITECTURE, DECISIONS, TESTING, NOTICE, KNOWN_LIMITATIONS, RESUME_EVIDENCE, docs/*.
- CLI `./ff`: setup/start/stop/build/test/asan/tsan/pytest/web-test/e2e/scenario/ros2/coverage/lint/docker/bench/run.

## Written but NOT executed
- docker/Dockerfile.app + docker-compose.yml + Prometheus/Grafana config: image build failed because Docker Hub was unreachable (DNS) in this session; not retried successfully. 
- .github/workflows/ci.yml: never run (no remote).
- Demo video: not produced (screenshots + recorded replay instead). Gazebo, RViz, Nav2: not attempted.

## Remaining ideas
Retry app image build when online; frontend/python coverage; clang-tidy over all files; charging-station contention; video capture; publishing is the owner's decision (docs/PUBLISHING.md). Do not push without explicit authorization.

## Final verification phase (2026-12-21)
- Integration audit: MotionLayer (Kanayama or PID tracker + per-robot sensors/EKF) runs inside the fleet loop; PID was previously standalone and is now selectable (`controller=pid`, tested). A pytest proves API/UI metrics equal direct engine output. All 7 UI views exercised by Playwright/vitest; fixed a stale "running" state bug and engine-crash recovery.
- Infra: app image built, compose + Prometheus scrape + Grafana dashboard + health/restart/shutdown verified locally; workflow passed remotely (run 50907193359) after one flake fix.
- Tests: 54 C++ (ASan/UBSan, TSan), 7 perception, 16 pytest (92% cov), 12 vitest (90% cov), 8 Playwright, 18 ROS checks; fresh clone verified on macOS and Linux/Docker. clang-tidy 0 warnings, clang-format clean.
- Benchmarks audited and separated by kind (results/benchmark_audit.md). RViz2 headless works; Gazebo/Nav2 not integrated (documented).
- UI polish (charts, stat tiles, md tables), screenshots, 40 s demo video (docs/demo), static showcase (docs/showcase), LICENSE (MIT), THIRD_PARTY_NOTICES, history purged of generated artifacts, portfolio entry added locally (not deployed, not committed there).
- Nothing pushed/published/deployed.
