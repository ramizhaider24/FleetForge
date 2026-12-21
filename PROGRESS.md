# PROGRESS (read first when resuming)

Last updated: 2026-12-18. Repo: local only, nothing published.

## Environment (inspected)
macOS 14.7.2, x86_64 Intel i7-9750H (6c/12t), 16 GB RAM, Apple clang 16, CMake 4.5, Node 20, Python 3.14,
Docker CLI 29.1.3 (daemon **not verified running**; ROS2/Gazebo not yet attempted). No clang-tidy/clang-format installed
(`brew install llvm` needed). Homebrew `ninja` present but not on PATH; build uses Makefiles.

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

## NOT done (honest status: everything below is unimplemented)
Integrating control/localization into fleet sim, OR-Tools,
task cancellation/reassignment API, dynamic obstacles, breakdown/e-stop injection, deadlock detector (only retry),
path smoothing, OpenCV/ArUco, ROS2/Gazebo, FastAPI+WebSocket, React UI, Playwright,
coverage, clang-tidy, Docker, CI, Prometheus/Grafana, remaining docs, screenshots, video, showcase.

## Next steps (suggested order)
1. (done) scheduling. Remaining scheduling gaps: task cancellation/reassignment API, charging-station reservations.
2. (done) sensors + EKF. Remaining: wire control+localization into fleet sim.
3. (done) concurrency/benchmarks. Remaining: deadlock detector/recovery (still unimplemented), p99 tick latency, CPU/mem over long runs.
4. FastAPI bridge (JSON over WebSocket first; protobuf only if justified) + React/Canvas UI.
5. Docker + ROS2 Humble container (verify daemon first); OpenCV ArUco eval.
6. Docs, evidence matrix, CI, portfolio assets. Do not publish without explicit user authorization.
