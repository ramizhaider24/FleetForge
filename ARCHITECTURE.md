# Architecture

```
React UI (web/)  ──WebSocket /ws + REST──►  FastAPI (python/fleetforge_api)  ──stdin/stdout JSON lines──►  ff_server (C++ engine)
                                                │  /metrics (Prometheus)                                     ├─ Simulation (grid, planners, schedulers, deadlock recovery)
ROS 2 sim_bridge ──links same engine sources──────────────────────────────────────────────────────────────  ├─ MotionLayer (diff-drive, PID/Kanayama, sensors, PoseEkf)
                                                                                                             └─ perception (OpenCV ArUco, Docker/ROS only)
```
- **Engine is authoritative.** Python never re-implements simulation logic; it orchestrates one `ff_server` child process (restart on crash), fans snapshots out to WebSocket clients, and runs headless experiments (`/api/lab/run`) in separate engine processes.
- **Determinism.** All randomness is `ff::Rng(seed)` (splitmix64); planning timers are metrics only. Checked by tests, identical-checksum batch runs, and a pytest that resets and replays a scenario.
- **Layering.** `Simulation` is a discrete grid world (1 cell/tick). `MotionLayer` follows its plans with continuous diff-drive dynamics, either a Kanayama tracker (default) or the PID controller (`controller=pid`), and per-robot EKF fed by simulated odometry/gyro/LiDAR (the controller acts on the EKF estimate); it can lag/diverge from the grid plan (tracking and separation are measured, not guaranteed).
- **Engine protocol** (`apps/ff_server.cpp`): `configure`, `step`, `snapshot`, `watch`, `submit_order`, `cancel_order`, `fail_robot`, `repair_robot`, `set_obstacle`, `shutdown`; one JSON object per line. Scenario timelines (timed faults/obstacles) run inside the engine so they replay identically.
- **ROS 2.** `sim_bridge` wraps the same engine; REP-105 TF tree, Odometry, LaserScan, camera image, services/action. See docs/ROS2.md.
- **Observability.** JSON structured API logs, `/api/health`, `/metrics` (engine up, step latency mean/p95, RSS, CPU, orders, collisions).
