# Known limitations (current)
- Grid sim motion is discrete (1 cell/tick). Continuous diff-drive/PID/EKF runs in the optional `MotionLayer` on top; it tracks plans with ~6-8 cm mean error but max ~1.3 m (start-up/corner lag) and robot footprints can come within 0.098 m. No physical-robot validation; ROS 2 verified only in Docker with synthetic sensors (no Gazebo/RViz/Nav2).
- Prioritized planning is neither optimal nor complete; a head-on corridor without a pocket is reported unsolved (tested).
  A joint replan can still fail after retries, in which case robots hold position and a retry runs every 8 ticks.
- CBS is optimal for sum-of-costs only within node/time caps; unsolvable instances run until the cap. In-sim use is far slower than prioritized.
- Space-time A* is complete only within its time horizon (grid size + latest reservation).
- Coordinates must be < 1024 and time < 2^24 (packed reservation keys).
- Obstacle inflation exists on Grid but the sim uses point robots (radius 0).
- `FF_DEBUG=1` prints planner retry diagnostics to stderr.
- The 50-100 robot throughput collapse was a scheduler-policy artifact, now fixed by default (docs/SATURATION.md). Remaining: congestion with narrower layouts untested; fleet benchmarks widen the map with fleet size, so cross-size throughput mixes in trip length.
- Parallelism exists only for batches of independent simulations; a single simulation is single-threaded (planning is ~99% of its time and sequential by design).
- Incremental replanning changes plans relative to the reference mode and is off by default; it has only been checked for collision-freedom on tested configurations.
- Deadlock detection is heuristic (wait-for graph from static shortest paths); recovery re-prioritizes then releases orders but cannot route around a permanently sealed aisle (scenario `limitation_blocked_corridor`; docs/DEADLOCK.md).
- Each robot has a private dock: charging-station contention is not modelled (scenario `charging_surge`).
- Space-time search horizon is bounded by 2x static path length + reservation span + 40; extremely congested detours longer than that are reported as failures (hold + backoff).
- CBS inside the sim: ~28 s planning for 600 ticks of an 8-robot scenario (`limitation_cbs_latency`) vs ~30 ms prioritized.
- Perception: synthetic frames only, OpenCV only in Docker; position error 31.6 cm at 6 m; p95 rotation error 9-15 deg; the dim-light sweep is weak (docs/PERCEPTION.md).
- UI: backend is a single-session service (one shared simulation for all browser clients); no auth; not hardened for exposure beyond localhost.
- Docker app image / docker-compose monitoring stack and GitHub Actions workflow: written, see PROGRESS.md for what was actually executed.
- EKF results are optimistic (same sensor model as the filter, perfect map, NEES 11-31 vs ideal 3).
