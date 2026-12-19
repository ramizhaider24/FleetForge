# Known limitations (current)
- Sim motion is discrete grid steps (1 cell/tick); no kinematics/PID yet. No physical or ROS validation exists.
- Prioritized planning is neither optimal nor complete; a head-on corridor without a pocket is reported unsolved (tested).
  A joint replan can still fail after retries, in which case robots hold position and a retry runs every 8 ticks.
- CBS is optimal for sum-of-costs only within node/time caps; unsolvable instances run until the cap. In-sim use is far slower than prioritized.
- Space-time A* is complete only within its time horizon (grid size + latest reservation).
- Coordinates must be < 1024 and time < 2^24 (packed reservation keys).
- Obstacle inflation exists on Grid but the sim uses point robots (radius 0).
- `FF_DEBUG=1` prints planner retry diagnostics to stderr.
