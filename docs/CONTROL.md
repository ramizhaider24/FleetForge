# Motion control (simulation only)
`engine/include/ff/control.hpp`: unicycle (differential-drive) kinematics with velocity and acceleration limits
(`stepKinematics`), a PID with anti-windup, and a `WaypointFollower` (heading PID -> w, distance PID -> v scaled by cos(heading error),
terminal speed cap sqrt(2·0.8·a·d)), emergency stop with a higher braking limit, plus `analyzeStep` (overshoot, settling time, steady-state error)
and `crossTrack` error. Kinematic model only: no wheel slip, motor dynamics, latency or hardware. **No physical-robot validation.**

## Measured velocity-loop sweep (step 0 -> 1 m/s, dt 10 ms, accel limit 1 m/s², 2% band, 10 s window)
| kp | ki | overshoot | settling | steady-state error |
|---|---|---|---|---|
| 0.5 | 2 | 1.0% | 0.98 s | 0 |
| 1.0 | 2 | 1.0% | 0.98 s | 0.005 |
| 2.0 | 2 | 0.5% | 4.37 s | 0.005 |
| 0.5 | 3 | 24.3% | 2.49 s | 0 |
| 1.0 | 3 | 15.0% | 2.66 s | 0.005 |
| 2.0 | 3 | 0.5% | 2.44 s | 0.005 |
| 0.5 | 5 | 23.0% | 1.96 s | 0 |
| 1.0 | 5 | 16.0% | 2.10 s | 0.005 |
| 2.0 | 5 | 3.0% | 1.36 s | 0.005 |
P-only and low-ki settings never converge in 10 s because the actuator model tracks the command directly (command = kp·error leaves
residual error). The 0.98 s settling is near the physical floor (1 m/s / 1 m/s²). Selected: kp 0.5, ki 2 (used in tests).
Stability here means finite outputs and convergence in this one plant; no frequency-domain analysis was done.

## Waypoint following (L-shaped 3 m path, default gains/limits, single deterministic run)
Completed in 9.72 s simulated; max cross-track error 0.337 m (corner cutting at waypoint tolerance 0.15 m, test bound 0.35 m);
final position error 0.049 m. Emergency brake test: stop distance ≤ v²/(2·3 m/s²) + 0.05 m. Tracking is noise-tested with ±1 cm/±0.01 rad
uniform pose noise for determinism and finiteness only.
