# Localization and sensor fusion

**Scope: localization on a known map with a known start pose (pose tracking). This is not SLAM and not global localization.**
All sensors are synthetic (`engine/src/localization.cpp`); results say nothing about real sensors.

## Models
- Wheel odometry: `v_meas = v(1+s) + N(0,σv)`, `w_meas = w + b_w + N(0,σw)` with fixed scale error `s` and bias `b_w` (these cause the drift).
- Gyro (IMU yaw rate): `w + b_g(t) + N(0,σg)`, bias is a random walk. No accelerometer is simulated.
- LiDAR: 12 beams over 360°, 10 Hz, exact grid raycast (DDA) + Gaussian range noise + random outlier returns.
- EKF state `[x, y, θ, b_g, s]`. Predict: unicycle midpoint model driven by odometry v (corrected by scale state) and gyro w (minus bias state).
  Update: sequential scalar range updates per beam; Jacobian by central finite differences of the raycast; 3σ innovation gate; Joseph-form covariance.
- Noise levels (low/medium/high) are defined in `kNoise*`; the EKF assumes the true sigmas × `ekfInflation` (2.5, tuned on seeds 100-102, results below use seeds 1-5).
- Trajectory: 32×16 warehouse grid (1 m cells), 108 m route through aisles (~78 s simulated), driven by the PID follower on the *true* pose so all estimators see identical motion.

## Results (seeds 1-5, mean of runs; `./build/ff_localize 1 5 2.5 0`; raw data in `results/localization_mapped.jsonl`)
| noise | lidar | runs finished | raw odo pos RMSE (m) | fused pos RMSE (m) | raw yaw RMSE (rad) | fused yaw RMSE (rad) | fused max pos err (m) | mean NEES (ideal 3) | beams rejected |
|---|---|---|---|---|---|---|---|---|---|
| low | off | 5/5 | 1.306 | 2.487 | 0.092 | 0.180 | 5.692 | 0.6 | 0.0% |
| low | on | 5/5 | 1.228 | 0.012 | 0.088 | 0.002 | 0.034 | 30.3 | 0.9% |
| medium | off | 5/5 | 6.239 | 5.272 | 0.456 | 0.364 | 12.207 | 2.7 | 0.0% |
| medium | on | 5/5 | 6.338 | 0.016 | 0.463 | 0.004 | 0.051 | 14.7 | 1.7% |
| high | off | 5/5 | 11.914 | 11.839 | 0.913 | 0.856 | 26.687 | 6.1 | 0.0% |
| high | on | 5/5 | 11.529 | 0.031 | 0.889 | 0.010 | 0.091 | 20.6 | 3.9% |
obstacle-contact runs: 0 of 30

### With 5 obstacles missing from the EKF's map (`results/localization_unmapped.jsonl`)
| noise | lidar | runs finished | raw odo pos RMSE (m) | fused pos RMSE (m) | raw yaw RMSE (rad) | fused yaw RMSE (rad) | fused max pos err (m) | mean NEES (ideal 3) | beams rejected |
|---|---|---|---|---|---|---|---|---|---|
| low | on | 5/5 | 1.228 | 0.011 | 0.088 | 0.002 | 0.032 | 26.9 | 1.7% |
| medium | on | 5/5 | 6.338 | 0.015 | 0.463 | 0.004 | 0.045 | 13.0 | 2.5% |
| high | on | 5/5 | 11.529 | 0.042 | 0.889 | 0.012 | 0.115 | 28.1 | 4.5% |

## Honest reading
- With LiDAR, fused position RMSE is 1-4 cm vs 1.2-11.5 m for raw odometry dead reckoning. **This is optimistic**: the simulated LiDAR and the filter use the *same* raycast model of the *same* grid (only noise differs), the map is perfect, and the start pose is known. Real sensors have map error, beam-model mismatch, and unknown start.
- NEES is above the ideal 3 (≈11-31): the filter is overconfident even with inflated noise (sequential beam updates treat map-correlated errors as independent). Position error is small, but the covariance should not be trusted as calibrated.
- Without LiDAR the "fused" estimate is **not** better than raw odometry in general (it was worse in the low-noise case): gyro bias and scale error are unobservable without an absolute reference.
- Unmapped obstacles increase beam rejections (gating) but did not hurt accuracy in this run; only 5 obstacles on a mostly open route, so this is a weak stress test.
- Not tested: kidnapped robot, wrong initial pose, map changes affecting long stretches, real IMU/LiDAR data.
