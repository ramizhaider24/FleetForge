# Scenario matrix

Mean of seeds 1-3, headless, real C++ engine (motion layer and sensors off). Collisions are summed over seeds. ⚠ = scenario deliberately exposes a limitation. `dead robots` counts breakdown events.

| scenario | robots | ticks | completed / released | abandoned | collisions | stuck | deadlocks | recoveries | dead robots | planning ms | wall ms |
|---|---|---|---|---|---|---|---|---|---|---|---|
| battery_depletion | 6 | 2000 | 77.7 / 198.7 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 20 | 152 |
| ⚠ charging_surge | 14 | 2000 | 166.3 / 308.3 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 60 | 778 |
| dynamic_obstacles | 6 | 1500 | 32.0 / 152.7 | 0.0 | 0 | 3.7 | 0.0 | 1.7 | 0.0 | 826 | 845 |
| fleet_stress_100 | 100 | 1000 | 359.7 / 513.7 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 631 | 1195 |
| high_order_volume | 20 | 1500 | 289.7 / 455.3 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 119 | 183 |
| intersection_conflicts | 8 | 1500 | 117.0 / 183.7 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 30 | 60 |
| ⚠ limitation_blocked_corridor | 3 | 1500 | 19.3 / 46.7 | 0.0 | 0 | 22.7 | 0.0 | 21.3 | 0.0 | 9 | 40 |
| ⚠ limitation_cbs_latency | 8 | 600 | 43.7 / 76.0 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 29050 | 29134 |
| localization_noise | 4 | 800 | 32.0 / 64.0 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 6 | 25 |
| narrow_aisle_congestion | 12 | 1500 | 174.3 / 301.3 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 48 | 91 |
| opposing_corridor | 3 | 2500 | 61.3 / 75.7 | 0.0 | 0 | 0.7 | 0.0 | 0.0 | 0.0 | 22 | 35 |
| robot_failure_mid_task | 5 | 1500 | 68.7 / 123.3 | 0.3 | 0 | 2.3 | 0.0 | 1.7 | 1.0 | 1679 | 1702 |
| single_robot | 1 | 1500 | 14.7 / 28.3 | 0.0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 | 2 | 11 |
| warehouse_bottleneck | 15 | 2000 | 217.0 / 407.7 | 0.0 | 0 | 2.0 | 0.0 | 0.0 | 0.0 | 709 | 761 |
