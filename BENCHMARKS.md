# Benchmarks

Hardware: MacBook Pro, Intel i7-9750H (6c/12t), 16 GB, macOS 14.7.2, Apple clang 16, Release build.
All numbers are measured by `scripts/compare_schedulers.py` (5 seeds × 1500 ticks, prioritized planner, one tick = one grid step; simulated, no physical robots). Raw runs: `results/scheduler_comparison.json`.

## Scheduling strategies (means over seeds 1-5)
| workload | scheduler | completed | deadline viol. | distance | idle robot-ticks | mean latency | high-prio latency | collisions |
|---|---|---|---|---|---|---|---|---|
| 8 robots, rate 0.08 | nearest | 110.4 | 6.0 | 11170 | 45 | 119.6 | 123.6 | 0 |
| 8 robots, rate 0.08 | priority | 109.8 | 2.0 | 11136 | 53 | 119.8 | 100.5 | 0 |
| 8 robots, rate 0.08 | deadline | 110.0 | 2.0 | 11140 | 48 | 120.5 | 101.8 | 0 |
| 8 robots, rate 0.08 | hungarian | 110.6 | 5.6 | 11158 | 44 | 118.2 | 122.2 | 0 |
| 4 robots, rate 0.15 (overload) | nearest | 60.8 | 41.4 | 5900 | 15 | 560.1 | 548.6 | 0 |
| 4 robots, rate 0.15 (overload) | priority | 60.6 | 32.4 | 5905 | 10 | 258.6 | 165.0 | 0 |
| 4 robots, rate 0.15 (overload) | deadline | 61.0 | 47.4 | 5904 | 11 | 546.9 | 300.5 | 0 |
| 4 robots, rate 0.15 (overload) | hungarian | 63.0 | 43.4 | 5898 | 17 | 555.0 | 531.9 | 0 |

Reading these results honestly:
- Throughput (completed orders) and distance are nearly identical across schedulers; differences of 1-2 orders are within seed noise (5 seeds, no significance test run).
- Priority and deadline scheduling reduce deadline violations and high-priority latency; deadlines were generated from priority (high = tighter), so EDF and priority correlate by construction.
- Hungarian gives at most a marginal completion gain (63.0 vs 60.8 in overload, 110.6 vs 110.4 otherwise). The workload rarely has several simultaneously idle robots competing for several orders, which is where Hungarian could differ from greedy.
- "Mean latency" counts only completed orders, so under overload it is survivorship-biased (priority starves low-priority work, which then does not count).
- Planner comparison (prioritized vs CBS) is in PROGRESS.md as a single run, not a benchmark.

## Performance engineering (wall-clock) — see docs/CONCURRENCY.md
Hardware/methodology are recorded there. Summary of measured effects (3 seeds, medians): flat hash sets ≈2.2x with identical outputs; incremental replanning 17.9x at 25 robots and 92.6x at 50 robots versus the original baseline (different plans, 0 collisions); thread-pool batches 6.8x on 12 threads (5.2x on 6). Fleet of 100 robots ran in ~1.1 s per 1000 ticks (incremental) but completes only ~29% of released orders — saturated.
