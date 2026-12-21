# Benchmarks

Hardware: MacBook Pro, Intel i7-9750H (6c/12t), 16 GB, macOS 14.7.2, Apple clang 16, Release build.
All numbers are measured by `scripts/compare_schedulers.py` (5 seeds × 1500 ticks, prioritized planner, one tick = one grid step; simulated, no physical robots). Raw runs: `results/scheduler_comparison.json`.

## Scheduling strategies (means over seeds 1-5; regenerated 2026-12-21 after the exclusive-pickup default changed, see docs/SATURATION.md)
| workload | scheduler | completed | deadline viol. | distance | idle robot-ticks | mean latency | high-prio latency | collisions |
|---|---|---|---|---|---|---|---|---|
| 8 robots, rate 0.08 | nearest | 111.6 | 5.0 | 11158 | 51 | 110.1 | 113.3 | 0 |
| 8 robots, rate 0.08 | priority | 110.8 | 0.0 | 11146 | 55 | 111.3 | 96.8 | 0 |
| 8 robots, rate 0.08 | deadline | 111.0 | 0.0 | 11150 | 51 | 111.4 | 96.6 | 0 |
| 8 robots, rate 0.08 | hungarian | 112.4 | 3.2 | 11147 | 57 | 107.6 | 109.3 | 0 |
| 4 robots, rate 0.15 (overload) | nearest | 60.6 | 41.6 | 5906 | 11 | 558.9 | 551.7 | 0 |
| 4 robots, rate 0.15 (overload) | priority | 59.6 | 28.2 | 5905 | 12 | 251.7 | 143.5 | 0 |
| 4 robots, rate 0.15 (overload) | deadline | 61.2 | 48.4 | 5906 | 11 | 554.1 | 300.4 | 0 |
| 4 robots, rate 0.15 (overload) | hungarian | 62.8 | 43.4 | 5901 | 16 | 561.0 | 540.1 | 0 |

Reading these results honestly:
- Throughput (completed orders) and distance are nearly identical across schedulers; differences of 1-2 orders are within seed noise (5 seeds, no significance test run).
- Priority and deadline scheduling reduce deadline violations (5.0 → 0.0 at 8 robots) and high-priority latency; deadlines were generated from priority (high = tighter), so EDF and priority correlate by construction.
- Hungarian gives at most a marginal completion gain (62.8 vs 60.6 completed in overload, 112.4 vs 111.6 otherwise). The workload rarely has several simultaneously idle robots competing for several orders, which is where Hungarian could differ from greedy.
- "Mean latency" counts only completed orders, so under overload it is survivorship-biased (priority starves low-priority work, which then does not count).
- Planner comparison (prioritized vs CBS) is in PROGRESS.md as a single run, not a benchmark.

## Performance engineering (wall-clock) — see docs/CONCURRENCY.md
Hardware/methodology are recorded there. Summary of measured effects (3 seeds, medians) — **see results/benchmark_audit.md for the audited, separated version, which supersedes the combined figures that used to be here**: equivalent-implementation changes (flat hash sets, bounded search horizon) 2.0x at 25 robots and 2.1x at 50 with identical completed-order counts; incremental replanning (an algorithmic change, different plans) a further 8x / 40x with exclusive pickup ON; the exclusive-pickup policy fix changes the workload outcome and is not a like-for-like speedup; thread-pool batches 6.8x on 12 threads (5.2x on 6). Fleet of 100 robots ran in ~1.1 s per 1000 ticks (incremental) but completes only ~29% of released orders — saturated.

## Audit (2026-12-21)
Full table, method and caveats: results/benchmark_audit.md (raw runs: results/bench_*.json, `scripts/bench_fleet.py`).
- Repeat runs of the same configuration agree within ~1% wall time and are bit-identical in completed counts.
- The earlier "17.9x / 92.6x" headline combined three different effects and is retired; use the per-effect figures.
- Collision counts are 0 in every benchmark run, but that is a statement about these seeds/workloads only.
- Scenario matrix (results/scenario_matrix.md) shows 0 collisions over 14 scenarios x 3 seeds; this is not a proof of collision freedom.
- Peak-RSS fields in older raw files are unreliable (unit handling) and are not used for any claim.
- All numbers: one Intel i7-9750H laptop, synthetic workloads, wall-clock timings.
