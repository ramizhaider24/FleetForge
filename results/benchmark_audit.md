# Benchmark audit (generated; raw runs in results/bench_*.json)

Machine: Intel i7-9750H, macOS 14.7.2, Release build, `scripts/bench_fleet.py` (3 seeds, 1000 ticks, rate 0.01×robots, map widens with fleet size). Wall = median of 3 seeds; completed = mean. Collisions summed over seeds.

| configuration | wall ms @25 | completed @25 | wall ms @50 | completed @50 | collisions |
|---|---|---|---|---|---|
| baseline (original code, exclusive pickup ON) — recorded earlier | 3020 | 156.7 | 35671 | 152.7 | 0 |
| current code, exclusive ON, default replanning (equivalent-implementation changes only) | 1505 | 156.7 | 16999 | 152.7 | 0 |
| current code, exclusive ON, incremental replanning (algorithmic change) | 189 | 190.0 | 419 | 184.3 | 0 |
| current code, exclusive OFF (default policy), default replanning, run 1 | 661 | 223.7 | 1595 | 334.7 | 0 |
| … run 2 (reproducibility) | 658 | 223.7 | 1596 | 334.7 | 0 |
| current code, exclusive OFF, incremental, run 1 | 178 | 227.7 | 362 | 342.7 | 0 |
| … run 2 (reproducibility) | 173 | 227.7 | 359 | 342.7 | 0 |

## How to read this
- **Equivalent-implementation optimizations** (FlatSet hash set, bounded space-time horizon): baseline → 'exclusive ON, default replanning' gives the *same completed-order counts* (156.7 / 152.7) in 2.0× (25 robots) and 2.1× (50 robots) less time. Outputs identical on these runs; the horizon bound could in principle change failure-case outcomes, and is only evidence-checked on these workloads and the test suite.
- **Algorithmic change** (incremental replanning): 8× / 40× faster than the same-code default replanning with exclusive ON, but plans differ (completed 190 vs 157 at 25 robots), so it is NOT output-equivalent.
- **Policy fix** (exclusive pickup OFF): changes the workload's outcome (completed 224 vs 157 at 25; 335 vs 153 at 50). Wall times are not like-for-like with exclusive ON.
- The previously quoted 17.9× / 92.6× (baseline → incremental) combine all three effects and must not be attributed to one technique. Per-effect figures above supersede them.
- Reproducibility: two repeat runs of the same configuration agree within ~1% wall time and are bit-identical in completed counts (deterministic engine).
- `rssMB` in the raw files is unreliable (macOS `time -l` units) and is not cited anywhere.
