# Investigation: why 50-100 robots completed only ~30% of orders

**Question** (from docs/CONCURRENCY.md): at 50/100 robots only 29-36% of released orders completed in 1000 ticks, with zero collisions. Congestion, gridlock, planner failure, or something else?

## Evidence, in the order it was gathered
1. **Instrumentation** (new `Metrics`: robot-ticks per mode, "waiting" = had a goal but did not move, queue length, assignment skips). At 50 robots (incremental replanning, seed 1): robots idle 46% of the time, waiting-with-goal 0.1% (no congestion), average pending queue 164 orders, 164,333 assignments skipped by the pickup-busy rule. At 25 robots idle was 14%, at 10 robots 7%.
2. **Cause:** the assignment rule allowed at most one robot to be *en route* to a given pickup cell, and the generated warehouse has only 6 pickup cells (`height/4`). Concurrent pickups were capped at 6 regardless of fleet size; the rest of the fleet sat idle at docks while the queue grew. This was a policy artifact of my own scheduler, not physical congestion and not a planner limit.
3. **Controlled experiment** (`scripts/saturation_experiment.py`, `results/saturation_experiment.md`; 3 seeds, 1000 ticks, order rate 0.5/tick): at 50 robots, 6 stations, completed orders 183 → 342 when the exclusivity rule is removed (idle 46% → 4%); 100 robots 149 → 360. Adding stations alone (6 → 22) helped the old rule (183 → 324) but removing the rule gave the same result regardless of station count. Collisions 0 and plan failures 0 in every configuration.
4. **Fixed-horizon artifact:** even after the fix only ~340/510 orders completed at 50 robots, because orders released near tick 1000 cannot finish (a single robot needs ~100-240 ticks per order). A **drain experiment** removes that: 300 orders released at tick 0 (`scripts/drain_experiment.py`, `results/drain_experiment.md`). Compared against the ideal makespan `ceil(300/robots) × single-robot ticks/order on the same map`, the fleet reaches **94-101% of ideal at 5-100 robots** with the exclusivity rule off (73% at 25, 45% at 50, 33% at 100 with it on). The ideal is an estimate from a mean cycle time, not a strict lower bound (one case reads 101%).
5. **Confound found along the way:** my fleet-size benchmarks widen the map with fleet size (`width = robots + 8`, to fit one dock per robot), so the 100-robot map is 108 columns and a single robot needs 241 ticks per order vs 100 on the 40-column map (measured). Cross-fleet-size throughput comparisons in earlier benchmarks therefore mix fleet size with map size.

## Changes made
- `SimConfig::exclusivePickup` now defaults to **false** (old behaviour available with `--exclusive 1`). This changes default results; the scheduler comparison in BENCHMARKS.md was regenerated (conclusions unchanged). The wall-clock tables in docs/CONCURRENCY.md used the old policy for all columns, so their speedup ratios still compare like with like; a rerun under the new default is in `results/fleet_scaling_exclusive_vs_default.md`.
- New options: `--stations`, `--burst`, `--exclusive`; new diagnostics in `ff_run` output.
- Regression tests: exclusive policy is slower than the default on a burst, waiting-with-goal stays <2% at 50 robots, zero collisions.

## What this does NOT show
- No deadlock was observed, but there is **no deadlock detector or recovery implementation** yet; `waiting-with-goal` ≈ 0.1% only shows none occurred in these workloads, not that none can. The corridor head-on case remains unsolvable by design (tested).
- Layouts were the generated warehouse only (single-width aisles with two cross aisles, stations on the left/right edges). Narrower or more crowded stations may congest; not tested.
- Dock-return trips and nearest-robot assignment are unoptimized; efficiency numbers above are against a mean-cycle estimate, not an optimal schedule.
