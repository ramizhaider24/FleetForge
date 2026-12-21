# Concurrency and performance engineering

Machine: MacBook Pro, Intel i7-9750H (6 cores / 12 hardware threads), 16 GB, macOS 14.7.2, Apple clang 16, Release (-O3 default CMake Release). Other apps were running (load average 4–5 during micro-benchmarks), so absolute numbers carry noise; one baseline case varied by ~35% between identical runs.

## What is concurrent, and why
- `ff::ThreadPool` (`engine/include/ff/threadpool.hpp`): fixed workers, `std::mutex` + `std::condition_variable` queue, `std::packaged_task`/`std::future` results, exceptions propagate through futures, destructor drains the queue and joins (RAII).
- `ff::runBatch` (`engine/src/batch.cpp`): runs many *independent, seeded* simulations (algorithm laboratory / benchmark sweeps). Each simulation owns all its state, so no locks are needed inside the engine. `threads <= 1` is the single-threaded reference path (no pool). Results are identical for any thread count and returned in input order (tested, and checksum-verified in every benchmark run).
- Tests: `tests/test_concurrency.cpp` (pool results, drain-on-destroy, exception propagation, concurrent submitters, parallel == reference). ThreadSanitizer: clean (`./ff tsan`).

## What was deliberately NOT parallelized (profiling result)
Profiling with macOS `sample` (50 robots, 1000 ticks): ~99% of wall time is in `Simulation::replan → prioritizedPlan → spaceTimeAStar`; the task-assignment cost matrix (`assign`, the obvious parallel candidate) was ~0.6%. Prioritized planning is inherently sequential (each robot plans against its predecessors' reservations), so parallelizing the inner loop would change results or need speculative planning. Parallel assignment was therefore not implemented — it would add threads for no measurable gain.

## Optimizations (each measured; results unchanged unless stated)
1. **Profile-driven:** top self-time was `spaceTimeAStar` + `Reservations::vertexBlocked` + `unordered_set` insertion/rehash/malloc. Replaced `std::unordered_set` with an open-addressing `FlatSet` (`flatset.hpp`). Output identical to baseline on all 15 benchmark runs (completed orders, collisions, distance, nodes expanded, replans); ~2.2x faster.
2. **Algorithmic:** incremental replanning (`SimConfig::incrementalReplan`). Previously every event re-planned all robots; now only robots whose goal changed are re-planned against the other robots' remaining plans as fixed reservations, falling back to a full replan if any dirty robot cannot be planned or a robot dies. **This changes plans** (so results differ from the reference; no collisions observed, tests assert zero collisions on 12 configurations). Default is off (reference behaviour).

## Fleet scaling (wall-clock, 3 seeds, median; 1000 ticks; order rate 0.01·robots/tick)
Wall-clock execution time, not simulated throughput. Raw: `results/bench_*.json`, table: `results/fleet_scaling.md`.
| robots | baseline wall ms | rerun of baseline | + flat hash sets | + incremental replan | speedup vs baseline (total) | completed/released (baseline → incremental) | collisions | peak RSS MB (incremental) |
|---|---|---|---|---|---|---|---|---|
| 1 | 3 | 3 | 2 | 2 | 1.4x | 9/11 → 9/11 | 0 | 1 |
| 5 | 39 | 48 | 24 | 17 | 2.3x | 42/52 → 43/52 | 0 | 1 |
| 10 | 160 | 174 | 80 | 44 | 3.7x | 84/94 → 85/94 | 0 | 1 |
| 25 | 3020 | 3087 | 1355 | 169 | 17.9x | 147/248 → 186/248 | 0 | 2 |
| 50 | 35671 | 35042 | 16464 | 385 | 92.6x | 179/517 → 183/517 | 0 | 2 |
| 100 | n/a | n/a | n/a | 1116 | n/a | n/a → 149/517 | 0 | 3 |

Notes: baseline vs rerun shows run-to-run noise (25 robots 3020 vs 3087 ms; one 50-robot seed 37 s vs 50 s). 100 robots was not run on the baseline/flat-set builds (the 50-robot baseline already took 16–37 s per run; no timeout was hit at 240 s). At 50–100 robots the fleet is **congestion-saturated**: only ~35% / ~29% of released orders completed within 1000 ticks. **Update:** this was later diagnosed as a scheduler-policy artifact (a one-robot-per-pickup assignment rule) plus a fixed-horizon effect, not physical congestion; see docs/SATURATION.md. Tables in this document were measured with that old policy (all columns equally); the default has since changed (`results/fleet_scaling_exclusive_vs_default.md`).

## Thread scaling (24 independent sims × 25 robots × 600 ticks, median of 3; checksum identical at every thread count)
Reference planner (`incremental=0`, heavier per-sim work, 20.8 s single-threaded):

| threads | wall s | speedup | efficiency | avg cores busy | CPU s | peak RSS MB | sims/s |
|---|---|---|---|---|---|---|---|
| 1 | 20.827 | 1.00x | 100% | 1.00 | 20.78 | 3.8 | 1.15 |
| 2 | 10.953 | 1.90x | 95% | 1.90 | 20.83 | 4.7 | 2.19 |
| 4 | 5.870 | 3.55x | 89% | 3.57 | 20.96 | 5.4 | 4.09 |
| 6 | 4.045 | 5.15x | 86% | 5.34 | 21.59 | 6.0 | 5.93 |
| 8 | 3.726 | 5.59x | 70% | 6.70 | 24.97 | 6.6 | 6.44 |
| 12 | 3.067 | 6.79x | 57% | 9.72 | 29.79 | 7.6 | 7.83 |
checksum identical across thread counts: True

Incremental replanning (`incremental=1`, much shorter work per sim so fixed overheads and load imbalance weigh more):

| threads | wall s | speedup | efficiency | avg cores busy | CPU s | peak RSS MB | sims/s |
|---|---|---|---|---|---|---|---|
| 1 | 2.396 | 1.00x | 100% | 1.00 | 2.39 | 2.6 | 10.02 |
| 2 | 1.214 | 1.97x | 99% | 1.97 | 2.39 | 2.5 | 19.77 |
| 4 | 0.621 | 3.86x | 96% | 3.89 | 2.42 | 2.8 | 38.62 |
| 6 | 0.438 | 5.47x | 91% | 5.76 | 2.51 | 3.1 | 54.78 |
| 8 | 0.400 | 5.99x | 75% | 7.58 | 3.03 | 3.4 | 60.05 |
| 12 | 0.327 | 7.33x | 61% | 11.28 | 3.69 | 3.5 | 73.33 |
checksum identical across thread counts: True

Reading: near-linear up to 6 threads (= physical cores; 86–91% efficiency), then diminishing returns on hyper-threads (12 threads: 6.8x/7.3x, CPU seconds rise because SMT siblings share cores). "avg cores busy" is CPU time / wall time from `getrusage`. Peak RSS stays below 8 MB (these simulations are tiny; memory was never a constraint). Scaling is for *batches*; a single simulation does not get faster with more threads.

## Micro-benchmarks (Google Benchmark, `./ff_micro`, raw: `results/micro_benchmarks.txt`)
64×32 warehouse grid. A* (Manhattan) 12.5 µs vs Dijkstra 116 µs for the same corner-to-corner query (~9x; expansion counts not recorded in this benchmark). Space-time A* with no reservations 23 µs. Hungarian 10×10 4.2 µs, 50×50 108 µs, 100×100 607 µs (O(n³) growth visible). Raycast 55 ns. One simulation tick (steady state, after 200 warm-up ticks): 10 robots 71 µs (reference) vs 39 µs (incremental); 25 robots 1.80 ms vs 0.16 ms; 50 robots (incremental) 0.37 ms. The `SpaceTimeAStar_Reserved` cases are *not* comparable to the empty case (different start/goal geometry), so they say nothing about reservation cost.

## Not measured
Cache-miss/branch profiles (no hardware counters via `sample`), tick-latency percentiles (only means), memory growth over long runs, parallel speedup of anything except batches, benchmarks on other machines.
