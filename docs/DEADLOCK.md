# Stuck / deadlock detection and recovery

Implemented in `Simulation::detectStuck()` / `abandonOrder()` (engine/src/sim.cpp), tested in `tests/test_sim.cpp` (`Deadlock.*`).

**Detection.** Each robot counts `stillTicks` = consecutive ticks with an active goal, no movement and `pos != goal`. A robot is *stuck* at `stuckTicks` (default 20).
For stuck robots the engine builds a wait-for graph (robot → robot occupying the next cell of its static shortest path) and `findWaitCycles()` finds cycles; a cycle counts as a *deadlock*.
Note this graph is derived from static shortest paths, not from the reservation table, so it reports true mutual blocking only when the blockers sit on those paths. It is a heuristic detector.

**Recovery, two levels.**
1. At `stuckTicks`: full joint replan with the stuck robots moved to the front of the priority order (after immovable dead robots). Breaks priority-induced mutual waiting.
2. At `3 * stuckTicks`: the robot's order goes back to the queue and the robot is sent to its dock. An order released `maxAttempts` (3) times is abandoned and counted in `ordersAbandoned`.

**Related planning fixes made while testing this (measured):**
- Dead robots are immovable: nothing is planned ahead of them (otherwise their plan could "dodge", causing collisions).
- Static reachability pre-check (A* with dead robots blocked) and per-robot exponential backoff after a failed search.
- The space-time horizon is bounded by `2 × static path + reservation span + 40`.
  Before these, `robot_failure_mid_task` (seed 2) spent 1,257,864 ms cumulative planning time (a goal sealed off by a broken robot made each replan exhaust a ~1M-node search); after: ~5 s. `dynamic_obstacles` 18.9 s → 1.6 s.

**Limitations.** Detection is heuristic (see above). Recovery does not reroute around a permanently sealed aisle — it releases/abandons orders (scenario `limitation_blocked_corridor`). Normal workloads produce zero stuck events (`Deadlock.NormalWorkloadsHaveNoStuckEvents`).
