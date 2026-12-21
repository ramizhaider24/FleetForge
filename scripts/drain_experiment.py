#!/usr/bin/env python3
"""Drain experiment: 300 orders released at tick 0, no further arrivals; makespan (tick of last delivery) vs fleet size.
Removes the fixed-horizon artifact of the arrival-rate benchmarks. Ideal makespan = ceil(300/robots) x single-robot ticks/order measured on the same map width (map width grows with fleet size to fit docks). 3 seeds, median."""
import json, math, subprocess, statistics as st
rows = []; raw = []
def cycle(width):  # single-robot steady-state ticks per order on a map of this width (20-order burst)
    d = json.loads(subprocess.check_output(["./build/ff_run", "--robots", "1", "--seed", "1", "--ticks", "40000", "--rate", "0", "--burst", "20", "--width", str(width), "--incremental", "1"]))
    return d["lastCompletionTick"] / 20
for stations, excl in [(6, 1), (6, 0), (22, 0)]:
    for n in [5, 10, 25, 50, 100]:
        width = max(40, n + 8); cyc = cycle(width); ideal = math.ceil(300 / n) * cyc
        runs = [json.loads(subprocess.check_output(["./build/ff_run", "--robots", str(n), "--seed", str(sd), "--ticks", "12000", "--rate", "0", "--burst", "300",
                "--width", str(max(40, n + 8)), "--incremental", "1", "--stations", str(stations), "--exclusive", str(excl)])) for sd in (1, 2, 3)]
        raw += runs
        done = st.median(r["ordersCompleted"] for r in runs); mk = st.median(r["lastCompletionTick"] for r in runs)
        coll = sum(r["collisions"] for r in runs); wait = st.median(100 * r["waitingTicks"] / sum(r["modeTicks"]) for r in runs)
        rows.append((stations, "yes" if excl else "no", n, width, done, mk, ideal, ideal / mk * 100, wait, coll))
json.dump(raw, open("results/drain_experiment.json", "w"), indent=1)
print("| stations | exclusive pickup | robots | map width | completed/300 | makespan (ticks) | ideal makespan | makespan efficiency | waiting-with-goal % | collisions |\n|---|---|---|---|---|---|---|---|---|---|")
for r in rows: print("| %d | %s | %d | %d | %.0f | %.0f | %.0f | %.0f%% | %.1f | %d |" % r)
