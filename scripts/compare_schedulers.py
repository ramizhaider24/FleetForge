#!/usr/bin/env python3
"""Run identical seeded workloads under each scheduler; write results/scheduler_comparison.{json,md}."""
import json, statistics as st, subprocess, sys
SCHEDS = ["nearest", "priority", "deadline", "hungarian"]
CONFIGS = [("8 robots, rate 0.08", ["--robots", "8", "--rate", "0.08"]),
           ("4 robots, rate 0.15 (overload)", ["--robots", "4", "--rate", "0.15"])]
SEEDS = range(1, 6); TICKS = "1500"
rows, raw = [], []
for name, extra in CONFIGS:
    for s in SCHEDS:
        runs = [json.loads(subprocess.check_output(["./build/ff_run", "--scheduler", s, "--seed", str(sd), "--ticks", TICKS, *extra])) for sd in SEEDS]
        raw += runs
        m = lambda k: st.mean(r[k] for r in runs)
        rows.append((name, s, m("ordersCompleted"), m("deadlineViolations"), m("totalDistance"), m("idleRobotTicks"), m("avgCompletionTicks"), m("avgLatencyHigh"), sum(r["collisions"] for r in runs)))
json.dump(raw, open("results/scheduler_comparison.json", "w"), indent=1)
out = ["| workload | scheduler | completed | deadline viol. | distance | idle robot-ticks | mean latency | high-prio latency | collisions |", "|---|---|---|---|---|---|---|---|---|"]
out += ["| %s | %s | %.1f | %.1f | %.0f | %.0f | %.1f | %.1f | %d |" % r for r in rows]
open("results/scheduler_comparison.md", "w").write("\n".join(out) + "\n")
print("\n".join(out))
