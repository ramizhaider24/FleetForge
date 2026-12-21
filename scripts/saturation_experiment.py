#!/usr/bin/env python3
"""Saturation diagnosis: vary pickup stations and the exclusive-pickup assignment rule (incremental replanning, 1000 ticks, rate 0.5)."""
import json, subprocess, statistics as st, sys
rows = []; raw = []
for n in [50, 100]:
    for stations in [6, 11, 22]:
        for excl in [1, 0]:
            runs = []
            for sd in [1, 2, 3]:
                d = json.loads(subprocess.check_output(["./build/ff_run", "--robots", str(n), "--seed", str(sd), "--ticks", "1000", "--rate", "0.5",
                    "--width", str(n + 8), "--incremental", "1", "--stations", str(stations), "--exclusive", str(excl)]))
                d.update(stationsCfg=stations, exclusive=excl); runs.append(d); raw.append(d)
            m = lambda f: st.median(f(r) for r in runs)
            tot = lambda r: sum(r["modeTicks"])
            rows.append((n, stations, "yes" if excl else "no", m(lambda r: r["ordersCompleted"]), m(lambda r: 100 * r["modeTicks"][0] / tot(r)),
                         m(lambda r: 100 * r["waitingTicks"] / tot(r)), m(lambda r: r["avgQueue"]), m(lambda r: r["totalDistance"]),
                         sum(r["collisions"] for r in runs), m(lambda r: r["planFailures"]), m(lambda r: r["wallMs"])))
json.dump(raw, open("results/saturation_experiment.json", "w"), indent=1)
print("| robots | stations | exclusive pickup | completed (of ~510) | idle % | waiting-with-goal % | avg queue | distance | collisions | plan failures | wall ms |\n|---|---|---|---|---|---|---|---|---|---|---|")
for r in rows: print("| %d | %d | %s | %.0f | %.0f | %.1f | %.0f | %.0f | %d | %.0f | %.0f |" % r)
