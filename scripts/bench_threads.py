#!/usr/bin/env python3
"""Thread-scaling benchmark for independent-sim batches (3 repeats per point, median reported)."""
import json, subprocess, statistics as st, sys
robots, sims, ticks, incr = sys.argv[1:5]
rows = []
for t in [1, 2, 4, 6, 8, 12]:
    runs = [json.loads(subprocess.check_output(["./build/ff_batch", "--sims", sims, "--robots", robots, "--ticks", ticks, "--threads", str(t), "--incremental", incr])) for _ in range(3)]
    assert len({r["checksum"] for r in runs}) == 1, "non-deterministic results!"
    m = lambda k: st.median(r[k] for r in runs)
    rows.append({"threads": t, "wallSec": m("wallSec"), "cpuSec": m("cpuSec"), "avgCores": m("avgCores"), "simsPerSec": m("simsPerSec"), "maxRssMB": m("maxRssMB"), "checksum": runs[0]["checksum"]})
base = rows[0]["wallSec"]
print("| threads | wall s | speedup | efficiency | avg cores busy | CPU s | peak RSS MB | sims/s |\n|---|---|---|---|---|---|---|---|")
for r in rows:
    sp = base / r["wallSec"]
    print("| %d | %.3f | %.2fx | %.0f%% | %.2f | %.2f | %.1f | %.2f |" % (r["threads"], r["wallSec"], sp, 100 * sp / r["threads"], r["avgCores"], r["cpuSec"], r["maxRssMB"], r["simsPerSec"]))
print("checksum identical across thread counts:", len({r["checksum"] for r in rows}) == 1)
json.dump({"robots": robots, "sims": sims, "ticks": ticks, "incremental": incr, "rows": rows}, open("results/threads_r%s_inc%s.json" % (robots, incr), "w"), indent=1)
