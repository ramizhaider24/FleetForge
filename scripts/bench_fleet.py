#!/usr/bin/env python3
"""Fleet-size scaling benchmark (wall-clock). Usage: bench_fleet.py LABEL [extra ff_run args...]
Each run: fixed seed workload, ticks=1000, order rate = 0.01*robots (capped 0.5), width=max(40, robots+8).
Reports wall ms, ms/tick, planning ms, nodes expanded, peak RSS, CPU seconds; timeouts are reported, not hidden."""
import json, subprocess, sys, re, statistics as st, platform, os
label = sys.argv[1]; extra = sys.argv[2:]
import os
SIZES = [int(x) for x in os.environ.get("FF_SIZES", "1,5,10,25,50").split(",")]; SEEDS = [1, 2, 3]; TIMEOUT = 240
out = {"label": label, "machine": platform.platform(), "extra": extra, "runs": []}
for n in SIZES:
    for sd in SEEDS:
        cmd = ["/usr/bin/time", "-l", "./build/ff_run", "--robots", str(n), "--seed", str(sd), "--ticks", "1000",
               "--rate", str(min(0.5, 0.01 * n)), "--width", str(max(40, n + 8)), *extra]
        try:
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=TIMEOUT)
            d = json.loads(p.stdout.strip().splitlines()[-1])
            m = re.search(r"(\d+)\s+maximum resident set size", p.stderr)
            u = re.search(r"([\d.]+)\s+user", p.stderr); s = re.search(r"([\d.]+)\s+sys", p.stderr)
            d["rssMB"] = int(m.group(1)) / 1e6 if m else None
            d["cpuSec"] = float(u.group(1)) + float(s.group(1)) if u and s else None
            d["timeout"] = False
        except subprocess.TimeoutExpired:
            d = {"robots": n, "seed": sd, "timeout": True}
        out["runs"].append(d)
        print(n, sd, "TIMEOUT" if d["timeout"] else "wall %.0f ms, %.3f ms/tick, rss %.0f MB, done %d/%d coll %d" % (d["wallMs"], d["msPerTick"], d["rssMB"] or 0, d["ordersCompleted"], d["ordersReleased"], d["collisions"]), flush=True)
os.makedirs("results", exist_ok=True)
json.dump(out, open("results/bench_%s.json" % label, "w"), indent=1)
