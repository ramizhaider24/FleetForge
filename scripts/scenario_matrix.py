#!/usr/bin/env python3
"""Run every library scenario headlessly (3 seeds) and write results/scenario_matrix.md. Measured by the real engine."""
import json, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from fleetforge_api.scenarios import load_scenario, list_scenarios  # noqa: E402

rows = ["| scenario | robots | ticks | completed / released | abandoned | collisions | stuck | deadlocks | recoveries | dead robots | planning ms | wall ms |", "|---|---|---|---|---|---|---|---|---|---|---|---|"]
for info in list_scenarios():
    sc = load_scenario(info["name"]); acc = []
    for seed in (1, 2, 3):
        cfg = {**sc["config"], "seed": seed, "continuous_motion": False, "sensors": False}
        inp = json.dumps({"cmd": "configure", "name": sc["name"], "config": cfg, "obstacles": sc["obstacles"], "timeline": sc["timeline"]}) + "\n" + json.dumps({"cmd": "step", "n": sc["ticks"]}) + "\n"
        import time; t = time.time()
        out = subprocess.run([str(ROOT / "build" / "ff_server")], input=inp, capture_output=True, text=True, timeout=900).stdout.splitlines()
        m = json.loads(out[1])["metrics"]; m["wall"] = (time.time() - t) * 1000; acc.append(m)
    mean = lambda k: sum(a[k] for a in acc) / 3
    rows.append(f"| {'⚠ ' if sc['limitation'] else ''}{sc['name']} | {sc['config']['robots']} | {sc['ticks']} | {mean('completed'):.1f} / {mean('released'):.1f} | {mean('abandoned'):.1f} | {sum(a['collisions'] for a in acc)} | {mean('stuck_events'):.1f} | {mean('deadlocks'):.1f} | {mean('recoveries'):.1f} | {mean('breakdowns'):.1f} | {mean('planning_ms'):.0f} | {mean('wall'):.0f} |")
    print(rows[-1], flush=True)
Path(ROOT / "results" / "scenario_matrix.md").write_text("# Scenario matrix\n\nMean of seeds 1-3, headless, real C++ engine (motion layer and sensors off). Collisions are summed over seeds. ⚠ = scenario deliberately exposes a limitation. `dead robots` counts breakdown events.\n\n" + "\n".join(rows) + "\n")
