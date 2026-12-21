#!/usr/bin/env python3
"""Run a library scenario headlessly through the real engine and print JSON metrics. Usage: run_scenario.py NAME [ticks] [seed]"""
import json, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from fleetforge_api.scenarios import load_scenario, list_scenarios  # noqa: E402

if len(sys.argv) < 2:
    for s in list_scenarios():
        print(f"{s['name']:32s} {'[limitation] ' if s['limitation'] else ''}{s['title']}")
    sys.exit(0)
sc = load_scenario(sys.argv[1])
ticks = int(sys.argv[2]) if len(sys.argv) > 2 else sc["ticks"]
cfg = {**sc["config"], "continuous_motion": False, "sensors": False}
if len(sys.argv) > 3: cfg["seed"] = int(sys.argv[3])
inp = json.dumps({"cmd": "configure", "name": sc["name"], "config": cfg, "obstacles": sc["obstacles"], "timeline": sc["timeline"]}) + "\n" + json.dumps({"cmd": "step", "n": ticks}) + "\n"
out = subprocess.run([str(ROOT / "build" / "ff_server")], input=inp, capture_output=True, text=True, check=True).stdout.splitlines()
m = json.loads(out[1])["metrics"]
print(json.dumps({"scenario": sc["name"], "ticks": ticks, **m}, indent=1))
