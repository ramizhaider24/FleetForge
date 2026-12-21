"""Scenario library loader. Scenario JSON lives in <repo>/scenarios; obstacle 'patterns' are expanded to cell lists here."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCENARIO_DIR = ROOT / "scenarios"


def expand_patterns(patterns, width, height):
    cells = []
    for p in patterns:
        if p["type"] == "corridor":  # wall off columns x0..x1 everywhere except row y
            cells += [[x, y] for x in range(p["x0"], p["x1"] + 1) for y in range(height) if y != p["y"]]
        elif p["type"] == "gate":  # wall columns x0..x1 except the listed open rows (a gate)
            cells += [[x, y] for x in range(p["x0"], p["x1"] + 1) for y in range(height) if y not in p["open_y"]]
    return cells


def list_scenarios():
    out = []
    for f in sorted(SCENARIO_DIR.glob("*.json")):
        d = json.loads(f.read_text())
        out.append({k: d[k] for k in ("name", "title", "description", "expect", "limitation", "ticks")} | {"robots": d["config"].get("robots")})
    return out


def load_scenario(name):
    f = SCENARIO_DIR / f"{name}.json"
    if not f.is_file() or "/" in name or ".." in name:
        raise KeyError(name)
    d = json.loads(f.read_text())
    cfg = d["config"]
    d["obstacles"] = d.get("obstacles", []) + expand_patterns(d.get("patterns", []), cfg.get("width", 40), cfg.get("height", 24))
    return d


def custom_scenario(config, obstacles=None, timeline=None, name="custom"):
    """Scenario editor payload -> engine request. Values are clamped/validated by the engine as well."""
    return {"name": name, "title": name, "description": "", "expect": "", "limitation": False, "ticks": 0,
            "config": config, "obstacles": obstacles or [], "timeline": timeline or []}
