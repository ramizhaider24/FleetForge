#!/usr/bin/env python3
"""Record scenario runs from the real engine into docs/showcase/ and emit a static replay page (GitHub-Pages-safe, no backend)."""
import json, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from fleetforge_api.scenarios import load_scenario  # noqa: E402

OUT = ROOT / "docs" / "showcase"; OUT.mkdir(parents=True, exist_ok=True)
picks = [("intersection_conflicts", 400), ("robot_failure_mid_task", 400), ("warehouse_bottleneck", 400)]
rec = []
for name, ticks in picks:
    sc = load_scenario(name)
    cfg = {**sc["config"], "continuous_motion": False, "sensors": False}
    lines = [json.dumps({"cmd": "configure", "name": name, "config": cfg, "obstacles": sc["obstacles"], "timeline": sc["timeline"]})] + [json.dumps({"cmd": "step", "n": 1})] * ticks
    out = subprocess.run([str(ROOT / "build" / "ff_server")], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout.splitlines()
    st = json.loads(out[0]); frames = []
    for l in out[1:]:
        s = json.loads(l)
        frames.append({"t": s["tick"], "c": s["metrics"]["completed"], "r": [[r["cell"][0], r["cell"][1], {"idle": "i", "to_pickup": "p", "to_dropoff": "o", "to_dock": "k", "charging": "c", "dead": "d"}[r["mode"]]] for r in s["robots"]], "col": s["metrics"]["collisions"]})
    rec.append({"name": name, "title": sc["title"], "expect": sc["expect"], "w": st["width"], "h": st["height"], "blocked": st["blocked"], "pickups": st["pickups"], "dropoffs": st["dropoffs"], "frames": frames})
(OUT / "data.json").write_text(json.dumps(rec, separators=(",", ":")))
(OUT / "index.html").write_text("""<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>FleetForge showcase (recorded replay)</title>
<style>body{font:14px system-ui;margin:16px;max-width:1000px}canvas{width:100%;border:1px solid #ccc;border-radius:6px}.b{background:#fef3c7;border:1px solid #f59e0b;padding:8px;border-radius:6px}</style>
<h1>FleetForge &mdash; recorded replay</h1>
<p class=b><b>This is a pre-recorded replay, not a live simulation.</b> Frames were captured from the real C++ engine (<code>scripts/make_showcase.py</code>, seeded scenarios) and are played back here with no backend. Run the full app locally with <code>./ff start</code>. Developed with AI assistance; all data synthetic.</p>
<select id=s aria-label=Scenario></select> <button id=p>Pause</button> <input id=t type=range min=0 value=0 aria-label=Tick style="width:40%"> <span id=i></span><p id=e></p>
<canvas id=c width=1000 height=600></canvas>
<script>
fetch('data.json').then(r=>r.json()).then(D=>{const s=document.getElementById('s'),c=document.getElementById('c'),x=c.getContext('2d'),t=document.getElementById('t'),p=document.getElementById('p'),inf=document.getElementById('i');
const col={i:'#8b95a7',t:'#3b82f6',c:'#eab308',d:'#ef4444'},mc={ti:'#3b82f6',td:'#22c55e',td_:'#a78bfa'};let cur=D[0],f=0,run=true;
D.forEach((d,i)=>s.add(new Option(d.title,i)));
function load(i){cur=D[i];f=0;t.max=cur.frames.length-1;document.getElementById('e').textContent='Expected: '+cur.expect}
function draw(){const k=Math.floor(Math.min(c.width/cur.w,c.height/cur.h));x.clearRect(0,0,c.width,c.height);x.fillStyle='#f4f6f9';x.fillRect(0,0,k*cur.w,k*cur.h);
x.fillStyle='#9aa5b5';cur.blocked.forEach(([a,b])=>x.fillRect(a*k,b*k,k-1,k-1));x.fillStyle='rgba(59,130,246,.5)';cur.pickups.forEach(([a,b])=>x.fillRect(a*k+2,b*k+2,k-3,k-3));x.fillStyle='rgba(34,197,94,.5)';cur.dropoffs.forEach(([a,b])=>x.fillRect(a*k+2,b*k+2,k-3,k-3));
const fr=cur.frames[f];fr.r.forEach(([a,b,m],n)=>{x.fillStyle={o:'#22c55e',d:'#ef4444',p:'#3b82f6',k:'#a78bfa',c:'#eab308'}[m]||'#8b95a7';x.beginPath();x.arc((a+.5)*k,(b+.5)*k,k*.36,0,7);x.fill()});
inf.textContent='tick '+fr.t+' | completed '+fr.c+' | collisions '+fr.col;t.value=f}
s.onchange=()=>load(s.value);t.oninput=()=>{f=+t.value;draw()};p.onclick=()=>{run=!run;p.textContent=run?'Pause':'Play'};
setInterval(()=>{if(run){f=(f+1)%cur.frames.length;draw()}},80);load(0);draw()});
</script></html>""")
print("wrote", OUT)
