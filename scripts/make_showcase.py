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
import html, re
audit = (ROOT / "results" / "benchmark_audit.md").read_text().splitlines()
rows = [l for l in audit if l.startswith("|")][2:]
bench = "".join("<tr>" + "".join(f"<td>{html.escape(c.strip())}</td>" for c in r.strip("|").split("|")) + "</tr>" for r in rows)
matrix = [l for l in (ROOT / "results" / "scenario_matrix.md").read_text().splitlines() if l.startswith("|")]
mhead = "".join(f"<th>{html.escape(c.strip())}</th>" for c in matrix[0].strip("|").split("|"))
mrows = "".join("<tr>" + "".join(f"<td>{html.escape(c.strip())}</td>" for c in r.strip("|").split("|")) + "</tr>" for r in matrix[2:])
shots = [("live-simulator.png", "Live simulator"), ("failure-simulation.png", "Failure simulation"), ("algorithm-lab-dark.png", "Algorithm lab (dark)"), ("localization-perception.png", "Localization and perception"), ("scenario-editor.png", "Scenario editor"), ("benchmarks-health.png", "Benchmarks and health"), ("fleet-ops.png", "Fleet ops"), ("mobile-live.png", "Mobile layout")]
gallery = "".join(f'<figure><a href="../screenshots/{f}"><img loading=lazy src="../screenshots/{f}" alt="{html.escape(t)}"></a><figcaption>{html.escape(t)}</figcaption></figure>' for f, t in shots)
page = """<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>FleetForge - warehouse robotics fleet simulation (static showcase)</title>
<style>:root{--ink:#17202b;--mute:#5b6676;--line:#dde3ec;--acc:#2563eb}body{font:15px/1.55 system-ui,sans-serif;margin:0;color:var(--ink);background:#f7f8fb}main{max-width:1060px;margin:0 auto;padding:20px 16px 60px}
h1{margin:.2em 0}h2{margin-top:2em;border-bottom:1px solid var(--line);padding-bottom:4px}canvas,video{width:100%;border:1px solid var(--line);border-radius:8px;background:#fff}
.tag{display:inline-block;font-size:12px;padding:1px 8px;border-radius:99px;margin-right:6px;color:#fff}.rec{background:#b45309}.live{background:#15803d}
.b{background:#fef3c7;border:1px solid #f59e0b;padding:10px 12px;border-radius:8px}table{border-collapse:collapse;width:100%;font-size:13px;display:block;overflow-x:auto}th,td{border-bottom:1px solid var(--line);padding:4px 8px;text-align:left}
.gal{display:grid;grid-template-columns:repeat(auto-fill,minmax(300px,1fr));gap:12px}figure{margin:0}figure img{width:100%;border:1px solid var(--line);border-radius:8px}figcaption{font-size:12px;color:var(--mute)}
button,select{font:inherit;padding:4px 10px}svg{max-width:100%}</style>
<main><h1>FleetForge</h1>
<p>A deterministic C++20 warehouse-robot fleet simulator (multi-agent path planning, scheduling, deadlock recovery, control + EKF localization) with a FastAPI/WebSocket service, a React + TypeScript Canvas operations UI, a ROS 2 Humble bridge and OpenCV ArUco perception. Built as a portfolio project <b>with AI assistance (Claude Code)</b>. Everything is simulation with synthetic data: no physical robots, no Gazebo physics, no production use.</p>
<p class=b><span class="tag rec">RECORDED</span> Everything on this page is <b>pre-recorded</b>: frames captured from the real C++ engine, screenshots and a video of the real app running locally, and benchmark tables copied from raw result files. There is <b>no live backend here</b>. To run it live: <code>./ff setup &amp;&amp; ./ff start</code> (see the repository README).</p>

<h2>Recorded simulation replay</h2>
<p><span class="tag rec">RECORDED</span> Seeded scenarios from the engine, 400 ticks each. Blue/green squares are pickup/dropoff cells; red robots are broken down.</p>
<select id=s aria-label=Scenario></select> <button id=p>Pause</button> <input id=t type=range min=0 value=0 aria-label=Tick style="width:40%"> <span id=i></span><p id=e></p>
<canvas id=c width=1000 height=600></canvas>

<h2>Demo video</h2>
<p><span class="tag rec">RECORDED</span> A 40-second screen recording of the real application (local backend + C++ engine): running a scenario, selecting a robot with the keyboard, injecting and repairing a robot failure, comparing schedulers in the Algorithm lab, viewing localization and health. WebM, no audio.</p>
<video controls preload=metadata src="../demo/fleetforge-demo.webm"></video>

<h2>Screenshots (real app)</h2><div class=gal>__GALLERY__</div>

<h2>Architecture</h2>
<svg viewBox="0 0 760 170" role=img aria-label="Architecture: React UI to FastAPI to C++ engine; ROS 2 bridge uses the same engine">
<style>rect{fill:#fff;stroke:#9aa5b5}text{font:13px system-ui;fill:#17202b}.s{fill:#5b6676;font-size:11px}</style>
<rect x=10 y=20 width=150 height=60 rx=8 /><text x=30 y=48>React + TS UI</text><text class=s x=30 y=66>Canvas, 7 views</text>
<rect x=220 y=20 width=170 height=60 rx=8 /><text x=240 y=48>FastAPI + WebSocket</text><text class=s x=240 y=66>Prometheus /metrics</text>
<rect x=450 y=20 width=300 height=130 rx=8 /><text x=470 y=44>C++20 engine (ff_server)</text><text class=s x=470 y=66>grid sim: A*, space-time A*, prioritized, CBS</text><text class=s x=470 y=84>schedulers, deadlock recovery</text><text class=s x=470 y=102>MotionLayer: PID/Kanayama + EKF</text><text class=s x=470 y=120>ArUco perception (Docker/OpenCV)</text>
<rect x=10 y=100 width=380 height=50 rx=8 /><text x=30 y=130>ROS 2 Humble bridge (Docker): TF, odom, scan, services, action</text>
<path d="M160 50H220M390 50H450M390 125H450" stroke="#2563eb" fill=none marker-end="none" stroke-width=2 /></svg>

<h2>Benchmarks (raw files in results/)</h2>
<p><span class="tag rec">RECORDED</span> Intel i7-9750H laptop, synthetic workloads, 3 seeds, medians. Equivalent-implementation optimizations, algorithmic changes and policy changes are separated in the repository's BENCHMARKS.md; the table below is the audit table.</p>
<table><tr><th>configuration</th><th>wall ms @25</th><th>completed @25</th><th>wall ms @50</th><th>completed @50</th><th>collisions</th></tr>__BENCH__</table>

<h2>Scenario matrix</h2>
<p><span class="tag rec">RECORDED</span> Headless engine runs, mean of seeds 1-3. Collision-free only on these scenarios; two scenarios are deliberate limitation cases.</p>
<table><tr>__MHEAD__</tr>__MROWS__</table>

<h2>Verification summary</h2>
<ul><li>C++: 54 GoogleTest tests; ASan, UBSan and TSan clean; engine line coverage 98.5%, branch 72.6% (perception/apps excluded).</li><li>ROS 2 Humble in Docker: 18/18 integration checks. RViz2 started headless under Xvfb; Gazebo and Nav2 not integrated.</li><li>Python: 16 pytest tests; frontend: 12 vitest tests, 8 Playwright tests.</li></ul>
<h2>Limits</h2><p>Synthetic sensors with a perfect known map (EKF results are optimistic); heuristic deadlock detector that cannot route around a sealed aisle; CBS far slower than prioritized planning in-sim; single shared simulation session in the web service; GitHub Actions passed once remotely after one flake fix (one run, not a reliability record). See KNOWN_LIMITATIONS.md.</p>
</main>
<script>
fetch('data.json').then(r=>r.json()).then(D=>{const s=document.getElementById('s'),c=document.getElementById('c'),x=c.getContext('2d'),t=document.getElementById('t'),p=document.getElementById('p'),inf=document.getElementById('i');
let cur=D[0],f=0,run=true;D.forEach((d,i)=>s.add(new Option(d.title,i)));
function load(i){cur=D[i];f=0;t.max=cur.frames.length-1;document.getElementById('e').textContent='Expected: '+cur.expect}
function draw(){const k=Math.floor(Math.min(c.width/cur.w,c.height/cur.h));x.clearRect(0,0,c.width,c.height);x.fillStyle='#f4f6f9';x.fillRect(0,0,k*cur.w,k*cur.h);
x.fillStyle='#9aa5b5';cur.blocked.forEach(([a,b])=>x.fillRect(a*k,b*k,k-1,k-1));x.fillStyle='rgba(59,130,246,.5)';cur.pickups.forEach(([a,b])=>x.fillRect(a*k+2,b*k+2,k-3,k-3));x.fillStyle='rgba(34,197,94,.5)';cur.dropoffs.forEach(([a,b])=>x.fillRect(a*k+2,b*k+2,k-3,k-3));
const fr=cur.frames[f];fr.r.forEach(([a,b,m])=>{x.fillStyle={o:'#22c55e',d:'#ef4444',p:'#3b82f6',k:'#a78bfa',c:'#eab308'}[m]||'#8b95a7';x.beginPath();x.arc((a+.5)*k,(b+.5)*k,k*.36,0,7);x.fill()});
inf.textContent='tick '+fr.t+' | completed '+fr.c+' | collisions '+fr.col;t.value=f}
s.onchange=()=>load(s.value);t.oninput=()=>{f=+t.value;draw()};p.onclick=()=>{run=!run;p.textContent=run?'Pause':'Play'};
setInterval(()=>{if(run){f=(f+1)%cur.frames.length;draw()}},80);load(0);draw()});
</script></html>"""
page = page.replace("__GALLERY__", gallery).replace("__BENCH__", bench).replace("__MHEAD__", mhead).replace("__MROWS__", mrows)
(OUT / "index.html").write_text(page)
(ROOT / "docs" / "index.html").write_text('<!doctype html><meta http-equiv=refresh content="0;url=showcase/"><a href="showcase/">FleetForge showcase</a>')
print("wrote", OUT)
