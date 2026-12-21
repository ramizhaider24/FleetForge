import { useEffect, useMemo, useRef, useState } from "react";
import { get, post } from "./api";
import { accumulateHeat, draw, fitView, MODE_COLOR, pickCell, pickRobot, type Layers } from "./render";
import { useLive, useScenarios, type Live } from "./store";
import { BarChart, MdTables, parseMdTable } from "./charts";
import type { Robot, Snapshot, Static } from "./types";

const VIEWS = ["Live simulator", "Scenario editor", "Fleet ops", "Algorithm lab", "Localization & perception", "Failure simulation", "Benchmarks & health"] as const;
type ViewName = (typeof VIEWS)[number];

export function Sparkline({ values, label }: { values: number[]; label: string }) {
  const max = Math.max(1, ...values), pts = values.map((v, i) => `${(i / Math.max(1, values.length - 1)) * 100},${28 - (v / max) * 26}`).join(" ");
  return <svg role="img" aria-label={`${label} history`} viewBox="0 0 100 30" width="100%" height="30" preserveAspectRatio="none"><polyline points={pts} fill="none" stroke="var(--acc)" strokeWidth="1.5" vectorEffect="non-scaling-stroke" /></svg>;
}

export function FleetCanvas({ live, sel, onSel, onCell, layers, dark }: { live: Live; sel: number | null; onSel: (id: number | null) => void; onCell?: (c: [number, number]) => void; layers: Layers; dark: boolean }) {
  const ref = useRef<HTMLCanvasElement>(null), heat = useRef<Float32Array>(new Float32Array(0));
  const { st, snap } = live;
  useEffect(() => { if (st) heat.current = new Float32Array(st.width * st.height); }, [st]);
  useEffect(() => { if (st && snap) accumulateHeat(heat.current, st, snap); }, [snap, st]);
  useEffect(() => {
    const cv = ref.current; if (!cv || !st) return;
    const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
    if (cv.width !== w * dpr) { cv.width = w * dpr; cv.height = h * dpr; }
    const ctx = cv.getContext("2d"); if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw(ctx, st, snap, fitView(st, w, h), sel, layers, dark, heat.current);
  }, [st, snap, sel, layers, dark]);
  const click = (e: React.MouseEvent) => {
    if (!st) return; const cv = ref.current!, rc = cv.getBoundingClientRect(), v = fitView(st, cv.clientWidth, cv.clientHeight), px = e.clientX - rc.left, py = e.clientY - rc.top;
    const r = snap ? pickRobot(snap, v, px, py) : null; if (r) { onSel(r.id); return; }
    const c = pickCell(v, st, px, py); if (c && onCell) onCell(c); else onSel(null);
  };
  const key = (e: React.KeyboardEvent) => {
    if (!snap) return; const n = snap.robots.length;
    if (e.key === "ArrowRight" || e.key === "ArrowDown") onSel(((sel ?? -1) + 1) % n);
    else if (e.key === "ArrowLeft" || e.key === "ArrowUp") onSel(((sel ?? 0) - 1 + n) % n);
    else if (e.key === "Escape") onSel(null);
  };
  return <div className="canvaswrap"><canvas ref={ref} tabIndex={0} data-testid="fleet-canvas" aria-label={`Warehouse map with ${snap?.robots.length ?? 0} robots. Arrow keys cycle through robots.`} onClick={click} onKeyDown={key} /></div>;
}

function Controls({ live, scenarios }: { live: Live; scenarios: ReturnType<typeof useScenarios> }) {
  const { send, running, speed, meta } = live;
  return <div className="row" role="toolbar" aria-label="Simulation controls">
    <select aria-label="Scenario" value={meta?.name ?? ""} onChange={(e) => send({ cmd: "load", name: e.target.value })}>
      {meta?.name === "custom" && <option value="custom">custom</option>}
      {scenarios.map((s) => <option key={s.name} value={s.name}>{s.limitation ? "⚠ " : ""}{s.title}</option>)}
    </select>
    <button onClick={() => send({ cmd: running ? "pause" : "start" })} aria-pressed={running}>{running ? "Pause" : "Run"}</button>
    <button onClick={() => send({ cmd: "step", n: 1 })} disabled={running}>Step</button>
    <button onClick={() => send({ cmd: "step", n: 50 })} disabled={running}>+50</button>
    <button onClick={() => send({ cmd: "reset" })}>Reset</button>
    <label>Speed <input type="range" min={1} max={200} value={speed} aria-label="Ticks per second" onChange={(e) => send({ cmd: "speed", ticks_per_second: +e.target.value })} /> {Math.round(speed)} t/s</label>
  </div>;
}

function RobotTable({ snap, sel, onSel }: { snap: Snapshot | null; sel: number | null; onSel: (n: number) => void }) {
  if (!snap) return null;
  return <table aria-label="Robots"><thead><tr><th>#</th><th>Mode</th><th>Batt</th><th>Done</th></tr></thead><tbody>
    {snap.robots.slice(0, 200).map((r) => <tr key={r.id} onClick={() => onSel(r.id)} style={{ cursor: "pointer", background: sel === r.id ? "var(--line)" : undefined }}>
      <td>{r.id}</td><td><span className="pill" style={{ background: MODE_COLOR[r.mode] }}>{r.mode}</span></td><td>{r.battery.toFixed(0)}%</td><td>{r.ordersDone}</td></tr>)}
  </tbody></table>;
}

function MetricsPanel({ snap }: { snap: Snapshot | null }) {
  if (!snap) return <p className="note">No data yet — press Step or Run.</p>;
  const m = snap.metrics, rows: [string, string | number][] = [["Tick", snap.tick], ["Completed", `${m.completed} / ${m.released}`], ["Pending", m.pending], ["Collisions", m.collisions], ["Replans", m.replans], ["Plan failures", m.plan_failures],
    ["Stuck / deadlocks / recoveries", `${m.stuck_events} / ${m.deadlocks} / ${m.recoveries}`], ["Deadline violations", m.deadline_violations], ["Distance (cells)", m.total_distance], ["Planning ms", m.planning_ms]];
  return <div className="kv" role="group" aria-label="Metrics">{rows.map(([k, v]) => [<span key={k}>{k}</span>, <span key={k + "v"} data-testid={`m-${k}`}>{v}</span>])}</div>;
}

function Detail({ r }: { r?: Robot }) {
  if (!r) return <p className="note">Select a robot (click it, or focus the map and use arrow keys).</p>;
  const err = Math.hypot(r.ex - r.x, r.ey - r.y);
  return <div className="kv"><span>Robot</span><span>#{r.id}</span><span>Mode</span><span>{r.mode}</span><span>Cell</span><span>{r.cell.join(",")}</span><span>Goal</span><span>{r.goal ? r.goal.join(",") : "—"}</span><span>Order</span><span>{r.order}</span>
    <span>Distance</span><span>{r.distance}</span><span>Still ticks</span><span>{r.stillTicks}</span><span>Localization error</span><span>{(err * 100).toFixed(1)} cm</span></div>;
}

function EventLog({ live }: { live: Live }) {
  return <div className="events" role="log" aria-label="Event log">{live.events.slice(-60).reverse().map((e, i) => <div key={i}>t{e.tick} {e.type}{e.robot >= 0 ? ` r${e.robot}` : ""}{e.order >= 0 ? ` #${e.order}` : ""} {e.msg}</div>)}</div>;
}

function LiveView({ live, scenarios, dark }: { live: Live; scenarios: ReturnType<typeof useScenarios>; dark: boolean }) {
  const [sel, setSel] = useState<number | null>(null);
  const [layers, setLayers] = useState<Layers>({ plans: true, trails: true, estimates: false, heat: false });
  useEffect(() => { live.send({ cmd: "watch", robots: sel === null ? [] : [sel] }); }, [sel]);
  const watched = live.snap?.robots.find((r) => r.id === sel);
  return <>
    <section className="card"><h2>{live.meta?.title ?? "Simulation"}</h2>
      <Controls live={live} scenarios={scenarios} />
      <div className="row" role="group" aria-label="Layers">{(["plans", "trails", "estimates", "heat"] as const).map((k) => <label key={k}><input type="checkbox" checked={layers[k]} onChange={() => setLayers({ ...layers, [k]: !layers[k] })} />{k === "estimates" ? "EKF estimate" : k === "heat" ? "traffic heatmap" : k}</label>)}</div>
      <FleetCanvas live={live} sel={sel} onSel={setSel} layers={layers} dark={dark} />
      {live.meta?.expect && <p className="note">Expected: {live.meta.expect}</p>}
      {live.meta?.limitation && <p className="warn">This scenario deliberately exposes a known limitation.</p>}
    </section>
    <aside style={{ display: "grid", gap: 12, alignContent: "start" }}>
      <section className="card"><h2>Metrics</h2><MetricsPanel snap={live.snap} /><Sparkline label="completed orders" values={live.history.map((h) => h.completed)} /><Sparkline label="pending orders" values={live.history.map((h) => h.pending)} /></section>
      <section className="card"><h2>Selected robot</h2><Detail r={watched} /></section>
      <section className="card"><h2>Events</h2><EventLog live={live} /></section>
    </aside></>;
}

function EditorView({ live, dark }: { live: Live; dark: boolean }) {
  const [cfg, setCfg] = useState({ robots: 6, width: 40, height: 24, seed: 1, order_rate: 0.08, planner: "prioritized", scheduler: "nearest", noise_level: "low", controller: "kanayama" });
  const [obst, setObst] = useState<[number, number][]>([]);
  const [msg, setMsg] = useState("");
  const toggle = (c: [number, number]) => setObst((o) => o.some((x) => x[0] === c[0] && x[1] === c[1]) ? o.filter((x) => x[0] !== c[0] || x[1] !== c[1]) : [...o, c]);
  const apply = async () => { try { await post("/api/configure", { config: cfg, obstacles: obst, name: "custom" }); setMsg("Applied. Switch to Live simulator to run it."); } catch (e: any) { setMsg(String(e.message)); } };
  const preview: Static | null = live.st ? { ...live.st, blocked: [...live.st.blocked, ...obst] } : null;
  const num = (k: keyof typeof cfg, step = 1) => <label>{k}<input type="number" step={step} value={cfg[k] as number} onChange={(e) => setCfg({ ...cfg, [k]: +e.target.value })} style={{ width: 80 }} /></label>;
  return <>
    <section className="card"><h2>Scenario editor</h2>
      <div className="row">{num("robots")}{num("width")}{num("height")}{num("seed")}{num("order_rate", 0.01)}
        <label>planner<select value={cfg.planner} onChange={(e) => setCfg({ ...cfg, planner: e.target.value })}><option>prioritized</option><option>cbs</option></select></label>
        <label>scheduler<select value={cfg.scheduler} onChange={(e) => setCfg({ ...cfg, scheduler: e.target.value })}><option>nearest</option><option>priority</option><option>deadline</option><option>hungarian</option></select></label>
        <label>controller<select value={cfg.controller} onChange={(e) => setCfg({ ...cfg, controller: e.target.value })}><option value="kanayama">Kanayama</option><option value="pid">PID</option></select></label>
        <label>noise<select value={cfg.noise_level} onChange={(e) => setCfg({ ...cfg, noise_level: e.target.value })}><option>low</option><option>medium</option><option>high</option></select></label></div>
      <p className="note">Click map cells to toggle extra obstacles (shown over the currently loaded layout). {obst.length} added.</p>
      <FleetCanvas live={{ ...live, st: preview, snap: null }} sel={null} onSel={() => {}} onCell={toggle} layers={{ plans: false, trails: false, estimates: false, heat: false }} dark={dark} />
      <div className="row"><button onClick={apply}>Apply configuration</button><button onClick={() => setObst([])}>Clear obstacles</button><span role="status">{msg}</span></div>
    </section><aside className="card"><h2>Notes</h2><p className="note">Values are validated and clamped by the C++ engine (grid 8–512, robots ≤ width). Obstacles on pickup/dropoff/dock cells are rejected by orders but not by the editor.</p></aside></>;
}

function OpsView({ live, dark }: { live: Live; dark: boolean }) {
  const [p, setP] = useState("0,4"), [d, setD] = useState("39,4"), [pr, setPr] = useState(1), [msg, setMsg] = useState("");
  const cell = (s: string) => s.split(",").map((x) => parseInt(x, 10));
  const submit = async () => { try { const r = await post("/api/orders", { pickup: cell(p), dropoff: cell(d), priority: pr }); setMsg(`Order #${r.order_id} queued`); } catch (e: any) { setMsg(`Rejected: ${e.message}`); } };
  const cancel = async (id: number) => { try { await fetch(`/api/orders/${id}`, { method: "DELETE" }); } catch {} };
  return <>
    <section className="card"><h2>Fleet operations</h2><div className="row"><label>Pickup <input value={p} onChange={(e) => setP(e.target.value)} aria-label="Pickup cell" style={{ width: 70 }} /></label><label>Dropoff <input value={d} onChange={(e) => setD(e.target.value)} aria-label="Dropoff cell" style={{ width: 70 }} /></label>
      <label>Priority <select value={pr} onChange={(e) => setPr(+e.target.value)} aria-label="Priority"><option value={0}>low</option><option value={1}>normal</option><option value={2}>high</option></select></label>
      <button onClick={submit}>Submit order</button><span role="status">{msg}</span></div>
      <h2>Pending orders ({live.snap?.metrics.pending ?? 0})</h2>
      <table aria-label="Pending orders"><thead><tr><th>#</th><th>Pickup</th><th>Dropoff</th><th>Prio</th><th>Deadline</th><th /></tr></thead><tbody>{live.snap?.pending.map((o) => <tr key={o.id}><td>{o.id}</td><td>{o.pickup.join(",")}</td><td>{o.dropoff.join(",")}</td><td>{o.priority}</td><td>{o.deadline}</td><td><button onClick={() => cancel(o.id)}>Cancel</button></td></tr>)}</tbody></table>
      <h2>Robots</h2><RobotTable snap={live.snap} sel={null} onSel={() => {}} /></section>
    <aside className="card"><h2>Map</h2><FleetCanvas live={live} sel={null} onSel={() => {}} layers={{ plans: false, trails: false, estimates: false, heat: false }} dark={dark} /><MetricsPanel snap={live.snap} /></aside></>;
}

function LabView() {
  const [scn, setScn] = useState("intersection_conflicts"), [out, setOut] = useState<any>(null), [busy, setBusy] = useState(false), [err, setErr] = useState("");
  const scenarios = useScenarios();
  const run = async (variants: any[]) => { setBusy(true); setErr(""); try { setOut(await post("/api/lab/run", { scenario: scn, variants, seeds: [1, 2, 3], ticks: 400 })); } catch (e: any) { setErr(e.message); } setBusy(false); };
  const sched = ["nearest", "priority", "deadline", "hungarian"].map((s) => ({ label: s, config: { scheduler: s } }));
  const planners = [{ label: "prioritized", config: { planner: "prioritized", incremental_replan: false } }, { label: "prioritized+incremental", config: { planner: "prioritized", incremental_replan: true } }, { label: "cbs", config: { planner: "cbs", incremental_replan: false } }];
  return <section className="card full"><h2>Algorithm lab — runs the real engine headless</h2>
    <div className="row"><label>Scenario<select value={scn} onChange={(e) => setScn(e.target.value)}>{scenarios.map((s) => <option key={s.name} value={s.name}>{s.title}</option>)}</select></label>
      <button disabled={busy} onClick={() => run(sched)}>Compare schedulers</button><button disabled={busy} onClick={() => run(planners)}>Compare planners</button>{busy && <span role="status">running…</span>}</div>
    <p className="note">3 seeds × 400 ticks per variant; averages shown. CBS on large fleets can be very slow (documented limitation).</p>
    {err && <p className="warn" role="alert">{err}</p>}
    {out && <table aria-label="Lab results"><thead><tr><th>Variant</th><th>Completed</th><th>Distance</th><th>Nodes expanded</th><th>Planning ms</th><th>Replans</th><th>Deadline viol.</th><th>Collisions</th></tr></thead><tbody>
      {out.aggregate.map((a: any) => <tr key={a.label}><td>{a.label}</td><td>{a.completed}</td><td>{a.total_distance}</td><td>{a.nodes_expanded}</td><td>{a.planning_ms}</td><td>{a.replans}</td><td>{a.deadline_violations}</td><td>{a.collisions}</td></tr>)}</tbody></table>}
    {out && <div className="charts">
      <BarChart title="Orders completed (higher is better)" bars={out.aggregate.map((a: any) => ({ label: a.label, value: a.completed }))} />
      <BarChart title="Deadline violations (lower is better)" bars={out.aggregate.map((a: any) => ({ label: a.label, value: a.deadline_violations }))} />
      <BarChart title="Planning time, ms (lower is better)" bars={out.aggregate.map((a: any) => ({ label: a.label, value: a.planning_ms }))} />
      <BarChart title="Nodes expanded" bars={out.aggregate.map((a: any) => ({ label: a.label, value: a.nodes_expanded }))} fmt={(v) => v.toFixed(0)} />
    </div>}
  </section>;
}

function LocView({ live }: { live: Live }) {
  const [perc, setPerc] = useState("");
  useEffect(() => { fetch("/api/results/perception_eval.md").then((r) => r.ok ? r.text() : "Perception results not recorded.").then(setPerc); }, []);
  const rows = live.snap?.robots.slice(0, 12) ?? [], m = live.snap?.metrics ?? {};
  const pt = parseMdTable(perc, "condition"), pp = pt ? pt.filter((r) => r[0].startsWith("distance")).map((r) => ({ label: r[0].replace("distance ", ""), value: parseFloat(r[4]) })) : null;
  return <><section className="card"><h2>Localization (live)</h2>
    {!live.st?.sensors ? <p className="warn">Sensors are off for this scenario (fleet &gt; 25 robots). Load “Localization noise”.</p> : null}
    <div className="kv"><span>Mean tracking error</span><span>{m.track_err_mean?.toFixed(3)} m</span><span>Mean EKF error</span><span>{m.loc_err_mean?.toFixed(3)} m</span><span>Raw odometry error</span><span>{m.raw_odo_err_mean?.toFixed(3)} m</span><span>Min robot separation</span><span>{m.min_separation} m</span></div>
    <table aria-label="Per-robot localization"><thead><tr><th>#</th><th>EKF err (cm)</th><th>Truth</th><th>Estimate</th></tr></thead><tbody>{rows.map((r) => <tr key={r.id}><td>{r.id}</td><td>{(Math.hypot(r.ex - r.x, r.ey - r.y) * 100).toFixed(1)}</td><td>{r.x.toFixed(2)},{r.y.toFixed(2)}</td><td>{r.ex.toFixed(2)},{r.ey.toFixed(2)}</td></tr>)}</tbody></table>
    {live.st?.sensors && m.raw_odo_err_mean !== undefined && <BarChart title="Mean position error, metres (lower is better)" bars={[{ label: "raw odometry", value: m.raw_odo_err_mean, color: "var(--bad)" }, { label: "EKF estimate", value: m.loc_err_mean, color: "var(--ok)" }, { label: "tracking vs plan", value: m.track_err_mean }]} fmt={(v) => v.toFixed(3)} />}
    <p className="note">Synthetic sensors with a perfect known map — optimistic (see docs/LOCALIZATION.md).</p></section>
    <section className="card full"><h2>ArUco perception (recorded evaluation, synthetic frames — not live)</h2>{pp && <BarChart title="Median position error vs distance, cm" bars={pp} fmt={(v) => v.toFixed(1)} />}<div className="mdbox"><MdTables text={perc.split("## Preprocessing: CLAHE")[0]} /></div></section></>;
}

function FailureView({ live, scenarios, dark }: { live: Live; scenarios: ReturnType<typeof useScenarios>; dark: boolean }) {
  const [cell, setCell] = useState<[number, number] | null>(null), [sel, setSel] = useState<number | null>(null), [msg, setMsg] = useState("");
  const act = async (fn: () => Promise<any>, ok: string) => { try { await fn(); setMsg(ok); } catch (e: any) { setMsg(`Failed: ${e.message}`); } };
  return <><section className="card"><h2>Failure simulation</h2><Controls live={live} scenarios={scenarios} />
    <div className="row"><span>Robot {sel ?? "—"}:</span>
      <button className="danger" disabled={sel === null} onClick={() => act(() => post("/api/faults", { robot: sel, fail: true }), `Robot ${sel} failed`)}>Break down</button>
      <button disabled={sel === null} onClick={() => act(() => post("/api/faults", { robot: sel, fail: false }), `Robot ${sel} repaired`)}>Repair</button>
      <span>Cell {cell ? cell.join(",") : "—"}:</span>
      <button disabled={!cell} onClick={() => act(() => post("/api/obstacles", { cell, blocked: true }), "Obstacle placed")}>Block</button>
      <button disabled={!cell} onClick={() => act(() => post("/api/obstacles", { cell, blocked: false }), "Obstacle removed")}>Unblock</button><span role="status">{msg}</span></div>
    <FleetCanvas live={live} sel={sel} onSel={setSel} onCell={setCell} layers={{ plans: true, trails: false, estimates: false, heat: false }} dark={dark} />
    <p className="note">Click a robot to select it, an empty cell to target an obstacle.</p></section>
    <aside style={{ display: "grid", gap: 12, alignContent: "start" }}><section className="card"><h2>Recovery metrics</h2><MetricsPanel snap={live.snap} /></section><section className="card"><h2>Events</h2><EventLog live={live} /></section></aside></>;
}

function shortCfg(c: string) {
  if (c.startsWith("baseline")) return "baseline (orig.)";
  if (c.startsWith("…")) return "↳ repeat run";
  const ex = c.includes("exclusive ON") ? "excl. ON" : "excl. OFF", inc = c.includes("incremental") ? "incremental" : "default";
  return `${ex} · ${inc}`;
}
function Stat({ label, value }: { label: string; value: string }) { return <div className="stat"><div className="statv">{value}</div><div className="statl">{label}</div></div>; }

function BenchView({ live }: { live: Live }) {
  const [health, setHealth] = useState<any>(null), [metrics, setMetrics] = useState(""), [audit, setAudit] = useState("");
  useEffect(() => { const f = () => { get("/api/health").then(setHealth).catch(() => setHealth({ status: "unreachable" })); fetch("/metrics").then((r) => r.text()).then(setMetrics).catch(() => {}); }; f(); const t = setInterval(f, 3000); return () => clearInterval(t); }, []);
  useEffect(() => { fetch("/api/results/benchmark_audit.md").then((r) => r.ok ? r.text() : "").then(setAudit); }, []);
  const mv = (k: string) => { const m = metrics.match(new RegExp(`^${k} ([-0-9.e+]+)$`, "m")); return m ? parseFloat(m[1]) : NaN; };
  const ms = (v: number) => (isFinite(v) ? `${(v * 1000).toFixed(1)} ms` : "—");
  const rows = parseMdTable(audit, "configuration"), at50 = rows ? rows.map((r) => ({ label: shortCfg(r[0]), value: parseFloat(r[3]) })) : null;
  return <><section className="card"><h2>Live service health</h2>
    <div className="stats"><Stat label="API" value={health?.status ?? "…"} /><Stat label="C++ engine" value={health?.engine_alive ? "alive" : "down"} /><Stat label="WebSocket" value={live.connected ? "connected" : "down"} /><Stat label="Uptime" value={`${Math.round(health?.uptime_s ?? 0)} s`} />
      <Stat label="Engine step p95" value={ms(mv("fleetforge_step_latency_seconds_p95"))} /><Stat label="Engine RSS" value={isFinite(mv("fleetforge_engine_rss_megabytes")) ? `${mv("fleetforge_engine_rss_megabytes").toFixed(1)} MB` : "—"} /><Stat label="Tick" value={String(mv("fleetforge_tick") || 0)} /><Stat label="Collisions" value={String(mv("fleetforge_collisions_total") || 0)} /></div>
    <span data-testid="health" hidden>{health?.status}</span>
    <details><summary>Raw Prometheus /metrics</summary><pre style={{ fontSize: 11, maxHeight: 300, overflow: "auto" }}>{metrics}</pre></details></section>
    <section className="card full"><h2>Recorded benchmark audit (not live)</h2>{at50 && <BarChart title="Wall ms at 50 robots, 1000 ticks (lower is better)" bars={at50} fmt={(v) => v.toFixed(0)} />}<div className="mdbox">{audit ? <MdTables text={audit} /> : "not recorded"}</div></section></>;
}

export function App() {
  const live = useLive(), scenarios = useScenarios();
  const [view, setView] = useState<ViewName>("Live simulator");
  const [dark, setDark] = useState(() => matchMedia("(prefers-color-scheme: dark)").matches);
  useEffect(() => { document.documentElement.dataset.theme = dark ? "dark" : "light"; }, [dark]);
  return <>
    <header><h1>FleetForge</h1>
      <nav role="tablist" aria-label="Views">{VIEWS.map((v) => <button key={v} role="tab" aria-selected={view === v} onClick={() => setView(v)}>{v}</button>)}</nav>
      <span style={{ marginLeft: "auto", color: live.connected ? "var(--ok)" : "var(--bad)" }} data-testid="conn">{live.connected ? "● connected" : "○ reconnecting…"}</span>
      <button onClick={() => setDark(!dark)} aria-pressed={dark}>Dark</button></header>
    {!live.connected && <div className="banner" role="alert">Backend not reachable — the simulator runs in the C++ engine behind the API. Retrying…</div>}
    <main>
      {view === "Live simulator" && <LiveView live={live} scenarios={scenarios} dark={dark} />}
      {view === "Scenario editor" && <EditorView live={live} dark={dark} />}
      {view === "Fleet ops" && <OpsView live={live} dark={dark} />}
      {view === "Algorithm lab" && <LabView />}
      {view === "Localization & perception" && <LocView live={live} />}
      {view === "Failure simulation" && <FailureView live={live} scenarios={scenarios} dark={dark} />}
      {view === "Benchmarks & health" && <BenchView live={live} />}
    </main></>;
}
