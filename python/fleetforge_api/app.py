"""FleetForge API: FastAPI + WebSockets in front of the authoritative C++ engine process."""
import asyncio
import json
import logging
import os
import sys
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import PlainTextResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from .engine import Engine, EngineError, server_path
from .scenarios import ROOT, custom_scenario, list_scenarios, load_scenario

log = logging.getLogger("fleetforge")


class JsonFormatter(logging.Formatter):  # structured logs
    def format(self, r):
        return json.dumps({"ts": round(r.created, 3), "level": r.levelname, "logger": r.name, "msg": r.getMessage()})


def setup_logging():
    h = logging.StreamHandler(sys.stderr)
    h.setFormatter(JsonFormatter())
    logging.getLogger("fleetforge").handlers[:] = [h]
    logging.getLogger("fleetforge").setLevel(logging.INFO)


class Orchestrator:
    """Owns the engine process, the simulation loop and the websocket fan-out."""

    def __init__(self):
        self.engine = Engine()
        self.static = None          # 'configured' message for the current scenario
        self.snapshot = None
        self.running = False
        self.speed = 10.0           # ticks per wall second
        self.clients: set[WebSocket] = set()
        self.events: list = []      # rolling event log
        self.task = None
        self.step_latencies: list[float] = []
        self.scenario_meta = None
        self.started = time.time()

    async def start(self):
        await self.engine.start()
        await self.load("single_robot")
        self.task = asyncio.create_task(self.loop())

    async def stop(self):
        if self.task:
            self.task.cancel()
        await self.engine.stop()

    async def configure(self, scen: dict):
        req = {"cmd": "configure", "name": scen["name"], "config": scen["config"], "obstacles": scen.get("obstacles", []), "timeline": scen.get("timeline", [])}
        self.static = await self.engine.request(req)
        self.running = False
        self.events.clear()
        self.snapshot = await self.engine.request({"cmd": "snapshot"})
        self.scenario_meta = {k: scen.get(k) for k in ("name", "title", "description", "expect", "limitation", "ticks")}
        log.info("configured scenario=%s robots=%s", scen["name"], self.static["robots"])
        await self.broadcast({"type": "configured", "static": self.static, "meta": self.scenario_meta, "running": self.running, "speed": self.speed})
        await self.broadcast(self.snapshot)

    async def load(self, name):
        await self.configure(load_scenario(name))

    async def tick(self, n=1):
        t0 = time.perf_counter()
        snap = await self.engine.request({"cmd": "step", "n": n})
        self.step_latencies.append(time.perf_counter() - t0)
        del self.step_latencies[:-300]
        self.snapshot = snap
        self.events.extend(snap.get("events", []))
        del self.events[:-500]
        return snap

    async def loop(self):
        while True:
            try:
                if not self.engine.alive:
                    raise EngineError("engine process died")
                if self.running and self.static:
                    t0 = time.perf_counter()
                    snap = await self.tick(1)
                    await self.broadcast(snap)
                    await asyncio.sleep(max(0.0, 1.0 / self.speed - (time.perf_counter() - t0)))
                else:
                    await asyncio.sleep(0.05)
            except EngineError as e:
                log.error("engine error: %s", e)
                self.running = False
                await self.restart_engine()
            except asyncio.CancelledError:
                raise

    async def restart_engine(self):
        await self.engine.stop()
        await self.engine.start()
        self.engine.restarts += 1
        log.warning("engine restarted (%d)", self.engine.restarts)
        await self.load("single_robot")

    async def broadcast(self, msg):
        dead = []
        text = json.dumps(msg)
        for ws in list(self.clients):
            try:
                await ws.send_text(text)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    async def command(self, body: dict) -> dict:
        """Single entry point for REST and WebSocket commands."""
        cmd = body.get("cmd")
        if cmd == "start" or cmd == "resume":
            self.running = True
        elif cmd == "pause":
            self.running = False
        elif cmd == "reset":
            self.running = False
            await self.configure(self._current_scenario())
        elif cmd == "step":
            snap = await self.tick(int(body.get("n", 1)))
            await self.broadcast(snap)
        elif cmd == "speed":
            self.speed = max(0.5, min(float(body.get("ticks_per_second", 10)), 500.0))
        elif cmd == "load":
            await self.load(body["name"])
        elif cmd == "configure":
            self._custom = custom_scenario(body["config"], body.get("obstacles"), body.get("timeline"), body.get("name", "custom"))
            await self.configure(self._custom)
        elif cmd in ("submit_order", "cancel_order", "fail_robot", "repair_robot", "set_obstacle", "watch"):
            r = await self.engine.request(body)
            if cmd != "watch":
                self.snapshot = await self.engine.request({"cmd": "snapshot"})
                self.events.extend(self.snapshot.get("events", []))
                await self.broadcast(self.snapshot)
            return r
        else:
            raise HTTPException(400, f"unknown command {cmd}")
        return {"type": "ack", "ok": True, "running": self.running, "speed": self.speed}

    def _current_scenario(self):
        if self.scenario_meta and self.scenario_meta["name"] != "custom":
            return load_scenario(self.scenario_meta["name"])
        return self._custom

    def prometheus(self) -> str:
        m = (self.snapshot or {}).get("metrics", {})
        lat = sorted(self.step_latencies)
        p95 = lat[int(0.95 * (len(lat) - 1))] if lat else 0.0
        mean = sum(lat) / len(lat) if lat else 0.0
        lines = []

        def g(name, val, help_, typ="gauge"):
            lines.extend([f"# HELP {name} {help_}", f"# TYPE {name} {typ}", f"{name} {val}"])
        g("fleetforge_engine_up", int(self.engine.alive), "1 if the C++ engine process is alive")
        g("fleetforge_engine_restarts_total", self.engine.restarts, "Engine process restarts", "counter")
        g("fleetforge_simulation_running", int(self.running), "1 while the simulation loop is running")
        g("fleetforge_websocket_clients", len(self.clients), "Connected websocket clients")
        g("fleetforge_tick", (self.snapshot or {}).get("tick", 0), "Current simulation tick")
        g("fleetforge_orders_completed_total", m.get("completed", 0), "Completed orders", "counter")
        g("fleetforge_orders_pending", m.get("pending", 0), "Orders waiting for a robot")
        g("fleetforge_collisions_total", m.get("collisions", 0), "Detected collisions", "counter")
        g("fleetforge_replans_total", m.get("replans", 0), "Planning invocations", "counter")
        g("fleetforge_planning_milliseconds_total", m.get("planning_ms", 0), "Cumulative planning time", "counter")
        g("fleetforge_step_latency_seconds_mean", round(mean, 6), "Mean engine step round-trip over the last 300 steps")
        g("fleetforge_step_latency_seconds_p95", round(p95, 6), "p95 engine step round-trip over the last 300 steps")
        g("fleetforge_engine_rss_megabytes", m.get("rss_mb", 0), "Engine peak resident set size")
        g("fleetforge_engine_cpu_milliseconds_total", m.get("cpu_ms", 0), "Engine CPU time", "counter")
        g("fleetforge_uptime_seconds", round(time.time() - self.started, 1), "API uptime")
        return "\n".join(lines) + "\n"


orch = Orchestrator()


@asynccontextmanager
async def lifespan(app):
    setup_logging()
    await orch.start()
    yield
    await orch.stop()


app = FastAPI(title="FleetForge API", version="0.1.0", lifespan=lifespan)


class Control(BaseModel):
    cmd: str
    n: int = 1
    ticks_per_second: float = 10.0
    name: str | None = None


class OrderReq(BaseModel):
    pickup: tuple[int, int]
    dropoff: tuple[int, int]
    priority: int = Field(0, ge=0, le=2)


class FaultReq(BaseModel):
    robot: int
    fail: bool = True


class ObstacleReq(BaseModel):
    cell: tuple[int, int]
    blocked: bool = True


class ConfigReq(BaseModel):
    config: dict
    obstacles: list[list[int]] = []
    timeline: list[dict] = []
    name: str = "custom"


class LabReq(BaseModel):
    scenario: str
    variants: list[dict]           # each: {"label":..., "config": {overrides}}
    seeds: list[int] = [1, 2, 3]
    ticks: int | None = None


@app.get("/api/health")
async def health():
    ok = orch.engine.alive
    return {"status": "ok" if ok else "degraded", "engine_alive": ok, "engine_binary": Path(server_path()).name, "clients": len(orch.clients),
            "tick": (orch.snapshot or {}).get("tick"), "uptime_s": round(time.time() - orch.started, 1)}


@app.get("/api/scenarios")
async def scenarios():
    return list_scenarios()


@app.get("/api/state")
async def state():
    return {"static": orch.static, "snapshot": orch.snapshot, "meta": orch.scenario_meta, "running": orch.running, "speed": orch.speed, "events": orch.events[-100:]}


@app.post("/api/control")
async def control(c: Control):
    try:
        if c.cmd == "load":
            if not c.name:
                raise HTTPException(400, "name required")
            return await orch.command({"cmd": "load", "name": c.name})
        return await orch.command(c.model_dump())
    except KeyError:
        raise HTTPException(404, "unknown scenario")
    except EngineError as e:
        raise HTTPException(500, str(e))


@app.post("/api/configure")
async def configure(c: ConfigReq):
    try:
        return await orch.command({"cmd": "configure", "config": c.config, "obstacles": c.obstacles, "timeline": c.timeline, "name": c.name})
    except EngineError as e:
        raise HTTPException(400, str(e))


@app.post("/api/orders")
async def submit_order(o: OrderReq):
    r = await orch.command({"cmd": "submit_order", "pickup": list(o.pickup), "dropoff": list(o.dropoff), "priority": o.priority})
    if not r.get("ok"):
        raise HTTPException(422, "pickup or dropoff is blocked or out of bounds")
    return r


@app.delete("/api/orders/{order_id}")
async def cancel_order(order_id: int):
    r = await orch.command({"cmd": "cancel_order", "order_id": order_id})
    if not r.get("ok"):
        raise HTTPException(404, "order not found or already finished")
    return r


@app.post("/api/faults")
async def faults(f: FaultReq):
    r = await orch.command({"cmd": "fail_robot" if f.fail else "repair_robot", "robot": f.robot})
    if not r.get("ok"):
        raise HTTPException(409, "robot unknown or already in that state")
    return r


@app.post("/api/obstacles")
async def obstacles(o: ObstacleReq):
    r = await orch.command({"cmd": "set_obstacle", "cell": list(o.cell), "blocked": o.blocked})
    if not r.get("ok"):
        raise HTTPException(409, "cell out of bounds or occupied by a robot")
    return r


@app.get("/api/events")
async def events():
    return orch.events[-200:]


@app.get("/metrics", response_class=PlainTextResponse)
async def metrics():
    return orch.prometheus()


async def _run_headless(scen, label, seed, ticks, sem):
    async with sem:
        eng = Engine()
        await eng.start()
        try:
            cfg = {**scen["config"], "seed": seed, "sensors": False, "continuous_motion": False}
            await eng.request({"cmd": "configure", "name": scen["name"], "config": cfg, "obstacles": scen.get("obstacles", []), "timeline": scen.get("timeline", [])})
            t0 = time.perf_counter()
            snap = await eng.request({"cmd": "step", "n": ticks})
            wall = time.perf_counter() - t0
            m = snap["metrics"]
            return {"label": label, "seed": seed, "ticks": ticks, "wall_ms": round(wall * 1000, 1), **m}
        finally:
            await eng.stop()


@app.post("/api/lab/run")
async def lab_run(req: LabReq):
    """Algorithm laboratory: identical seeded scenarios under different planner/scheduler settings, measured by the real engine."""
    try:
        scen = load_scenario(req.scenario)
    except KeyError:
        raise HTTPException(404, "unknown scenario")
    ticks = req.ticks or scen["ticks"] or 1000
    if len(req.variants) * len(req.seeds) > 64 or ticks > 20000:
        raise HTTPException(400, "request too large (max 64 runs, 20000 ticks)")
    sem = asyncio.Semaphore(max(1, (os.cpu_count() or 2) // 2))
    jobs = []
    for v in req.variants:
        s = {**scen, "config": {**scen["config"], **v.get("config", {})}}
        for seed in req.seeds:
            jobs.append(_run_headless(s, v.get("label", "variant"), seed, ticks, sem))
    try:
        runs = await asyncio.wait_for(asyncio.gather(*jobs), timeout=600)
    except asyncio.TimeoutError:
        raise HTTPException(504, "lab run timed out")
    summary = {}
    for r in runs:
        summary.setdefault(r["label"], []).append(r)
    agg = []
    for label, rs in summary.items():
        mean = lambda k: round(sum(x[k] for x in rs) / len(rs), 2)
        agg.append({"label": label, "runs": len(rs), "completed": mean("completed"), "released": mean("released"), "total_distance": mean("total_distance"),
                    "nodes_expanded": mean("nodes_expanded"), "planning_ms": mean("planning_ms"), "replans": mean("replans"), "makespan_ticks": mean("last_completion"),
                    "collisions": sum(x["collisions"] for x in rs), "deadline_violations": mean("deadline_violations"), "wall_ms": mean("wall_ms"),
                    "cpu_ms": mean("cpu_ms"), "rss_mb": mean("rss_mb"), "stuck_events": mean("stuck_events")})
    return {"scenario": req.scenario, "ticks": ticks, "aggregate": agg, "runs": runs}


RESULTS = ROOT / "results"


@app.get("/api/results/{name}")
async def results(name: str):
    """Serves recorded benchmark/evaluation artifacts (measured earlier by scripts; not generated on request)."""
    allowed = {"scheduler_comparison.json", "fleet_scaling.md", "threads_r25_inc0.json", "threads_r25_inc1.json", "saturation_experiment.json", "drain_experiment.json",
               "localization_mapped.jsonl", "perception_eval.md", "micro_benchmarks.txt", "ros2_integration.txt", "scheduler_comparison.md", "drain_experiment.md", "saturation_experiment.md", "benchmark_audit.md", "scenario_matrix.md", "coverage.txt"}
    f = RESULTS / name
    if name not in allowed or not f.is_file():
        raise HTTPException(404, "no such result")
    return PlainTextResponse(f.read_text())


@app.websocket("/ws")
async def ws(ws: WebSocket):
    await ws.accept()
    orch.clients.add(ws)
    try:
        if orch.static:
            await ws.send_text(json.dumps({"type": "configured", "static": orch.static, "meta": orch.scenario_meta, "running": orch.running, "speed": orch.speed}))
            await ws.send_text(json.dumps(orch.snapshot))
        while True:
            msg = json.loads(await ws.receive_text())
            try:
                r = await orch.command(msg)
            except (EngineError, HTTPException, KeyError) as e:
                r = {"type": "error", "message": str(getattr(e, "detail", e))}
            await ws.send_text(json.dumps({**r, "type": "reply", "to": msg.get("cmd"), "kind": r.get("type")}))
    except WebSocketDisconnect:
        pass
    finally:
        orch.clients.discard(ws)


WEB = ROOT / "web" / "dist"
if WEB.is_dir():
    app.mount("/", StaticFiles(directory=WEB, html=True), name="web")
