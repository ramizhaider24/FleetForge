import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App, Sparkline } from "./App";
import { draw, fitView } from "./render";

const st = { width: 12, height: 8, robots: 2, name: "t", planner: "prioritized", scheduler: "nearest", blocked: [[3, 3]], pickups: [[0, 1]], dropoffs: [[11, 1]], docks: [[0, 7]], sensors: true };
const robot = (id: number, mode: string) => ({ id, mode, battery: 90, cell: [id + 1, 2], x: id + 1, y: 2, th: 0, ex: id + 1.01, ey: 2, eth: 0, order: id, distance: 5, ordersDone: 1, stillTicks: 0, goal: [5, 5], plan: [[1, 2], [2, 2]], trail: [[1, 2], [1.5, 2]], refTrail: [[1, 2], [1.4, 2]] });
const snap = { type: "snapshot", tick: 42, metrics: { completed: 3, released: 5, pending: 2, collisions: 0, replans: 7, plan_failures: 0, stuck_events: 1, deadlocks: 0, recoveries: 1, deadline_violations: 0, total_distance: 99, planning_ms: 1.5, track_err_mean: 0.07, loc_err_mean: 0.01, raw_odo_err_mean: 0.9, min_separation: 0.5 }, robots: [robot(0, "to_pickup"), robot(1, "dead")], pending: [{ id: 9, pickup: [0, 1], dropoff: [11, 1], priority: 1, deadline: 100 }], events: [{ tick: 40, type: "robot_failed", robot: 1, order: -1, msg: "" }] };

let sock: any;
class FakeWS { static OPEN = 1; readyState = 1; sent: string[] = []; onopen: any; onmessage: any; onclose: any; constructor() { sock = this; setTimeout(() => this.onopen?.(), 0); } send(m: string) { this.sent.push(m); } close() {} }

beforeEach(() => {
  vi.stubGlobal("WebSocket", FakeWS);
  vi.stubGlobal("matchMedia", () => ({ matches: false }));
  vi.stubGlobal("fetch", vi.fn(async (url: string) => ({ ok: true, json: async () => (String(url).includes("scenarios") ? [{ name: "a", title: "Scenario A", description: "", expect: "", limitation: false, ticks: 10, robots: 2 }] : { status: "ok", engine_alive: true, uptime_s: 1 }), text: async () => "recorded text" })));
  HTMLCanvasElement.prototype.getContext = vi.fn(() => new Proxy({}, { get: () => () => {}, set: () => true })) as any;
});
afterEach(cleanup);

const deliver = async () => { await act(async () => { await new Promise((r) => setTimeout(r, 5)); sock.onmessage({ data: JSON.stringify({ type: "configured", static: st, meta: { name: "a", title: "Scenario A", expect: "No collisions", limitation: false }, running: false, speed: 10 }) }); sock.onmessage({ data: JSON.stringify(snap) }); }); };

describe("App", () => {
  it("shows connection state and a banner until connected", async () => {
    render(<App />); expect(screen.getByRole("alert").textContent).toMatch(/Backend not reachable/);
    await deliver(); expect(screen.getByTestId("conn").textContent).toMatch(/connected/);
  });
  it("renders engine metrics unchanged and sends commands", async () => {
    render(<App />); await deliver();
    expect(screen.getByTestId("m-Tick").textContent).toBe("42"); expect(screen.getByTestId("m-Completed").textContent).toBe("3 / 5");
    fireEvent.click(screen.getByText("+50")); expect(sock.sent.some((m: string) => JSON.parse(m).cmd === "step")).toBe(true);
    fireEvent.click(screen.getByText("Run")); expect(sock.sent.some((m: string) => JSON.parse(m).cmd === "start")).toBe(true);
  });
  it("selects robots by keyboard and shows detail incl. localization error", async () => {
    render(<App />); await deliver();
    const cv = screen.getByTestId("fleet-canvas"); fireEvent.keyDown(cv, { key: "ArrowRight" });
    expect(screen.getByText("Localization error")).toBeTruthy();
    fireEvent.keyDown(cv, { key: "Escape" }); expect(screen.getByText(/Select a robot/)).toBeTruthy();
  });
  it("switches through all seven views", async () => {
    render(<App />); await deliver();
    for (const name of ["Scenario editor", "Fleet ops", "Algorithm lab", "Localization & perception", "Failure simulation", "Benchmarks & health", "Live simulator"]) {
      await act(async () => { fireEvent.click(screen.getByRole("tab", { name })); });
      expect(screen.getByRole("tab", { name }).getAttribute("aria-selected")).toBe("true");
    }
  });
  it("lists pending orders in fleet ops", async () => {
    render(<App />); await deliver(); await act(async () => { fireEvent.click(screen.getByRole("tab", { name: "Fleet ops" })); });
    expect(screen.getByRole("table", { name: "Pending orders" }).textContent).toContain("100");
  });
  it("toggles dark theme", async () => {
    render(<App />); fireEvent.click(screen.getByText("Dark")); expect(document.documentElement.dataset.theme).toBe("dark");
  });
});

describe("components", () => {
  it("Sparkline exposes an accessible label", () => { render(<Sparkline values={[1, 2, 3]} label="x" />); expect(screen.getByRole("img", { name: "x history" })).toBeTruthy(); });
  it("draw paints every layer without throwing", () => {
    const calls: string[] = []; const ctx: any = new Proxy({ canvas: { width: 200, height: 100 } }, { get: (t: any, k: string) => (k in t ? t[k] : (..._a: any[]) => { calls.push(k); }), set: () => true });
    draw(ctx, st as any, snap as any, fitView(st as any, 200, 100), 0, { plans: true, trails: true, estimates: true, heat: true }, true, new Float32Array(96).fill(1));
    expect(calls).toContain("arc"); expect(calls).toContain("fillRect");
  });
});
