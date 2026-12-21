import { describe, expect, it } from "vitest";
import { accumulateHeat, fitView, pickCell, pickRobot } from "./render";
import type { Snapshot, Static } from "./types";
const st: Static = { width: 40, height: 24, robots: 1, name: "t", planner: "p", scheduler: "n", blocked: [], pickups: [], dropoffs: [], docks: [], sensors: false };
const snap = { type: "snapshot", tick: 0, metrics: {}, pending: [], events: [], robots: [{ id: 0, mode: "idle", battery: 100, cell: [3, 2], x: 3, y: 2, th: 0, ex: 3, ey: 2, eth: 0, order: -1, distance: 0, ordersDone: 0, stillTicks: 0, goal: null }] } as Snapshot;
describe("render helpers", () => {
  it("fits the grid centred in the viewport", () => { const v = fitView(st, 800, 480); expect(v.cell).toBe(20); expect(v.ox).toBe(0); expect(v.oy).toBe(0); const w = fitView(st, 1000, 480); expect(w.ox).toBe(100); });
  it("picks cells and rejects outside clicks", () => { const v = fitView(st, 800, 480); expect(pickCell(v, st, 65, 45)).toEqual([3, 2]); expect(pickCell(v, st, -5, 10)).toBeNull(); expect(pickCell(v, st, 799, 479)).toEqual([39, 23]); });
  it("picks the nearest robot within radius", () => { const v = fitView(st, 800, 480); expect(pickRobot(snap, v, 70, 50)?.id).toBe(0); expect(pickRobot(snap, v, 300, 300)).toBeNull(); });
  it("accumulates traffic heat per cell", () => { const h = new Float32Array(40 * 24); accumulateHeat(h, st, snap); accumulateHeat(h, st, snap); expect(h[2 * 40 + 3]).toBe(2); });
});
