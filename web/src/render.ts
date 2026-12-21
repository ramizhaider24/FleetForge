import type { Robot, Snapshot, Static } from "./types";

export const MODE_COLOR: Record<string, string> = { idle: "#8b95a7", to_pickup: "#3b82f6", to_dropoff: "#22c55e", to_dock: "#a78bfa", charging: "#eab308", dead: "#ef4444" };

export interface View { cell: number; ox: number; oy: number }
export function fitView(st: Static, w: number, h: number): View {
  const cell = Math.max(4, Math.floor(Math.min(w / st.width, h / st.height)));
  return { cell, ox: Math.floor((w - cell * st.width) / 2), oy: Math.floor((h - cell * st.height) / 2) };
}
export function pickCell(v: View, st: Static, px: number, py: number): [number, number] | null {
  const x = Math.floor((px - v.ox) / v.cell), y = Math.floor((py - v.oy) / v.cell);
  return x < 0 || y < 0 || x >= st.width || y >= st.height ? null : [x, y];
}
export function pickRobot(snap: Snapshot, v: View, px: number, py: number): Robot | null {
  let best: Robot | null = null, bd = (v.cell * 0.8) ** 2;
  for (const r of snap.robots) {
    const dx = v.ox + (r.x + 0.5) * v.cell - px, dy = v.oy + (r.y + 0.5) * v.cell - py;
    if (dx * dx + dy * dy < bd) { bd = dx * dx + dy * dy; best = r; }
  }
  return best;
}
export interface Layers { plans: boolean; trails: boolean; estimates: boolean; heat: boolean }

export function draw(ctx: CanvasRenderingContext2D, st: Static, snap: Snapshot | null, v: View, sel: number | null, layers: Layers, dark: boolean, heat?: Float32Array) {
  const c = v.cell, W = ctx.canvas.width, H = ctx.canvas.height;
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = dark ? "#0f141b" : "#f4f6f9"; ctx.fillRect(v.ox, v.oy, st.width * c, st.height * c);
  if (layers.heat && heat) {
    const mx = Math.max(1, ...heat);
    for (let i = 0; i < heat.length; i++) if (heat[i] > 0) { ctx.fillStyle = `rgba(249,115,22,${0.65 * heat[i] / mx})`; ctx.fillRect(v.ox + (i % st.width) * c, v.oy + Math.floor(i / st.width) * c, c, c); }
  }
  ctx.strokeStyle = dark ? "#1b2330" : "#e1e6ee"; ctx.lineWidth = 1; ctx.beginPath();
  for (let x = 0; x <= st.width; x++) { ctx.moveTo(v.ox + x * c + .5, v.oy); ctx.lineTo(v.ox + x * c + .5, v.oy + st.height * c); }
  for (let y = 0; y <= st.height; y++) { ctx.moveTo(v.ox, v.oy + y * c + .5); ctx.lineTo(v.ox + st.width * c, v.oy + y * c + .5); }
  ctx.stroke();
  ctx.fillStyle = dark ? "#3a4658" : "#9aa5b5";
  for (const [x, y] of st.blocked) ctx.fillRect(v.ox + x * c + 1, v.oy + y * c + 1, c - 1, c - 1);
  const mark = (cells: [number, number][], col: string) => { ctx.fillStyle = col; for (const [x, y] of cells) ctx.fillRect(v.ox + x * c + 2, v.oy + y * c + 2, c - 3, c - 3); };
  mark(st.pickups, "rgba(59,130,246,.55)"); mark(st.dropoffs, "rgba(34,197,94,.55)"); mark(st.docks, "rgba(167,139,250,.35)");
  if (!snap) return;
  const line = (pts: ArrayLike<number[]>, col: string, dash: number[], off = 0.5) => {
    if (pts.length < 2) return; ctx.strokeStyle = col; ctx.setLineDash(dash); ctx.lineWidth = 2; ctx.beginPath();
    for (let i = 0; i < pts.length; i++) { const px = v.ox + (pts[i][0] + off) * c, py = v.oy + (pts[i][1] + off) * c; i ? ctx.lineTo(px, py) : ctx.moveTo(px, py); }
    ctx.stroke(); ctx.setLineDash([]);
  };
  for (const r of snap.robots) {
    if (layers.plans && r.plan && (sel === r.id || sel === null)) line(r.plan, "#f59e0b", [4, 3]);
    if (layers.trails && r.trail) { line(r.refTrail ?? [], "rgba(148,163,184,.8)", [2, 3], 0); line(r.trail, "#38bdf8", [], 0); }
  }
  for (const r of snap.robots) {
    const px = v.ox + (r.x + .5) * c, py = v.oy + (r.y + .5) * c, rad = Math.max(3, c * .36);
    if (layers.estimates) { ctx.strokeStyle = "#f472b6"; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(v.ox + (r.ex + .5) * c, v.oy + (r.ey + .5) * c, rad * .6, 0, 7); ctx.stroke(); }
    ctx.fillStyle = MODE_COLOR[r.mode] ?? "#fff"; ctx.beginPath(); ctx.arc(px, py, rad, 0, 7); ctx.fill();
    ctx.strokeStyle = sel === r.id ? "#fff" : "rgba(0,0,0,.5)"; ctx.lineWidth = sel === r.id ? 3 : 1; ctx.stroke();
    ctx.strokeStyle = "#0b0f14"; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px + Math.cos(r.th) * rad, py + Math.sin(r.th) * rad); ctx.stroke();
    if (c >= 14) { ctx.fillStyle = "#fff"; ctx.font = `${Math.floor(c * .4)}px sans-serif`; ctx.textAlign = "center"; ctx.fillText(String(r.id), px, py - rad - 2); }
  }
}
export function accumulateHeat(heat: Float32Array, st: Static, snap: Snapshot) { for (const r of snap.robots) { const i = r.cell[1] * st.width + r.cell[0]; if (i >= 0 && i < heat.length) heat[i]++; } }
