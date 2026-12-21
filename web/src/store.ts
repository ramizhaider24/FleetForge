import { useEffect, useRef, useState } from "react";
import type { FEvent, ScenarioInfo, Snapshot, Static } from "./types";

export interface Live { st: Static | null; snap: Snapshot | null; running: boolean; speed: number; events: FEvent[]; connected: boolean; meta: any; history: { tick: number; completed: number; pending: number }[]; send: (m: object) => void }

export function useLive(): Live {
  const [st, setSt] = useState<Static | null>(null), [snap, setSnap] = useState<Snapshot | null>(null);
  const [running, setRunning] = useState(false), [speed, setSpeed] = useState(10), [events, setEvents] = useState<FEvent[]>([]);
  const [connected, setConnected] = useState(false), [meta, setMeta] = useState<any>(null);
  const [history, setHistory] = useState<Live["history"]>([]);
  const ws = useRef<WebSocket | null>(null);
  useEffect(() => {
    let closed = false, timer: any;
    const open = () => {
      const s = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`); ws.current = s;
      s.onopen = () => setConnected(true);
      s.onclose = () => { setConnected(false); if (!closed) timer = setTimeout(open, 1000); };
      s.onmessage = (e) => {
        const m = JSON.parse(e.data);
        if (m.type === "configured") { setSt(m.static); setMeta(m.meta); setEvents([]); setHistory([]); setSnap(null); if (m.running !== undefined) { setRunning(m.running); setSpeed(m.speed); } }
        else if (m.type === "snapshot") { setSnap(m); setEvents((p) => [...p, ...m.events].slice(-300)); setHistory((h) => [...h.slice(-599), { tick: m.tick, completed: m.metrics.completed, pending: m.metrics.pending }]); }
        else if (m.type === "reply" && m.to === "start") setRunning(true);
        else if (m.type === "reply" && m.to === "pause") setRunning(false);
        else if (m.type === "reply" && m.to === "speed") setSpeed(m.speed);
      };
    };
    open();
    return () => { closed = true; clearTimeout(timer); ws.current?.close(); };
  }, []);
  const send = (m: object) => { if (ws.current?.readyState === 1) ws.current.send(JSON.stringify(m)); };
  return { st, snap, running, speed, events, connected, meta, history, send };
}
export function useScenarios(): ScenarioInfo[] {
  const [s, set] = useState<ScenarioInfo[]>([]);
  useEffect(() => { fetch("/api/scenarios").then((r) => r.json()).then(set).catch(() => {}); }, []);
  return s;
}
