export type Cell = [number, number];
export interface Robot { id: number; mode: string; battery: number; cell: Cell; x: number; y: number; th: number; ex: number; ey: number; eth: number; order: number; distance: number; ordersDone: number; stillTicks: number; goal: Cell | null; plan?: Cell[]; trail?: [number, number][]; refTrail?: [number, number][] }
export interface Metrics { [k: string]: number }
export interface FEvent { tick: number; type: string; robot: number; order: number; msg: string }
export interface Snapshot { type: "snapshot"; tick: number; metrics: Metrics; robots: Robot[]; pending: { id: number; pickup: Cell; dropoff: Cell; priority: number; deadline: number }[]; events: FEvent[] }
export interface Static { width: number; height: number; robots: number; name: string; planner: string; scheduler: string; blocked: Cell[]; pickups: Cell[]; dropoffs: Cell[]; docks: Cell[]; sensors: boolean }
export interface ScenarioInfo { name: string; title: string; description: string; expect: string; limitation: boolean; ticks: number; robots: number }
