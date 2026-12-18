/** Pure helpers for the log viewer's chart: time view, ticks, cursor lookup, graph presets. */

export type View = [number, number];

/** Smallest window the chart zooms to (seconds). */
export const MIN_SPAN = 0.05;

export function clampView(v: View, lo: number, hi: number): View {
  let span = Math.max(MIN_SPAN, v[1] - v[0]);
  span = Math.min(span, Math.max(MIN_SPAN, hi - lo));
  let a = v[0];
  if (a < lo) a = lo;
  if (a + span > hi) a = hi - span;
  return [a, a + span];
}

/** Zoom by `factor` (>1 zooms in) keeping the time under `anchor` where it is. */
export function zoomView(v: View, anchor: number, factor: number, lo: number, hi: number): View {
  const span = (v[1] - v[0]) / factor;
  const f = (anchor - v[0]) / (v[1] - v[0]);
  const a = anchor - f * span;
  return clampView([a, a + span], lo, hi);
}

export function panView(v: View, dt: number, lo: number, hi: number): View {
  return clampView([v[0] + dt, v[1] + dt], lo, hi);
}

/** 1/2/5 × 10^n tick step giving about `target` ticks across the span. */
export function tickStep(span: number, target: number): number {
  const raw = span / Math.max(1, target);
  const mag = 10 ** Math.floor(Math.log10(raw));
  const n = raw / mag;
  return (n < 1.5 ? 1 : n < 3.5 ? 2 : n < 7.5 ? 5 : 10) * mag;
}

export function ticks(a: number, b: number, target: number): number[] {
  const step = tickStep(b - a, target);
  const out: number[] = [];
  for (let k = Math.ceil(a / step - 1e-9); k * step <= b + 1e-9; k++) out.push(Number((k * step).toPrecision(10)));
  return out;
}

/** "83.5 s" for short logs, "1:23" once past two minutes. */
export function fmtTime(t: number, span: number): string {
  if (t < 120 && span < 120) return `${Number(t.toFixed(span < 5 ? 2 : span < 30 ? 1 : 0))}s`;
  const m = Math.floor(t / 60);
  const s = t - m * 60;
  return `${m}:${String(Math.floor(s)).padStart(2, "0")}`;
}

/** Value of a sorted `[t, v]` series at time `t` (last sample at or before it); null before the first. */
export function valueAt(points: [number, number][], t: number): number | null {
  if (!points.length || t < points[0][0]) return null;
  let lo = 0, hi = points.length - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (points[mid][0] <= t) lo = mid; else hi = mid - 1;
  }
  return points[lo][1];
}

export function fmtValue(v: number | null): string {
  if (v === null || !Number.isFinite(v)) return "–";
  const a = Math.abs(v);
  if (a >= 1000) return v.toFixed(0);
  if (a >= 100) return v.toFixed(1);
  return Number(v.toPrecision(4)).toString();
}

/** Min/max of the points inside the view, padded; a flat line still gets a range. */
export function rangeOf(points: [number, number][], view: View): [number, number] {
  let lo = Infinity, hi = -Infinity;
  for (const [t, v] of points) {
    if (t < view[0] || t > view[1]) continue;
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  if (!Number.isFinite(lo)) return [0, 1];
  if (hi - lo < 1e-9) return [lo - 1, hi + 1];
  const m = (hi - lo) * 0.08;
  return [lo - m, hi + m];
}

export interface TraceSpec {
  msg: string;
  field: string;
  instance: number | null;
}

export const traceKey = (t: TraceSpec) => `${t.msg}${t.instance === null ? "" : `[${t.instance}]`}.${t.field}`;

/** One-tap graphs (like Mission Planner's graph presets); fields the log lacks are dropped. */
export const PRESETS: { label: string; traces: TraceSpec[] }[] = [
  { label: "Attitude", traces: [["ATT", "DesRoll"], ["ATT", "Roll"], ["ATT", "DesPitch"], ["ATT", "Pitch"]].map(([msg, field]) => ({ msg, field, instance: null })) },
  { label: "Altitude", traces: [["CTUN", "DAlt"], ["CTUN", "Alt"], ["CTUN", "BAlt"], ["POS", "RelHomeAlt"]].map(([msg, field]) => ({ msg, field, instance: null })) },
  { label: "Vibration", traces: ["VibeX", "VibeY", "VibeZ"].map((field) => ({ msg: "VIBE", field, instance: null })) },
  { label: "Battery", traces: [{ msg: "BAT", field: "Volt", instance: 0 }, { msg: "BAT", field: "Curr", instance: 0 }] },
  { label: "Motors", traces: ["C1", "C2", "C3", "C4"].map((field) => ({ msg: "RCOU", field, instance: null })) },
  { label: "GPS", traces: [{ msg: "GPS", field: "NSats", instance: 0 }, { msg: "GPS", field: "HDop", instance: 0 }] },
  { label: "Gyro", traces: ["GyrX", "GyrY", "GyrZ"].map((field) => ({ msg: "IMU", field, instance: 0 })) },
  { label: "EKF", traces: ["SV", "SP", "SH", "SM"].map((field) => ({ msg: "XKF4", field, instance: 0 })) },
];

/** Keeps the preset traces that exist in the log; `has(msg, field)` says whether a field is plottable. */
export function resolvePreset(traces: TraceSpec[], has: (msg: string, field: string) => boolean, instances: (msg: string) => number[]): TraceSpec[] {
  const out: TraceSpec[] = [];
  for (const t of traces) {
    if (!has(t.msg, t.field)) continue;
    const inst = instances(t.msg);
    out.push({ ...t, instance: inst.length ? (t.instance !== null && inst.includes(t.instance) ? t.instance : inst[0]) : null });
  }
  return out;
}
