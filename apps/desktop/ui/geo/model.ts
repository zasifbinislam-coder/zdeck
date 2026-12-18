import type { MissionItem } from "../api";

export const FENCE = { RETURN: 5000, POLY_IN: 5001, POLY_OUT: 5002, CIRCLE_IN: 5003, CIRCLE_OUT: 5004, RALLY: 5100 } as const;

export type ShapeKind = "poly-in" | "poly-out" | "circle-in" | "circle-out";
export type LonLat = [number, number];

export interface Shape {
  id: number;
  kind: ShapeKind;
  /** Polygon vertices, or one centre point for circles. [lon, lat] */
  pts: LonLat[];
  /** Circle radius in metres. */
  radius: number;
}
export interface RallyPoint {
  id: number;
  lon: number;
  lat: number;
  /** Metres above home. */
  alt: number;
}
export interface FenceModel {
  shapes: Shape[];
  ret: LonLat | null;
}

export const isCircle = (k: ShapeKind) => k === "circle-in" || k === "circle-out";
export const isInclusion = (k: ShapeKind) => k === "poly-in" || k === "circle-in";
export const KIND_LABEL: Record<ShapeKind, string> = {
  "poly-in": "Stay-inside area",
  "poly-out": "No-fly area",
  "circle-in": "Stay-inside circle",
  "circle-out": "No-fly circle",
};

let nextId = 1;
export const newId = () => nextId++;

const base = (command: number): MissionItem => ({ command, frame: 0, params: [0, 0, 0, 0], lat: 0, lon: 0, alt: 0, autocontinue: true });

/** Editor shapes → the flat item list ArduPilot stores (each polygon vertex repeats the vertex count). */
export function fenceToItems(m: FenceModel): MissionItem[] {
  const items: MissionItem[] = [];
  for (const s of m.shapes) {
    if (isCircle(s.kind)) {
      const [lon, lat] = s.pts[0];
      items.push({ ...base(s.kind === "circle-in" ? FENCE.CIRCLE_IN : FENCE.CIRCLE_OUT), params: [s.radius, 0, 0, 0], lat, lon });
    } else {
      const cmd = s.kind === "poly-in" ? FENCE.POLY_IN : FENCE.POLY_OUT;
      for (const [lon, lat] of s.pts) items.push({ ...base(cmd), params: [s.pts.length, 0, 0, 0], lat, lon });
    }
  }
  if (m.ret) items.push({ ...base(FENCE.RETURN), frame: 3, lat: m.ret[1], lon: m.ret[0] });
  return items;
}

export function fenceFromItems(items: MissionItem[]): FenceModel {
  const shapes: Shape[] = [];
  let ret: LonLat | null = null;
  for (let i = 0; i < items.length; ) {
    const it = items[i];
    if (it.command === FENCE.POLY_IN || it.command === FENCE.POLY_OUT) {
      const n = Math.max(1, Math.round(it.params[0]));
      const pts = items.slice(i, i + n).filter((x) => x.command === it.command).map((x): LonLat => [x.lon, x.lat]);
      shapes.push({ id: newId(), kind: it.command === FENCE.POLY_IN ? "poly-in" : "poly-out", pts, radius: 0 });
      i += n;
    } else if (it.command === FENCE.CIRCLE_IN || it.command === FENCE.CIRCLE_OUT) {
      shapes.push({ id: newId(), kind: it.command === FENCE.CIRCLE_IN ? "circle-in" : "circle-out", pts: [[it.lon, it.lat]], radius: it.params[0] });
      i++;
    } else {
      if (it.command === FENCE.RETURN) ret = [it.lon, it.lat];
      i++;
    }
  }
  return { shapes, ret };
}

export const rallyToItems = (pts: RallyPoint[]): MissionItem[] => pts.map((p) => ({ ...base(FENCE.RALLY), frame: 3, lat: p.lat, lon: p.lon, alt: p.alt }));
export const rallyFromItems = (items: MissionItem[]): RallyPoint[] =>
  items.filter((i) => i.command === FENCE.RALLY).map((i) => ({ id: newId(), lon: i.lon, lat: i.lat, alt: i.alt }));

/** First problem that would make the vehicle reject the fence, or null. */
export function validateFence(m: FenceModel): string | null {
  for (const s of m.shapes) {
    if (isCircle(s.kind)) {
      if (!(s.radius > 0)) return "A circle needs a radius above 0 m.";
    } else if (s.pts.length < 3) return "A fence area needs at least 3 corners.";
  }
  return null;
}

/** Circle as a polygon ring (equirectangular offsets; fine at fence sizes). */
export function circleRing(lon: number, lat: number, r: number): LonLat[] {
  const dLat = r / 111_320;
  const dLon = r / (111_320 * Math.max(0.01, Math.cos((lat * Math.PI) / 180)));
  const out: LonLat[] = [];
  for (let i = 0; i <= 72; i++) {
    const a = (i / 72) * 2 * Math.PI;
    out.push([lon + dLon * Math.sin(a), lat + dLat * Math.cos(a)]);
  }
  return out;
}
