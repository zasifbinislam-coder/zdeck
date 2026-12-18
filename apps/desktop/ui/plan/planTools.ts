/** Pure mission-editing helpers: shift altitudes, reverse a route, build a circle survey. Kept free of imports so `npm run test:plan` can run them directly. */

export interface Item {
  command: number;
  frame: number;
  params: [number, number, number, number];
  lat: number;
  lon: number;
  alt: number;
  autocontinue: boolean;
}

const TAKEOFF = 22;
const LAND = 21;
const RTL = 20;
const JUMP = 177;
const DO_JUMP_TAGGED = 600;
/** Navigation commands that carry a map position. */
const POSITIONED = new Set([16, 17, 18, 19, 21, 82, 84, 85, 195, 201]);
/** Commands that mean "this leg ends the flight". */
const ENDINGS = new Set([LAND, RTL]);

export const isPositioned = (it: Item) => POSITIONED.has(it.command) && (it.lat !== 0 || it.lon !== 0);
const hasAltitude = (it: Item) => isPositioned(it) || it.command === TAKEOFF;

export interface ToolResult<T> {
  items: T[];
  changed: number;
  warnings: string[];
}

/** Sets every altitude (`set`) or moves them all up/down (`offset`). Relative and terrain heights never go below 0. */
export function shiftAltitudes<T extends Item>(items: T[], mode: "set" | "offset", value: number): ToolResult<T> {
  let changed = 0;
  let clamped = 0;
  const out = items.map((it) => {
    if (!hasAltitude(it)) return it;
    let alt = mode === "set" ? value : it.alt + value;
    if (alt < 0 && it.frame !== 0) {
      alt = 0;
      clamped++;
    }
    alt = Math.round(alt * 100) / 100;
    if (alt === it.alt) return it;
    changed++;
    return { ...it, alt };
  });
  const warnings = clamped ? [`${clamped} item${clamped > 1 ? "s were" : " was"} held at 0 m (they cannot go below home or the ground).`] : [];
  return { items: out, changed, warnings };
}

/**
 * Flies the same route the other way. A leading takeoff and a trailing land / return stay where they
 * are. Commands that belong to a waypoint (change speed, servo, camera...) stay in front of the
 * waypoint they preceded, so "speed 3 then waypoint" still reads that way after reversing.
 * Jumps are left as they are and reported, since their targets change.
 */
export function reverseMission<T extends Item>(items: T[]): ToolResult<T> {
  const warnings: string[] = [];
  let head = 0;
  while (head < items.length && items[head].command === TAKEOFF) head++;
  let tail = items.length;
  while (tail > head && ENDINGS.has(items[tail - 1].command)) tail--;
  const body = items.slice(head, tail);
  // groups: loose commands followed by the positioned item they belong to; trailing loose commands form their own group
  const groups: T[][] = [];
  let cur: T[] = [];
  for (const it of body) {
    cur.push(it);
    if (isPositioned(it)) {
      groups.push(cur);
      cur = [];
    }
  }
  if (cur.length) groups.push(cur);
  const reversed = groups.reverse().flat();
  if (items.some((i) => i.command === JUMP || i.command === DO_JUMP_TAGGED)) warnings.push("The mission has jump commands: check their target numbers, they still point at the old order.");
  if (groups.length < 2) warnings.push("Nothing to reverse: fewer than two waypoints.");
  const out = [...items.slice(0, head), ...reversed, ...items.slice(tail)];
  return { items: out, changed: groups.length < 2 ? 0 : body.length, warnings };
}

const R = 6371000;
const rad = (d: number) => (d * Math.PI) / 180;
const deg = (r: number) => (r * 180) / Math.PI;

/** The point `dist` metres from (lat, lon) along `bearing` degrees (0 = north). */
export function destination(lat: number, lon: number, bearing: number, dist: number): { lat: number; lon: number } {
  const d = dist / R;
  const b = rad(bearing);
  const la1 = rad(lat);
  const lo1 = rad(lon);
  const la2 = Math.asin(Math.sin(la1) * Math.cos(d) + Math.cos(la1) * Math.sin(d) * Math.cos(b));
  const lo2 = lo1 + Math.atan2(Math.sin(b) * Math.sin(d) * Math.cos(la1), Math.cos(d) - Math.sin(la1) * Math.sin(la2));
  return { lat: deg(la2), lon: ((deg(lo2) + 540) % 360) - 180 };
}

export interface CircleOptions {
  center: { lat: number; lon: number };
  /** Outer ring radius, metres. */
  radius: number;
  /** Number of concentric rings (1 = a single orbit). */
  rings: number;
  /** Distance between rings, metres. */
  spacing: number;
  /** Distance between waypoints along a ring, metres. */
  step: number;
  altitude: number;
  frame: number;
  clockwise: boolean;
  /** Camera trigger distance (m) for the whole survey; 0 = no camera commands. */
  triggerDist: number;
  /** Bearing of the first waypoint, degrees. */
  startBearing: number;
}

export function validateCircle(o: CircleOptions): string | null {
  if (!(o.radius >= 5)) return "The radius must be at least 5 m.";
  if (!(o.rings >= 1) || o.rings > 40) return "Use 1 to 40 rings.";
  if (o.rings > 1 && !(o.spacing >= 2)) return "Rings must be at least 2 m apart.";
  if (o.radius - (o.rings - 1) * o.spacing < 3) return "The inner ring would be smaller than 3 m: use fewer rings or less spacing.";
  if (!(o.step >= 3)) return "Waypoints must be at least 3 m apart.";
  if (!(o.altitude >= 0)) return "The altitude cannot be negative.";
  return null;
}

/** Concentric circles flown from the outside in, one continuous path (like Mission Planner's circle survey). */
export function circleSurvey<T extends Item>(o: CircleOptions, make: (command: number, lat: number, lon: number, alt: number, frame: number) => T): T[] {
  const err = validateCircle(o);
  if (err) throw new Error(err);
  const out: T[] = [];
  const dir = o.clockwise ? 1 : -1;
  if (o.triggerDist > 0) {
    const t = make(206, 0, 0, 0, o.frame);
    out.push({ ...t, params: [o.triggerDist, 0, 1, 0] });
  }
  for (let k = 0; k < o.rings; k++) {
    const r = o.radius - k * o.spacing;
    const n = Math.max(8, Math.ceil((2 * Math.PI * r) / o.step));
    // each ring starts where the previous one ended, so the move to the next ring is short
    for (let i = 0; i <= n; i++) {
      if (k > 0 && i === 0) continue;
      const bearing = o.startBearing + dir * (360 * i) / n;
      const p = destination(o.center.lat, o.center.lon, bearing, r);
      out.push(make(16, p.lat, p.lon, o.altitude, o.frame));
    }
  }
  if (o.triggerDist > 0) {
    const t = make(206, 0, 0, 0, o.frame);
    out.push({ ...t, params: [0, 0, 1, 0] });
  }
  return out;
}

/** Great-circle distance in metres. */
export function distance(a: { lat: number; lon: number }, b: { lat: number; lon: number }): number {
  const dLat = rad(b.lat - a.lat);
  const dLon = rad(b.lon - a.lon);
  const h = Math.sin(dLat / 2) ** 2 + Math.cos(rad(a.lat)) * Math.cos(rad(b.lat)) * Math.sin(dLon / 2) ** 2;
  return 2 * R * Math.asin(Math.sqrt(h));
}
