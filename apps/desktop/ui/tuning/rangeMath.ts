// Pure helpers for the tuning slider: a zoomable window over a parameter's range, and fine nudging.
// No imports, so it can be checked with plain node (see rangeMath.check.ts).

export interface Win {
  lo: number;
  hi: number;
}

/** Slider range when the firmware metadata has none: 0..3x the current value (symmetric if negative). */
export function fallbackWin(v: number): Win {
  const m = Math.abs(v);
  if (m === 0) return { lo: 0, hi: 1 };
  const top = Number((m * 3).toPrecision(2));
  return v < 0 ? { lo: -top, hi: top } : { lo: 0, hi: top };
}

/** 1, 2 or 5 times a power of ten, at least `floor`. */
export function niceStep(raw: number, floor: number): number {
  if (!(raw > 0) || !Number.isFinite(raw)) return floor;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  const n = (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * p;
  return Number(Math.max(n, floor).toPrecision(10));
}

/** Decimals needed to show a step exactly (0.005 -> 3). */
export function decimals(step: number): number {
  let d = 0;
  while (d < 10 && Math.abs(step * 10 ** d - Math.round(step * 10 ** d)) > 1e-9) d++;
  return d;
}

/** Round to the step's decimals so 0.1 + 0.2 never reaches the vehicle as 0.30000000000000004. */
export function snap(v: number, step: number): number {
  return Number(v.toFixed(decimals(step)));
}

export function isIntType(ptype: string): boolean {
  return /^[UI](8|16|32|64)$/i.test(ptype);
}

/** Finest step offered for a float (the same floor the slider always had). */
export const MIN_FLOAT_STEP = 1e-4;

/** Step for the slider and the +/- buttons in a window: about 200 positions, never finer than the floor. */
export function stepFor(win: Win, isInt: boolean): number {
  return niceStep((win.hi - win.lo) / 200, isInt ? 1 : MIN_FLOAT_STEP);
}

export function clamp(v: number, hard: Win | null): number {
  return hard ? Math.min(hard.hi, Math.max(hard.lo, v)) : v;
}

/** The window grown just enough to contain v (a typed value, or one set elsewhere). */
export function include(win: Win, v: number): Win {
  return { lo: Math.min(win.lo, v), hi: Math.max(win.hi, v) };
}

/**
 * Zoom around the current value. factor < 1 narrows, > 1 widens. The window keeps its size when it
 * hits a hard limit (it slides instead of shrinking). The narrowest window is 20 steps wide.
 */
export function zoom(win: Win, cur: number, hard: Win | null, factor: number, isInt: boolean): Win {
  const span = win.hi - win.lo;
  let want = span * factor;
  const minSpan = 20 * (isInt ? 1 : MIN_FLOAT_STEP);
  if (factor < 1) want = Math.max(want, Math.min(span, minSpan));
  if (hard) want = Math.min(want, hard.hi - hard.lo);
  let lo = cur - want / 2;
  let hi = cur + want / 2;
  if (hard) {
    if (lo < hard.lo) {
      hi += hard.lo - lo;
      lo = hard.lo;
    }
    if (hi > hard.hi) {
      lo -= hi - hard.hi;
      hi = hard.hi;
    }
    lo = Math.max(lo, hard.lo);
  }
  const step = stepFor({ lo, hi }, isInt);
  return { lo: snap(lo, step), hi: snap(hi, step) };
}

/** One +/- press. Always moves by at least one step, stays inside the hard limits. */
export function nudge(cur: number, dir: 1 | -1, step: number, hard: Win | null): number {
  const k = Math.round(cur / step);
  // already on the grid -> move one step; off the grid -> land on the next grid line in that direction
  const onGrid = Math.abs(cur - k * step) < step * 1e-6;
  const next = onGrid ? (k + dir) * step : (dir > 0 ? Math.ceil(cur / step) : Math.floor(cur / step)) * step;
  return snap(clamp(next, hard), step);
}

export interface Touch {
  x0: number;
  y0: number;
  x1: number;
  y1: number;
  /** Screen x of the slider thumb when the finger went down. */
  thumbX: number;
}

/**
 * A finger-down on the slider track far from the thumb, released without a deliberate horizontal drag,
 * is the start of a page scroll or a stray tap, not a request to move the value. Grabbing the thumb
 * (within `slop` px) or dragging mainly sideways is. Touch only: a mouse click on the track is deliberate.
 */
export function isStrayTouch(t: Touch, slop = 40, minDrag = 12): boolean {
  const dx = Math.abs(t.x1 - t.x0);
  const dy = Math.abs(t.y1 - t.y0);
  if (Math.abs(t.x0 - t.thumbX) <= slop) return dy > dx && dy > minDrag; // on the thumb, but swiped up/down
  return !(dx >= minDrag && dx > dy);
}
