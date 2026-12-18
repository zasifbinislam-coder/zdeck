import { useEffect, useRef, useState } from "react";
import type { DfEvent } from "../api";
import { fmtTime, fmtValue, rangeOf, ticks, valueAt, type View } from "./viewMath";

export interface ChartTrace {
  key: string;
  label: string;
  unit: string;
  color: string;
  points: [number, number][];
}

const PAD_T = 18, PAD_B = 20, PAD_R = 10;

/**
 * Time-series canvas: drag to pan, wheel / pinch / buttons to zoom, tap or hover for the values at
 * that time. Mode changes are drawn as dashed lines. `separate` scales every trace to its own
 * min/max (roll in degrees next to altitude in metres); otherwise they share one axis.
 */
export function LogChart({
  traces, view, bounds, onView, modes, separate, cursor, onCursor,
}: {
  traces: ChartTrace[];
  view: View;
  bounds: View;
  onView: (v: View) => void;
  modes: DfEvent[];
  separate: boolean;
  cursor: number | null;
  onCursor: (t: number | null) => void;
}) {
  const ref = useRef<HTMLCanvasElement>(null);
  const [size, setSize] = useState({ w: 0, h: 0 });
  const live = useRef({ view, bounds, onView, onCursor, padL: 12 });
  live.current = { view, bounds, onView, onCursor, padL: live.current.padL };

  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const ro = new ResizeObserver(() => setSize({ w: c.clientWidth, h: c.clientHeight }));
    ro.observe(c);
    return () => ro.disconnect();
  }, []);

  // ---- drawing
  useEffect(() => {
    const c = ref.current;
    if (!c || !size.w) return;
    const dpr = window.devicePixelRatio || 1;
    c.width = Math.round(size.w * dpr);
    c.height = Math.round(size.h * dpr);
    const g = c.getContext("2d");
    if (!g) return;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const css = getComputedStyle(c);
    const line = css.getPropertyValue("--line").trim() || "#222a35";
    const dim = css.getPropertyValue("--dim").trim() || "#8795a8";
    const text = css.getPropertyValue("--text").trim() || "#eaf0f7";
    const { w, h } = size;
    const shared = !separate && traces.length ? traces.reduce<[number, number] | null>((r, t) => {
      const [a, b] = rangeOf(t.points, view);
      return r ? [Math.min(r[0], a), Math.max(r[1], b)] : [a, b];
    }, null) : null;
    const padL = shared ? 52 : 12;
    live.current.padL = padL;
    const pw = w - padL - PAD_R, ph = h - PAD_T - PAD_B;
    const x = (t: number) => padL + ((t - view[0]) / (view[1] - view[0])) * pw;
    g.clearRect(0, 0, w, h);
    g.font = "11px system-ui, sans-serif";

    // time grid
    g.textBaseline = "top"; g.textAlign = "center";
    const span = view[1] - view[0];
    for (const t of ticks(view[0], view[1], Math.max(3, Math.floor(pw / 90)))) {
      const xx = x(t);
      g.strokeStyle = line; g.lineWidth = 1;
      g.beginPath(); g.moveTo(xx, PAD_T); g.lineTo(xx, PAD_T + ph); g.stroke();
      g.fillStyle = dim; g.fillText(fmtTime(t, span), xx, PAD_T + ph + 4);
    }
    g.strokeStyle = line; g.strokeRect(padL, PAD_T, pw, ph);

    // shared value axis
    if (shared) {
      g.textAlign = "right"; g.textBaseline = "middle"; g.fillStyle = dim;
      for (const v of ticks(shared[0], shared[1], 5)) {
        const yy = PAD_T + (1 - (v - shared[0]) / (shared[1] - shared[0])) * ph;
        g.strokeStyle = line; g.beginPath(); g.moveTo(padL, yy); g.lineTo(padL + pw, yy); g.stroke();
        g.fillText(fmtValue(v), padL - 6, yy);
      }
    }

    // flight mode changes
    g.save();
    g.beginPath(); g.rect(padL, 0, pw, h); g.clip();
    g.setLineDash([4, 4]); g.textAlign = "left"; g.textBaseline = "top";
    let lastLabelX = -1e9;
    for (const m of modes) {
      if (m.t < view[0] || m.t > view[1]) continue;
      const xx = x(m.t);
      g.strokeStyle = dim; g.beginPath(); g.moveTo(xx, PAD_T); g.lineTo(xx, PAD_T + ph); g.stroke();
      if (xx - lastLabelX > 56) {
        g.fillStyle = text; g.fillText(m.text, xx + 3, 3);
        lastLabelX = xx;
      }
    }
    g.setLineDash([]);

    // traces
    g.beginPath(); g.rect(padL, PAD_T, pw, ph); g.clip();
    for (const tr of traces) {
      const [lo, hi] = shared ?? rangeOf(tr.points, view);
      const y = (v: number) => PAD_T + (1 - (v - lo) / (hi - lo)) * ph;
      g.strokeStyle = tr.color; g.lineWidth = 1.6; g.lineJoin = "round";
      g.beginPath();
      let started = false;
      for (const [t, v] of tr.points) {
        if (t < view[0] - span * 0.05 || t > view[1] + span * 0.05) continue;
        if (started) g.lineTo(x(t), y(v)); else { g.moveTo(x(t), y(v)); started = true; }
      }
      g.stroke();
    }
    g.restore();

    // cursor
    if (cursor !== null && cursor >= view[0] && cursor <= view[1]) {
      const xx = x(cursor);
      g.strokeStyle = text; g.lineWidth = 1; g.beginPath(); g.moveTo(xx, PAD_T); g.lineTo(xx, PAD_T + ph); g.stroke();
    }
  }, [traces, view, size, modes, separate, cursor]);

  // ---- interaction
  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const pointers = new Map<number, { x: number; x0: number; t0: number }>();
    let pinch: { dist: number; span: number; mid: number } | null = null;
    const timeAt = (clientX: number) => {
      const r = c.getBoundingClientRect();
      const { view: v, padL } = live.current;
      const pw = r.width - padL - PAD_R;
      return v[0] + ((clientX - r.left - padL) / pw) * (v[1] - v[0]);
    };
    const pxPerSec = () => {
      const { view: v, padL } = live.current;
      return (c.clientWidth - padL - PAD_R) / (v[1] - v[0]);
    };
    const clamp = (a: number, b: number): View => {
      const { bounds: bd } = live.current;
      let span = Math.min(Math.max(b - a, 0.05), bd[1] - bd[0]);
      let s = a;
      if (s < bd[0]) s = bd[0];
      if (s + span > bd[1]) s = bd[1] - span;
      return [s, s + span];
    };
    const down = (e: PointerEvent) => {
      c.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, { x: e.clientX, x0: e.clientX, t0: performance.now() });
      if (pointers.size === 2) {
        const [a, b] = [...pointers.values()];
        pinch = { dist: Math.abs(a.x - b.x) || 1, span: live.current.view[1] - live.current.view[0], mid: timeAt((a.x + b.x) / 2) };
      }
    };
    const move = (e: PointerEvent) => {
      const p = pointers.get(e.pointerId);
      if (!p) {
        if (e.pointerType === "mouse") live.current.onCursor(timeAt(e.clientX));
        return;
      }
      const { view: v } = live.current;
      if (pointers.size === 2 && pinch) {
        p.x = e.clientX;
        const [a, b] = [...pointers.values()];
        const span = Math.min(Math.max(pinch.span * (pinch.dist / (Math.abs(a.x - b.x) || 1)), 0.05), live.current.bounds[1] - live.current.bounds[0]);
        const f = (pinch.mid - v[0]) / (v[1] - v[0]);
        const mid = timeAt((a.x + b.x) / 2);
        const start = mid - f * span;
        live.current.onView(clamp(start, start + span));
      } else if (pointers.size === 1) {
        const dx = e.clientX - p.x;
        p.x = e.clientX;
        if (Math.abs(e.clientX - p.x0) > 4 || dx !== 0) live.current.onView(clamp(v[0] - dx / pxPerSec(), v[1] - dx / pxPerSec()));
      }
    };
    const up = (e: PointerEvent) => {
      const p = pointers.get(e.pointerId);
      pointers.delete(e.pointerId);
      pinch = null;
      if (p && Math.abs(e.clientX - p.x0) < 5 && performance.now() - p.t0 < 400) live.current.onCursor(timeAt(e.clientX));
    };
    const leave = () => live.current.onCursor(null);
    const wheel = (e: WheelEvent) => {
      e.preventDefault();
      const { view: v } = live.current;
      if (Math.abs(e.deltaX) > Math.abs(e.deltaY)) {
        const dt = (e.deltaX / pxPerSec());
        live.current.onView(clamp(v[0] + dt, v[1] + dt));
        return;
      }
      const f = Math.exp(-e.deltaY * 0.0015);
      const anchor = timeAt(e.clientX);
      const span = (v[1] - v[0]) / f;
      const fr = (anchor - v[0]) / (v[1] - v[0]);
      live.current.onView(clamp(anchor - fr * span, anchor - fr * span + span));
    };
    c.addEventListener("pointerdown", down);
    c.addEventListener("pointermove", move);
    c.addEventListener("pointerup", up);
    c.addEventListener("pointercancel", up);
    c.addEventListener("pointerleave", leave);
    c.addEventListener("wheel", wheel, { passive: false });
    return () => {
      c.removeEventListener("pointerdown", down);
      c.removeEventListener("pointermove", move);
      c.removeEventListener("pointerup", up);
      c.removeEventListener("pointercancel", up);
      c.removeEventListener("pointerleave", leave);
      c.removeEventListener("wheel", wheel);
    };
  }, []);

  return <canvas ref={ref} className="lchart" role="img" aria-label="Log graph" />;
}

/** Legend chips with the value under the cursor. */
export function Legend({ traces, cursor, onRemove }: { traces: ChartTrace[]; cursor: number | null; onRemove: (key: string) => void }) {
  return (
    <div className="lchart-legend">
      {traces.map((t) => {
        const v = cursor === null ? t.points[t.points.length - 1]?.[1] ?? null : valueAt(t.points, cursor);
        return (
          <span key={t.key} className="plot-chip" style={{ borderColor: t.color }}>
            <i style={{ background: t.color }} />
            <span className="mono small">{t.label}</span>
            <b className="mono small">{fmtValue(v)}{t.unit && v !== null ? ` ${t.unit}` : ""}</b>
            <button className="ghost" title="Remove" aria-label={`Remove ${t.label}`} onClick={() => onRemove(t.key)}>×</button>
          </span>
        );
      })}
    </div>
  );
}
