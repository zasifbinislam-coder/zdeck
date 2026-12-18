import { useEffect, useRef } from "react";

export interface Trace {
  key: string;
  label: string;
  color: string;
  /** (seconds since start, value) */
  points: [number, number][];
}

const WINDOW_S = 30;

/** Several live traces, each scaled to its own min/max so roll (rad) and altitude (m) both read. */
export function PlotPanel({ traces, now, onRemove }: { traces: Trace[]; now: number; onRemove: (key: string) => void }) {
  const ref = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const g = c.getContext("2d");
    if (!g) return;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const css = getComputedStyle(c);
    const line = css.getPropertyValue("--line").trim() || "#223041";
    const dim = css.getPropertyValue("--dim").trim() || "#7d8da1";
    const pad = 6, padB = 16;
    const pw = w - pad * 2, ph = h - pad - padB;
    const t0 = now - WINDOW_S;
    const x = (t: number) => pad + ((t - t0) / WINDOW_S) * pw;

    g.strokeStyle = line; g.lineWidth = 1; g.fillStyle = dim; g.font = "10px system-ui, sans-serif";
    g.textAlign = "center"; g.textBaseline = "top";
    for (let s = 0; s <= WINDOW_S; s += 5) {
      const xx = x(t0 + s);
      g.beginPath(); g.moveTo(xx, pad); g.lineTo(xx, pad + ph); g.stroke();
      g.fillText(`-${WINDOW_S - s}s`, xx, pad + ph + 3);
    }
    for (const tr of traces) {
      const pts = tr.points.filter(([t]) => t >= t0);
      if (!pts.length) continue;
      let lo = Infinity, hi = -Infinity;
      for (const [, v] of pts) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
      if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
      const m = (hi - lo) * 0.08; lo -= m; hi += m;
      const y = (v: number) => pad + (1 - (v - lo) / (hi - lo)) * ph;
      g.strokeStyle = tr.color; g.lineWidth = 1.5; g.lineJoin = "round";
      g.beginPath();
      pts.forEach(([t, v], i) => (i ? g.lineTo(x(t), y(v)) : g.moveTo(x(t), y(v))));
      g.stroke();
    }
  }, [traces, now]);

  return (
    <div className="plot">
      <canvas ref={ref} className="plot-canvas" role="img" aria-label="Live plot" />
      <div className="plot-legend">
        {traces.map((t) => {
          const last = t.points[t.points.length - 1]?.[1];
          return (
            <span key={t.key} className="plot-chip" style={{ borderColor: t.color }}>
              <i style={{ background: t.color }} />
              <span className="mono small">{t.label}</span>
              <b className="mono small">{last === undefined ? "–" : Number(last.toPrecision(5))}</b>
              <button className="ghost" title="Remove" onClick={() => onRemove(t.key)}>×</button>
            </span>
          );
        })}
      </div>
    </div>
  );
}
