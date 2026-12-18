import { useEffect, useRef } from "react";
import type { PidSample } from "../api";

const WINDOW_S = 10;

/** Desired vs achieved over the last 10 s. Canvas, redrawn on each new batch of samples. */
export function TuningChart({ samples, unit }: { samples: PidSample[]; unit: string }) {
  const ref = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth;
    const h = c.clientHeight;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const g = c.getContext("2d");
    if (!g) return;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const css = getComputedStyle(c);
    const col = (n: string, d: string) => css.getPropertyValue(n).trim() || d;
    g.clearRect(0, 0, w, h);

    const padL = 44, padR = 8, padT = 8, padB = 18;
    const pw = w - padL - padR, ph = h - padT - padB;
    const tEnd = samples.length ? samples[samples.length - 1].t : 0;
    const t0 = tEnd - WINDOW_S;
    const vis = samples.filter((s) => s.t >= t0);

    let lo = 0, hi = 0;
    for (const s of vis) {
      lo = Math.min(lo, s.desired, s.achieved);
      hi = Math.max(hi, s.desired, s.achieved);
    }
    if (hi - lo < 1e-3) { lo -= 1; hi += 1; }
    const m = (hi - lo) * 0.1;
    lo -= m; hi += m;
    const x = (t: number) => padL + ((t - t0) / WINDOW_S) * pw;
    const y = (v: number) => padT + (1 - (v - lo) / (hi - lo)) * ph;

    // grid + labels
    g.font = "10px system-ui, sans-serif";
    g.fillStyle = col("--dim", "#7d8da1");
    g.strokeStyle = col("--line", "#223041");
    g.lineWidth = 1;
    g.textAlign = "right";
    g.textBaseline = "middle";
    for (let i = 0; i <= 4; i++) {
      const v = lo + ((hi - lo) * i) / 4;
      const yy = y(v);
      g.beginPath(); g.moveTo(padL, yy); g.lineTo(w - padR, yy); g.stroke();
      g.fillText(v.toFixed(Math.abs(hi - lo) < 5 ? 2 : 0).replace(/^-(0(\.0+)?)$/, "$1"), padL - 4, yy);
    }
    g.textAlign = "center"; g.textBaseline = "top";
    for (let s = 0; s <= WINDOW_S; s += 2) g.fillText(`-${WINDOW_S - s}s`, x(t0 + s), h - padB + 4);
    if (lo < 0 && hi > 0) {
      g.strokeStyle = col("--dim", "#7d8da1");
      g.beginPath(); g.moveTo(padL, y(0)); g.lineTo(w - padR, y(0)); g.stroke();
    }

    const line = (get: (s: PidSample) => number, color: string, width: number) => {
      if (!vis.length) return;
      g.strokeStyle = color; g.lineWidth = width; g.lineJoin = "round";
      g.beginPath();
      vis.forEach((s, i) => (i ? g.lineTo(x(s.t), y(get(s))) : g.moveTo(x(s.t), y(get(s)))));
      g.stroke();
    };
    line((s) => s.desired, col("--accent", "#0ea5e9"), 1.5);
    line((s) => s.achieved, col("--ok", "#22c55e"), 1.5);

    g.textAlign = "left"; g.textBaseline = "top";
    g.fillStyle = col("--dim", "#7d8da1");
    g.fillText(unit, 4, 2);
  }, [samples, unit]);

  return <canvas ref={ref} className="tune-canvas" role="img" aria-label="Desired versus achieved response" />;
}
