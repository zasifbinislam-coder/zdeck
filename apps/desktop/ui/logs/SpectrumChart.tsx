import { useEffect, useRef, useState } from "react";
import type { DfSpectrum } from "../api";
import { fmtValue, ticks } from "./viewMath";

const COLORS = ["#ff6b81", "#2fd27a", "#4cc2ff"];
const PAD_L = 44, PAD_R = 10, PAD_T = 12, PAD_B = 24;

/** Frequency spectrum (dB) of the three axes, with the strongest peaks labelled and a readout under the pointer. */
export function SpectrumChart({ sp, maxHz }: { sp: DfSpectrum; maxHz: number }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const [size, setSize] = useState({ w: 0, h: 0 });
  const [hover, setHover] = useState<number | null>(null);

  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const ro = new ResizeObserver(() => setSize({ w: c.clientWidth, h: c.clientHeight }));
    ro.observe(c);
    return () => ro.disconnect();
  }, []);

  const hi = Math.min(maxHz, sp.freqs[sp.freqs.length - 1]);
  const n = sp.freqs.findIndex((f) => f > hi);
  const last = n < 0 ? sp.freqs.length : n;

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
    const pw = w - PAD_L - PAD_R, ph = h - PAD_T - PAD_B;
    let lo = Infinity, top = -Infinity;
    for (const arr of [sp.x, sp.y, sp.z]) for (let i = 1; i < last; i++) { lo = Math.min(lo, arr[i]); top = Math.max(top, arr[i]); }
    lo = Math.max(lo, top - 90);
    top += 4;
    const x = (f: number) => PAD_L + (f / hi) * pw;
    const y = (v: number) => PAD_T + (1 - (Math.max(v, lo) - lo) / (top - lo)) * ph;
    g.clearRect(0, 0, w, h);
    g.font = "11px system-ui, sans-serif";
    g.strokeStyle = line; g.fillStyle = dim;
    g.textAlign = "center"; g.textBaseline = "top";
    for (const f of ticks(0, hi, Math.max(3, Math.floor(pw / 80)))) {
      g.beginPath(); g.moveTo(x(f), PAD_T); g.lineTo(x(f), PAD_T + ph); g.stroke();
      g.fillText(`${f}`, x(f), PAD_T + ph + 5);
    }
    g.textAlign = "right"; g.textBaseline = "middle";
    for (const v of ticks(lo, top, 5)) {
      g.beginPath(); g.moveTo(PAD_L, y(v)); g.lineTo(PAD_L + pw, y(v)); g.stroke();
      g.fillText(`${v}`, PAD_L - 6, y(v));
    }
    g.textAlign = "left"; g.textBaseline = "alphabetic";
    g.fillText("Hz", PAD_L + pw - 14, PAD_T + ph + 20);
    g.fillText("dB", 6, PAD_T + 4);
    g.save();
    g.beginPath(); g.rect(PAD_L, PAD_T, pw, ph); g.clip();
    [sp.x, sp.y, sp.z].forEach((arr, k) => {
      g.strokeStyle = COLORS[k]; g.lineWidth = 1.3;
      g.beginPath();
      for (let i = 1; i < last; i++) (i === 1 ? g.moveTo : g.lineTo).call(g, x(sp.freqs[i]), y(arr[i]));
      g.stroke();
    });
    g.restore();
    g.fillStyle = text; g.textAlign = "center"; g.textBaseline = "bottom";
    for (const p of sp.peaks) {
      if (p.freq > hi) continue;
      const px = x(p.freq), py = Math.max(PAD_T + 12, y(p.db) - 2);
      g.beginPath(); g.arc(px, py + 2, 3, 0, Math.PI * 2); g.fill();
      g.fillText(`${Math.round(p.freq)} Hz`, px, py - 2);
    }
    if (hover !== null && hover >= 0 && hover <= hi) {
      g.strokeStyle = text; g.beginPath(); g.moveTo(x(hover), PAD_T); g.lineTo(x(hover), PAD_T + ph); g.stroke();
    }
  }, [sp, size, hi, last, hover]);

  const at = (e: React.PointerEvent) => {
    const r = e.currentTarget.getBoundingClientRect();
    return ((e.clientX - r.left - PAD_L) / (r.width - PAD_L - PAD_R)) * hi;
  };
  let readout = "";
  if (hover !== null) {
    const i = Math.min(last - 1, Math.max(0, Math.round(hover / (sp.freqs[1] || 1))));
    readout = `${fmtValue(sp.freqs[i])} Hz: X ${fmtValue(sp.x[i])}  Y ${fmtValue(sp.y[i])}  Z ${fmtValue(sp.z[i])} dB`;
  }
  return (
    <div className="spec-wrap">
      <canvas ref={ref} className="lchart" role="img" aria-label="Vibration spectrum" onPointerMove={(e) => setHover(at(e))} onPointerDown={(e) => setHover(at(e))} onPointerLeave={() => setHover(null)} />
      <div className="spec-read mono small">{readout || "Hover or tap for values"}</div>
    </div>
  );
}
