import type { ReactNode } from "react";

export type Tone = "ok" | "warn" | "bad" | undefined;

const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v));
const polar = (cx: number, cy: number, r: number, deg: number): [number, number] => {
  const a = ((deg - 90) * Math.PI) / 180;
  return [cx + r * Math.cos(a), cy + r * Math.sin(a)];
};
/** SVG arc from angle a0 to a1 (degrees, 0 = top, clockwise). */
function arc(cx: number, cy: number, r: number, a0: number, a1: number) {
  const [x0, y0] = polar(cx, cy, r, a0);
  const [x1, y1] = polar(cx, cy, r, a1);
  return `M${x0.toFixed(2)} ${y0.toFixed(2)} A${r} ${r} 0 ${Math.abs(a1 - a0) > 180 ? 1 : 0} ${a1 > a0 ? 1 : 0} ${x1.toFixed(2)} ${y1.toFixed(2)}`;
}
/** Smallest "nice" scale maximum that fits `v`, so a dial isn't pinned at one end. */
export function niceMax(v: number, steps: number[]) {
  return steps.find((s) => v <= s * 0.92) ?? steps[steps.length - 1];
}
export const fmt = (v: number | null | undefined, d = 0) => (v == null || !Number.isFinite(v) ? "—" : v.toFixed(d));
export function fmtTime(s: number | null | undefined) {
  if (s == null || !Number.isFinite(s)) return "—";
  const m = Math.floor(s / 60);
  const h = Math.floor(m / 60);
  const ss = String(Math.floor(s % 60)).padStart(2, "0");
  return h ? `${h}:${String(m % 60).padStart(2, "0")}:${ss}` : `${m}:${ss}`;
}

/** A framed panel: the unit every dashboard page is made of. */
export function MeterBox({ title, tone, children, foot }: { title: string; tone?: Tone; children: ReactNode; foot?: ReactNode }) {
  return (
    <section className={`mbox ${tone ? `mbox-${tone}` : ""}`}>
      <header className="mbox-title">{title}</header>
      <div className="mbox-body">{children}</div>
      {foot && <footer className="mbox-foot">{foot}</footer>}
    </section>
  );
}

const SWEEP = 120; // dial runs from -120° to +120°

/** Round dial: arc fills with the value, big digital reading in the middle. */
export function ArcGauge({
  value, min = 0, max, unit, decimals = 0, tone, bipolar, ticks = 8, caption,
}: { value: number | null; min?: number; max: number; unit?: string; decimals?: number; tone?: Tone; bipolar?: boolean; ticks?: number; caption?: string }) {
  const f = value == null ? 0 : clamp((value - min) / (max - min), 0, 1);
  const a = -SWEEP + f * 2 * SWEEP;
  const zero = bipolar ? -SWEEP + clamp((0 - min) / (max - min), 0, 1) * 2 * SWEEP : -SWEEP;
  const [tx, ty] = polar(100, 100, 78, a);
  const tickEls = Array.from({ length: ticks + 1 }, (_, i) => {
    const ang = -SWEEP + (i / ticks) * 2 * SWEEP;
    const [x0, y0] = polar(100, 100, 90, ang);
    const [x1, y1] = polar(100, 100, 84, ang);
    return <line key={i} x1={x0} y1={y0} x2={x1} y2={y1} className="g-tick" />;
  });
  return (
    <svg viewBox="0 0 200 180" className={`gauge ${tone ? `g-${tone}` : ""}`} role="img" aria-label={caption}>
      <path d={arc(100, 100, 78, -SWEEP, SWEEP)} className="g-track" />
      {value != null && Math.abs(a - zero) > 0.5 && <path d={arc(100, 100, 78, Math.min(zero, a), Math.max(zero, a))} className="g-val" />}
      {tickEls}
      {value != null && <circle cx={tx} cy={ty} r="5" className="g-dot" />}
      <text x="100" y="104" className="g-num" textAnchor="middle">{fmt(value, decimals)}</text>
      {unit && <text x="100" y="124" className="g-unit" textAnchor="middle">{unit}</text>}
      <text x={polar(100, 100, 78, -SWEEP)[0] + 2} y="168" className="g-lim" textAnchor="start">{min}</text>
      <text x={polar(100, 100, 78, SWEEP)[0] - 2} y="168" className="g-lim" textAnchor="end">{max}</text>
    </svg>
  );
}

/** Rotating compass card with a fixed lubber line. */
export function Compass({ heading, bug }: { heading: number | null; bug?: number | null }) {
  const h = heading ?? 0;
  const marks = [];
  for (let d = 0; d < 360; d += 10) {
    const major = d % 30 === 0;
    const [x0, y0] = polar(100, 100, 86, d);
    const [x1, y1] = polar(100, 100, major ? 74 : 79, d);
    marks.push(<line key={d} x1={x0} y1={y0} x2={x1} y2={y1} className={major ? "g-tick g-major" : "g-tick"} />);
    if (major) {
      const label = d === 0 ? "N" : d === 90 ? "E" : d === 180 ? "S" : d === 270 ? "W" : String(d / 10);
      const [lx, ly] = polar(100, 100, 61, d);
      marks.push(
        <text key={`t${d}`} x={lx} y={ly} className={`g-card ${d % 90 === 0 ? "g-cardinal" : ""}`} textAnchor="middle" dominantBaseline="central" transform={`rotate(${d} ${lx} ${ly})`}>
          {label}
        </text>,
      );
    }
  }
  return (
    <svg viewBox="0 0 200 200" className="gauge gauge-sq" role="img" aria-label="Heading">
      <circle cx="100" cy="100" r="90" className="g-track" />
      <g transform={`rotate(${-h} 100 100)`}>
        {marks}
        {bug != null && <path d="M100 8 L106 18 L94 18 Z" className="g-bug" transform={`rotate(${bug} 100 100)`} />}
      </g>
      <path d="M100 4 L108 20 L92 20 Z" className="g-lubber" />
      <text x="100" y="106" className="g-num" textAnchor="middle">{heading == null ? "—" : `${Math.round(h)}°`}</text>
    </svg>
  );
}

/** Artificial horizon. */
export function Attitude({ roll, pitch }: { roll: number | null; pitch: number | null }) {
  const r = roll ?? 0;
  const p = clamp(pitch ?? 0, -45, 45);
  const k = 2.2; // px per degree of pitch
  const ladder = [-30, -20, -10, 10, 20, 30].map((d) => (
    <g key={d} transform={`translate(0 ${-d * k})`}>
      <line x1={d % 20 === 0 ? -22 : -14} x2={d % 20 === 0 ? 22 : 14} y1="0" y2="0" className="g-ladder" />
      <text x="46" y="3" className="g-lim" textAnchor="start">{Math.abs(d)}</text>
    </g>
  ));
  const rollTicks = [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60].map((d) => {
    const [x0, y0] = polar(100, 100, 90, d);
    const [x1, y1] = polar(100, 100, d % 30 === 0 ? 80 : 84, d);
    return <line key={d} x1={x0} y1={y0} x2={x1} y2={y1} className="g-tick g-major" />;
  });
  return (
    <svg viewBox="0 0 200 200" className="gauge gauge-sq" role="img" aria-label="Attitude">
      <defs>
        <clipPath id="att-clip"><circle cx="100" cy="100" r="84" /></clipPath>
      </defs>
      <g clipPath="url(#att-clip)">
        <g transform={`rotate(${-r} 100 100)`}>
          <g transform={`translate(0 ${p * k})`}>
            <rect x="-100" y="-200" width="400" height="300" className="att-sky" />
            <rect x="-100" y="100" width="400" height="300" className="att-ground" />
            <line x1="-100" y1="100" x2="300" y2="100" className="att-horizon" />
            <g transform="translate(100 100)">{ladder}</g>
          </g>
        </g>
      </g>
      <circle cx="100" cy="100" r="84" className="g-ring" />
      <g>{rollTicks}</g>
      <path d="M100 18 L106 30 L94 30 Z" className="g-lubber" transform={`rotate(${-r} 100 100)`} />
      <path d="M60 100 H88 M112 100 H140 M100 96 V104" className="att-craft" />
    </svg>
  );
}

/** Segmented bar, e.g. throttle or battery. */
export function SegBar({ value, max = 100, segments = 24, tone }: { value: number | null; max?: number; segments?: number; tone?: Tone }) {
  const lit = value == null ? 0 : Math.round(clamp(value / max, 0, 1) * segments);
  return (
    <div className={`segbar ${tone ? `g-${tone}` : ""}`} aria-hidden>
      {Array.from({ length: segments }, (_, i) => <i key={i} className={i < lit ? "on" : ""} />)}
    </div>
  );
}

/** One labelled digital reading. */
export function Tile({ label, value, unit, tone }: { label: string; value: string; unit?: string; tone?: Tone }) {
  return (
    <div className={`tile ${tone ? `g-${tone}` : ""}`}>
      <span className="tile-k">{label}</span>
      <span className="tile-v">{value}{unit && <small>{unit}</small>}</span>
    </div>
  );
}
