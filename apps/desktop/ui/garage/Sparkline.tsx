import { useState } from "react";

export interface SparkPoint {
  t: number;
  v: number;
  label: string;
}

/**
 * One series over time with good / check / bad bands (e.g. battery resistance: < 15, < 30, ≥ 30).
 * The line wears the text color; status colors only tint the bands, which are also named
 * in the tooltip, so nothing relies on color alone. Hover any point for its value.
 */
export function Sparkline({ points, bands, unit, width = 220, height = 48 }: { points: SparkPoint[]; bands: [number, number]; unit: string; width?: number; height?: number }) {
  const [hover, setHover] = useState<number | null>(null);
  if (points.length < 2) {
    return <span className="dim small">{points.length ? `${points[0].v.toFixed(0)} ${unit} (one flight so far)` : "No measurements yet"}</span>;
  }
  const pad = { l: 2, r: 2, t: 4, b: 4 };
  const vmax = Math.max(bands[1] * 1.2, ...points.map((p) => p.v)) * 1.05;
  const x = (i: number) => pad.l + (i / (points.length - 1)) * (width - pad.l - pad.r);
  const y = (v: number) => pad.t + (1 - v / vmax) * (height - pad.t - pad.b);
  const d = points.map((p, i) => `${i ? "L" : "M"}${x(i).toFixed(1)},${y(p.v).toFixed(1)}`).join("");
  const band = (v: number) => (v < bands[0] ? "good" : v < bands[1] ? "check" : "bad");
  const last = points[points.length - 1];
  const h = hover != null ? points[hover] : null;

  return (
    <div className="spark">
      <svg width={width} height={height} viewBox={`0 0 ${width} ${height}`} role="img" aria-label={`Trend, latest ${last.v.toFixed(0)} ${unit}`} onMouseLeave={() => setHover(null)}>
        <rect className="band band-bad" x={0} y={0} width={width} height={y(bands[1])} />
        <rect className="band band-check" x={0} y={y(bands[1])} width={width} height={y(bands[0]) - y(bands[1])} />
        <rect className="band band-good" x={0} y={y(bands[0])} width={width} height={height - y(bands[0])} />
        <path d={d} className="spark-line" />
        <circle cx={x(points.length - 1)} cy={y(last.v)} r={4} className="spark-dot" />
        {hover != null && <circle cx={x(hover)} cy={y(points[hover].v)} r={4} className="spark-dot" />}
        {points.map((_, i) => (
          <rect
            key={i}
            x={x(i) - width / points.length / 2}
            y={0}
            width={Math.max(8, width / points.length)}
            height={height}
            fill="transparent"
            onMouseEnter={() => setHover(i)}
          />
        ))}
      </svg>
      <span className="spark-val">
        {h ? (
          <>
            <b>
              {h.v.toFixed(0)} {unit}
            </b>{" "}
            <span className="dim">
              {h.label} · {band(h.v)}
            </span>
          </>
        ) : (
          <>
            <b>
              {last.v.toFixed(0)} {unit}
            </b>{" "}
            <span className="dim">latest · {band(last.v)}</span>
          </>
        )}
      </span>
    </div>
  );
}
