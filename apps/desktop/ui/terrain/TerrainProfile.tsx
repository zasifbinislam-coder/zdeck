import { useEffect, useRef, useState } from "react";
import type { TerrainReport } from "../api";
import { fmtDist } from "../health/EnergyCard";

const H = 150;
const PAD = { l: 44, r: 10, t: 10, b: 22 };
const BAD_M = 10;

function ticks(lo: number, hi: number, n = 4) {
  const raw = (hi - lo) / n;
  const p = 10 ** Math.floor(Math.log10(raw || 1));
  const step = [1, 2, 5, 10].map((m) => m * p).find((s) => s >= raw) ?? raw;
  const out: number[] = [];
  for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) out.push(v);
  return out;
}

/**
 * Side view of the mission: ground (filled) and the drone's path (line) on one altitude axis,
 * distance along the route on x. Points under 10 m clearance are marked. Hover for values.
 */
export function TerrainProfile({ r }: { r: TerrainReport }) {
  const box = useRef<HTMLDivElement>(null);
  const [w, setW] = useState(560);
  const [hover, setHover] = useState<number | null>(null);
  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setW(Math.max(260, el.clientWidth)));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const p = r.profile;
  if (p.length < 2) return null;
  const dmax = p[p.length - 1][0] || 1;
  const lo = Math.min(...p.map((q) => q[2]));
  const hi = Math.max(...p.map((q) => Math.max(q[1], q[2])));
  const pad = Math.max(10, (hi - lo) * 0.08);
  const [y0, y1] = [lo - pad, hi + pad];
  const x = (d: number) => PAD.l + (d / dmax) * (w - PAD.l - PAD.r);
  const y = (a: number) => PAD.t + (1 - (a - y0) / (y1 - y0)) * (H - PAD.t - PAD.b);
  const ground = `M${x(p[0][0])},${y(y0)} ` + p.map((q) => `L${x(q[0]).toFixed(1)},${y(q[2]).toFixed(1)}`).join(" ") + ` L${x(dmax)},${y(y0)} Z`;
  const path = p.map((q, i) => `${i ? "L" : "M"}${x(q[0]).toFixed(1)},${y(q[1]).toFixed(1)}`).join(" ");
  const low = p.filter((q) => q[1] - q[2] < BAD_M);
  const h = hover != null ? p[hover] : null;

  const onMove = (e: React.MouseEvent<SVGSVGElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    const d = ((e.clientX - rect.left - PAD.l) / (w - PAD.l - PAD.r)) * dmax;
    let best = 0;
    for (let i = 1; i < p.length; i++) if (Math.abs(p[i][0] - d) < Math.abs(p[best][0] - d)) best = i;
    setHover(best);
  };

  return (
    <div className="tprof" ref={box}>
      <div className="tprof-legend">
        <span>
          <i className="sw sw-ground" /> Ground
        </span>
        <span>
          <i className="sw sw-path" /> Drone path
        </span>
        {low.length > 0 && (
          <span>
            <i className="sw sw-low" /> Under {BAD_M} m clearance
          </span>
        )}
        <span className="dim">metres above sea level</span>
      </div>
      <svg width={w} height={H} role="img" aria-label={`Terrain profile. ${r.message}`} onMouseMove={onMove} onMouseLeave={() => setHover(null)}>
        {ticks(y0, y1).map((v) => (
          <g key={v}>
            <line x1={PAD.l} x2={w - PAD.r} y1={y(v)} y2={y(v)} className="tprof-grid" />
            <text x={PAD.l - 6} y={y(v) + 4} textAnchor="end" className="tprof-axis">
              {Math.round(v)}
            </text>
          </g>
        ))}
        {ticks(0, dmax).map((d) => (
          <text key={d} x={x(d)} y={H - 6} textAnchor="middle" className="tprof-axis">
            {fmtDist(d)}
          </text>
        ))}
        <path d={ground} className="tprof-ground" />
        <path d={path} className="tprof-path" />
        {low.map((q, i) => (
          <circle key={i} cx={x(q[0])} cy={y(q[1])} r={4} className="tprof-low" />
        ))}
        {h && (
          <g>
            <line x1={x(h[0])} x2={x(h[0])} y1={PAD.t} y2={H - PAD.b} className="tprof-cross" />
            <circle cx={x(h[0])} cy={y(h[1])} r={4} className="tprof-dot" />
          </g>
        )}
      </svg>
      <div className="tprof-tip mono small">
        {h ? (
          <>
            at {fmtDist(h[0])}: drone {Math.round(h[1])} m · ground {Math.round(h[2])} m · <b>clearance {Math.round(h[1] - h[2])} m</b>
          </>
        ) : (
          <span className="dim">Hover the chart for heights along the route.</span>
        )}
      </div>
    </div>
  );
}

const LABEL = { ok: "Terrain OK", warn: "Low over terrain", bad: "Too low over terrain", collision: "Hits terrain", unknown: "Terrain not checked" } as const;

/** Debounced terrain check of a plan; null while there is nothing to check. */
export function useTerrain(plan: { home: unknown; items: unknown[] } | null, check: () => Promise<TerrainReport>, deps: unknown[]) {
  const [r, setR] = useState<TerrainReport | null>(null);
  useEffect(() => {
    if (!plan || !plan.items.length) return setR(null);
    let live = true;
    const h = setTimeout(() => check().then((x) => live && setR(x), () => live && setR(null)), 500);
    return () => {
      live = false;
      clearTimeout(h);
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, deps);
  return r;
}

export function TerrainChip({ r, onClick }: { r: TerrainReport; onClick?: () => void }) {
  return (
    <button className={`tchip tchip-${r.status}`} onClick={onClick} title={r.message}>
      {LABEL[r.status]}
      {r.min_clearance_m != null && <span className="mono"> · min {Math.round(r.min_clearance_m)} m</span>}
    </button>
  );
}
