import { useEffect, useRef, type PointerEvent as RPointerEvent } from "react";
import { api, type SphereFit } from "../api";

type P3 = [number, number, number];

/**
 * Live magnetometer sample cloud with the fitted sphere as wireframe. Points are pulled
 * incrementally from Rust (only new ones) and drawn on a canvas each animation frame.
 * Auto-rotates; drag to rotate manually.
 */
export function MagSphere({ samples, fit, size = 360 }: { samples: number; fit: SphereFit | null; size?: number }) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const pts = useRef<P3[]>([]);
  const fetching = useRef(false);
  const fitRef = useRef(fit);
  fitRef.current = fit;
  const view = useRef({ yaw: 0.6, pitch: 0.35, dragging: false, lastX: 0, lastY: 0, auto: true });

  // Pull new points whenever the sample count grows; reset when a new calibration starts.
  useEffect(() => {
    if (samples < pts.current.length) pts.current = [];
    if (samples <= pts.current.length || fetching.current) return;
    fetching.current = true;
    api
      .calibMagPoints(pts.current.length)
      .then((p) => (pts.current = pts.current.concat(p)))
      .catch(() => {})
      .finally(() => (fetching.current = false));
  }, [samples]);

  useEffect(() => {
    const cv = canvas.current!;
    const ctx = cv.getContext("2d")!;
    const dpr = window.devicePixelRatio || 1;
    cv.width = size * dpr;
    cv.height = size * dpr;
    ctx.scale(dpr, dpr);
    const css = getComputedStyle(document.documentElement);
    const accent = css.getPropertyValue("--accent").trim() || "#0ea5e9";
    const line = css.getPropertyValue("--line").trim() || "#223041";
    let raf = 0;
    let last = performance.now();

    const draw = (now: number) => {
      const dt = (now - last) / 1000;
      last = now;
      const v = view.current;
      if (v.auto && !v.dragging) v.yaw += dt * 0.35;

      const data = pts.current;
      const f = fitRef.current;
      let c: P3 = [0, 0, 0];
      let r = 1;
      if (f) {
        c = f.center;
        r = f.radius;
      } else if (data.length) {
        for (const p of data) for (let i = 0; i < 3; i++) c[i] += p[i] / data.length;
        r = Math.max(...data.map((p) => Math.hypot(p[0] - c[0], p[1] - c[1], p[2] - c[2])), 1);
      }
      const scale = (size * 0.4) / r;
      const [cy, sy, cp, sp] = [Math.cos(v.yaw), Math.sin(v.yaw), Math.cos(v.pitch), Math.sin(v.pitch)];
      // world (x fwd, y right, z down, NED-ish) → screen
      const project = (x: number, y: number, z: number) => {
        const x1 = x * cy - y * sy;
        const y1 = x * sy + y * cy;
        const zz = z * cp - x1 * sp;
        const depth = x1 * cp + z * sp;
        return [size / 2 + y1 * scale, size / 2 + zz * scale, depth] as const;
      };

      ctx.clearRect(0, 0, size, size);

      // fitted sphere wireframe: 3 latitude rings + 4 meridians
      ctx.strokeStyle = line;
      ctx.lineWidth = 1;
      const ring = (fn: (t: number) => P3) => {
        ctx.beginPath();
        for (let i = 0; i <= 64; i++) {
          const [x, y, z] = fn((i / 64) * Math.PI * 2);
          const [sx, sy2] = project(x, y, z);
          i ? ctx.lineTo(sx, sy2) : ctx.moveTo(sx, sy2);
        }
        ctx.stroke();
      };
      for (const lat of [-0.5, 0, 0.5]) {
        const rr = r * Math.cos(lat);
        const zz = r * Math.sin(lat);
        ring((t) => [rr * Math.cos(t), rr * Math.sin(t), zz]);
      }
      for (let m = 0; m < 4; m++) {
        const a = (m * Math.PI) / 4;
        ring((t) => [r * Math.cos(t) * Math.cos(a), r * Math.cos(t) * Math.sin(a), r * Math.sin(t)]);
      }

      // points, back to front
      const proj = data.map((p) => project(p[0] - c[0], p[1] - c[1], p[2] - c[2]));
      proj.sort((a, b) => a[2] - b[2]);
      ctx.fillStyle = accent;
      for (const [sx, sy2, d] of proj) {
        ctx.globalAlpha = 0.25 + 0.75 * Math.max(0, Math.min(1, (d / r + 1) / 2));
        ctx.fillRect(sx - 1.5, sy2 - 1.5, 3, 3);
      }
      ctx.globalAlpha = 1;
      if (!data.length) {
        ctx.fillStyle = "#7d8da1";
        ctx.font = "13px system-ui";
        ctx.textAlign = "center";
        ctx.fillText("Samples appear here while calibrating", size / 2, size / 2);
      }
      raf = requestAnimationFrame(draw);
    };
    raf = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(raf);
  }, [size]);

  const onDown = (e: RPointerEvent) => {
    const v = view.current;
    v.dragging = true;
    v.auto = false;
    v.lastX = e.clientX;
    v.lastY = e.clientY;
    (e.target as Element).setPointerCapture(e.pointerId);
  };
  const onMove = (e: RPointerEvent) => {
    const v = view.current;
    if (!v.dragging) return;
    v.yaw += (e.clientX - v.lastX) * 0.01;
    v.pitch = Math.max(-1.4, Math.min(1.4, v.pitch + (e.clientY - v.lastY) * 0.01));
    v.lastX = e.clientX;
    v.lastY = e.clientY;
  };
  const onUp = () => (view.current.dragging = false);

  return (
    <canvas
      ref={canvas}
      className="mag-sphere"
      style={{ width: size, height: size }}
      onPointerDown={onDown}
      onPointerMove={onMove}
      onPointerUp={onUp}
      onDoubleClick={() => (view.current.auto = true)}
      title="Drag to rotate · double-click to auto-rotate"
    />
  );
}
