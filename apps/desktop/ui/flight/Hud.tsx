import { useEffect, useRef } from "react";
import { telemetry } from "./telemetryStore";

/**
 * Primary Flight Display on a single <canvas>, drawn every animation frame (display refresh,
 * normally 60 Hz). The webview composites canvas 2D on the GPU. Telemetry arrives at ≤30 Hz;
 * each frame eases displayed values toward the latest sample (time-constant smoothing), so the
 * horizon moves continuously instead of stepping. Nothing here touches React state per frame.
 */

const C = {
  sky0: "#1b4f8a",
  sky1: "#3d86c6",
  ground0: "#6b4a2b",
  ground1: "#3e2a17",
  white: "#f8fafc",
  yellow: "#facc15",
  magenta: "#e879f9",
  tape: "rgba(8, 12, 18, 0.62)",
  tapeLine: "rgba(255,255,255,0.75)",
  box: "#05080c",
  green: "#22c55e",
  red: "#ef4444",
  dim: "rgba(255,255,255,0.55)",
};

interface Shown {
  roll: number;
  pitch: number;
  heading: number;
  speed: number;
  gs: number;
  alt: number;
  climb: number;
  bug: number;
}

/** Shortest signed angular difference b - a in degrees. */
const angDiff = (a: number, b: number) => ((((b - a) % 360) + 540) % 360) - 180;

/** `compact`: horizon, bank scale and compass only (no speed/altitude tapes), for the small attitude view on the flight screen. */
export function Hud({ useAirspeed = false, showFps = true, compact = false }: { useAirspeed?: boolean; showFps?: boolean; compact?: boolean }) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const opts = useRef({ useAirspeed, showFps, compact });
  opts.current = { useAirspeed, showFps, compact };

  useEffect(() => {
    const cv = canvas.current!;
    const ctx = cv.getContext("2d", { alpha: false })!;
    let w = 0;
    let h = 0;
    let dpr = 1;
    const resize = () => {
      dpr = window.devicePixelRatio || 1;
      const r = cv.getBoundingClientRect();
      w = Math.max(1, r.width);
      h = Math.max(1, r.height);
      cv.width = Math.round(w * dpr);
      cv.height = Math.round(h * dpr);
    };
    const ro = new ResizeObserver(resize);
    ro.observe(cv);
    resize();

    const s: Shown = { roll: 0, pitch: 0, heading: 0, speed: 0, gs: 0, alt: 0, climb: 0, bug: 0 };
    let last = performance.now();
    let frames = 0;
    let fpsT = last;
    let fps = 0;
    let raf = 0;

    const frame = (now: number) => {
      const dt = Math.min(0.1, (now - last) / 1000);
      last = now;
      frames++;
      if (now - fpsT >= 1000) {
        fps = (frames * 1000) / (now - fpsT);
        frames = 0;
        fpsT = now;
      }

      const t = telemetry.latest;
      if (t) {
        const k = 1 - Math.exp(-dt * 18); // ~55 ms time constant
        s.roll += angDiff(s.roll, t.roll) * k;
        s.pitch += (t.pitch - s.pitch) * k;
        s.heading = (s.heading + angDiff(s.heading, t.heading) * k + 360) % 360;
        const spd = opts.current.useAirspeed ? t.airspeed : t.groundspeed;
        s.speed += (spd - s.speed) * k;
        s.gs = opts.current.useAirspeed ? t.groundspeed : t.airspeed;
        s.alt += (t.alt_rel - s.alt) * k;
        s.climb += (t.climb - s.climb) * k;
        s.bug = t.nav.target_bearing;
      }

      // Hidden or collapsed (display: none) → skip; and one bad frame must never kill the loop for good.
      if (w >= 24 && h >= 24) {
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        try {
          draw(ctx, w, h, s, t, fps);
        } catch {
          /* drawn again next frame */
        }
      }
      raf = requestAnimationFrame(frame);
    };
    raf = requestAnimationFrame(frame);
    return () => {
      cancelAnimationFrame(raf);
      ro.disconnect();
    };
  }, []);

  function draw(ctx: CanvasRenderingContext2D, w: number, h: number, s: Shown, t: typeof telemetry.latest, fps: number) {
    const compassH = Math.max(34, h * 0.08);
    const ah = h - compassH; // attitude area height
    const cx = w / 2;
    const cy = ah / 2;
    const ppd = ah / 50; // pixels per degree of pitch (±25° visible)
    const font = (px: number, weight = 600) => `${weight} ${px}px ui-monospace, "SF Mono", Menlo, Consolas, monospace`;
    const fs = Math.max(11, Math.min(16, h / 36));

    // ---------- attitude ----------
    ctx.save();
    ctx.beginPath();
    ctx.rect(0, 0, w, ah);
    ctx.clip();
    ctx.translate(cx, cy);
    ctx.rotate((-s.roll * Math.PI) / 180);
    ctx.translate(0, s.pitch * ppd);
    const big = Math.hypot(w, h) * 2;
    let g = ctx.createLinearGradient(0, -ah, 0, 0);
    g.addColorStop(0, C.sky0);
    g.addColorStop(1, C.sky1);
    ctx.fillStyle = g;
    ctx.fillRect(-big, -big, big * 2, big);
    g = ctx.createLinearGradient(0, 0, 0, ah);
    g.addColorStop(0, C.ground0);
    g.addColorStop(1, C.ground1);
    ctx.fillStyle = g;
    ctx.fillRect(-big, 0, big * 2, big);
    ctx.strokeStyle = C.white;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-big, 0);
    ctx.lineTo(big, 0);
    ctx.stroke();

    // pitch ladder (every 5°, labels every 10°), only near the current pitch
    ctx.font = font(fs * 0.85);
    ctx.fillStyle = C.white;
    ctx.textBaseline = "middle";
    for (let p = -90; p <= 90; p += 5) {
      if (p === 0 || Math.abs(p - s.pitch) > 22) continue;
      const y = -p * ppd;
      const half = p % 10 === 0 ? w * 0.09 : w * 0.045;
      ctx.lineWidth = 1.5;
      ctx.setLineDash(p < 0 ? [6, 4] : []);
      ctx.beginPath();
      ctx.moveTo(-half, y);
      ctx.lineTo(half, y);
      // end ticks point toward the horizon
      const tick = p > 0 ? 6 : -6;
      ctx.moveTo(-half, y);
      ctx.lineTo(-half, y + tick);
      ctx.moveTo(half, y);
      ctx.lineTo(half, y + tick);
      ctx.stroke();
      if (p % 10 === 0) {
        ctx.textAlign = "right";
        ctx.fillText(String(Math.abs(p)), -half - 6, y);
        ctx.textAlign = "left";
        ctx.fillText(String(Math.abs(p)), half + 6, y);
      }
    }
    ctx.setLineDash([]);
    ctx.restore();

    // ---------- bank scale (rotates with the horizon), fixed roll pointer ----------
    const R = Math.min(w * 0.32, ah * 0.4);
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate((-s.roll * Math.PI) / 180);
    ctx.strokeStyle = C.white;
    ctx.fillStyle = C.white;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, R, (-150 * Math.PI) / 180, (-30 * Math.PI) / 180);
    ctx.stroke();
    for (const a of [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60]) {
      const len = Math.abs(a) % 30 === 0 ? 14 : 8;
      const rad = ((a - 90) * Math.PI) / 180;
      ctx.beginPath();
      ctx.moveTo(Math.cos(rad) * R, Math.sin(rad) * R);
      ctx.lineTo(Math.cos(rad) * (R + len), Math.sin(rad) * (R + len));
      ctx.stroke();
    }
    // zero mark: inverted triangle on the scale
    ctx.beginPath();
    ctx.moveTo(0, -R - 1);
    ctx.lineTo(-8, -R - 13);
    ctx.lineTo(8, -R - 13);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
    // fixed roll pointer (aircraft's up)
    ctx.fillStyle = C.yellow;
    ctx.beginPath();
    ctx.moveTo(cx, cy - R + 2);
    ctx.lineTo(cx - 9, cy - R + 16);
    ctx.lineTo(cx + 9, cy - R + 16);
    ctx.closePath();
    ctx.fill();
    // bank angle readout
    ctx.font = font(fs * 0.8);
    ctx.textAlign = "center";
    ctx.fillStyle = C.white;
    ctx.fillText(`${Math.abs(s.roll).toFixed(0)}°`, cx, cy - R + 30);

    // ---------- aircraft symbol ----------
    ctx.strokeStyle = C.box;
    ctx.lineWidth = 7;
    ctx.lineJoin = "round";
    const wing = w * 0.11;
    const drawSymbol = () => {
      ctx.beginPath();
      ctx.moveTo(cx - wing * 1.6, cy);
      ctx.lineTo(cx - wing * 0.6, cy);
      ctx.lineTo(cx - wing * 0.3, cy + wing * 0.25);
      ctx.moveTo(cx + wing * 1.6, cy);
      ctx.lineTo(cx + wing * 0.6, cy);
      ctx.lineTo(cx + wing * 0.3, cy + wing * 0.25);
      ctx.stroke();
    };
    drawSymbol();
    ctx.strokeStyle = C.yellow;
    ctx.lineWidth = 3.5;
    drawSymbol();
    ctx.fillStyle = C.yellow;
    ctx.beginPath();
    ctx.arc(cx, cy, 4, 0, Math.PI * 2);
    ctx.fill();

    // ---------- tapes ----------
    const tw = Math.max(64, w * 0.1);
    const vsiW = Math.max(26, w * 0.035);
    const tapeTop = ah * 0.12;
    const tapeH = ah * 0.76;
    if (!opts.current.compact) {
    tape(ctx, 8, tapeTop, tw, tapeH, s.speed, 8 * (ah / 600), 1, 5, "left", opts.current.useAirspeed ? "AS" : "GS", `${opts.current.useAirspeed ? "GS" : "AS"} ${s.gs.toFixed(1)}`, fs, font);
    tape(ctx, w - tw - vsiW - 14, tapeTop, tw, tapeH, s.alt, 4 * (ah / 600), 2, 10, "right", "ALT", `m rel`, fs, font);
    vsi(ctx, w - vsiW - 6, tapeTop, vsiW, tapeH, s.climb, fs, font);
    }

    // ---------- compass ribbon ----------
    compass(ctx, 0, ah, w, compassH, s.heading, t?.nav.valid ? s.bug : null, fs, font);

    // ---------- status overlays ----------
    ctx.textAlign = "left";
    ctx.font = font(fs);
    if (t && !opts.current.compact) {
      ctx.fillStyle = t.armed ? C.red : C.green;
      ctx.fillText(t.armed ? "ARMED" : "DISARMED", tw + 24, tapeTop - 4);
      ctx.fillStyle = C.white;
      ctx.fillText(t.mode, tw + 24, tapeTop + fs * 1.3);
      if (t.nav.valid && t.nav.wp_dist > 0) {
        ctx.textAlign = "right";
        ctx.fillStyle = C.magenta;
        ctx.fillText(`WP ${t.nav.wp_dist.toFixed(0)} m`, w - tw - vsiW - 24, tapeTop - 4);
      }
    }
    if (!t || !t.alive || telemetry.age > 3000) {
      ctx.fillStyle = "rgba(0,0,0,0.55)";
      ctx.fillRect(0, 0, w, h);
      ctx.fillStyle = C.red;
      ctx.font = font(fs * 1.6, 700);
      ctx.textAlign = "center";
      ctx.fillText("NO TELEMETRY", cx, cy);
    }
    if (opts.current.showFps) {
      ctx.font = font(10, 400);
      ctx.textAlign = "right";
      ctx.fillStyle = C.dim;
      ctx.fillText(`${fps.toFixed(0)} fps`, w - 6, ah - 8);
    }
  }

  return <canvas ref={canvas} className="hud" />;
}

type FontFn = (px: number, weight?: number) => string;

/** Vertical scrolling tape with a value box in the middle. */
function tape(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number,
  value: number,
  pxPerUnit: number,
  tickStep: number,
  labelStep: number,
  side: "left" | "right",
  title: string,
  footer: string,
  fs: number,
  font: FontFn,
) {
  const mid = y + h / 2;
  ctx.save();
  ctx.fillStyle = C.tape;
  ctx.fillRect(x, y, w, h);
  ctx.beginPath();
  ctx.rect(x, y, w, h);
  ctx.clip();
  ctx.strokeStyle = C.tapeLine;
  ctx.fillStyle = C.white;
  ctx.lineWidth = 1.5;
  ctx.font = font(fs * 0.85);
  ctx.textBaseline = "middle";
  const range = h / 2 / pxPerUnit;
  const start = Math.floor((value - range) / tickStep) * tickStep;
  for (let v = start; v <= value + range; v += tickStep) {
    const ty = mid - (v - value) * pxPerUnit;
    const major = Math.abs(v % labelStep) < 1e-6;
    const len = major ? 12 : 6;
    ctx.beginPath();
    if (side === "left") {
      ctx.moveTo(x + w - len, ty);
      ctx.lineTo(x + w, ty);
    } else {
      ctx.moveTo(x, ty);
      ctx.lineTo(x + len, ty);
    }
    ctx.stroke();
    if (major) {
      ctx.textAlign = side === "left" ? "right" : "left";
      ctx.fillText(String(Math.round(v)), side === "left" ? x + w - 16 : x + 16, ty);
    }
  }
  ctx.restore();

  // value box with pointer
  const bh = fs * 2;
  ctx.fillStyle = C.box;
  ctx.strokeStyle = C.white;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  if (side === "left") {
    ctx.moveTo(x, mid - bh / 2);
    ctx.lineTo(x + w - 8, mid - bh / 2);
    ctx.lineTo(x + w, mid);
    ctx.lineTo(x + w - 8, mid + bh / 2);
    ctx.lineTo(x, mid + bh / 2);
  } else {
    ctx.moveTo(x + w, mid - bh / 2);
    ctx.lineTo(x + 8, mid - bh / 2);
    ctx.lineTo(x, mid);
    ctx.lineTo(x + 8, mid + bh / 2);
    ctx.lineTo(x + w, mid + bh / 2);
  }
  ctx.closePath();
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = C.white;
  ctx.font = font(fs * 1.15, 700);
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(value.toFixed(Math.abs(value) < 100 ? 1 : 0), x + w / 2 + (side === "left" ? -4 : 4), mid);

  ctx.font = font(fs * 0.8);
  ctx.fillStyle = C.dim;
  ctx.fillText(title, x + w / 2, y - fs * 0.8);
  ctx.fillText(footer, x + w / 2, y + h + fs * 0.9);
}

/** Vertical speed indicator: ±10 m/s, compressed above 5. */
function vsi(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, climb: number, fs: number, font: FontFn) {
  const mid = y + h / 2;
  const half = h / 2 - 6;
  const map = (v: number) => {
    const a = Math.min(10, Math.abs(v));
    const f = a <= 5 ? (a / 5) * 0.7 : 0.7 + ((a - 5) / 5) * 0.3;
    return mid - Math.sign(v) * f * half;
  };
  ctx.fillStyle = C.tape;
  ctx.fillRect(x, y, w, h);
  ctx.strokeStyle = C.tapeLine;
  ctx.fillStyle = C.dim;
  ctx.lineWidth = 1;
  ctx.font = font(fs * 0.7, 400);
  ctx.textAlign = "left";
  ctx.textBaseline = "middle";
  for (const v of [-10, -5, -2, -1, 0, 1, 2, 5, 10]) {
    const ty = map(v);
    ctx.beginPath();
    ctx.moveTo(x, ty);
    ctx.lineTo(x + (v % 5 === 0 ? 10 : 5), ty);
    ctx.stroke();
    if (v !== 0 && Math.abs(v) % 5 === 0) ctx.fillText(String(Math.abs(v)), x + 12, ty);
  }
  ctx.strokeStyle = Math.abs(climb) > 0.2 ? C.yellow : C.white;
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(x + w, mid);
  ctx.lineTo(x + 2, map(climb));
  ctx.stroke();
  ctx.fillStyle = C.white;
  ctx.font = font(fs * 0.8);
  ctx.textAlign = "center";
  ctx.fillText(`${climb >= 0 ? "+" : ""}${climb.toFixed(1)}`, x + w / 2, y + h + fs * 0.9);
  ctx.fillStyle = C.dim;
  ctx.fillText("VS", x + w / 2, y - fs * 0.8);
}

/** Heading ribbon with heading box and waypoint bug. */
function compass(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, heading: number, bug: number | null, fs: number, font: FontFn) {
  const cx = x + w / 2;
  const ppd = w / 100; // ±50° visible
  ctx.fillStyle = "#070b10";
  ctx.fillRect(x, y, w, h);
  ctx.strokeStyle = C.tapeLine;
  ctx.fillStyle = C.white;
  ctx.lineWidth = 1.5;
  ctx.font = font(fs * 0.85);
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  const names: Record<number, string> = { 0: "N", 45: "NE", 90: "E", 135: "SE", 180: "S", 225: "SW", 270: "W", 315: "NW" };
  const start = Math.floor((heading - 52) / 5) * 5;
  for (let d = start; d <= heading + 52; d += 5) {
    const hdg = ((d % 360) + 360) % 360;
    const tx = cx + angDiff(heading, hdg) * ppd;
    const major = hdg % 15 === 0;
    ctx.beginPath();
    ctx.moveTo(tx, y);
    ctx.lineTo(tx, y + (major ? 10 : 5));
    ctx.stroke();
    if (hdg % 45 === 0) {
      ctx.fillStyle = hdg % 90 === 0 ? C.yellow : C.white;
      ctx.fillText(names[hdg], tx, y + 12);
      ctx.fillStyle = C.white;
    } else if (hdg % 15 === 0) {
      ctx.fillStyle = C.dim;
      ctx.fillText(String(hdg), tx, y + 12);
      ctx.fillStyle = C.white;
    }
  }
  if (bug !== null) {
    const d = angDiff(heading, bug);
    const bx = cx + Math.max(-50, Math.min(50, d)) * ppd;
    ctx.fillStyle = C.magenta;
    ctx.beginPath();
    ctx.moveTo(bx, y + 1);
    ctx.lineTo(bx - 7, y + 11);
    ctx.lineTo(bx + 7, y + 11);
    ctx.closePath();
    ctx.fill();
  }
  // heading box
  const bw = fs * 3.4;
  ctx.fillStyle = C.box;
  ctx.strokeStyle = C.white;
  ctx.fillRect(cx - bw / 2, y - fs * 1.7, bw, fs * 1.6);
  ctx.strokeRect(cx - bw / 2, y - fs * 1.7, bw, fs * 1.6);
  ctx.fillStyle = C.white;
  ctx.font = font(fs, 700);
  ctx.textBaseline = "middle";
  ctx.fillText(`${String(Math.round(heading) % 360).padStart(3, "0")}°`, cx, y - fs * 0.9);
}
