import { useEffect, useRef, useState } from "react";
import type { ParamRow } from "../api";
import { clamp, fallbackWin, include, isIntType, isStrayTouch, nudge, snap, stepFor, zoom, type Touch, type Win } from "./rangeMath";

const NUDGE_DELAY_MS = 450;
// How long a written value is shown before the vehicle's confirmation arrives. Slow links (a radio, an emulator)
// can take many seconds; falling back to the old number meanwhile looks like the write was lost.
const SENT_HOLD_MS = 20000;
// A slider unlocked by a tap locks itself again after this long without being touched.
const ARM_IDLE_MS = 6000;

/**
 * Slider + number box, with +/- nudge buttons and a zoomable slider window.
 * The slider writes on release (a drag would flood the vehicle with writes). "Finer" halves the slider
 * window around the current value so one pixel is a smaller change; "Wider" doubles it again.
 * Quick +/- presses are collected and sent as one write.
 */
export function TuneField({ row, original, onWrite }: { row: ParamRow; original: string; onWrite: (n: string, v: string) => Promise<unknown> }) {
  const cur = Number(row.value);
  const isInt = isIntType(row.ptype);
  const [draft, setDraft] = useState<string | null>(null);
  // Value sent but not yet confirmed by the vehicle: shown instead of the old one so the field does not snap back.
  const [sent, setSent] = useState<string | null>(null);
  const hard: Win | null = row.min !== null && row.max !== null && row.max > row.min ? { lo: row.min, hi: row.max } : null;
  const base: Win = hard ?? fallbackWin(Number.isFinite(cur) ? cur : 0);
  const [zoomed, setZoomed] = useState<Win | null>(null);
  // A value outside the window (typed, or changed elsewhere) stretches it instead of pinning the thumb.
  const win = Number.isFinite(cur) ? include(zoomed ?? base, cur) : (zoomed ?? base);
  const isToggle = row.values.length === 2 && row.max === 1;
  const shown = draft ?? sent ?? row.value;
  const step = stepFor(win, isInt);
  const busy = row.status === "writing";
  const changed = row.value !== original && Number(row.value) !== Number(original);
  const hasSlider = !(row.values.length > 0 && !isToggle) && !isToggle;
  const isZoomed = zoomed !== null && (zoomed.lo !== base.lo || zoomed.hi !== base.hi);

  const touch = useRef<Touch | null>(null);
  // Sliders start locked so a swipe that scrolls the page can never move one. A tap unlocks it; then dragging works.
  const [armed, setArmed] = useState(false);
  const input = useRef<HTMLInputElement | null>(null);
  const armTimer = useRef<number | null>(null);
  const keepArmed = () => {
    if (armTimer.current !== null) window.clearTimeout(armTimer.current);
    armTimer.current = window.setTimeout(() => setArmed(false), ARM_IDLE_MS);
  };
  const arm = () => {
    setArmed(true);
    keepArmed();
    window.setTimeout(() => input.current?.focus({ preventScroll: true }), 0);
  };
  useEffect(() => () => {
    if (armTimer.current !== null) window.clearTimeout(armTimer.current);
  }, []);
  const timer = useRef<number | null>(null);
  const latest = useRef<string | null>(null);
  const send = useRef<(v: string) => void>(() => {});

  const commit = (v: string) => {
    setDraft(null);
    latest.current = null;
    const n = Number(v);
    if (!Number.isFinite(n) || n === cur) {
      setSent(null);
      return;
    }
    setSent(String(n));
    onWrite(row.name, String(n));
  };
  send.current = commit;

  // The vehicle confirmed (or refused) the write: drop the optimistic value. Never hold it forever.
  useEffect(() => {
    if (sent === null) return;
    if (Number(row.value) === Number(sent) || row.error) setSent(null);
    const t = window.setTimeout(() => setSent(null), SENT_HOLD_MS);
    return () => window.clearTimeout(t);
  }, [sent, row.value, row.error]);

  // Leaving the page with a nudge still waiting must not silently lose it.
  useEffect(
    () => () => {
      if (timer.current !== null) window.clearTimeout(timer.current);
      if (latest.current !== null) send.current(latest.current);
    },
    [],
  );

  const press = (dir: 1 | -1) => {
    // Start from what the user last saw, not from a value the vehicle has not confirmed yet.
    const from = Number(draft ?? sent ?? row.value);
    if (!Number.isFinite(from)) return;
    const next = nudge(from, dir, step, hard);
    if (next === from) return;
    const text = String(next);
    latest.current = text;
    setDraft(text);
    if (timer.current !== null) window.clearTimeout(timer.current);
    timer.current = window.setTimeout(() => {
      timer.current = null;
      commit(text);
    }, NUDGE_DELAY_MS);
  };

  const fromWin = Number.isFinite(Number(shown)) ? Number(shown) : cur;
  const finer = () => Number.isFinite(fromWin) && setZoomed(zoom(win, fromWin, hard, 0.5, isInt));
  const wider = () => Number.isFinite(fromWin) && setZoomed(zoom(win, fromWin, hard, 2, isInt));
  const decimalsShown = (v: number) => String(snap(v, step));
  const atMin = hard !== null && Number(shown) <= hard.lo;
  const atMax = hard !== null && Number(shown) >= hard.hi;

  return (
    <div className={`tune-field ${busy ? "busy" : ""} ${hasSlider ? "has-slider" : ""}`}>
      <div className="tune-label">
        <span className="mono">{row.name}</span>
        {row.display_name && <span className="dim small"> {row.display_name}</span>}
      </div>
      {row.values.length > 0 && !isToggle ? (
        <select value={row.value} disabled={row.read_only} onChange={(e) => commit(e.target.value)}>
          {row.values.map(([c, l]) => (
            <option key={c} value={String(c)}>{c}: {l}</option>
          ))}
        </select>
      ) : isToggle ? (
        <input type="checkbox" checked={cur === 1} disabled={row.read_only} onChange={(e) => commit(e.target.checked ? "1" : "0")} />
      ) : (
        <>
          <div className="tune-slider">
            <div className="tune-slider-row">
              <button className="ghost tune-step" disabled={row.read_only || atMin} title={`− ${step}`} onClick={() => press(-1)}>
                −
              </button>
              <div className={`tune-range ${armed ? "armed" : "locked"}`}>
              <input
                ref={input}
                type="range"
                min={win.lo}
                max={win.hi}
                step={step}
                value={Number.isFinite(Number(shown)) ? clamp(Number(shown), win) : win.lo}
                disabled={row.read_only}
                onChange={(e) => setDraft(e.target.value)}
                onPointerDown={(e) => {
                  const el = e.currentTarget;
                  const r = el.getBoundingClientRect();
                  const frac = (Number(el.value) - win.lo) / (win.hi - win.lo || 1);
                  keepArmed();
                  // Unlocked: only an up/down swipe (a scroll) is ignored; the finger may start anywhere on the bar.
                  touch.current = e.pointerType === "mouse" ? null : { x0: e.clientX, y0: e.clientY, x1: e.clientX, y1: e.clientY, thumbX: armed ? e.clientX : r.left + frac * r.width };
                }}
                onPointerMove={(e) => {
                  if (touch.current) touch.current = { ...touch.current, x1: e.clientX, y1: e.clientY };
                }}
                onPointerUp={(e) => {
                  keepArmed();
                  const t = touch.current;
                  touch.current = null;
                  // Scrolling the page with a finger that happens to start on a slider must not change the value.
                  if (t && isStrayTouch({ ...t, x1: e.clientX, y1: e.clientY })) return setDraft(null);
                  commit((e.target as HTMLInputElement).value);
                }}
                onPointerCancel={() => {
                  touch.current = null;
                  setDraft(null);
                }}
                onBlur={() => setArmed(false)}
                onKeyUp={(e) => ["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", "Home", "End", "PageUp", "PageDown"].includes(e.key) && commit((e.target as HTMLInputElement).value)}
              />
              {!armed && !row.read_only && <div className="tune-lock" onClick={arm} title="Tap to unlock this slider" />}
              </div>
              <button className="ghost tune-step" disabled={row.read_only || atMax} title={`+ ${step}`} onClick={() => press(1)}>
                +
              </button>
            </div>
            <div className="tune-slider-meta dim small">
              <span className="mono">
                {decimalsShown(win.lo)} … {decimalsShown(win.hi)}
              </span>
              <span>step {step}</span>
              <span className={armed ? "tune-armed-hint" : ""}>{armed ? "drag to change" : "tap the bar to unlock"}</span>
              <button className="ghost" disabled={row.read_only} title="Halve the slider range around the current value for finer control" onClick={finer}>
                Finer
              </button>
              <button className="ghost" disabled={hard !== null && !isZoomed} title="Double the slider range" onClick={wider}>
                Wider
              </button>
              {isZoomed && (
                <button className="ghost" title="Back to the full range" onClick={() => setZoomed(null)}>
                  Full
                </button>
              )}
            </div>
          </div>
          <input
            className="mono tune-num"
            inputMode="decimal"
            value={shown}
            disabled={row.read_only}
            onChange={(e) => setDraft(e.target.value)}
            onBlur={() => draft !== null && commit(draft)}
            onKeyDown={(e) => e.key === "Enter" && (e.target as HTMLInputElement).blur()}
          />
        </>
      )}
      <span className="dim small tune-unit">{row.units ?? ""}</span>
      <button className="ghost tune-revert" disabled={!changed} title={`Back to ${original}`} onClick={() => onWrite(row.name, original)}>
        ↺
      </button>
      {row.error && <span className="tune-err small">{row.error}</span>}
    </div>
  );
}
