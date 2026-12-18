import { useRef, useState, type KeyboardEvent, type PointerEvent } from "react";

/**
 * Safety slider: the action fires only when the knob is dragged to the end. Releasing early
 * springs back. Keyboard: focus the knob and press → repeatedly (Home resets).
 */
export function SlideToConfirm({ label, onConfirm, tone = "danger", disabled = false }: { label: string; onConfirm: () => void; tone?: "danger" | "ok"; disabled?: boolean }) {
  const track = useRef<HTMLDivElement>(null);
  // Refs drive the gesture (pointer events can arrive faster than React re-renders on a slow
  // remote, and a stale `dragging`/`x` from a closure would drop the release); state only renders.
  const [x, setXState] = useState(0);
  const [dragging, setDraggingState] = useState(false);
  const xRef = useRef(0);
  const dragRef = useRef(false);
  const setX = (v: number) => {
    xRef.current = v;
    setXState(v);
  };
  const setDragging = (v: boolean) => {
    dragRef.current = v;
    setDraggingState(v);
  };
  const start = useRef({ px: 0, x: 0 });
  const knob = useRef<HTMLDivElement>(null);
  // Measured, not assumed: the knob is larger in Easy mode and on touch layouts (touch.css).
  const knobW = () => knob.current?.offsetWidth ?? 40;
  const max = () => (track.current ? track.current.clientWidth - knobW() - 4 : 200);

  const finish = (pos: number) => {
    setDragging(false);
    if (pos >= max() * 0.92) {
      setX(max());
      onConfirm();
      setTimeout(() => setX(0), 400);
    } else {
      setX(0);
    }
  };

  const down = (e: PointerEvent<HTMLDivElement>) => {
    if (disabled) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    start.current = { px: e.clientX, x: xRef.current };
    setDragging(true);
  };
  const move = (e: PointerEvent<HTMLDivElement>) => {
    if (!dragRef.current) return;
    setX(Math.max(0, Math.min(max(), start.current.x + e.clientX - start.current.px)));
  };
  const key = (e: KeyboardEvent) => {
    if (disabled) return;
    if (e.key === "ArrowRight") {
      e.preventDefault();
      const nx = Math.min(max(), xRef.current + max() / 4);
      nx >= max() * 0.92 ? finish(nx) : setX(nx);
    }
    if (e.key === "Home" || e.key === "ArrowLeft") setX(0);
  };

  const pct = max() > 0 ? x / max() : 0;
  return (
    <div ref={track} className={`slide slide-${tone} ${disabled ? "disabled" : ""}`} aria-disabled={disabled}>
      <div className="slide-fill" style={{ width: x + knobW() / 2 + 2, transition: dragging ? "none" : "width .25s" }} />
      <span className="slide-label" style={{ opacity: 1 - pct * 1.4 }}>
        {label} ›››
      </span>
      <div
        ref={knob}
        className="slide-knob"
        role="slider"
        aria-label={label}
        aria-valuemin={0}
        aria-valuemax={100}
        aria-valuenow={Math.round(pct * 100)}
        tabIndex={disabled ? -1 : 0}
        style={{ transform: `translateX(${x}px)`, transition: dragging ? "none" : "transform .25s" }}
        onPointerDown={down}
        onPointerMove={move}
        onPointerUp={() => dragRef.current && finish(xRef.current)}
        onPointerCancel={() => finish(0)}
        onKeyDown={key}
      >
        ⟫
      </div>
    </div>
  );
}
