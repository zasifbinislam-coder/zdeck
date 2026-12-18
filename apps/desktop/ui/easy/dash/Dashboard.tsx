import { useCallback, useEffect, useRef, useState, type PointerEvent as RPointerEvent } from "react";
import type { FlightTelemetry, VehicleStatus } from "../../api";
import { BOXES, BOX_BY_ID } from "./boxes";
import { MAX_BOXES, MAX_PAGES, useDashLayout, type DashPage } from "./layout";

const clamp = (v: number, a: number, b: number) => Math.min(b, Math.max(a, v));

/**
 * Full-screen instrument dashboard: a vertical stack of pages made of meter boxes.
 * Swipe up/down (or scroll, arrow keys, the side arrows) to move between pages; swiping down on the
 * first page, Esc or the MAP button returns to the flight screen. `page` is 1-based.
 * EDIT lets the pilot choose, order and remove boxes per page, rename/add/delete pages; saved on this device.
 */
export function Dashboard({ t, status, page: pageProp, onPage, onClose }: { t: FlightTelemetry | null; status: VehicleStatus; page: number; onPage: (p: number) => void; onClose: () => void }) {
  const { layout, customized, commit, reset } = useDashLayout(status.vehicle?.class === "Plane");
  const n = layout.pages.length;
  const page = clamp(pageProp, 1, n);
  const cur = layout.pages[page - 1];
  const [edit, setEdit] = useState(false);
  const [adding, setAdding] = useState(false);
  const [sure, setSure] = useState<"" | "delete" | "reset">(""); // two-tap confirmation for destructive buttons
  useEffect(() => {
    if (!sure) return;
    const id = setTimeout(() => setSure(""), 3000);
    return () => clearTimeout(id);
  }, [sure]);

  const go = useCallback(
    (delta: number) => {
      const next = page + delta;
      if (next < 1) onClose();
      else if (next <= n) onPage(next);
    },
    [page, n, onPage, onClose],
  );

  // ---- layout edits (each saves at once) ----
  const patchPage = (fn: (p: DashPage) => DashPage) => commit({ pages: layout.pages.map((p, i) => (i === page - 1 ? fn(p) : p)) });
  const moveBox = (i: number, d: number) =>
    patchPage((p) => {
      const j = i + d;
      if (j < 0 || j >= p.boxes.length) return p;
      const boxes = [...p.boxes];
      [boxes[i], boxes[j]] = [boxes[j], boxes[i]];
      return { ...p, boxes };
    });
  const removeBox = (i: number) => patchPage((p) => ({ ...p, boxes: p.boxes.filter((_, k) => k !== i) }));
  const addBox = (id: string) => {
    patchPage((p) => (p.boxes.length >= MAX_BOXES ? p : { ...p, boxes: [...p.boxes, id] }));
    setAdding(false);
  };
  const rename = (name: string) => patchPage((p) => ({ ...p, name: name.slice(0, 24) }));
  const addPage = () => {
    if (n >= MAX_PAGES) return;
    commit({ pages: [...layout.pages, { id: `p${Date.now().toString(36)}`, name: `Page ${n + 1}`, boxes: [] }] });
    onPage(n + 1);
  };
  const deletePage = () => {
    if (n <= 1) return;
    if (sure !== "delete") return setSure("delete");
    setSure("");
    commit({ pages: layout.pages.filter((_, i) => i !== page - 1) });
    onPage(Math.max(1, page - 1));
  };
  const resetAll = () => {
    if (sure !== "reset") return setSure("reset");
    setSure("");
    reset();
    onPage(1);
  };

  // ---- drag to reorder (edit mode): grab the ⠿ grip, drop on another box ----
  const moveTo = (from: number, to: number) =>
    patchPage((p) => {
      if (from === to || to < 0 || to >= p.boxes.length) return p;
      const boxes = [...p.boxes];
      const [m] = boxes.splice(from, 1);
      boxes.splice(to, 0, m);
      return { ...p, boxes };
    });
  const moveToRef = useRef(moveTo);
  moveToRef.current = moveTo;
  const dragRef = useRef<{ from: number; to: number; sx: number; sy: number; rects: DOMRect[] } | null>(null);
  const [drag, setDrag] = useState<{ from: number; to: number; dx: number; dy: number } | null>(null);
  const startDrag = (e: RPointerEvent, from: number) => {
    const grid = (e.currentTarget as HTMLElement).closest(".dash-grid");
    if (!grid) return;
    e.preventDefault();
    const rects = [...grid.children].filter((c) => c.classList.contains("mslot")).map((c) => c.getBoundingClientRect());
    dragRef.current = { from, to: from, sx: e.clientX, sy: e.clientY, rects };
    setDrag({ from, to: from, dx: 0, dy: 0 });
  };
  const dragging = drag !== null;
  useEffect(() => {
    if (!dragging) return;
    const move = (e: PointerEvent) => {
      const d = dragRef.current;
      if (!d) return;
      const hit = d.rects.findIndex((r) => e.clientX >= r.left && e.clientX <= r.right && e.clientY >= r.top && e.clientY <= r.bottom);
      if (hit >= 0) d.to = hit;
      setDrag({ from: d.from, to: d.to, dx: e.clientX - d.sx, dy: e.clientY - d.sy });
    };
    const end = (ok: boolean) => {
      const d = dragRef.current;
      dragRef.current = null;
      setDrag(null);
      if (ok && d) moveToRef.current(d.from, d.to);
    };
    const up = () => end(true);
    const cancel = () => end(false);
    const key = (e: KeyboardEvent) => e.key === "Escape" && end(false);
    window.addEventListener("pointermove", move);
    window.addEventListener("pointerup", up);
    window.addEventListener("pointercancel", cancel);
    window.addEventListener("keydown", key, true);
    return () => {
      window.removeEventListener("pointermove", move);
      window.removeEventListener("pointerup", up);
      window.removeEventListener("pointercancel", cancel);
      window.removeEventListener("keydown", key, true);
    };
  }, [dragging]);

  // ---- gestures (off while editing) ----
  const swipe = useRef<{ x: number; y: number } | null>(null);
  const down = (e: RPointerEvent) => {
    if (edit || (e.target as HTMLElement).closest("button, input")) return;
    swipe.current = { x: e.clientX, y: e.clientY };
  };
  const up = (e: RPointerEvent) => {
    const d = swipe.current;
    swipe.current = null;
    if (!d) return;
    const dx = e.clientX - d.x;
    const dy = e.clientY - d.y;
    if (Math.abs(dy) > 48 && Math.abs(dy) > Math.abs(dx) * 1.3) go(dy < 0 ? 1 : -1);
  };

  const wheelAt = useRef(0);
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if ((e.target as HTMLElement | null)?.tagName === "INPUT") {
        if (e.key === "Enter" || e.key === "Escape") (e.target as HTMLElement).blur();
        return;
      }
      if (e.key === "Escape") return adding ? setAdding(false) : edit ? setEdit(false) : onClose();
      if (edit) return;
      if (e.key === "ArrowDown" || e.key === "PageDown") go(1);
      else if (e.key === "ArrowUp" || e.key === "PageUp") go(-1);
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [go, onClose, edit, adding]);

  /** Boxes in display order; while dragging, the grabbed one already sits in the cell it hovers over. */
  const shown = (boxes: string[], mine: boolean) => {
    const list = boxes.map((id, i) => ({ id, i }));
    if (drag && mine) {
      const [m] = list.splice(drag.from, 1);
      list.splice(drag.to, 0, m);
    }
    return list;
  };
  const available = BOXES.filter((b) => !cur.boxes.includes(b.id));
  const groups = ["Flight", "Power", "Navigation", "System"] as const;

  return (
    <div
      className={`dash ${edit ? "dash-editing" : ""}`}
      onPointerDown={down}
      onPointerUp={up}
      onPointerCancel={() => (swipe.current = null)}
      onWheel={(e) => {
        const now = Date.now();
        if (edit || Math.abs(e.deltaY) < 8 || now - wheelAt.current < 450) return;
        wheelAt.current = now;
        go(e.deltaY > 0 ? 1 : -1);
      }}
    >
      <div className="dash-head">
        {edit ? (
          <>
            <input className="dash-name" value={cur.name} onChange={(e) => rename(e.target.value)} maxLength={24} aria-label="Page name" spellCheck={false} />
            <span className="dash-edit-tools">
              <button onClick={() => setAdding(true)} disabled={cur.boxes.length >= MAX_BOXES || available.length === 0}>+ BOX</button>
              <button onClick={addPage} disabled={n >= MAX_PAGES}>+ PAGE</button>
              <button className={sure === "delete" ? "danger" : ""} onClick={deletePage} disabled={n <= 1}>{sure === "delete" ? "SURE?" : "DELETE PAGE"}</button>
              <button className={sure === "reset" ? "danger" : ""} onClick={resetAll} disabled={!customized}>{sure === "reset" ? "SURE?" : "RESET ALL"}</button>
              <button className="primary" onClick={() => { setEdit(false); setAdding(false); }}>DONE</button>
            </span>
          </>
        ) : (
          <>
            <button className="dash-back" onClick={onClose} aria-label="Back to the map">◂ MAP</button>
            <span className="dash-title">{cur.name}</span>
            <span className="dash-right">
              <button className="dash-editbtn" onClick={() => setEdit(true)}>✎ EDIT</button>
              <span className="dash-count">{String(page).padStart(2, "0")} / {String(n).padStart(2, "0")}</span>
            </span>
          </>
        )}
      </div>

      <div className="dash-view">
        <div className="dash-strip" style={{ transform: `translateY(${-(page - 1) * 100}%)` }}>
          {layout.pages.map((p, i) => {
            const mine = i === page - 1;
            const count = p.boxes.length;
            return (
              <div key={p.id} className="dash-page" aria-hidden={!mine}>
                <div className="dash-grid" data-n={Math.max(1, count)}>
                  {Math.abs(i - (page - 1)) <= 1 &&
                    shown(p.boxes, mine).map(({ id, i: bi }, pos) => {
                      const isDrag = drag && mine && drag.from === bi;
                      const style =
                        isDrag && dragRef.current
                          ? { transform: `translate(${drag.dx + dragRef.current.rects[drag.from].left - dragRef.current.rects[pos].left}px, ${drag.dy + dragRef.current.rects[drag.from].top - dragRef.current.rects[pos].top}px)` }
                          : undefined;
                      return (
                        <div key={id} className={`mslot ${isDrag ? "dragging" : ""}`} style={style}>
                          {BOX_BY_ID.get(id)?.render({ t, status })}
                          {edit && mine && (
                            <div className="edit-bar">
                              <button className="grip" onPointerDown={(e) => startDrag(e, bi)} aria-label="Drag to reorder" title="Drag to reorder">⠿</button>
                              <button onClick={() => moveBox(bi, -1)} disabled={bi === 0} aria-label="Move earlier">◂</button>
                              <button onClick={() => moveBox(bi, 1)} disabled={bi === p.boxes.length - 1} aria-label="Move later">▸</button>
                              <button className="x" onClick={() => removeBox(bi)} aria-label="Remove this box">✕</button>
                            </div>
                          )}
                        </div>
                      );
                    })}
                  {p.boxes.length === 0 && (
                    <p className="dash-empty">
                      This page is empty. {edit ? <>Tap <b>+ BOX</b> to add meter boxes.</> : <>Tap <b>✎ EDIT</b> to add meter boxes.</>}
                    </p>
                  )}
                </div>
              </div>
            );
          })}
        </div>
      </div>

      <nav className="dash-nav" aria-label="Dashboard pages">
        <button onClick={() => go(-1)} aria-label="Previous page">▲</button>
        {layout.pages.map((p, i) => (
          <button key={p.id} className={`dot ${i === page - 1 ? "sel" : ""}`} onClick={() => onPage(i + 1)} aria-label={p.name} title={p.name} />
        ))}
        <button onClick={() => go(1)} aria-label="Next page" disabled={page >= n}>▼</button>
      </nav>

      {adding && (
        <div className="dash-picker" onClick={() => setAdding(false)}>
          <div className="dash-picker-box" role="dialog" aria-modal onClick={(e) => e.stopPropagation()}>
            <header>
              <b>Add a meter box to “{cur.name}”</b>
              <button onClick={() => setAdding(false)} aria-label="Close">✕</button>
            </header>
            {available.length === 0 ? (
              <p className="dim">Every box is already on this page.</p>
            ) : (
              groups.map((g) => {
                const items = available.filter((b) => b.group === g);
                return (
                  items.length > 0 && (
                    <section key={g}>
                      <h4>{g}</h4>
                      <div className="dash-picker-grid">
                        {items.map((b) => (
                          <button key={b.id} onClick={() => addBox(b.id)}>{b.title}</button>
                        ))}
                      </div>
                    </section>
                  )
                );
              })
            )}
          </div>
        </div>
      )}
    </div>
  );
}
