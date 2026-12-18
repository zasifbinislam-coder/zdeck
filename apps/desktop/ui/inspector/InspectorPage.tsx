import { useEffect, useMemo, useRef, useState } from "react";
import { api, type InspectorRow, type VehicleStatus } from "../api";
import { PlotPanel, type Trace } from "./PlotPanel";

type Key = string;
const keyOf = (r: InspectorRow): Key => `${r.sys}:${r.comp}:${r.id}`;

/** Live view of every MAVLink message type on the link, with rate and the latest field values. */
export function InspectorPage({ status }: { status: VehicleStatus }) {
  const [rows, setRows] = useState<InspectorRow[]>([]);
  const [selRow, setSel] = useState<InspectorRow | null>(null);
  // The selection's own numbers (Hz, count) must follow the live list, not the row clicked.
  const sel = useMemo(() => (selRow ? rows.find((r) => keyOf(r) === keyOf(selRow)) ?? selRow : null), [rows, selRow]);
  const [fields, setFields] = useState<Record<string, unknown> | null>(null);
  const [paused, setPaused] = useState(false);
  const [q, setQ] = useState("");
  const live = status.connected;

  // ---- live plots: numeric fields picked with the chart button, sampled at 5 Hz
  const COLORS = ["#0ea5e9", "#22c55e", "#f59e0b", "#ef4444", "#a78bfa", "#14b8a6"];
  const [plots, setPlots] = useState<{ key: string; row: InspectorRow; field: string; color: string }[]>([]);
  const data = useRef(new Map<string, [number, number][]>());
  const t0 = useRef(performance.now());
  const [now, setNow] = useState(0);
  const togglePlot = (field: string) => {
    if (!sel) return;
    const key = `${sel.sys}:${sel.comp}:${sel.id}:${field}`;
    setPlots((p) => {
      if (p.some((x) => x.key === key)) return p.filter((x) => x.key !== key);
      const used = new Set(p.map((x) => x.color));
      return [...p, { key, row: sel, field, color: COLORS.find((c) => !used.has(c)) ?? COLORS[p.length % COLORS.length] }];
    });
  };
  const removePlot = (key: string) => setPlots((p) => p.filter((x) => x.key !== key));
  useEffect(() => {
    if (!live || plots.length === 0) return;
    let alive = true;
    const tick = async () => {
      const t = (performance.now() - t0.current) / 1000;
      const msgs = new Map<string, InspectorRow>();
      plots.forEach((p) => msgs.set(`${p.row.sys}:${p.row.comp}:${p.row.id}`, p.row));
      for (const [mk, row] of msgs) {
        try {
          const f = await api.inspectorMessage(row.sys, row.comp, row.id);
          if (!alive || !f) continue;
          for (const p of plots) {
            if (`${p.row.sys}:${p.row.comp}:${p.row.id}` !== mk) continue;
            const v = f[p.field];
            if (typeof v !== "number") continue;
            const arr = data.current.get(p.key) ?? [];
            arr.push([t, v]);
            while (arr.length && arr[0][0] < t - 35) arr.shift();
            data.current.set(p.key, arr);
          }
        } catch {
          /* not connected */
        }
      }
      if (alive) setNow(t);
    };
    const id = setInterval(tick, 200);
    return () => {
      alive = false;
      clearInterval(id);
    };
  }, [live, plots]);
  const traces: Trace[] = plots.map((p) => ({ key: p.key, label: `${p.row.name}.${p.field}`, color: p.color, points: data.current.get(p.key) ?? [] }));

  useEffect(() => {
    if (!live || paused) return;
    let alive = true;
    const tick = async () => {
      try {
        const r = await api.inspectorList();
        if (!alive) return;
        setRows(r);
        if (selRow) {
          const f = await api.inspectorMessage(selRow.sys, selRow.comp, selRow.id);
          if (alive) setFields(f);
        }
      } catch {
        /* not connected */
      }
    };
    tick();
    const id = setInterval(tick, 500);
    return () => {
      alive = false;
      clearInterval(id);
    };
  }, [live, paused, selRow]);

  const shown = useMemo(() => {
    const t = q.trim().toLowerCase();
    return t ? rows.filter((r) => r.name.toLowerCase().includes(t) || String(r.id) === t) : rows;
  }, [rows, q]);

  // Show the message's sender only when more than one system/component is on the link.
  const multi = useMemo(() => new Set(rows.map((r) => `${r.sys}:${r.comp}`)).size > 1, [rows]);

  if (!live) return <div className="tune-empty">Connect to see the MAVLink traffic.</div>;

  return (
    <div className="insp">
      <div className="insp-list">
        <div className="insp-tools">
          <input className="insp-q" type="search" placeholder="Filter messages…" value={q} onChange={(e) => setQ(e.target.value)} />
          <button className={paused ? "primary" : ""} onClick={() => setPaused(!paused)}>
            {paused ? "Resume" : "Pause"}
          </button>
          <button
            onClick={() => {
              api.inspectorClear().catch(() => {});
              setRows([]);
              setSel(null);
              setFields(null);
            }}
          >
            Clear
          </button>
        </div>
        <div className="insp-rows">
          <table className="insp-table">
            <thead>
              <tr>
                <th>Message</th>
                {multi && <th>From</th>}
                <th className="r">Hz</th>
                <th className="r">Count</th>
              </tr>
            </thead>
            <tbody>
              {shown.map((r) => (
                <tr
                  key={keyOf(r)}
                  className={`${sel && keyOf(sel) === keyOf(r) ? "sel" : ""} ${r.age_ms > 3000 ? "stale" : ""}`}
                  onClick={() => {
                    setSel(r);
                    setFields(null);
                  }}
                >
                  <td className="mono">
                    {r.name} <span className="dim small">{r.id}</span>
                  </td>
                  {multi && <td className="dim">{r.sys}:{r.comp}</td>}
                  <td className="r">{r.hz > 0 ? r.hz.toFixed(r.hz < 10 ? 1 : 0) : "–"}</td>
                  <td className="r">{r.count}</td>
                </tr>
              ))}
            </tbody>
          </table>
          {shown.length === 0 && <div className="dim" style={{ padding: 14 }}>{rows.length ? "No match." : "Waiting for messages…"}</div>}
        </div>
      </div>
      <div className="insp-detail">
        {plots.length > 0 && <PlotPanel traces={traces} now={now} onRemove={removePlot} />}
        {sel ? (
          <>
            <h3 className="mono">
              {sel.name} <span className="dim small">id {sel.id} · from {sel.sys}:{sel.comp} · {sel.hz > 0 ? `${sel.hz.toFixed(1)} Hz` : "idle"}</span>
            </h3>
            <div className="insp-fields mono">
              {fields ? (
                Object.entries(fields).map(([k, v]) => (
                  <FieldRow key={k} name={k} value={v} plotted={plots.some((p) => p.key === `${sel.sys}:${sel.comp}:${sel.id}:${k}`)} onPlot={typeof v === "number" ? () => togglePlot(k) : undefined} />
                ))
              ) : (
                <span className="dim">Loading…</span>
              )}
            </div>
          </>
        ) : (
          <div className="dim">Pick a message on the left to watch its fields.</div>
        )}
      </div>
    </div>
  );
}

/** char arrays arrive as number lists: show text when it looks like text (param_id, text…). */
function render(name: string, v: unknown): string {
  if (Array.isArray(v)) {
    if (v.length > 0 && v.every((x) => typeof x === "number" && x >= 0 && x < 256) && /id|text|name|string|callsign|vendor|product/i.test(name)) {
      const s = String.fromCharCode(...(v as number[]).filter((c) => c > 0));
      if (/^[\x20-\x7e]*$/.test(s)) return `"${s}"`;
    }
    return `[${v.map((x) => (typeof x === "number" ? fmt(x) : JSON.stringify(x))).join(", ")}]`;
  }
  if (typeof v === "number") return fmt(v);
  if (v !== null && typeof v === "object") {
    const o = v as Record<string, unknown>;
    // enums arrive as {"type": "NAME"}, bit flags as {"bits": n}
    if (typeof o.type === "string" && Object.keys(o).length === 1) return o.type;
    if (typeof o.bits === "number" && Object.keys(o).length === 1) return `${o.bits} (0x${o.bits.toString(16).toUpperCase()}, 0b${o.bits.toString(2)})`;
    return JSON.stringify(v);
  }
  return String(v);
}
const fmt = (n: number) => (Number.isInteger(n) ? String(n) : Number(n.toPrecision(7)).toString());

function FieldRow({ name, value, plotted, onPlot }: { name: string; value: unknown; plotted: boolean; onPlot?: () => void }) {
  return (
    <>
      <span className="k">
        {onPlot && (
          <button className={`ghost plot-btn ${plotted ? "on" : ""}`} title={plotted ? "Remove from plot" : "Plot this field"} aria-pressed={plotted} onClick={onPlot}>
            ▤
          </button>
        )}
        {name}
      </span>
      <span className="v">{render(name, value)}</span>
    </>
  );
}
