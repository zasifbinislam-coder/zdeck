import React, { memo, useDeferredValue, useEffect, useMemo, useRef, useState } from "react";
import { open, save } from "@tauri-apps/plugin-dialog";
import { api, type DiffSource, type ParamRow, type ParamsSummary } from "../api";
import { useToast } from "../components/Toasts";
import { DiffDialog } from "./DiffDialog";
import { dialogFilters } from "../platform";
import { useFavorites } from "./favorites";

const PARAM_FILTERS = [{ name: "Parameter files", extensions: ["param", "params", "parm", "txt"] }];

export function ParamsPage({ summary, rows }: { summary: ParamsSummary | null; rows: ParamRow[] }) {
  const toast = useToast();
  const [query, setQuery] = useState("");
  const [modifiedOnly, setModifiedOnly] = useState(false);
  const [favOnly, setFavOnly] = useState(false);
  const [nonDefault, setNonDefault] = useState(false);
  const { favs, toggle: toggleFav } = useFavorites();
  const hasDefaults = useMemo(() => rows.some((r) => r.default !== null), [rows]);
  const [group, setGroup] = useState<string | null>(null);
  const [diffSource, setDiffSource] = useState<DiffSource | null>(null);
  const [compareOpen, setCompareOpen] = useState(false);
  const searchRef = useRef<HTMLInputElement>(null);

  // Instant search: lowercase haystacks are rebuilt only when rows change; typing is deferred so
  // the input never waits on the table render.
  const deferredQuery = useDeferredValue(query);
  const haystacks = useMemo(
    () => rows.map((r) => `${r.name} ${r.display_name ?? ""} ${r.description} ${r.long_description}`.toLowerCase()),
    [rows],
  );
  const filtered = useMemo(() => {
    const tokens = deferredQuery.toLowerCase().split(/\s+/).filter(Boolean);
    return rows.filter(
      (r, i) =>
        (!modifiedOnly || r.status !== "clean") &&
        (!favOnly || favs.has(r.name)) &&
        (!nonDefault || (r.default !== null && Number(r.pending ?? r.value) !== r.default)) &&
        tokens.every((t) => haystacks[i].includes(t)),
    );
  }, [rows, haystacks, deferredQuery, modifiedOnly, favOnly, nonDefault, favs]);

  const groups = useMemo(() => {
    const m = new Map<string, ParamRow[]>();
    for (const r of filtered) {
      const g = m.get(r.group);
      g ? g.push(r) : m.set(r.group, [r]);
    }
    return [...m.entries()].sort(([a], [b]) => a.localeCompare(b));
  }, [filtered]);

  const visibleGroups = group ? groups.filter(([g]) => g === group) : groups;
  const searching = deferredQuery.trim() !== "" || modifiedOnly || favOnly || nonDefault;

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      const typing = (e.target as HTMLElement)?.tagName === "INPUT";
      if ((e.key === "f" && (e.metaKey || e.ctrlKey)) || (e.key === "/" && !typing)) {
        e.preventDefault();
        searchRef.current?.focus();
        searchRef.current?.select();
      }
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, []);

  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));

  const loadFile = async () => {
    const path = await open({ multiple: false, filters: dialogFilters(PARAM_FILTERS) });
    if (typeof path !== "string") return;
    try {
      const r = await api.paramLoadFile(path);
      const extra = [
        r.unknown.length && `${r.unknown.length} not on vehicle`,
        r.skipped.length && `${r.skipped.length} vehicle-specific skipped`,
        r.invalid.length && `${r.invalid.length} invalid`,
      ].filter(Boolean);
      toast(r.staged ? "ok" : "info", `Staged ${r.staged} change${r.staged === 1 ? "" : "s"} (${r.unchanged} identical)${extra.length ? " · " + extra.join(" · ") : ""}. Review, then Write.`);
      if (r.staged) setModifiedOnly(true);
    } catch (e) {
      toast("error", String(e));
    }
  };

  const saveFile = async () => {
    const px4 = summary?.autopilot === "Px4";
    const path = await save({
      defaultPath: px4 ? "vehicle.params" : "vehicle.param",
      filters: dialogFilters(px4
        ? [{ name: "QGC/PX4 params", extensions: ["params"] }, { name: "ArduPilot param", extensions: ["param"] }]
        : [{ name: "ArduPilot param", extensions: ["param"] }, { name: "QGC/PX4 params", extensions: ["params"] }]),
    });
    if (!path) return;
    run(api.paramSaveFile(path).then((n) => toast("ok", `Saved ${n} parameters to ${path}`)));
  };

  const loadMeta = async () => {
    const path = await open({ multiple: false, filters: dialogFilters([{ name: "Parameter metadata", extensions: ["xml"] }]) });
    if (typeof path !== "string") return;
    run(api.paramLoadMetadata(path).then((n) => toast("ok", `Loaded metadata for ${n} parameters`)));
  };

  const compareFile = async () => {
    setCompareOpen(false);
    const path = await open({ multiple: false, filters: dialogFilters(PARAM_FILTERS) });
    if (typeof path === "string") setDiffSource({ kind: "file", path });
  };

  const dirty = summary?.dirty ?? 0;
  const p = summary?.progress;
  const showProgress = p && (p.active || (!p.complete && p.total !== null && p.received < p.total));

  return (
    <div className="params">
      <div className="toolbar">
        <div className="search">
          <input
            ref={searchRef}
            placeholder="Search name or description  ( / )"
            value={query}
            onChange={(e) => setQuery(e.target.value)}
            onKeyDown={(e) => e.key === "Escape" && setQuery("")}
            spellCheck={false}
          />
          {query && (
            <button className="ghost clear" onClick={() => setQuery("")} aria-label="Clear search">
              ×
            </button>
          )}
        </div>
        <label className="toggle">
          <input type="checkbox" checked={modifiedOnly} onChange={(e) => setModifiedOnly(e.target.checked)} />
          Modified only
        </label>
        <label className="toggle" title="Only starred parameters">
          <input type="checkbox" checked={favOnly} onChange={(e) => setFavOnly(e.target.checked)} />
          ★ Favorites{favs.size ? ` (${favs.size})` : ""}
        </label>
        {hasDefaults && (
          <label className="toggle" title="Only parameters that differ from the firmware default">
            <input type="checkbox" checked={nonDefault} onChange={(e) => setNonDefault(e.target.checked)} />
            Changed from default
          </label>
        )}
        <span className="count">
          {filtered.length} / {rows.length}
        </span>
        <div className="spacer" />
        <button onClick={() => run(api.paramRequestAll())} disabled={p?.active}>
          Refresh
        </button>
        <button onClick={loadFile} disabled={!rows.length}>
          Load…
        </button>
        <button onClick={saveFile} disabled={!rows.length}>
          Save…
        </button>
        <div className="menu-wrap">
          <button onClick={() => setCompareOpen((o) => !o)} disabled={!rows.length}>
            Compare ▾
          </button>
          {compareOpen && (
            <div className="menu" onMouseLeave={() => setCompareOpen(false)}>
              <button onClick={compareFile}>With file…</button>
              <button
                onClick={() => {
                  setCompareOpen(false);
                  setDiffSource({ kind: "defaults" });
                }}
              >
                With defaults (metadata)
              </button>
            </div>
          )}
        </div>
        <button onClick={loadMeta} title="PX4 parameters.xml or ArduPilot apm.pdef.xml">
          Metadata…
        </button>
        <button onClick={() => run(api.paramDiscard(null))} disabled={!dirty}>
          Discard
        </button>
        <button className={dirty ? "commit" : ""} onClick={() => run(api.paramCommit())} disabled={!dirty}>
          Write {dirty || ""} change{dirty === 1 ? "" : "s"}
        </button>
      </div>

      {showProgress && p && (
        <div className={`progress ${p.active ? "" : "stalled"}`}>
          <div className="bar" style={{ width: p.total ? `${(100 * p.received) / p.total}%` : "0%" }} />
          <span>
            {p.active ? "Downloading parameters" : "Download incomplete"} {p.received}
            {p.total !== null && ` / ${p.total}`}
          </span>
        </div>
      )}

      <div className="params-body">
        <nav className="tree">
          <button className={group === null ? "sel" : ""} onClick={() => setGroup(null)}>
            <span>All</span>
            <span className="n">{filtered.length}</span>
          </button>
          {groups.map(([g, list]) => {
            const d = list.some((r) => r.status !== "clean");
            return (
              <button key={g} className={group === g ? "sel" : ""} onClick={() => setGroup(g === group ? null : g)}>
                <span>
                  {d && <i className="dirty-dot" />}
                  {g}
                </span>
                <span className="n">{list.length}</span>
              </button>
            );
          })}
          {group && !groups.some(([g]) => g === group) && <div className="empty">No matches in {group}</div>}
        </nav>

        <div className="table-wrap">
          {rows.length === 0 ? (
            <div className="empty big">
              {summary?.progress.active ? "Waiting for parameters…" : "Connect to a vehicle to load parameters."}
            </div>
          ) : visibleGroups.length === 0 ? (
            <div className="empty big">No parameters match “{deferredQuery}”.</div>
          ) : (
            <table className="ptable">
              <thead>
                <tr>
                  <th style={{ width: "17%" }}>Name</th>
                  <th style={{ width: "16%" }}>Value</th>
                  <th style={{ width: "7%" }}>Units</th>
                  <th style={{ width: "12%" }}>Range</th>
                  <th>Description</th>
                  <th style={{ width: 56 }} />
                </tr>
              </thead>
              {visibleGroups.map(([g, list]) => (
                <Group key={g} name={g} rows={list} favs={favs} onFav={toggleFav} defaultOpen={searching || group !== null || visibleGroups.length <= 3} />
              ))}
            </table>
          )}
        </div>
      </div>

      {diffSource && <DiffDialog source={diffSource} rows={rows} onClose={() => setDiffSource(null)} />}
    </div>
  );
}

function Group({ name, rows, defaultOpen, favs, onFav }: { name: string; rows: ParamRow[]; defaultOpen: boolean; favs: Set<string>; onFav: (n: string) => void }) {
  const [open, setOpen] = useState(defaultOpen);
  useEffect(() => setOpen(defaultOpen), [defaultOpen]);
  const dirty = rows.filter((r) => r.status !== "clean").length;
  return (
    <tbody className="group">
      <tr className="group-head" onClick={() => setOpen((o) => !o)}>
        <td colSpan={6}>
          <span className="chev">{open ? "▾" : "▸"}</span>
          {name}
          <span className="n">{rows.length}</span>
          {dirty > 0 && <span className="badge-mod">{dirty} modified</span>}
        </td>
      </tr>
      {open && rows.map((r) => <Row key={r.name} row={r} fav={favs.has(r.name)} onFav={onFav} />)}
    </tbody>
  );
}

export const Row = memo(function Row({ row, fav, onFav }: { row: ParamRow; fav: boolean; onFav: (n: string) => void }) {
  const toast = useToast();
  const shown = row.pending ?? row.value;
  const num = Number(shown);
  const outOfRange = (row.min !== null && num < row.min) || (row.max !== null && num > row.max);
  const enumLabel =
    row.values.find(([c]) => String(c) === shown)?.[1] ??
    (row.bits.length > 0 ? bitLabels(row.bits, num) : undefined);
  const range =
    row.min !== null || row.max !== null ? `${row.min ?? "−∞"} … ${row.max ?? "∞"}` : row.values.length ? `${row.values.length} options` : "";

  return (
    <tr className={`prow st-${row.status}`} data-param={row.name} title={row.error ?? undefined}>
      <td className="mono name">
        <button className={`ghost star ${fav ? "on" : ""}`} title={fav ? "Remove from favorites" : "Add to favorites"} aria-pressed={fav} onClick={() => onFav(row.name)}>
          {fav ? "★" : "☆"}
        </button>
        {row.name}
        {row.reboot_required && <span className="tag" title="Reboot required after change">⟳</span>}
        {row.read_only && <span className="tag">RO</span>}
      </td>
      <td>
        <ValueCell row={row} shown={shown} warn={outOfRange} />
        {row.pending !== null && <div className="was">was {row.value}</div>}
      </td>
      <td className="dim">{row.units}</td>
      <td className="dim mono small">
        {range}
        {row.default !== null && <div title="Firmware default">default {row.default}</div>}
      </td>
      <td className="desc" title={row.long_description || row.description}>
        {row.display_name && <b>{row.display_name}. </b>}
        {enumLabel && (row.values.length > 0 || row.bits.length > 0) && <span className="enum">{enumLabel} · </span>}
        {row.description}
      </td>
      <td className="actions">
        {row.default !== null && Number(row.pending ?? row.value) !== row.default && !row.read_only && (
          <button
            className="ghost"
            title={`Reset to default (${row.default})`}
            onClick={() => api.paramStage(row.name, String(row.default)).catch((e) => toast("error", String(e)))}
          >
            ⟲
          </button>
        )}
        {row.pending !== null && row.status !== "writing" && (
          <button className="ghost" title="Revert" onClick={() => api.paramDiscard(row.name).catch((e) => toast("error", String(e)))}>
            ↺
          </button>
        )}
        <button className="ghost" title="Re-read from vehicle" onClick={() => api.paramRead(row.name).catch((e) => toast("error", String(e)))}>
          ⤓
        </button>
      </td>
    </tr>
  );
});

function ValueCell({ row, shown, warn }: { row: ParamRow; shown: string; warn: boolean }) {
  const [draft, setDraft] = useState<string | null>(null);
  const [err, setErr] = useState<string | null>(null);
  const disabled = row.read_only || row.status === "writing";

  const stage = (v: string) =>
    api.paramStage(row.name, v).then(
      () => {
        setDraft(null);
        setErr(null);
      },
      (e) => setErr(String(e)),
    );

  if (row.bits.length > 0 && row.values.length === 0) {
    return <BitmaskCell row={row} shown={shown} disabled={disabled} stage={stage} err={err} />;
  }

  if (row.values.length > 0) {
    const known = row.values.some(([c]) => String(c) === shown);
    return (
      <select className="val" value={shown} disabled={disabled} onChange={(e) => stage(e.target.value)}>
        {!known && <option value={shown}>{shown} (custom)</option>}
        {row.values.map(([c, label]) => (
          <option key={c} value={String(c)}>
            {c}: {label}
          </option>
        ))}
      </select>
    );
  }

  const commit = () => {
    if (draft === null || draft.trim() === shown) return setDraft(null);
    stage(draft);
  };
  return (
    <>
      <input
        className={`val mono ${warn ? "warn" : ""} ${err ? "invalid" : ""}`}
        value={draft ?? shown}
        disabled={disabled}
        spellCheck={false}
        onChange={(e) => setDraft(e.target.value)}
        onBlur={commit}
        onKeyDown={(e) => {
          if (e.key === "Enter") (e.target as HTMLInputElement).blur();
          if (e.key === "Escape") {
            setDraft(null);
            setErr(null);
          }
        }}
      />
      {err && <div className="err">{err}</div>}
    </>
  );
}

const bitSet = (v: number, b: number) => Math.floor(v / 2 ** b) % 2 === 1;

/** "Roll, Yaw" for the bits that are on; "none" for 0. */
function bitLabels(bits: [number, string][], v: number): string {
  if (!Number.isFinite(v)) return "";
  const on = bits.filter(([b]) => bitSet(v, b)).map(([, l]) => l);
  return on.length ? on.join(", ") : "none";
}

/** Bitmask parameter: shows the number; click opens a checkbox list (like Mission Planner). */
function BitmaskCell({
  row,
  shown,
  disabled,
  stage,
  err,
}: {
  row: ParamRow;
  shown: string;
  disabled: boolean;
  stage: (v: string) => Promise<void>;
  err: string | null;
}) {
  const [open, setOpen] = useState(false);
  const [mask, setMask] = useState(0);
  const [pos, setPos] = useState<{ left: number; top: number; maxH: number }>({ left: 0, top: 0, maxH: 300 });
  const current = Number(shown);

  const openIt = (e: React.MouseEvent<HTMLButtonElement>) => {
    // Fixed position: the table's scroll container would clip an absolutely positioned popover.
    const r = e.currentTarget.getBoundingClientRect();
    const width = Math.min(320, window.innerWidth - 16);
    const below = window.innerHeight - r.bottom - 8;
    const above = r.top - 8;
    const useBelow = below >= 220 || below >= above;
    const room = Math.max(160, useBelow ? below : above);
    setPos({
      left: Math.max(8, Math.min(r.left, window.innerWidth - width - 8)),
      top: useBelow ? r.bottom + 4 : Math.max(8, r.top - 4 - Math.min(room, 420)),
      maxH: Math.min(room, 420),
    });
    setMask(Number.isFinite(current) ? current : 0);
    setOpen(true);
  };
  const toggle = (b: number) => setMask((m) => (bitSet(m, b) ? m - 2 ** b : m + 2 ** b));
  const all = row.bits.reduce((a, [b]) => a + 2 ** b, 0);

  return (
    <div className="bitmask">
      <button className={`val mono ${err ? "invalid" : ""}`} disabled={disabled} onClick={openIt} title="Choose options">
        {shown} ▾
      </button>
      {open && (
        <>
          <div className="bitmask-backdrop" onClick={() => setOpen(false)} />
          <div className="bitmask-pop" role="dialog" aria-label={`${row.name} options`} style={{ left: pos.left, top: pos.top, maxHeight: pos.maxH }}>
            <div className="bitmask-head">
              <b>{row.name}</b>
              <span className="mono dim">{mask}</span>
            </div>
            <div className="bitmask-list">
              {row.bits.map(([b, label]) => (
                <label key={b} className="bitmask-item">
                  <input type="checkbox" checked={bitSet(mask, b)} onChange={() => toggle(b)} />
                  <span>{label}</span>
                  <span className="dim small mono">bit {b}</span>
                </label>
              ))}
            </div>
            <div className="bitmask-foot">
              <button className="ghost" onClick={() => setMask(0)}>None</button>
              <button className="ghost" onClick={() => setMask(all)}>All</button>
              <span className="spacer" />
              <button onClick={() => setOpen(false)}>Cancel</button>
              <button
                className="primary"
                onClick={() => {
                  setOpen(false);
                  if (String(mask) !== shown) stage(String(mask));
                }}
              >
                Set
              </button>
            </div>
          </div>
        </>
      )}
    </div>
  );
}
