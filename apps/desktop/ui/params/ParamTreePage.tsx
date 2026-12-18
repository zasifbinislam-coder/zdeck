import { useDeferredValue, useEffect, useMemo, useRef, useState } from "react";
import { api, type ParamRow, type ParamsSummary } from "../api";
import { useToast } from "../components/Toasts";
import { useFavorites } from "./favorites";
import { Row } from "./ParamsPage";
import { ancestors, buildTree, findNode, leafLabel, nodeOf, subtreeRows, type TNode } from "./paramTree";

/** Most parameters shown at once on the right; a whole-vehicle node would be a thousand editable rows. */
const MAX_ROWS = 400;

/**
 * Full parameter tree: every parameter, nested by the prefixes of its name (ATC > RAT > RLL > P), like
 * Mission Planner's tree view. The flat "Parameters" page stays; this is a second way to browse the same
 * rows and the same staged edits (Write / Discard act on both).
 */
export function ParamTreePage({ summary, rows }: { summary: ParamsSummary | null; rows: ParamRow[] }) {
  const toast = useToast();
  const { favs, toggle: toggleFav } = useFavorites();
  const [query, setQuery] = useState("");
  const [modifiedOnly, setModifiedOnly] = useState(false);
  const [open, setOpen] = useState<Set<string>>(new Set());
  const [selected, setSelected] = useState<string | null>(null);
  const [focus, setFocus] = useState<string | null>(null);
  const bodyRef = useRef<HTMLDivElement>(null);

  const deferred = useDeferredValue(query);
  const haystacks = useMemo(() => rows.map((r) => `${r.name} ${r.display_name ?? ""} ${r.description}`.toLowerCase()), [rows]);
  const filtered = useMemo(() => {
    const tokens = deferred.toLowerCase().split(/\s+/).filter(Boolean);
    return rows.filter((r, i) => (!modifiedOnly || r.status !== "clean") && tokens.every((t) => haystacks[i].includes(t)));
  }, [rows, haystacks, deferred, modifiedOnly]);
  const searching = deferred.trim() !== "" || modifiedOnly;

  const tree = useMemo(() => buildTree(filtered), [filtered]);
  const node = selected !== null ? findNode(tree, selected) : null;
  const shownRows = useMemo(() => (node ? subtreeRows(node) : []), [node]);

  // While searching, show every match: expand everything that survived the filter.
  const allPaths = useMemo(() => {
    const out: string[] = [];
    const walk = (n: TNode<ParamRow>) => {
      if (n.path !== "") out.push(n.path);
      n.children.forEach(walk);
    };
    walk(tree);
    return out;
  }, [tree]);
  const isOpen = (p: string) => searching || open.has(p);
  const toggle = (p: string) =>
    setOpen((s) => {
      const n = new Set(s);
      n.has(p) ? n.delete(p) : n.add(p);
      return n;
    });

  // Picking a parameter in the tree opens its node on the right and scrolls to it.
  useEffect(() => {
    if (!focus) return;
    const el = bodyRef.current?.querySelector<HTMLElement>(`[data-param="${CSS.escape(focus)}"]`);
    el?.scrollIntoView({ block: "center" });
  }, [focus, selected, shownRows]);

  // A selected node that disappeared (filter changed): clear it.
  useEffect(() => {
    if (selected !== null && !findNode(tree, selected)) setSelected(null);
  }, [tree, selected]);

  const pickNode = (path: string) => {
    setSelected(path);
    setFocus(null);
  };
  const pickParam = (name: string) => {
    const n = nodeOf(tree, name);
    if (!n) return;
    setSelected(n.path);
    setFocus(name);
    setOpen((s) => new Set([...s, ...ancestors(tree, n.path), n.path]));
  };

  const dirty = summary?.dirty ?? 0;
  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));
  const crumbs = node && node.path ? node.path.split("_") : [];

  return (
    <div className="params ptree-page">
      <div className="toolbar">
        <div className="search">
          <input
            placeholder="Search name or description"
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
        <span className="count">
          {filtered.length} / {rows.length}
        </span>
        <div className="spacer" />
        <button onClick={() => setOpen(new Set(allPaths))} disabled={!rows.length || searching}>
          Expand all
        </button>
        <button onClick={() => setOpen(new Set())} disabled={!rows.length || searching}>
          Collapse all
        </button>
        <button onClick={() => run(api.paramDiscard(null))} disabled={!dirty}>
          Discard
        </button>
        <button className={dirty ? "commit" : ""} onClick={() => run(api.paramCommit())} disabled={!dirty}>
          Write {dirty || ""} change{dirty === 1 ? "" : "s"}
        </button>
      </div>

      <div className="params-body">
        <nav className="ptree" aria-label="Parameter tree">
          {rows.length === 0 ? (
            <div className="empty">{summary?.progress.active ? "Waiting for parameters…" : "Connect to a vehicle to load parameters."}</div>
          ) : filtered.length === 0 ? (
            <div className="empty">No parameters match.</div>
          ) : (
            tree.children.map((c) => (
              <TreeNode key={c.path} n={c} depth={0} isOpen={isOpen} toggle={toggle} selected={selected} focus={focus} pickNode={pickNode} pickParam={pickParam} searching={searching} />
            ))
          )}
        </nav>

        <div className="table-wrap" ref={bodyRef}>
          {!node ? (
            <div className="empty big">{rows.length ? "Pick a group on the left to see its parameters." : ""}</div>
          ) : (
            <>
              <div className="ptree-head">
                <span className="ptree-crumbs">
                  {crumbs.map((c, i) => (
                    <span key={i}>
                      {i > 0 && <span className="dim"> › </span>}
                      {c}
                    </span>
                  ))}
                </span>
                <span className="count">{node.count} parameters</span>
                {node.count > MAX_ROWS && <span className="dim small">showing the first {MAX_ROWS}: pick a smaller group</span>}
              </div>
              <table className="ptable">
                <thead>
                  <tr>
                    <th style={{ width: "27%" }}>Name</th>
                    <th style={{ width: "17%" }}>Value</th>
                    <th style={{ width: "7%" }}>Units</th>
                    <th style={{ width: "12%" }}>Range</th>
                    <th>Description</th>
                    <th style={{ width: 56 }} />
                  </tr>
                </thead>
                <tbody>
                  {shownRows.slice(0, MAX_ROWS).map((r) => (
                    <Row key={r.name} row={r} fav={favs.has(r.name)} onFav={toggleFav} />
                  ))}
                </tbody>
              </table>
            </>
          )}
        </div>
      </div>
    </div>
  );
}

function TreeNode({
  n,
  depth,
  isOpen,
  toggle,
  selected,
  focus,
  pickNode,
  pickParam,
  searching,
}: {
  n: TNode<ParamRow>;
  depth: number;
  isOpen: (p: string) => boolean;
  toggle: (p: string) => void;
  selected: string | null;
  focus: string | null;
  pickNode: (p: string) => void;
  pickParam: (n: string) => void;
  searching: boolean;
}) {
  const expandable = n.children.length > 0 || n.rows.length > 0;
  const open = expandable && isOpen(n.path);
  const pad = { paddingLeft: 8 + depth * 14 };
  return (
    <div className="ptree-node">
      <div className={`ptree-row ${selected === n.path ? "sel" : ""}`} style={pad}>
        <button className="ghost chev" aria-label={open ? "Collapse" : "Expand"} aria-expanded={open} disabled={!expandable || searching} onClick={() => toggle(n.path)}>
          {open ? "▾" : "▸"}
        </button>
        <button className="ptree-label" onClick={() => pickNode(n.path)} title={n.path}>
          {n.dirty > 0 && <i className="dirty-dot" />}
          {n.label}
        </button>
        <span className="n">{n.count}</span>
      </div>
      {open && (
        <>
          {n.children.map((c) => (
            <TreeNode key={c.path} n={c} depth={depth + 1} isOpen={isOpen} toggle={toggle} selected={selected} focus={focus} pickNode={pickNode} pickParam={pickParam} searching={searching} />
          ))}
          {n.rows.map((r) => (
            <div key={r.name} className={`ptree-row leaf ${focus === r.name ? "sel" : ""}`} style={{ paddingLeft: 8 + (depth + 1) * 14 }}>
              <span className="chev-pad" />
              <button className="ptree-label" onClick={() => pickParam(r.name)} title={r.display_name ? `${r.name}: ${r.display_name}` : r.name}>
                {r.status !== "clean" && <i className="dirty-dot" />}
                {leafLabel(r.name)}
              </button>
              <span className="ptree-val mono dim">{r.pending ?? r.value}</span>
            </div>
          ))}
        </>
      )}
    </div>
  );
}
