import { useEffect, useMemo, useState } from "react";
import { api, type DiffEntry, type DiffKind, type DiffSource, type ParamRow } from "../api";
import { useToast } from "../components/Toasts";

const TABS: { kind: DiffKind; label: string }[] = [
  { kind: "changed", label: "Different" },
  { kind: "only_in_left", label: "Only on vehicle" },
  { kind: "only_in_right", label: "Only in other" },
];

export function DiffDialog({ source, rows, onClose }: { source: DiffSource; rows: ParamRow[]; onClose: () => void }) {
  const toast = useToast();
  const [entries, setEntries] = useState<DiffEntry[] | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [tab, setTab] = useState<DiffKind>("changed");
  const [selected, setSelected] = useState<Set<string>>(new Set());
  const [busy, setBusy] = useState(false);

  const readOnly = useMemo(() => new Set(rows.filter((r) => r.read_only).map((r) => r.name)), [rows]);
  const otherLabel = source.kind === "file" ? source.path.split(/[\\/]/).pop() : "Default";

  useEffect(() => {
    api.paramDiff(source).then(
      (d) => {
        setEntries(d);
        setSelected(new Set(d.filter((e) => e.kind === "changed" && !readOnly.has(e.name)).map((e) => e.name)));
      },
      (e) => setError(String(e)),
    );
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [source]);

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => e.key === "Escape" && onClose();
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [onClose]);

  const counts = useMemo(() => {
    const c: Record<DiffKind, number> = { changed: 0, only_in_left: 0, only_in_right: 0 };
    entries?.forEach((e) => c[e.kind]++);
    return c;
  }, [entries]);
  const shown = entries?.filter((e) => e.kind === tab) ?? [];
  const changed = entries?.filter((e) => e.kind === "changed") ?? [];

  const toggle = (name: string) =>
    setSelected((s) => {
      const n = new Set(s);
      n.has(name) ? n.delete(name) : n.add(name);
      return n;
    });

  const stageSelected = async () => {
    setBusy(true);
    let ok = 0;
    const failed: string[] = [];
    for (const e of changed) {
      if (!selected.has(e.name) || e.right === null) continue;
      try {
        await api.paramStage(e.name, e.right);
        ok++;
      } catch (err) {
        failed.push(`${e.name}: ${err}`);
      }
    }
    setBusy(false);
    toast(failed.length ? "warn" : "ok", `Staged ${ok} value${ok === 1 ? "" : "s"} from ${otherLabel}${failed.length ? ` · ${failed.length} failed (${failed[0]})` : ""}. Review, then Write.`);
    if (!failed.length) onClose();
  };

  return (
    <div className="modal-bg" onMouseDown={(e) => e.target === e.currentTarget && onClose()}>
      <div className="modal" role="dialog" aria-label="Parameter diff">
        <header>
          <h2>
            Vehicle vs <span className="mono">{otherLabel}</span>
          </h2>
          <button className="ghost" onClick={onClose} aria-label="Close">
            ×
          </button>
        </header>
        {error ? (
          <div className="empty big">{error}</div>
        ) : !entries ? (
          <div className="empty big">Comparing…</div>
        ) : (
          <>
            <div className="tabs">
              {TABS.map((t) => (
                <button key={t.kind} className={tab === t.kind ? "sel" : ""} onClick={() => setTab(t.kind)}>
                  {t.label} <span className="n">{counts[t.kind]}</span>
                </button>
              ))}
            </div>
            <div className="modal-body">
              {shown.length === 0 ? (
                <div className="empty">Nothing here.</div>
              ) : (
                <table className="ptable diff">
                  <thead>
                    <tr>
                      {tab === "changed" && (
                        <th style={{ width: 32 }}>
                          <input
                            type="checkbox"
                            checked={changed.every((e) => selected.has(e.name) || readOnly.has(e.name))}
                            onChange={(ev) =>
                              setSelected(new Set(ev.target.checked ? changed.filter((e) => !readOnly.has(e.name)).map((e) => e.name) : []))
                            }
                          />
                        </th>
                      )}
                      <th>Name</th>
                      <th>Vehicle</th>
                      <th>{otherLabel}</th>
                    </tr>
                  </thead>
                  <tbody>
                    {shown.map((e) => (
                      <tr key={e.name} className={tab === "changed" && selected.has(e.name) ? "st-modified" : ""}>
                        {tab === "changed" && (
                          <td>
                            <input
                              type="checkbox"
                              disabled={readOnly.has(e.name)}
                              checked={selected.has(e.name)}
                              onChange={() => toggle(e.name)}
                            />
                          </td>
                        )}
                        <td className="mono">{e.name}</td>
                        <td className="mono">{e.left ?? "—"}</td>
                        <td className="mono">{e.right ?? "—"}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              )}
            </div>
            <footer>
              <span className="dim">Staging marks values as unsaved edits; nothing is sent until you press Write.</span>
              <button onClick={onClose}>Close</button>
              <button className="commit" disabled={busy || ![...selected].length} onClick={stageSelected}>
                Stage {selected.size} from {otherLabel}
              </button>
            </footer>
          </>
        )}
      </div>
    </div>
  );
}
