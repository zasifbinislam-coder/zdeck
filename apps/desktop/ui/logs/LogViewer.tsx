import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { open, save } from "@tauri-apps/plugin-dialog";
import { api, type DfCheck, type DfEvent, type DfFftSource, type DfNotchAdvice, type DfOverview, type DfSeries, type DfSpectrum } from "../api";
import { SpectrumChart } from "./SpectrumChart";
import { useToast } from "../components/Toasts";
import { dialogFilters } from "../platform";
import { Legend, LogChart, type ChartTrace } from "./LogChart";
import { PRESETS, panView, resolvePreset, traceKey, zoomView, type TraceSpec, type View } from "./viewMath";

const COLORS = ["#4cc2ff", "#ffb020", "#2fd27a", "#ff6b81", "#b48cff", "#ffe066", "#5eead4", "#ff9f5a"];
const MAX_TRACES = 8;
type Tab = "graph" | "analysis" | "fft" | "events" | "params";

const fmtSize = (b: number) => (b >= 1048576 ? `${(b / 1048576).toFixed(1)} MB` : `${Math.max(1, Math.round(b / 1024))} KB`);
const fmtDur = (s: number) => (s >= 3600 ? `${Math.floor(s / 3600)} h ${Math.floor((s % 3600) / 60)} min` : s >= 60 ? `${Math.floor(s / 60)} min ${Math.round(s % 60)} s` : `${s.toFixed(0)} s`);
const baseName = (p: string) => p.split(/[\\/]/).pop() ?? p;

/** DataFlash log viewer: open a `.bin`, graph any fields, see the auto-analysis, mode/event timeline and the parameters it flew with. */
export function LogViewer({ initialPath, onConsumed }: { initialPath: string | null; onConsumed: () => void }) {
  const toast = useToast();
  const [name, setName] = useState("");
  const [ov, setOv] = useState<DfOverview | null>(null);
  const [busy, setBusy] = useState(false);
  const [tab, setTab] = useState<Tab>("graph");
  const [specs, setSpecs] = useState<TraceSpec[]>([]);
  const [data, setData] = useState<Record<string, DfSeries>>({});
  const [view, setView] = useState<View>([0, 1]);
  const [separate, setSeparate] = useState(true);
  const [cursor, setCursor] = useState<number | null>(null);
  const [events, setEvents] = useState<DfEvent[]>([]);
  const [checks, setChecks] = useState<DfCheck[] | null>(null);
  const [params, setParams] = useState<[string, number][] | null>(null);
  const [picker, setPicker] = useState(true);
  const [find, setFind] = useState("");
  const [openMsg, setOpenMsg] = useState<string | null>(null);
  const [instPick, setInstPick] = useState<Record<string, number>>({});
  const chartBox = useRef<HTMLDivElement>(null);
  const reqId = useRef(0);

  const bounds: View = useMemo(() => (ov ? [ov.start_s, ov.start_s + Math.max(ov.duration_s, 0.1)] : [0, 1]), [ov]);
  const modes = useMemo(() => events.filter((e) => e.kind === "mode"), [events]);

  const field = useCallback((msg: string, f: string) => ov?.types.find((t) => t.name === msg)?.fields.find((x) => x.name === f), [ov]);
  const instances = useCallback((msg: string) => ov?.types.find((t) => t.name === msg)?.instances ?? [], [ov]);

  const openPath = useCallback(
    async (path: string) => {
      setBusy(true);
      try {
        const o = await api.dflogOpen(path);
        setOv(o);
        setName(o.name || baseName(path));
        setData({});
        setCursor(null);
        setChecks(null);
        setParams(null);
        setView([o.start_s, o.start_s + Math.max(o.duration_s, 0.1)]);
        const has = (m: string, f: string) => !!o.types.find((t) => t.name === m)?.fields.find((x) => x.name === f && x.plot);
        const inst = (m: string) => o.types.find((t) => t.name === m)?.instances ?? [];
        const first = PRESETS.map((p) => resolvePreset(p.traces, has, inst)).find((t) => t.length) ?? [];
        setSpecs(first);
        api.dflogEvents().then(setEvents, () => setEvents([]));
        api.dflogAnalyze().then(setChecks, () => setChecks([]));
        api.dflogParams().then(setParams, () => setParams([]));
      } catch (e) {
        toast("error", String(e));
      } finally {
        setBusy(false);
      }
    },
    [toast],
  );

  useEffect(() => {
    if (initialPath) {
      openPath(initialPath);
      onConsumed();
    }
  }, [initialPath, openPath, onConsumed]);

  const pick = async () => {
    const p = await open({ multiple: false, filters: dialogFilters([{ name: "ArduPilot DataFlash log", extensions: ["bin", "BIN"] }]) });
    if (typeof p === "string") openPath(p);
  };

  // Re-ask the backend for the visible window (zooming in gives real detail), a moment after the view settles.
  useEffect(() => {
    if (!ov || !specs.length) return;
    const id = ++reqId.current;
    const w = Math.max(400, (chartBox.current?.clientWidth ?? 800) * 2);
    const t = setTimeout(() => {
      const full = view[0] <= bounds[0] + 1e-6 && view[1] >= bounds[1] - 1e-6;
      api.dflogSeries(specs, full ? null : view, w).then(
        (res) => {
          if (id !== reqId.current) return;
          setData(Object.fromEntries(specs.map((s, i) => [traceKey(s), res[i]])));
        },
        (e) => toast("error", String(e)),
      );
    }, 100);
    return () => clearTimeout(t);
  }, [ov, specs, view, bounds, toast]);

  const traces: ChartTrace[] = specs.map((s, i) => ({
    key: traceKey(s),
    label: traceKey(s),
    unit: field(s.msg, s.field)?.unit ?? "",
    color: COLORS[i % COLORS.length],
    points: data[traceKey(s)]?.points ?? [],
  }));

  const toggle = (msg: string, f: string) => {
    const inst = instances(msg);
    const spec: TraceSpec = { msg, field: f, instance: inst.length ? (instPick[msg] ?? inst[0]) : null };
    const k = traceKey(spec);
    setSpecs((s) => {
      if (s.some((x) => traceKey(x) === k)) return s.filter((x) => traceKey(x) !== k);
      if (s.length >= MAX_TRACES) {
        toast("error", `At most ${MAX_TRACES} lines at once`);
        return s;
      }
      return [...s, spec];
    });
  };
  const applyPreset = (list: TraceSpec[]) => {
    const t = resolvePreset(list, (m, f) => !!field(m, f)?.plot, instances);
    if (!t.length) return toast("error", "This log has none of those fields");
    setSpecs(t);
  };

  const exportAs = async (kind: "kml" | "gpx" | "csv") => {
    const msg = specs.length ? specs[specs.length - 1].msg : null;
    if (kind === "csv" && !msg) return toast("error", "Add a field to the graph first: its message type is exported");
    const stem = name.replace(/\.[^.]+$/, "");
    const path = await save({ defaultPath: kind === "csv" ? `${stem}_${msg}.csv` : `${stem}.${kind}`, filters: dialogFilters([{ name: kind.toUpperCase(), extensions: [kind] }]) });
    if (path) api.dflogExport(kind, msg, path).then(() => toast("ok", "Saved"), (e) => toast("error", String(e)));
  };

  const zoom = (f: number) => setView((v) => zoomView(v, cursor !== null && cursor >= v[0] && cursor <= v[1] ? cursor : (v[0] + v[1]) / 2, f, bounds[0], bounds[1]));
  const shift = (dir: number) => setView((v) => panView(v, dir * (v[1] - v[0]) * 0.4, bounds[0], bounds[1]));
  const zoomed = ov && (view[0] > bounds[0] + 1e-6 || view[1] < bounds[1] - 1e-6);

  const shownTypes = useMemo(() => {
    const q = find.trim().toLowerCase();
    if (!ov) return [];
    return ov.types.filter((t) => !q || t.name.toLowerCase().includes(q) || t.fields.some((f) => f.name.toLowerCase().includes(q)));
  }, [ov, find]);

  if (!ov) {
    return (
      <div className="lv lv-empty">
        <div className="empty big">
          <p>Open a DataFlash log (<code>.bin</code>) to graph it, run the auto-analysis, and export the flight path.</p>
          <button className="primary" onClick={pick} disabled={busy}>{busy ? "Reading…" : "Open log file…"}</button>
          <p className="dim small">Download one from the Logs page first, or copy a <code>.bin</code> off the vehicle's SD card.</p>
        </div>
      </div>
    );
  }

  const worst = checks?.some((c) => c.status === "fail") ? "fail" : checks?.some((c) => c.status === "warn") ? "warn" : "good";

  return (
    <div className="lv">
      <div className="lv-bar">
        <button onClick={pick} disabled={busy}>Open…</button>
        <b className="lv-name" title={name}>{name}</b>
        <span className="dim small">
          {ov.vehicle}{ov.firmware ? ` · ${ov.firmware}` : ""} · {fmtDur(ov.duration_s)} · {fmtSize(ov.size)} · {ov.messages.toLocaleString()} messages
        </span>
        <div className="spacer" />
        <button onClick={() => exportAs("kml")} title="Flight path for Google Earth">KML</button>
        <button onClick={() => exportAs("gpx")} title="Flight path as a GPX track">GPX</button>
        <button onClick={() => exportAs("csv")} title="The message type of the last field you added, as CSV">CSV</button>
      </div>
      <nav className="setup-tabs">
        {(["graph", "analysis", "fft", "events", "params"] as Tab[]).map((t) => (
          <button key={t} className={tab === t ? "sel" : ""} onClick={() => setTab(t)}>
            {t === "graph" ? "Graph" : t === "analysis" ? "Analysis" : t === "fft" ? "Vibration FFT" : t === "events" ? "Timeline" : "Parameters"}
            {t === "analysis" && checks && worst !== "good" && <i className={`dot ${worst}`} />}
          </button>
        ))}
      </nav>

      {tab === "graph" && (
        <div className="lv-graph">
          {picker && (
            <aside className="lv-picker">
              <input placeholder="Find message or field" value={find} onChange={(e) => setFind(e.target.value)} spellCheck={false} />
              <div className="lv-list">
                {shownTypes.map((t) => {
                  const isOpen = openMsg === t.name || (!!find && shownTypes.length < 6);
                  return (
                    <div key={t.name} className="lv-msg">
                      <button className={`lv-msg-h ${isOpen ? "open" : ""}`} onClick={() => setOpenMsg(isOpen ? null : t.name)}>
                        <span>{isOpen ? "▾" : "▸"} {t.name}</span>
                        <span className="dim small">{t.count.toLocaleString()}</span>
                      </button>
                      {isOpen && (
                        <div className="lv-fields">
                          {t.instances.length > 1 && (
                            <div className="lv-inst">
                              {t.instances.map((i) => (
                                <button key={i} className={(instPick[t.name] ?? t.instances[0]) === i ? "sel" : ""} onClick={() => setInstPick((p) => ({ ...p, [t.name]: i }))}>
                                  #{i}
                                </button>
                              ))}
                            </div>
                          )}
                          {t.fields.filter((f) => f.plot).map((f) => {
                            const on = specs.some((s) => s.msg === t.name && s.field === f.name && (t.instances.length < 2 || s.instance === (instPick[t.name] ?? t.instances[0])));
                            return (
                              <button key={f.name} className={`lv-field ${on ? "on" : ""}`} onClick={() => toggle(t.name, f.name)}>
                                {f.name}
                                {f.unit && <span className="dim small"> {f.unit}</span>}
                              </button>
                            );
                          })}
                        </div>
                      )}
                    </div>
                  );
                })}
              </div>
            </aside>
          )}
          <section className="lv-main">
            <div className="lv-tools">
              <button className="ghost" onClick={() => setPicker((p) => !p)}>{picker ? "‹ Fields" : "Fields ›"}</button>
              {PRESETS.map((p) => (
                <button key={p.label} onClick={() => applyPreset(p.traces)}>{p.label}</button>
              ))}
              <div className="spacer" />
              <label className="toggle small">
                <input type="checkbox" checked={separate} onChange={(e) => setSeparate(e.target.checked)} /> Own scale per line
              </label>
              <button onClick={() => shift(-1)} aria-label="Earlier">◀</button>
              <button onClick={() => shift(1)} aria-label="Later">▶</button>
              <button onClick={() => zoom(2)} aria-label="Zoom in">＋</button>
              <button onClick={() => zoom(0.5)} aria-label="Zoom out">－</button>
              <button onClick={() => setView(bounds)} disabled={!zoomed}>Reset</button>
              <button onClick={() => setSpecs([])} disabled={!specs.length}>Clear</button>
            </div>
            <div className="lv-chart" ref={chartBox}>
              {specs.length ? (
                <LogChart traces={traces} view={view} bounds={bounds} onView={setView} modes={modes} separate={separate} cursor={cursor} onCursor={setCursor} />
              ) : (
                <div className="empty big">Pick fields on the left, or tap a preset above.</div>
              )}
            </div>
            <Legend traces={traces} cursor={cursor} onRemove={(k) => setSpecs((s) => s.filter((x) => traceKey(x) !== k))} />
            <div className="dim small lv-hint">
              Drag to move, scroll or pinch to zoom, tap for values. {data[traces[0]?.key]?.count ? `${data[traces[0].key].count.toLocaleString()} samples in view` : ""}
            </div>
          </section>
        </div>
      )}

      {tab === "analysis" && (
        <div className="lv-pane">
          {!checks ? <div className="dim">Analysing…</div> : (
            <>
              <div className="dim small" style={{ marginBottom: 8 }}>
                Vibration, board voltage and similar limits follow ArduPilot's own log analyzer. Lines marked <i>heuristic</i> are this app's own rules of thumb.
              </div>
              <table className="log-table lv-checks">
                <tbody>
                  {checks.map((c) => (
                    <tr key={c.name}>
                      <td><span className={`lv-status ${c.status}`}>{c.status === "good" ? "Good" : c.status === "warn" ? "Warning" : c.status === "fail" ? "Problem" : c.status === "info" ? "Info" : "No data"}</span></td>
                      <td><b>{c.name}</b>{c.heuristic && <span className="dim small"> (heuristic)</span>}</td>
                      <td>{c.detail}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </>
          )}
        </div>
      )}

      {tab === "fft" && <FftPane />}
      {tab === "events" && <EventsPane events={events} onJump={(t) => { setCursor(t); setTab("graph"); setView((v) => panView(v, t - (v[0] + v[1]) / 2, bounds[0], bounds[1])); }} />}
      {tab === "params" && <ParamsPane params={params} />}
    </div>
  );
}

/** Vibration spectrum from the log's raw sensor data, with a harmonic-notch starting point. */
function FftPane() {
  const toast = useToast();
  const [sources, setSources] = useState<DfFftSource[] | null>(null);
  const [src, setSrc] = useState("");
  const [win, setWin] = useState(1024);
  const [maxHz, setMaxHz] = useState(0);
  const [sp, setSp] = useState<DfSpectrum | null>(null);
  const [advice, setAdvice] = useState<DfNotchAdvice | null>(null);
  const [err, setErr] = useState("");
  const [busy, setBusy] = useState(false);

  useEffect(() => {
    api.dflogFftSources().then((s) => {
      setSources(s);
      setSrc((s.find((x) => !x.limited && x.id.startsWith("BGY")) ?? s.find((x) => !x.limited && x.id.includes("GY")) ?? s[0])?.id ?? "");
    }, () => setSources([]));
  }, []);
  useEffect(() => {
    if (!src) return;
    let live = true;
    setBusy(true);
    api.dflogFft(src, win).then(
      (r) => live && (setSp(r.spectrum), setAdvice(r.advice), setErr("")),
      (e) => live && (setSp(null), setAdvice(null), setErr(String(e))),
    ).finally(() => live && setBusy(false));
    return () => { live = false; };
  }, [src, win]);

  const stage = async () => {
    if (!advice) return;
    let ok = 0;
    const bad: string[] = [];
    for (const [n, v] of advice.params) {
      try { await api.paramStage(n, String(v)); ok++; } catch { bad.push(n); }
    }
    if (bad.length) toast("error", `${ok} staged. Could not stage ${bad.join(", ")}: connect to the vehicle and load its parameters first`);
    else toast("ok", `${ok} parameters staged: review and write them on the Parameters page`);
  };

  if (sources === null) return <div className="lv-pane dim">Looking for sensor data…</div>;
  if (!sources.length) return <div className="lv-pane">No usable sensor data in this log.</div>;
  const cur = sources.find((s) => s.id === src);
  const nyq = cur ? cur.sample_rate / 2 : 500;
  const hz = maxHz || nyq;
  const hasBatch = sources.some((s) => s.id.startsWith("BGY") || s.id.startsWith("GYR"));

  return (
    <div className="lv-pane">
      <div className="lv-tools">
        <label className="dim small">Sensor{" "}
          <select value={src} onChange={(e) => setSrc(e.target.value)}>
            {sources.map((s) => <option key={s.id} value={s.id}>{s.label} · {Math.round(s.sample_rate)} Hz</option>)}
          </select>
        </label>
        <label className="dim small">Window{" "}
          <select value={win} onChange={(e) => setWin(Number(e.target.value))}>
            {[256, 512, 1024, 2048, 4096, 8192].map((n) => <option key={n} value={n}>{n} samples</option>)}
          </select>
        </label>
        <label className="dim small">Up to{" "}
          <select value={maxHz} onChange={(e) => setMaxHz(Number(e.target.value))}>
            <option value={0}>Full ({Math.round(nyq)} Hz)</option>
            {[50, 100, 200, 400, 800].filter((n) => n < nyq).map((n) => <option key={n} value={n}>{n} Hz</option>)}
          </select>
        </label>
        {busy && <span className="dim small">Calculating…</span>}
      </div>
      {!hasBatch && (
        <div className="lv-note warn">
          This log only has the normal log rate ({cur ? `${Math.round(cur.sample_rate)} Hz` : "low"}), which cannot show motor vibration. To record the raw data for a good spectrum, set <code>INS_LOG_BAT_MASK</code> = 1, <code>INS_LOG_BAT_OPT</code> = 0 and reboot, then fly (hover is enough) and open the new log here.
        </div>
      )}
      {cur?.limited && hasBatch && <div className="lv-note warn">This sensor is only logged at the normal rate; pick a batch sampler sensor for motor vibration.</div>}
      {err && <div className="lv-note warn">{err}</div>}
      {sp && (
        <>
          <div className="lv-chart" style={{ minHeight: 260 }}>
            <SpectrumChart sp={sp} maxHz={hz} />
          </div>
          <div className="dim small">
            <span style={{ color: "#ff6b81" }}>■</span> X <span style={{ color: "#2fd27a" }}>■</span> Y <span style={{ color: "#4cc2ff" }}>■</span> Z · averaged over {sp.segments} windows · peaks: {sp.peaks.length ? sp.peaks.map((p) => `${Math.round(p.freq)} Hz (${Math.round(p.db)} dB)`).join(", ") : "none stand out"}
          </div>
        </>
      )}
      {advice && (
        <div className="lv-advice">
          <b>Harmonic notch filter: starting point</b>
          <table className="log-table">
            <tbody>
              {advice.params.map(([n, v]) => <tr key={n}><td className="mono">{n}</td><td className="num mono">{v}</td></tr>)}
            </tbody>
          </table>
          <ul className="dim small">{advice.notes.map((n, i) => <li key={i}>{n}</li>)}</ul>
          <button className="primary" onClick={stage}>Stage on the connected vehicle</button>
          <span className="dim small"> (nothing is written until you press Write on the Parameters page)</span>
        </div>
      )}
    </div>
  );
}

function EventsPane({ events, onJump }: { events: DfEvent[]; onJump: (t: number) => void }) {
  const [kind, setKind] = useState<"all" | DfEvent["kind"]>("all");
  const rows = events.filter((e) => kind === "all" || e.kind === kind);
  const label: Record<DfEvent["kind"], string> = { mode: "Mode", msg: "Message", err: "Error", event: "Event" };
  return (
    <div className="lv-pane">
      <div className="lv-tools">
        {(["all", "mode", "event", "err", "msg"] as const).map((k) => (
          <button key={k} className={kind === k ? "sel" : ""} onClick={() => setKind(k)}>{k === "all" ? "All" : label[k]}</button>
        ))}
        <span className="dim small">{rows.length} entries · tap one to see it on the graph</span>
      </div>
      <table className="log-table">
        <tbody>
          {rows.slice(0, 1500).map((e, i) => (
            <tr key={i} className="clickable" onClick={() => onJump(e.t)}>
              <td className="num mono">{e.t.toFixed(1)} s</td>
              <td className={`lv-kind ${e.kind}`}>{label[e.kind]}</td>
              <td>{e.text}</td>
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}

function ParamsPane({ params }: { params: [string, number][] | null }) {
  const [q, setQ] = useState("");
  const rows = (params ?? []).filter(([n]) => n.toLowerCase().includes(q.trim().toLowerCase()));
  return (
    <div className="lv-pane">
      <div className="lv-tools">
        <input placeholder="Search parameter" value={q} onChange={(e) => setQ(e.target.value)} spellCheck={false} />
        <span className="dim small">{params ? `${rows.length} of ${params.length} parameters the vehicle flew with` : "Loading…"}</span>
      </div>
      <table className="log-table">
        <tbody>
          {rows.slice(0, 2000).map(([n, v]) => (
            <tr key={n}><td className="mono">{n}</td><td className="num mono">{Number(v.toPrecision(7))}</td></tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}
