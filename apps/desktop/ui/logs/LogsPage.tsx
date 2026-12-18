import { useCallback, useEffect, useRef, useState } from "react";
import { ask, save } from "@tauri-apps/plugin-dialog";
import { api, type LogEntryInfo, type LogSnapshot, type TlogInfo, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { dialogFilters } from "../platform";

const fmtSize = (b: number) => (b >= 1048576 ? `${(b / 1048576).toFixed(1)} MB` : `${Math.max(1, Math.round(b / 1024))} KB`);
const pad = (n: number) => String(n).padStart(2, "0");

function stamp(utc: number): string {
  if (!utc) return "";
  const d = new Date(utc * 1000);
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}`;
}
const fileName = (e: LogEntryInfo) => {
  const d = e.time_utc ? new Date(e.time_utc * 1000) : null;
  const t = d ? `_${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}` : "";
  return `log_${e.id}${t}.bin`;
};

const when = (unix: number) => {
  const d = new Date(unix * 1000);
  return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}`;
};

/** Sessions this app recorded (`.tlog`): replay them through the whole app, or export for other tools. */
function Recordings() {
  const toast = useToast();
  const [list, setList] = useState<TlogInfo[] | null>(null);
  const [speed, setSpeed] = useState(1);
  const load = useCallback(() => api.tlogList().then(setList).catch(() => setList([])), []);
  useEffect(() => {
    load();
  }, [load]);

  const replay = (t: TlogInfo) => api.tlogReplay(t.name, speed).then(() => toast("ok", "Replaying — open Fly to watch"), (e) => toast("error", String(e)));
  const exportIt = async (t: TlogInfo) => {
    const path = await save({ defaultPath: t.name, filters: dialogFilters([{ name: "MAVLink telemetry log", extensions: ["tlog"] }]) });
    if (path) api.tlogExport(t.name, path).then(() => toast("ok", "Saved"), (e) => toast("error", String(e)));
  };
  const remove = async (t: TlogInfo) => {
    if (!(await ask(`Delete this recording (${t.name})?`, { title: "Delete recording", kind: "warning" }))) return;
    api.tlogDelete(t.name).then(load, (e) => toast("error", String(e)));
  };

  return (
    <div className="logs-body">
      <div className="logs-bar" style={{ paddingLeft: 0 }}>
        <b>Flight recordings</b>
        <span className="dim small">every connection is recorded here automatically</span>
        <div className="spacer" />
        <label className="dim small">
          Replay speed{" "}
          <select value={speed} onChange={(e) => setSpeed(Number(e.target.value))}>
            {[0.5, 1, 2, 4, 8].map((x) => <option key={x} value={x}>{x}x</option>)}
          </select>
        </label>
      </div>
      {list?.length ? (
        <table className="log-table">
          <thead>
            <tr><th>Recorded</th><th>Size</th><th /></tr>
          </thead>
          <tbody>
            {list.map((t) => (
              <tr key={t.name}>
                <td>{when(t.modified)}</td>
                <td className="num">{fmtSize(t.size)}</td>
                <td style={{ textAlign: "right", whiteSpace: "nowrap" }}>
                  <button className="primary" onClick={() => replay(t)}>Replay</button>{" "}
                  <button onClick={() => exportIt(t)}>Save…</button>{" "}
                  <button onClick={() => remove(t)}>Delete</button>
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      ) : (
        <div className="dim">{list ? "No recordings yet. Connect to a vehicle and the session is saved automatically." : ""}</div>
      )}
    </div>
  );
}

/** Onboard dataflash logs: list, download to a file, erase. */
export function LogsPage({ status, onView }: { status: VehicleStatus; onView: (path: string) => void }) {
  const toast = useToast();
  const [snap, setSnap] = useState<LogSnapshot | null>(null);
  const live = status.vehicle_alive;
  const armed = status.vehicle?.armed;
  const listedOnce = useRef(false);
  const [savedPath, setSavedPath] = useState<string | null>(null);

  const poll = useCallback(() => api.logState().then(setSnap).catch(() => setSnap(null)), []);

  // Poll while the page is open; faster while something is running.
  const busy = !!snap && (snap.listing || snap.download?.active);
  useEffect(() => {
    if (!live) return;
    poll();
    const id = setInterval(poll, busy ? 300 : 1500);
    return () => clearInterval(id);
  }, [live, busy, poll]);

  // First time on the page: fetch the list.
  useEffect(() => {
    if (live && !listedOnce.current && snap && !snap.listed && !snap.listing) {
      listedOnce.current = true;
      api.logList().catch((e) => toast("error", String(e)));
    }
  }, [live, snap, toast]);
  useEffect(() => {
    if (!live) listedOnce.current = false;
  }, [live]);

  const refresh = () => api.logList().then(poll, (e) => toast("error", String(e)));

  const download = async (e: LogEntryInfo) => {
    const path = await save({ defaultPath: fileName(e), filters: dialogFilters([{ name: "ArduPilot log", extensions: ["bin"] }]) });
    if (!path) return;
    setSavedPath(null);
    api.logDownload(e.id, path).then(() => (setSavedPath(path), poll()), (err) => toast("error", String(err)));
  };

  const erase = async () => {
    if (!(await ask("Erase ALL logs on the vehicle? This cannot be undone.", { title: "Erase logs", kind: "warning" }))) return;
    api.logErase().then(() => (toast("ok", "Logs erased"), poll()), (e) => toast("error", String(e)));
  };

  if (!live) {
    return (
      <div className="logs">
        <div className="tune-empty">Connect to the vehicle to see its logs.</div>
        <Recordings />
      </div>
    );
  }

  const dl = snap?.download;
  const pct = dl && dl.total ? Math.min(100, (dl.received / dl.total) * 100) : 0;
  const eta = dl && dl.rate > 0 ? Math.ceil((dl.total - dl.received) / dl.rate) : null;

  return (
    <div className="logs">
      <div className="logs-bar">
        <button onClick={refresh} disabled={!!busy}>{snap?.listing ? "Reading…" : "Refresh"}</button>
        <button onClick={erase} disabled={!!busy || !snap?.entries.length}>Erase all…</button>
        <div className="spacer" />
        {armed && <span className="tune-warn">Armed: the vehicle won't send logs while flying</span>}
      </div>
      <div className="logs-body">
        {dl && (dl.active || dl.error || dl.done) && (
          <div className={`log-dl ${dl.error ? "err" : dl.done ? "ok" : ""}`}>
            <div className="row" style={{ display: "flex", gap: 10, alignItems: "center" }}>
              <b>Log {dl.id}</b>
              <span className="dim small mono">
                {fmtSize(dl.received)} / {fmtSize(dl.total)}
                {dl.active && dl.rate > 0 ? ` · ${fmtSize(dl.rate)}/s` : ""}
                {dl.active && eta !== null ? ` · ${eta}s left` : ""}
              </span>
              <div style={{ flex: 1 }} />
              {dl.active && <button onClick={() => api.logCancel()}>Cancel</button>}
            </div>
            {dl.active && <div className="bar"><i style={{ width: `${pct}%` }} /></div>}
            {dl.done && <span className="ok-text">Saved. {savedPath && <button className="primary" onClick={() => onView(savedPath)}>Open in Log Viewer</button>}</span>}
            {dl.error && <span className="tune-err">{dl.error}</span>}
          </div>
        )}
        {snap?.error && <div className="tune-err">{snap.error}</div>}
        {snap?.entries.length ? (
          <table className="log-table">
            <thead>
              <tr><th>#</th><th>Date</th><th>Size</th><th /></tr>
            </thead>
            <tbody>
              {[...snap.entries].reverse().map((e) => (
                <tr key={e.id}>
                  <td className="num mono">{e.id}</td>
                  <td>{stamp(e.time_utc) || <span className="dim">no clock</span>}</td>
                  <td className="num">{fmtSize(e.size)}</td>
                  <td style={{ textAlign: "right" }}>
                    <button className="primary" onClick={() => download(e)} disabled={!!busy || !e.size}>Download</button>
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        ) : (
          <div className="dim">{snap?.listing ? "Reading the log list…" : snap?.listed ? "No logs on the vehicle." : ""}</div>
        )}
        <p className="dim small">Logs open in Mission Planner, MAVExplorer or UAV Log Viewer (plot.ardupilot.org). Slow radios take a long time: use USB or WiFi for big logs.</p>
      </div>
      <Recordings />
    </div>
  );
}
