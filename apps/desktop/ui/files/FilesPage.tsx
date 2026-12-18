import { useCallback, useEffect, useRef, useState } from "react";
import { ask, open, save } from "@tauri-apps/plugin-dialog";
import { api, type FtpEntry, type FtpProgress, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

const ROOTS = [
  { path: "/", label: "Storage" },
  { path: "/APM", label: "APM" },
  { path: "/APM/scripts", label: "Lua scripts" },
  { path: "/APM/LOGS", label: "Logs" },
  { path: "@PARAM", label: "Parameters" },
  { path: "@SYS", label: "System" },
];

const join = (dir: string, name: string) => (dir.endsWith("/") ? dir + name : `${dir}/${name}`);
const parent = (p: string) => {
  if (p.startsWith("@")) return p.includes("/") ? p.slice(0, p.lastIndexOf("/")) : "/";
  const i = p.lastIndexOf("/");
  return i <= 0 ? "/" : p.slice(0, i);
};
const fmtSize = (n: number) => (n < 1024 ? `${n} B` : n < 1048576 ? `${(n / 1024).toFixed(1)} kB` : `${(n / 1048576).toFixed(1)} MB`);

/** Browse the vehicle's own storage over MAVLink (SD card, Lua scripts, logs, system files). */
export function FilesPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [dir, setDir] = useState("/");
  const [entries, setEntries] = useState<FtpEntry[] | null>(null);
  const [err, setErr] = useState<string | null>(null);
  const [prog, setProg] = useState<FtpProgress | null>(null);
  const [busy, setBusy] = useState(false);
  const [newDir, setNewDir] = useState<string | null>(null);
  const live = useRef(true);
  useEffect(() => () => { live.current = false; }, []);

  const load = useCallback(async (d: string) => {
    setBusy(true);
    setErr(null);
    try {
      const l = await api.ftpList(d);
      if (!live.current) return;
      setEntries(l);
      setDir(d);
    } catch (e) {
      if (live.current) { setErr(String(e)); setEntries([]); }
    } finally {
      if (live.current) setBusy(false);
    }
  }, []);

  useEffect(() => {
    if (status.vehicle_alive) load("/");
  }, [status.vehicle_alive, load]);

  // Poll progress while an operation runs.
  useEffect(() => {
    if (!busy) return;
    const t = setInterval(() => api.ftpProgress().then((p) => live.current && setProg(p)).catch(() => {}), 300);
    return () => clearInterval(t);
  }, [busy]);

  const run = async (what: string, f: () => Promise<unknown>, after?: () => void) => {
    setBusy(true);
    try {
      await f();
      toast("ok", what);
      after?.();
    } catch (e) {
      toast("error", String(e));
    } finally {
      if (live.current) setBusy(false);
    }
  };

  const download = async (e: FtpEntry) => {
    const dest = await save({ defaultPath: e.name });
    if (!dest) return;
    await run(`Saved ${e.name}`, () => api.ftpDownload(join(dir, e.name), dest));
  };
  const upload = async () => {
    const src = await open({ multiple: false });
    if (typeof src !== "string") return;
    const name = src.split(/[\\/]/).pop()?.replace(/^.*%2F/, "") || "file";
    const target = join(dir, name);
    if (entries?.some((x) => x.name === name) && !(await ask(`${name} already exists on the vehicle. Replace it?`, { title: "Replace file", kind: "warning" }))) return;
    await run(`Sent ${name}`, () => api.ftpUpload(src, target), () => load(dir));
  };
  const remove = async (e: FtpEntry) => {
    if (!(await ask(`Delete ${e.name} from the vehicle? This cannot be undone.`, { title: "Delete", kind: "warning" }))) return;
    await run(`Deleted ${e.name}`, () => api.ftpDelete(join(dir, e.name), e.is_dir), () => load(dir));
  };
  const mkdir = async () => {
    const name = (newDir ?? "").trim();
    if (!name || /[\\/]/.test(name)) return toast("warn", "Folder names cannot be empty or contain slashes");
    setNewDir(null);
    await run(`Created ${name}`, () => api.ftpMkdir(join(dir, name)), () => load(dir));
  };

  if (!status.vehicle_alive) return <div className="tune-empty">Connect to the vehicle to browse its files.</div>;
  const armed = status.vehicle?.armed;
  const pct = prog && prog.total > 0 ? Math.min(100, Math.round((prog.done / prog.total) * 100)) : null;
  const writable = !dir.startsWith("@");

  return (
    <div className="files">
      <div className="files-bar">
        {ROOTS.map((r) => (
          <button key={r.path} className={dir === r.path ? "sel" : ""} onClick={() => load(r.path)} disabled={busy}>{r.label}</button>
        ))}
        <div className="spacer" />
        <button onClick={() => load(dir)} disabled={busy}>Refresh</button>
        <button onClick={upload} disabled={busy || !writable || armed}>Upload…</button>
        <button onClick={() => setNewDir(newDir === null ? "" : null)} disabled={busy || !writable || armed}>New folder</button>
      </div>
      <div className="files-path">
        <button onClick={() => load(parent(dir))} disabled={busy || dir === "/"} aria-label="Up one folder">↑ Up</button>
        <code>{dir}</code>
        {armed && <span className="tune-warn">Armed: files are read-only</span>}
      </div>
      {newDir !== null && (
        <div className="files-path">
          <input autoFocus value={newDir} onChange={(e) => setNewDir(e.target.value)} onKeyDown={(e) => e.key === "Enter" && mkdir()} placeholder="Folder name" />
          <button className="primary" onClick={mkdir}>Create</button>
          <button onClick={() => setNewDir(null)}>Cancel</button>
        </div>
      )}
      {busy && (
        <div className="files-prog">
          <span>{prog?.op ?? "working"} {prog?.path ?? ""}</span>
          {pct !== null && <progress value={pct} max={100} />}
          {prog && prog.total > 0 && <span className="dim small">{fmtSize(prog.done)} of {fmtSize(prog.total)}</span>}
          <button onClick={() => api.ftpCancel()}>Cancel</button>
        </div>
      )}
      {err && <p className="tune-warn">{err}</p>}
      <table className="ptable files-table">
        <thead><tr><th>Name</th><th style={{ width: 110 }}>Size</th><th style={{ width: 200 }} /></tr></thead>
        <tbody>
          {entries?.map((e) => (
            <tr key={e.name}>
              <td>
                {e.is_dir ? <button className="link" onClick={() => load(join(dir, e.name))} disabled={busy}>📁 {e.name}</button> : <span>{e.name}</span>}
              </td>
              <td>{e.is_dir ? "" : fmtSize(e.size)}</td>
              <td className="files-actions">
                {!e.is_dir && <button onClick={() => download(e)} disabled={busy}>Download</button>}
                {writable && !e.name.startsWith("@") && <button className="danger-btn" onClick={() => remove(e)} disabled={busy || armed}>Delete</button>}
              </td>
            </tr>
          ))}
          {entries && entries.length === 0 && !err && <tr><td colSpan={3} className="dim">This folder is empty.</td></tr>}
        </tbody>
      </table>
      <p className="dim small">Files move over the telemetry link, so large files take a while on a radio: use the SD card or Logs page for big logs when you can.</p>
    </div>
  );
}
