import { useCallback, useEffect, useRef, useState } from "react";
import { ask, open } from "@tauri-apps/plugin-dialog";
import { dialogFilters } from "../platform";
import { api, type CanLimit, type CanNode, type CanNodeInfo, type CanNodeParam, type CanState, type CanValue, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

const HEALTH = ["OK", "Warning", "Error", "Critical"];
const HEALTH_TONE = ["ok", "warn", "err", "err"];
const MODE: Record<number, string> = { 0: "Operational", 1: "Starting up", 2: "Maintenance", 3: "Updating firmware", 7: "Offline" };

const fmtUptime = (s: number) => {
  if (s < 90) return `${s} s`;
  if (s < 5400) return `${Math.round(s / 60)} min`;
  return `${(s / 3600).toFixed(1)} h`;
};
const hex = (b: number[]) => b.map((x) => x.toString(16).padStart(2, "0")).join("");
const num = (n: number) => String(Number(n.toPrecision(7)));
const valueText = (v: CanValue): string => {
  switch (v.type) {
    case "int": return String(v.value);
    case "real": return num(v.value);
    case "bool": return v.value ? "true" : "false";
    case "str": return v.value;
    default: return "";
  }
};
const limitText = (l: CanLimit) => (l.type === "int" ? String(l.value) : l.type === "real" ? num(l.value) : null);
const sameValue = (a: CanValue, b: CanValue) => a.type === b.type && valueText(a) === valueText(b);
const version = (i: CanNodeInfo) => `v${i.sw_major}.${i.sw_minor}${i.sw_flags & 1 ? ` (${i.vcs_commit.toString(16)})` : ""}`;

/** Parses what was typed into a value of the parameter's own type; a string explains what is wrong. */
function parse(p: CanNodeParam, raw: string): CanValue | string {
  switch (p.value.type) {
    case "int": {
      const n = Number(raw);
      return raw.trim() !== "" && Number.isInteger(n) ? { type: "int", value: n } : "Enter a whole number";
    }
    case "real": {
      const n = Number(raw);
      return raw.trim() !== "" && Number.isFinite(n) ? { type: "real", value: n } : "Enter a number";
    }
    case "bool": return { type: "bool", value: raw === "true" };
    case "str": return { type: "str", value: raw };
    default: return "This parameter has no value";
  }
}

/** CAN peripherals behind the autopilot (GPS, compass, ESCs, ...): who is on the bus, and their parameters. */
export function DroneCanPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [snap, setSnap] = useState<CanState | null>(null);
  const [bus, setBus] = useState(1);
  const [sel, setSel] = useState<number | null>(null);
  const [params, setParams] = useState<CanNodeParam[] | null>(null);
  const [edits, setEdits] = useState<Record<string, string>>({});
  const [filter, setFilter] = useState("");
  const [busy, setBusy] = useState(false);
  const live = useRef(true);
  const watching = useRef(false);
  const armed = !!status.vehicle?.armed;
  const enabled = !!snap?.enabled;

  useEffect(() => {
    live.current = true;
    return () => {
      live.current = false;
      // Stop the autopilot copying CAN frames to us when the page is left. (The backend refuses this while a
      // firmware update is being served: the bus must stay up until the node is back.)
      if (watching.current) api.dronecanEnable(false, 1).catch(() => {});
    };
  }, []);
  useEffect(() => { watching.current = enabled; }, [enabled]);

  useEffect(() => {
    if (!status.vehicle_alive) return;
    const poll = () => api.dronecanState().then((s) => live.current && setSnap(s)).catch(() => {});
    poll();
    const t = setInterval(poll, 1000);
    return () => clearInterval(t);
  }, [status.vehicle_alive]);

  const toggle = async () => {
    try {
      await api.dronecanEnable(!enabled, bus);
      if (enabled) { setSel(null); setParams(null); }
      setSnap(await api.dronecanState());
    } catch (e) {
      toast("error", String(e));
    }
  };

  const node: CanNode | undefined = snap?.nodes.find((n) => n.id === sel);

  const pick = (id: number) => {
    setSel(id);
    setParams(null);
    setEdits({});
    setFilter("");
  };

  const readParams = useCallback(async () => {
    if (sel === null) return;
    setBusy(true);
    try {
      const list = await api.dronecanParams(sel);
      if (live.current) { setParams(list); setEdits({}); }
    } catch (e) {
      toast("error", String(e));
    } finally {
      if (live.current) setBusy(false);
    }
  }, [sel, toast]);

  const write = async (p: CanNodeParam) => {
    if (sel === null) return;
    const raw = edits[p.name];
    if (raw === undefined) return;
    const v = parse(p, raw);
    if (typeof v === "string") return toast("warn", `${p.name}: ${v}`);
    setBusy(true);
    try {
      const now = await api.dronecanSetParam(sel, p.name, v);
      if (!live.current) return;
      setParams((list) => list && list.map((x) => (x.name === now.name ? now : x)));
      setEdits(({ [p.name]: _gone, ...rest }) => rest);
      toast("ok", `${p.name} = ${valueText(now.value)}`);
    } catch (e) {
      toast("error", String(e));
    } finally {
      if (live.current) setBusy(false);
    }
  };

  const act = async (what: string, confirm: string, f: () => Promise<unknown>) => {
    if (!(await ask(confirm, { title: what, kind: "warning" }))) return;
    setBusy(true);
    try {
      await f();
      toast("ok", what);
    } catch (e) {
      toast("error", String(e));
    } finally {
      if (live.current) setBusy(false);
    }
  };

  const updating = snap?.update && ["starting", "sending", "finishing"].includes(snap.update.phase) ? snap.update : null;
  const updateFirmware = async () => {
    if (!node) return;
    const src = await open({ multiple: false, filters: dialogFilters([{ name: "Peripheral firmware (.bin)", extensions: ["bin"] }]) });
    if (typeof src !== "string") return;
    const name = node.info?.name ?? `node ${node.id}`;
    const msg = `Install this file on ${name} (node ${node.id})?\n\nIt will restart into its bootloader and be unusable until the update ends. Keep power and the link connected. Use the .bin for this exact board: a wrong file is refused by the device and it waits in its bootloader for a correct one.`;
    if (!(await ask(msg, { title: "Update device firmware", kind: "warning" }))) return;
    setBusy(true);
    try {
      await api.dronecanUpdateFirmware(node.id, src);
      toast("ok", `${name} is running the new firmware`);
    } catch (e) {
      toast("error", String(e));
    } finally {
      if (live.current) setBusy(false);
    }
  };

  if (!status.vehicle_alive) return <div className="tune-empty">Connect to the vehicle to see its CAN devices.</div>;

  const shown = params?.filter((p) => p.name.toLowerCase().includes(filter.trim().toLowerCase())) ?? [];
  const listing = snap?.listing && snap.listing.node === sel ? snap.listing.done : null;

  return (
    <div className="can-page">
      <div className="files-bar">
        <label className="inline">
          CAN bus
          <select value={bus} onChange={(e) => setBus(Number(e.target.value))} disabled={enabled}>
            <option value={1}>1</option>
            <option value={2}>2</option>
          </select>
        </label>
        <button className={enabled ? "" : "primary"} disabled={!!updating} title={updating ? "A firmware update is running: cancel it first" : undefined} onClick={toggle}>{enabled ? "Stop" : "Scan CAN bus"}</button>
        <span className="dim small">
          {enabled ? `Listening to CAN ${snap?.bus} · ${snap?.nodes.length ?? 0} device${snap?.nodes.length === 1 ? "" : "s"}` : "Asks the autopilot to pass the bus traffic on. Needs a DroneCAN driver on that bus (CAN_P1_DRIVER / CAN_D1_PROTOCOL)."}
        </span>
      </div>

      {enabled && snap && snap.nodes.length === 0 && (
        <p className="dim">{snap.frames === 0 ? `No CAN traffic yet. Check CAN_P${snap.bus}_DRIVER is on and the vehicle was rebooted after changing it.` : "Waiting for devices to announce themselves…"}</p>
      )}

      {snap && snap.nodes.length > 0 && (
        <table className="ptable can-nodes">
          <thead>
            <tr><th style={{ width: 56 }}>ID</th><th>Device</th><th style={{ width: 90 }}>Health</th><th style={{ width: 150 }}>Mode</th><th style={{ width: 90 }}>Up for</th><th style={{ width: 150 }}>Software</th></tr>
          </thead>
          <tbody>
            {snap.nodes.map((n) => (
              <tr key={n.id} className={`${n.id === sel ? "sel" : ""} ${n.online ? "" : "offline"}`} onClick={() => pick(n.id)}>
                <td>{n.id}{n.id === snap.node_id ? " (this GCS)" : ""}{n.fd ? " · FD" : ""}</td>
                <td>{n.info?.name ?? "…"}</td>
                <td><span className={`can-chip ${n.online ? HEALTH_TONE[n.status.health] : "off"}`}>{n.online ? HEALTH[n.status.health] : "Offline"}</span></td>
                <td>{MODE[n.status.mode] ?? `Mode ${n.status.mode}`}</td>
                <td>{n.online ? fmtUptime(n.status.uptime_sec) : "–"}</td>
                <td>{n.info ? version(n.info) : "–"}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}

      {node && (
        <div className="can-detail">
          <div className="can-title">
            <b>{node.info?.name ?? `Node ${node.id}`}</b>
            <span className="dim small">node {node.id}{node.fd ? " · CAN FD" : ""}{node.info ? ` · hardware v${node.info.hw_major}.${node.info.hw_minor} · id ${hex(node.info.unique_id)}` : ""}</span>
          </div>
          <div className="files-bar">
            <button onClick={readParams} disabled={busy || !node.online}>{params ? "Reload parameters" : "Read parameters"}</button>
            <button
              disabled={busy || armed || !node.online}
              onClick={() => act("Saved to the device", `Store ${node.info?.name ?? "this device"}'s parameters in its own memory?`, () => api.dronecanSave(node.id))}
            >
              Save to device
            </button>
            <button
              className="danger-btn"
              disabled={busy || armed || !node.online}
              onClick={() => act("Restarting the device", `Restart ${node.info?.name ?? "this device"}? It will drop off the bus for a few seconds.`, () => api.dronecanRestart(node.id))}
            >
              Restart
            </button>
            <button className="danger-btn" disabled={busy || armed || !node.online || !!updating} onClick={updateFirmware}>
              Update firmware…
            </button>
            {armed && <span className="tune-warn">Armed: devices cannot be changed</span>}
            {listing !== null && <span className="dim small">reading… {listing} parameters</span>}
          </div>

          {updating && updating.node === node.id && (
            <div className="can-update">
              <progress value={updating.total ? Math.round((updating.sent / updating.total) * 100) : 0} max={100} />
              <span className="small">
                {updating.phase === "starting" ? "Waiting for the device to start its bootloader…" : updating.phase === "finishing" ? "Sent. Waiting for the device to start the new firmware…" : `Sending ${Math.round(updating.sent / 1024)} of ${Math.round(updating.total / 1024)} kB`}
              </span>
              <button onClick={() => api.dronecanCancelUpdate().catch((e) => toast("error", String(e)))}>Cancel</button>
            </div>
          )}
          {snap?.update?.phase === "failed" && snap.update.node === node.id && !updating && <div className="tune-warn">Last update failed: {snap.update.error}</div>}

          {params && (
            <>
              <div className="files-bar">
                <input placeholder="Find a parameter" value={filter} onChange={(e) => setFilter(e.target.value)} />
                <span className="dim small">{shown.length} of {params.length}</span>
              </div>
              <table className="ptable can-params">
                <thead><tr><th>Name</th><th style={{ width: 220 }}>Value</th><th style={{ width: 170 }}>Range</th><th style={{ width: 120 }}>Default</th><th style={{ width: 90 }} /></tr></thead>
                <tbody>
                  {shown.map((p) => {
                    const edited = edits[p.name] !== undefined;
                    const lo = limitText(p.min);
                    const hi = limitText(p.max);
                    const typed = p.value.type;
                    return (
                      <tr key={p.name} className={sameValue(p.value, p.default) ? "" : "changed"}>
                        <td className="name">{p.name}</td>
                        <td>
                          {typed === "bool" ? (
                            <input type="checkbox" checked={(edits[p.name] ?? valueText(p.value)) === "true"} disabled={busy || armed} onChange={(e) => setEdits({ ...edits, [p.name]: String(e.target.checked) })} />
                          ) : (
                            <input
                              type={typed === "str" ? "text" : "number"}
                              step={typed === "int" ? 1 : "any"}
                              value={edits[p.name] ?? valueText(p.value)}
                              disabled={busy || armed}
                              onChange={(e) => setEdits({ ...edits, [p.name]: e.target.value })}
                              onKeyDown={(e) => e.key === "Enter" && write(p)}
                            />
                          )}
                        </td>
                        <td className="dim small">{lo !== null && hi !== null ? `${lo} – ${hi}` : ""}</td>
                        <td className="dim small">{valueText(p.default)}</td>
                        <td>{edited && <button className="primary" onClick={() => write(p)} disabled={busy || armed}>Write</button>}</td>
                      </tr>
                    );
                  })}
                  {shown.length === 0 && <tr><td colSpan={5} className="dim">No parameters match.</td></tr>}
                </tbody>
              </table>
              <p className="dim small">Values are written straight to the device. Some devices keep a value at once, others lose it on a restart until you press “Save to device”.</p>
            </>
          )}
        </div>
      )}
    </div>
  );
}
