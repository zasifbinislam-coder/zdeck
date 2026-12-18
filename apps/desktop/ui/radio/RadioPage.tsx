import { useEffect, useState } from "react";
import { ask } from "@tauri-apps/plugin-dialog";
import { api, type PortInfo, type SikBoth, type SikChange, type SikParam, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

/** Settings both radios must share to hear each other. */
const SHARED = [2, 3, 5, 8, 9, 10, 13];

const BAUDS = [57600, 115200, 38400, 9600, 19200, 230400, 460800, 921600];

type Edits = Record<number, string>;

function Field({ p, value, onChange }: { p: SikParam; value: string; onChange: (v: string) => void }) {
  if (p.read_only) return <span className="dim">{p.value}</span>;
  if (p.choices) {
    return (
      <select value={value} onChange={(e) => onChange(e.target.value)}>
        {!p.choices.includes(Number(value)) && <option value={value}>{value}</option>}
        {p.choices.map((c) => <option key={c} value={c}>{c}</option>)}
      </select>
    );
  }
  return <input value={value} onChange={(e) => onChange(e.target.value)} inputMode="numeric" style={{ width: 100 }} />;
}

function changes(params: SikParam[], edits: Edits): { list: SikChange[]; error: string | null } {
  const list: SikChange[] = [];
  for (const p of params) {
    const t = edits[p.id];
    if (t === undefined || p.read_only) continue;
    const v = Number(t);
    if (t.trim() === "" || !Number.isInteger(v)) return { list: [], error: `${p.name}: enter a whole number` };
    if (p.min !== null && v < p.min) return { list: [], error: `${p.name}: at least ${p.min}` };
    if (p.max !== null && v > p.max) return { list: [], error: `${p.name}: at most ${p.max}` };
    if (p.choices && !p.choices.includes(v)) return { list: [], error: `${p.name}: pick one of the listed values` };
    if (v !== p.value) list.push({ id: p.id, value: v });
  }
  return { list, error: null };
}

/** Configure SiK-type telemetry radios (3DR, RFD900, Holybro…) with AT commands. */
export function RadioPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [ports, setPorts] = useState<PortInfo[]>([]);
  const [port, setPort] = useState("");
  const [baud, setBaud] = useState(57600);
  const [withRemote, setWithRemote] = useState(true);
  const [data, setData] = useState<SikBoth | null>(null);
  const [le, setLe] = useState<Edits>({});
  const [re, setRe] = useState<Edits>({});
  const [busy, setBusy] = useState<string | null>(null);

  useEffect(() => {
    api.listPorts().then((p) => {
      const sorted = [...p].sort((a, b) => Number(b.kind === "radio") - Number(a.kind === "radio"));
      setPorts(sorted);
      setPort((cur) => cur || sorted[0]?.name || "");
    }).catch(() => {});
  }, []);

  const read = async () => {
    setBusy("Talking to the radio: this takes a few seconds…");
    try {
      const d = await api.sikRead(port, baud, withRemote);
      setData(d); setLe({}); setRe({});
      if (d.remote_error) toast("warn", d.remote_error);
    } catch (e) {
      toast("error", String(e));
    } finally {
      setBusy(null);
    }
  };

  const lc = data ? changes(data.local.params, le) : { list: [], error: null };
  const rc = data?.remote ? changes(data.remote.params, re) : { list: [], error: null };
  const err = lc.error ?? rc.error;
  const total = lc.list.length + rc.list.length;

  const apply = async () => {
    if (!data || err || !total) return;
    const names = (ps: SikParam[], l: SikChange[]) => l.map((c) => `${ps.find((p) => p.id === c.id)?.name}=${c.value}`).join(", ");
    const msg = [
      rc.list.length ? `Far radio: ${names(data.remote!.params, rc.list)}` : "",
      lc.list.length ? `This radio: ${names(data.local.params, lc.list)}` : "",
      "",
      "The radios restart. If the two ends end up with different network ID, air speed or error correction they will not hear each other until you fix it.",
    ].filter((l, i) => l || i === 2).join("\n");
    if (!(await ask(msg, { title: "Write radio settings", kind: "warning" }))) return;
    setBusy("Writing: the radio restarts…");
    try {
      await api.sikApply(port, baud, lc.list, rc.list);
      toast("ok", "Saved. The radio is restarting.");
      setData(null); setLe({}); setRe({});
    } catch (e) {
      toast("error", String(e));
    } finally {
      setBusy(null);
    }
  };

  const copyShared = () => {
    if (!data?.remote) return;
    const next: Edits = { ...re };
    for (const id of SHARED) {
      const v = le[id] ?? String(data.local.params.find((p) => p.id === id)?.value ?? "");
      if (v !== "") next[id] = v;
    }
    setRe(next);
  };

  const connectedOnSerial = status.vehicle_alive;

  return (
    <div className="radio-page">
      <section className="tune-group">
        <h3>Telemetry radio (SiK)</h3>
        <p className="dim small">Connect the radio to this device by USB, pick its port and read it. Disconnect the vehicle first if it is using the same radio. Both radios of a pair must use the same network ID, air speed, error correction and frequency range. Use only frequencies and power that are legal where you fly.</p>
        <div className="act-row">
          <label>Port{" "}
            <select value={port} onChange={(e) => setPort(e.target.value)}>
              {ports.length === 0 && <option value="">no ports found</option>}
              {ports.map((p) => <option key={p.name} value={p.name}>{p.label || p.name} ({p.name})</option>)}
            </select>
          </label>
          <label>Baud{" "}
            <select value={baud} onChange={(e) => setBaud(Number(e.target.value))}>{BAUDS.map((b) => <option key={b} value={b}>{b}</option>)}</select>
          </label>
          <label className="inline"><input type="checkbox" checked={withRemote} onChange={(e) => setWithRemote(e.target.checked)} /> Also read the far radio</label>
          <button className="primary" onClick={read} disabled={!!busy || !port}>Read radio</button>
        </div>
        {connectedOnSerial && <p className="dim small">A vehicle is connected. If it uses this radio's port, disconnect it first.</p>}
        {busy && <p className="dim">{busy}</p>}
      </section>
      {data && (
        <section className="tune-group">
          <h3>Settings</h3>
          <p className="dim small">This radio: {data.local.version || "unknown firmware"}{data.remote ? ` · Far radio: ${data.remote.version || "unknown firmware"}` : ""}</p>
          <table className="ptable radio-table">
            <thead><tr><th style={{ width: 170 }}>Setting</th><th style={{ width: 150 }}>This radio</th>{data.remote && <th style={{ width: 150 }}>Far radio</th>}<th>What it does</th></tr></thead>
            <tbody>
              {data.local.params.map((p) => {
                const rp = data.remote?.params.find((x) => x.id === p.id);
                const lv = le[p.id] ?? String(p.value);
                const rv = re[p.id] ?? String(rp?.value ?? "");
                return (
                  <tr key={p.id}>
                    <td>{p.name}<span className="dim small"> S{p.id}</span></td>
                    <td className={lv !== String(p.value) ? "changed" : ""}><Field p={p} value={lv} onChange={(v) => setLe({ ...le, [p.id]: v })} /></td>
                    {data.remote && <td className={rp && rv !== String(rp.value) ? "changed" : ""}>{rp ? <Field p={rp} value={rv} onChange={(v) => setRe({ ...re, [p.id]: v })} /> : "–"}</td>}
                    <td className="dim small">{p.help}</td>
                  </tr>
                );
              })}
            </tbody>
          </table>
          {err && <p className="tune-warn">{err}</p>}
          <div className="act-row">
            {data.remote && <button onClick={copyShared}>Copy shared settings to the far radio</button>}
            <div style={{ flex: 1 }} />
            <span className="dim small">{total} change{total === 1 ? "" : "s"}</span>
            <button className="primary" onClick={apply} disabled={!!busy || !!err || !total}>Write and restart</button>
          </div>
        </section>
      )}
    </div>
  );
}
