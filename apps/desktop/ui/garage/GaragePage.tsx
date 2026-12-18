import { useEffect, useMemo, useState } from "react";
import { ask } from "@tauri-apps/plugin-dialog";
import { api, on, type FlightRecord, type GarageBattery, type GarageVehicle, type SnapshotInfo, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { fmtDist, fmtDur } from "../health/EnergyCard";
import { Sparkline } from "./Sparkline";
import { Findings } from "../report/FlightReport";
import { fmtDate, fmtHours, useGarage } from "./useGarage";

const STATE_ICON = { good: "✓", check: "!", bad: "✕", unknown: "…" } as const;

/**
 * Drone garage: one profile per vehicle (auto-created on first connect), its batteries with
 * cycle counts and resistance trend, a flight logbook, maintenance reminders, and (Advanced)
 * parameter snapshots with one-click restore into the parameter editor.
 */
export function GaragePage({ status, advanced, onOpenParams }: { status: VehicleStatus; advanced: boolean; onOpenParams: () => void }) {
  const toast = useToast();
  const { garage, reload } = useGarage();
  const [sel, setSel] = useState<string | null>(null);
  const vid = sel ?? garage?.current ?? garage?.vehicles[0]?.id ?? null;
  const v = garage?.vehicles.find((x) => x.id === vid) ?? null;
  const [flights, setFlights] = useState<FlightRecord[]>([]);
  const [snaps, setSnaps] = useState<SnapshotInfo[]>([]);

  useEffect(() => {
    if (!vid) return;
    const load = () => {
      api.garageFlights(vid, 200).then(setFlights, () => setFlights([]));
      if (advanced) api.garageSnapshots(vid).then(setSnaps, () => setSnaps([]));
    };
    load();
    return on("garage-changed", load);
  }, [vid, advanced]);

  const run = (p: Promise<unknown>) => p.then(reload, (e) => toast("error", String(e)));

  if (!garage) return <div className="empty big">Loading garage…</div>;
  if (!v) {
    return (
      <div className="empty big">
        Your garage is empty. Connect a drone once and it gets its own profile here: flights, batteries, maintenance and settings history.
      </div>
    );
  }
  const connected = garage.current === v.id && status.vehicle_alive;
  const due = garage.due.filter((d) => d.vehicle_id === v.id);

  return (
    <div className="garage">
      <header className="garage-head">
        {garage.vehicles.length > 1 && (
          <select value={v.id} onChange={(e) => setSel(e.target.value)}>
            {garage.vehicles.map((x) => (
              <option key={x.id} value={x.id}>
                {x.name}
              </option>
            ))}
          </select>
        )}
        <input
          className="garage-name"
          defaultValue={v.name}
          key={v.id}
          aria-label="Vehicle name"
          onBlur={(e) => e.target.value !== v.name && run(api.garageUpdateVehicle(v.id, e.target.value, null))}
          onKeyDown={(e) => e.key === "Enter" && (e.target as HTMLInputElement).blur()}
        />
        {connected && <span className="pill pill-ok"><span className="dot" />Connected</span>}
        <div className="garage-facts">
          <Fact k="Flights" v={String(v.flights)} />
          <Fact k="Flight time" v={fmtHours(v.flight_time_s)} />
          <Fact k="Firmware" v={v.firmware ? `${v.autopilot === "Px4" ? "PX4" : v.autopilot} ${v.firmware}` : v.autopilot} />
          <Fact k="Since" v={new Date(v.first_seen * 1000).toLocaleDateString()} />
        </div>
      </header>

      <div className="garage-cols">
        <div className="garage-col">
          <Reminders v={v} due={due.map((d) => d.reminder_id)} onDone={(id) => run(api.garageMarkDone(v.id, id))} />
          <Batteries v={v} batteries={garage.batteries} run={run} />
          <section className="card">
            <h3>Notes</h3>
            <textarea
              key={v.id}
              defaultValue={v.notes}
              rows={4}
              placeholder="Frame, motors, props, changes you made…"
              onBlur={(e) => e.target.value !== v.notes && run(api.garageUpdateVehicle(v.id, null, e.target.value))}
            />
          </section>
        </div>
        <div className="garage-col wide">
          <Logbook flights={flights} batteries={garage.batteries} />
          {advanced && (
            <Snapshots
              snaps={snaps}
              canRestore={connected}
              onRestore={async (s) => {
                const ok = await ask(
                  `Stage the ${s.count} parameters from ${fmtDate(s.time)}? Only values that differ are staged; nothing is written until you review and press Write on the Parameters page.`,
                  { title: "Restore parameters", kind: "warning" },
                );
                if (!ok) return;
                try {
                  const r = await api.paramLoadFile(s.path);
                  toast(r.staged ? "ok" : "info", r.staged ? `${r.staged} changes staged — review them on the Parameters page` : "The vehicle already matches this snapshot");
                  if (r.staged) onOpenParams();
                } catch (e) {
                  toast("error", String(e));
                }
              }}
            />
          )}
        </div>
      </div>
    </div>
  );
}

function Fact({ k, v }: { k: string; v: string }) {
  return (
    <div className="stat">
      <span>{k}</span>
      <b>{v}</b>
    </div>
  );
}

function Reminders({ v, due, onDone }: { v: GarageVehicle; due: string[]; onDone: (id: string) => void }) {
  return (
    <section className="card">
      <h3>Maintenance {due.length > 0 && <span className="badge-mod">{due.length} due</span>}</h3>
      <ul className="rem-list">
        {v.reminders.map((r) => {
          const since = (v.flight_time_s - r.done_at_s) / 3600;
          const isDue = due.includes(r.id);
          return (
            <li key={r.id} className={isDue ? "due" : ""}>
              <div>
                <b>{r.title}</b>
                <div className="dim small">
                  every {r.every_hours} h of flying · {isDue ? `due (${since.toFixed(1)} h since last)` : `next in ${(r.every_hours - since).toFixed(1)} h`}
                </div>
              </div>
              <button className={isDue ? "primary" : "ghost"} onClick={() => onDone(r.id)}>
                {isDue ? "Done" : "Mark done"}
              </button>
            </li>
          );
        })}
      </ul>
    </section>
  );
}

function Batteries({ v, batteries, run }: { v: GarageVehicle; batteries: GarageBattery[]; run: (p: Promise<unknown>) => void }) {
  const [adding, setAdding] = useState(false);
  const [name, setName] = useState("");
  const [cap, setCap] = useState("");
  const [cells, setCells] = useState("");
  const [showRetired, setShowRetired] = useState(false);
  const list = batteries.filter((b) => showRetired || !b.retired);

  return (
    <section className="card">
      <h3>Batteries</h3>
      {list.length === 0 && <p className="dim small">Add your packs to track cycles and how each one ages. Smart batteries add themselves.</p>}
      <ul className="bat-list">
        {list.map((b) => {
          const installed = v.battery_id === b.id;
          const pts = b.history.filter((h) => h.mohm_cell != null).map((h) => ({ t: h.t, v: h.mohm_cell!, label: new Date(h.t * 1000).toLocaleDateString() }));
          return (
            <li key={b.id} className={`${installed ? "installed" : ""} ${b.retired ? "retired" : ""}`}>
              <div className="bat-top">
                <label className="bat-radio">
                  <input type="radio" name="installed" checked={installed} disabled={b.retired} onChange={() => run(api.garageSelectBattery(v.id, b.id))} />
                  <b>{b.name}</b>
                </label>
                <span className="dim small">
                  {[b.cells ? `${b.cells}S` : null, b.capacity_mah ? `${b.capacity_mah} mAh` : null, `${b.cycles.toFixed(1)} cycles`, `${b.flights} flights`].filter(Boolean).join(" · ")}
                </span>
              </div>
              <div className="bat-trend">
                <span className="dim small">Internal resistance</span>
                <Sparkline points={pts} bands={[15, 30]} unit="mΩ/cell" />
              </div>
              <div className="bat-actions">
                {installed && <span className="ok-text small">Installed</span>}
                <button className="ghost" onClick={() => run(api.garageUpdateBattery(b.id, { retired: !b.retired }))}>
                  {b.retired ? "Un-retire" : "Retire"}
                </button>
              </div>
            </li>
          );
        })}
      </ul>
      {adding ? (
        <form
          className="bat-form"
          onSubmit={(e) => {
            e.preventDefault();
            run(
              api.garageAddBattery(name, cap ? Number(cap) : null, cells ? Number(cells) : null).then((id) => api.garageSelectBattery(v.id, id)),
            );
            setAdding(false);
            setName("");
            setCap("");
            setCells("");
          }}
        >
          <input placeholder="Name (e.g. Pack A)" value={name} onChange={(e) => setName(e.target.value)} autoFocus />
          <input placeholder="mAh" type="number" min={100} value={cap} onChange={(e) => setCap(e.target.value)} />
          <input placeholder="Cells" type="number" min={1} max={16} value={cells} onChange={(e) => setCells(e.target.value)} />
          <button className="primary" type="submit">
            Add
          </button>
          <button type="button" className="ghost" onClick={() => setAdding(false)}>
            Cancel
          </button>
        </form>
      ) : (
        <div className="row">
          <button onClick={() => setAdding(true)}>+ Add battery</button>
          {batteries.some((b) => b.retired) && (
            <button className="ghost" onClick={() => setShowRetired(!showRetired)}>
              {showRetired ? "Hide retired" : "Show retired"}
            </button>
          )}
        </div>
      )}
    </section>
  );
}

function Logbook({ flights, batteries }: { flights: FlightRecord[]; batteries: GarageBattery[] }) {
  const [open, setOpen] = useState<string | null>(null);
  const names = useMemo(() => new Map(batteries.map((b) => [b.id, b.name])), [batteries]);
  return (
    <section className="card">
      <h3>Logbook</h3>
      {flights.length === 0 ? (
        <p className="dim small">Flights are saved automatically when you land and disarm.</p>
      ) : (
        <table className="log">
          <thead>
            <tr>
              <th>Date</th>
              <th>Time</th>
              <th>Battery</th>
              <th>Used</th>
              <th>Farthest</th>
              <th>Highest</th>
              <th>Health</th>
            </tr>
          </thead>
          <tbody>
            {flights.map((f) => (
              <FlightRow key={f.id} f={f} battery={f.battery_id ? names.get(f.battery_id) ?? "—" : "—"} open={open === f.id} onToggle={() => setOpen(open === f.id ? null : f.id)} />
            ))}
          </tbody>
        </table>
      )}
    </section>
  );
}

function FlightRow({ f, battery, open, onToggle }: { f: FlightRecord; battery: string; open: boolean; onToggle: () => void }) {
  const used = f.start_pct != null && f.end_pct != null ? `${Math.round(f.start_pct)}→${Math.round(f.end_pct)}%` : f.used_mah != null ? `${Math.round(f.used_mah)} mAh` : "—";
  return (
    <>
      <tr className="log-row" onClick={onToggle} aria-expanded={open}>
        <td>
          {fmtDate(f.start)}
          {f.incomplete && <span className="warn-text small" title="The connection was lost before landing"> · link lost</span>}
        </td>
        <td className="mono">{fmtDur(f.duration_s)}</td>
        <td>{battery}</td>
        <td className="mono">{used}</td>
        <td className="mono">{fmtDist(f.max_dist_m)}</td>
        <td className="mono">{Math.round(f.max_alt_m)} m</td>
        <td className="mono">{f.health_score ?? "—"}</td>
      </tr>
      {open && (
        <tr className="log-detail">
          <td colSpan={7}>
            <div className="log-grid">
              <span>Distance flown</span>
              <b>{fmtDist(f.distance_m)}</b>
              <span>Battery used</span>
              <b>{f.used_mah != null ? `${Math.round(f.used_mah)} mAh` : "—"}</b>
              <span>Lowest voltage</span>
              <b>{f.min_voltage != null ? `${f.min_voltage.toFixed(2)} V` : "—"}</b>
              <span>Average use</span>
              <b>{f.burn_pct_min != null ? `${f.burn_pct_min.toFixed(1)} %/min` : "—"}</b>
            </div>
            {f.analysis && (
              <div className="log-analysis">
                <Findings a={f.analysis} />
              </div>
            )}
            {f.health.length > 0 && (
              <ul className="log-health">
                {f.health.map((h) => (
                  <li key={h.id} className={`hi-${h.state}`}>
                    <span className="rc-icon">{STATE_ICON[h.state] ?? "…"}</span>
                    {h.id} <span className="mono dim">{h.value}</span>
                  </li>
                ))}
              </ul>
            )}
          </td>
        </tr>
      )}
    </>
  );
}

function Snapshots({ snaps, canRestore, onRestore }: { snaps: SnapshotInfo[]; canRestore: boolean; onRestore: (s: SnapshotInfo) => void }) {
  return (
    <section className="card">
      <h3>Parameter history</h3>
      <p className="dim small">A snapshot is saved after every parameter download and before each flight, whenever something changed.</p>
      {snaps.length === 0 ? (
        <p className="dim small">No snapshots yet.</p>
      ) : (
        <ul className="snap-list">
          {snaps.map((s, i) => (
            <li key={s.path}>
              <span>{fmtDate(s.time)}</span>
              <span className="dim small">
                {s.count} params{i < snaps.length - 1 ? ` · ${s.changes} changed` : " · first"}
              </span>
              <button disabled={!canRestore} title={!canRestore ? "Connect this vehicle first" : undefined} onClick={() => onRestore(s)}>
                Restore…
              </button>
            </li>
          ))}
        </ul>
      )}
    </section>
  );
}
