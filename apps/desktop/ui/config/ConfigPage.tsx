import { useEffect, useMemo, useRef, useState } from "react";
import { api, type ParamRow, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { TuneField } from "../tuning/TuneField";
import { CONFIG_TABS } from "./sets";
import { MotorTest } from "./MotorTest";
import { InitialTune } from "./InitialTune";

/** Everyday configuration as plain parameter pages (battery, failsafe, arming, geofence, servos…). */
export function ConfigPage({ status, rows }: { status: VehicleStatus; rows: ParamRow[] }) {
  const toast = useToast();
  const [tabId, setTabId] = useState("battery");
  const byName = useMemo(() => new Map(rows.map((r) => [r.name, r])), [rows]);

  const originals = useRef(new Map<string, string>());
  for (const r of rows) if (!originals.current.has(r.name)) originals.current.set(r.name, r.value);

  const write = (name: string, value: string) => api.paramWrite(name, value).catch((e) => toast("error", `${name}: ${e}`));

  // Parameters normally arrive on connect; ask again if the page found none.
  const asked = useRef(false);
  useEffect(() => {
    if (status.vehicle_alive && rows.length === 0 && !asked.current) {
      asked.current = true;
      api.paramRequestAll().catch(() => {});
    }
    if (rows.length > 0) asked.current = false;
  }, [status.vehicle_alive, rows.length]);

  if (!status.vehicle_alive) return <div className="tune-empty">Connect to the vehicle to configure it.</div>;
  if (rows.length === 0) return <div className="tune-empty">Waiting for parameters to download…</div>;

  // Tabs with nothing for this firmware (e.g. Rover has no FENCE_ALT_*) are hidden.
  const tabs = CONFIG_TABS.map((t) => ({ ...t, groups: t.groups.map((g) => ({ ...g, rows: g.params.map((n) => byName.get(n)).filter((r): r is ParamRow => !!r) })).filter((g) => g.rows.length) })).filter((t) => t.groups.length);
  const tab = tabs.find((t) => t.id === tabId) ?? tabs[0];
  const armed = status.vehicle?.armed;
  // Motor test is a multirotor tool; the motor count follows the frame class/type when known.
  const isCopter = status.vehicle?.class === "Copter";
  const frameClass = byName.get("FRAME_CLASS");
  const motors = ({ 1: 4, 2: 6, 3: 8, 4: 8, 5: 3 } as Record<number, number>)[Number(frameClass?.value)] ?? 4;
  const showMotors = isCopter && tabId === "motortest";
  const isPlane = status.vehicle?.class === "Plane";
  const showTune = (isCopter || isPlane) && tabId === "inittune";
  const special = showMotors || showTune;

  return (
    <div className="tune">
      <div className="tune-tabs" role="tablist">
        {tabs.map((t) => (
          <button key={t.id} role="tab" aria-selected={t.id === tab?.id} className={t.id === tab?.id && !special ? "sel" : ""} onClick={() => setTabId(t.id)}>
            {t.label}
          </button>
        ))}
        {isCopter && (
          <button role="tab" aria-selected={tabId === "motortest"} className={tabId === "motortest" ? "sel" : ""} onClick={() => setTabId("motortest")}>
            Motor test
          </button>
        )}
        {(isCopter || isPlane) && (
          <button role="tab" aria-selected={tabId === "inittune"} className={tabId === "inittune" ? "sel" : ""} onClick={() => setTabId("inittune")}>
            Initial tune
          </button>
        )}
        <div className="spacer" />
        {armed && <span className="tune-warn">Armed: change settings on the ground</span>}
      </div>
      <div className="tune-body">
        <div className="tune-params" style={{ maxWidth: 900 }}>
          {showMotors && <MotorTest status={status} motors={motors} />}
          {showTune && <InitialTune rows={rows} vehicleClass={status.vehicle?.class} />}
          {!special && !tab && <div className="dim">No configurable parameters found.</div>}
          {!special && tab?.groups.map((g) => (
            <section key={g.title} className="tune-group">
              <h3>{g.title}</h3>
              {g.hint && <p className="dim small">{g.hint}</p>}
              {g.rows.map((r) => (
                <TuneField key={r.name} row={r} original={originals.current.get(r.name) ?? r.value} onWrite={write} />
              ))}
            </section>
          ))}
        </div>
      </div>
    </div>
  );
}
