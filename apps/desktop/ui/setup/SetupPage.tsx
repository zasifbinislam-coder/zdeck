import { useState } from "react";
import type { ParamsSummary, VehicleStatus } from "../api";
import { AccelCal } from "./AccelCal";
import { CompassCal } from "./CompassCal";
import { FlightModes } from "./FlightModes";
import { RadioCal } from "./RadioCal";
import { useCalib, useSetupInfo } from "./useSetup";
import { CalCheckCard } from "./CalCheckCard";
import { QuickCal } from "./QuickCal";
import { EscCal } from "./EscCal";

type Tab = "accel" | "compass" | "radio" | "modes" | "esc";
const TABS: { id: Tab; label: string }[] = [
  { id: "accel", label: "Accelerometer" },
  { id: "compass", label: "Compass" },
  { id: "radio", label: "Radio" },
  { id: "modes", label: "Flight Modes" },
  { id: "esc", label: "ESC" },
];

export function SetupPage({ status, params }: { status: VehicleStatus; params: ParamsSummary | null }) {
  const [tab, setTab] = useState<Tab>("accel");
  const snap = useCalib();
  const v = status.vehicle;
  const { info, error } = useSetupInfo(params?.version, v ? `${v.system_id}/${v.autopilot}/${v.class}` : "");

  const done = (t: Tab) =>
    t === "accel" ? snap?.accel.phase === "Success" : t === "compass" ? snap?.mag.phase === "Success" : t === "radio" ? snap?.rc.step === "Done" : t === "esc" ? snap?.esc.phase === "Success" : false;

  if (!status.vehicle_alive || !v) {
    return <div className="empty big">Connect to a vehicle to run setup and calibration.</div>;
  }

  return (
    <div className="setup">
      <nav className="setup-tabs">
        {TABS.map((t) => (
          <button key={t.id} className={tab === t.id ? "sel" : ""} onClick={() => setTab(t.id)}>
            {done(t.id) && <span className="ok-mark">✓</span>}
            {t.label}
          </button>
        ))}
        <div className="spacer" />
        {v.armed && <span className="warn-text">Vehicle is ARMED — calibration will be rejected.</span>}
      </nav>
      <div className="setup-body">
        <CalCheckCard params={params} onFix={(f) => setTab(f)} />
        {!snap ? (
          <div className="empty big">Loading…</div>
        ) : tab === "accel" ? (
          <>
            <QuickCal state={snap.quick} armed={!!v.armed} />
            <AccelCal state={snap.accel} autopilot={v.autopilot} log={snap.log} />
          </>
        ) : tab === "compass" ? (
          <CompassCal state={snap.mag} autopilot={v.autopilot} log={snap.log} />
        ) : tab === "radio" ? (
          <RadioCal rc={snap.rc} map={info?.rc_map ?? null} />
        ) : tab === "esc" ? (
          <EscCal state={snap.esc} autopilot={v.autopilot} armed={!!v.armed} />
        ) : (
          <FlightModes rc={snap.rc} info={info} error={error} currentMode={status.mode} />
        )}
      </div>
    </div>
  );
}
