import { useEffect, useState } from "react";
import type { CalFix, ParamsSummary, VehicleStatus } from "../api";
import { AccelCal } from "../setup/AccelCal";
import { CompassCal } from "../setup/CompassCal";
import { RadioCal } from "../setup/RadioCal";
import { useCalib, useSetupInfo } from "../setup/useSetup";
import { CalCheckCard } from "../setup/CalCheckCard";
import { QuickCal } from "../setup/QuickCal";

const STEPS: { id: CalFix; title: string; why: string; how: string }[] = [
  {
    id: "accel",
    title: "Level sensor",
    why: "Tells the drone which way is level, so it hovers flat instead of drifting.",
    how: "Put the drone on a flat table. You'll be asked to place it on each side in turn.",
  },
  {
    id: "compass",
    title: "Compass",
    why: "Lets the drone know which way it's facing. A bad compass causes circling (\"toilet bowling\").",
    how: "Go away from metal, cars and speakers. Hold the drone and slowly rotate it in every direction until the bar fills.",
  },
  {
    id: "radio",
    title: "Remote controller",
    why: "Teaches the drone the full range of your sticks.",
    how: "Turn the remote on. Move both sticks to every corner and flick every switch.",
  },
];

/** Guided calibration: one step at a time, plain language, reusing the Advanced widgets. */
export function EasySetup({ status, params, start }: { status: VehicleStatus; params: ParamsSummary | null; start: CalFix | null }) {
  const [step, setStep] = useState(() => Math.max(0, STEPS.findIndex((s) => s.id === start)));
  useEffect(() => {
    const i = STEPS.findIndex((s) => s.id === start);
    if (i >= 0) setStep(i);
  }, [start]);
  const snap = useCalib();
  const v = status.vehicle;
  const { info } = useSetupInfo(params?.version, v ? `${v.system_id}/${v.autopilot}/${v.class}` : "");

  if (!status.vehicle_alive || !v) {
    return <div className="empty big">Connect your drone first — press “Connect drone” at the top.</div>;
  }
  const done = (id: CalFix) =>
    id === "accel" ? snap?.accel.phase === "Success" : id === "compass" ? snap?.mag.phase === "Success" : snap?.rc.step === "Done";
  const s = STEPS[step];

  return (
    <div className="easy-setup">
      <div className="easy-setup-side">
        <CalCheckCard params={params} onFix={(f) => setStep(Math.max(0, STEPS.findIndex((x) => x.id === f)))} />
        <ol className="wizard-steps">
        {STEPS.map((x, i) => (
          <li key={x.id} className={`${i === step ? "sel" : ""} ${done(x.id) ? "done" : ""}`}>
            <button onClick={() => setStep(i)}>
              <span className="num">{done(x.id) ? "✓" : i + 1}</span>
              {x.title}
            </button>
          </li>
        ))}
        </ol>
      </div>
      <div className="wizard-card">
        <h2>{s.title}</h2>
        <p>{s.why}</p>
        <p className="dim">{s.how}</p>
        {v.armed && <p className="warn-text">Stop the motors before calibrating.</p>}
        <div className="wizard-body">
          {!snap ? (
            <div className="empty">Loading…</div>
          ) : s.id === "accel" ? (
            <>
              <QuickCal state={snap.quick} armed={!!v.armed} />
              <AccelCal state={snap.accel} autopilot={v.autopilot} log={snap.log} />
            </>
          ) : s.id === "compass" ? (
            <CompassCal state={snap.mag} autopilot={v.autopilot} log={snap.log} />
          ) : (
            <RadioCal rc={snap.rc} map={info?.rc_map ?? null} />
          )}
        </div>
        <footer>
          <button disabled={step === 0} onClick={() => setStep(step - 1)}>
            ← Back
          </button>
          <div className="spacer" />
          {step < STEPS.length - 1 ? (
            <button className={done(s.id) ? "primary" : ""} onClick={() => setStep(step + 1)}>
              {done(s.id) ? "Next →" : "Skip →"}
            </button>
          ) : (
            done(s.id) && <span className="ok-text">All set. Head to Fly.</span>
          )}
        </footer>
      </div>
    </div>
  );
}
