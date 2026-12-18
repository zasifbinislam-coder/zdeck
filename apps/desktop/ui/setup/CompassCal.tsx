import { ALL_POSES, api, type Autopilot, type CompassProgress, type MagState } from "../api";
import { useToast } from "../components/Toasts";
import { CalLog } from "./CalLog";
import { MagSphere } from "./MagSphere";
import { PoseDiagram, poseLabel } from "./PoseDiagram";
import { ProgressRing } from "./ProgressRing";

/** ArduPilot fitness = RMS residual (mGauss); COMPASS_CAL_FIT default limit is 16. */
function fitnessLabel(f: number) {
  return f <= 8 ? "Good" : f <= 16 ? "Acceptable" : "Poor";
}

function compassName(c: CompassProgress) {
  return c.id === 0 ? "Primary" : c.id === 1 ? "Secondary" : `Compass ${c.id + 1}`;
}

export function CompassCal({ state, autopilot, log }: { state: MagState; autopilot: Autopilot; log: { severity: string; text: string }[] }) {
  const toast = useToast();
  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));
  const active = state.phase === "Starting" || state.phase === "Running";
  const px4 = autopilot === "Px4";
  const rmsPct = state.fit ? (100 * state.fit.rms) / state.fit.radius : null;

  return (
    <div className="cal">
      <section className="cal-main">
        <h2>Compass calibration</h2>
        <p className="dim">
          Hold the vehicle away from metal and electronics. Rotate it slowly so every side points down at least once, until the sphere is evenly covered.
        </p>

        <div className="mag-layout">
          <div className="rings">
            {px4 ? (
              <ProgressRing pct={state.px4_pct ?? 0} label="All compasses" tone={state.phase === "Success" ? "ok" : state.phase === "Failed" ? "err" : "accent"} />
            ) : state.compasses.length ? (
              state.compasses.map((c) => (
                <ProgressRing
                  key={c.id}
                  pct={c.pct}
                  label={compassName(c)}
                  sub={c.fitness !== null ? `fit ${c.fitness.toFixed(1)} · ${fitnessLabel(c.fitness)}` : c.status}
                  tone={c.done ? (c.ok ? "ok" : "err") : "accent"}
                />
              ))
            ) : (
              <ProgressRing pct={0} label="Waiting for compasses" />
            )}
          </div>
          <div className="sphere-col">
            <MagSphere samples={state.samples} fit={state.fit} />
            <div className="fit-stats">
              <div>
                <span className="dim">Samples</span> {state.samples}
              </div>
              <div>
                <span className="dim">Coverage</span> <b className={state.coverage > 0.85 ? "good" : state.coverage > 0.6 ? "" : "bad"}>{Math.round(state.coverage * 100)}%</b>
              </div>
              <div>
                <span className="dim">Field</span> {state.fit ? `${Math.round(state.fit.radius)} mG` : "—"}
              </div>
              <div title="RMS distance of samples from the fitted sphere, as % of radius">
                <span className="dim">Fit error</span>{" "}
                <b className={rmsPct === null ? "" : rmsPct < 5 ? "good" : rmsPct < 10 ? "" : "bad"}>{rmsPct === null ? "—" : `${rmsPct.toFixed(1)}%`}</b>
              </div>
            </div>
          </div>
        </div>

        {px4 && (
          <div className="pose-grid small">
            {ALL_POSES.map((p) => {
              const st = state.px4_completed.includes(p) ? "done" : state.px4_current === p ? "current" : "pending";
              return (
                <div key={p} className={`pose-tile tile-${st}`}>
                  <PoseDiagram pose={p} size={72} state={st} />
                  <span>{poseLabel(p)}</span>
                </div>
              );
            })}
          </div>
        )}

        <div className={`phase-line phase-${state.phase.toLowerCase()}`}>{state.message || "Press Start, then begin rotating the vehicle."}</div>
        {state.reboot_required && !state.needs_accept && <div className="warn-text">Reboot the flight controller to apply the new offsets.</div>}

        <div className="actions-row">
          {!active && (
            <button className="primary" onClick={() => run(api.calib({ type: "StartMag" }))}>
              {state.phase === "Idle" ? "Start" : "Restart"}
            </button>
          )}
          {active && <button onClick={() => run(api.calib({ type: "CancelMag" }))}>Cancel</button>}
          {state.needs_accept && (
            <button className="commit" onClick={() => run(api.calib({ type: "AcceptMag" }))}>
              Accept & save
            </button>
          )}
        </div>
      </section>
      <CalLog log={log} />
    </div>
  );
}
