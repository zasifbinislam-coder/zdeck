import { ALL_POSES, api, type AccelState, type Autopilot } from "../api";
import { useToast } from "../components/Toasts";
import { CalLog } from "./CalLog";
import { PoseDiagram, poseLabel } from "./PoseDiagram";

export function AccelCal({ state, autopilot, log }: { state: AccelState; autopilot: Autopilot; log: { severity: string; text: string }[] }) {
  const toast = useToast();
  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));
  const active = state.phase === "Starting" || state.phase === "Running";
  const px4 = autopilot === "Px4";
  const shown = state.pose ?? (active ? null : "Level");

  return (
    <div className="cal">
      <section className="cal-main">
        <h2>6-point accelerometer calibration</h2>
        <p className="dim">
          {px4
            ? "PX4 detects the orientation automatically: place the vehicle in each position and hold it still until the side turns green."
            : "ArduPilot asks for each position in turn. Place the vehicle, hold it still, then press Done."}
        </p>

        <div className={`stage ${state.sampling ? "sampling" : ""}`}>
          {shown ? <PoseDiagram pose={shown} size={220} state={state.phase === "Success" ? "done" : "current"} /> : <div className="pose-placeholder">Rotate to any remaining side</div>}
          <div className="stage-text">
            <div className={`phase phase-${state.phase.toLowerCase()}`}>{state.phase === "Idle" ? "Ready" : state.phase}</div>
            <div className="msg">{state.message || "Place the vehicle on a flat surface, disarmed, and press Start."}</div>
            {state.sampling && <div className="hold">● Hold still</div>}
          </div>
        </div>

        <div className="actions-row">
          {!active ? (
            <button className="primary" onClick={() => run(api.calib({ type: "StartAccel" }))}>
              {state.phase === "Idle" ? "Start" : "Restart"}
            </button>
          ) : (
            <>
              {!px4 && (
                <button className="primary big" disabled={!state.needs_confirm} onClick={() => run(api.calib({ type: "ConfirmAccel" }))}>
                  {state.needs_confirm ? `Done — vehicle is ${state.pose ? poseLabel(state.pose).toLowerCase() : "placed"}` : "Waiting…"}
                </button>
              )}
              <button onClick={() => run(api.calib({ type: "CancelAccel" }))}>Cancel</button>
            </>
          )}
        </div>
      </section>

      <section className="pose-grid">
        {ALL_POSES.map((p) => {
          const st = state.completed.includes(p) ? "done" : state.pose === p ? "current" : "pending";
          return (
            <div key={p} className={`pose-tile tile-${st}`}>
              <PoseDiagram pose={p} size={96} state={st} />
              <span>
                {st === "done" && "✓ "}
                {poseLabel(p)}
              </span>
            </div>
          );
        })}
      </section>
      <CalLog log={log} />
    </div>
  );
}
