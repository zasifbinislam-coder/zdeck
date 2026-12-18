import { useState } from "react";
import { api, type Autopilot, type EscCalState } from "../api";
import { useToast } from "../components/Toasts";

/**
 * ESC calibration teaches the ESCs the throttle range. The motors can spin at full power, so the user
 * must confirm the propellers are off; the vehicle cannot check that.
 *  - PX4: battery unplugged (USB power only), press Calibrate, plug the battery in when told.
 *  - ArduPilot: set ESC_CALIBRATION = 3, then power-cycle (USB off, USB on, battery on).
 */
export function EscCal({ state, autopilot, armed }: { state: EscCalState; autopilot: Autopilot; armed: boolean }) {
  const toast = useToast();
  const [propsOff, setPropsOff] = useState(false);
  const [armedForBoot, setArmedForBoot] = useState(false);
  const px4 = autopilot === "Px4";
  const busy = state.phase === "Starting" || state.phase === "Running";

  const startPx4 = () => api.calib({ type: "Esc" }).catch((e) => toast("error", String(e)));
  const scheduleAp = async () => {
    try {
      await api.paramWrite("ESC_CALIBRATION", "3");
      setArmedForBoot(true);
    } catch (e) {
      toast("error", String(e));
    }
  };
  const cancelAp = async () => {
    try {
      await api.paramWrite("ESC_CALIBRATION", "0");
      setArmedForBoot(false);
    } catch (e) {
      toast("error", String(e));
    }
  };

  if (autopilot === "Other") return <div className="empty">ESC calibration is available for ArduPilot and PX4.</div>;

  return (
    <section className="cal-esc">
      <div className="cal-esc-warn">
        <b>Remove the propellers first.</b> During calibration the motors can spin up at full power.
      </div>
      <label className="cal-esc-check">
        <input type="checkbox" checked={propsOff} onChange={(e) => setPropsOff(e.target.checked)} />
        The propellers are removed.
      </label>
      {px4 ? (
        <>
          <ol className="cal-esc-steps">
            <li>Unplug the battery. Keep the board powered from USB.</li>
            <li>Turn the safety switch off (if the vehicle has one).</li>
            <li>Press Calibrate, then plug the battery in when asked and wait for the beeps.</li>
          </ol>
          <button className="primary" disabled={!propsOff || armed || busy} title={armed ? "Disarm first" : undefined} onClick={startPx4}>
            {busy ? "Working…" : "Calibrate ESCs"}
          </button>
          {state.phase !== "Idle" && <p className={`phase phase-${state.phase.toLowerCase()}`}>{state.message}</p>}
        </>
      ) : (
        <>
          <ol className="cal-esc-steps">
            <li>Press the button below. It sets ESC_CALIBRATION to 3 on the vehicle.</li>
            <li>Unplug the battery and USB.</li>
            <li>Plug in USB, then the battery. The ESCs beep and calibrate by themselves; the parameter resets to 0 afterwards.</li>
          </ol>
          {armedForBoot ? (
            <>
              <p className="phase phase-running">Done: ESC_CALIBRATION = 3. Now power-cycle the vehicle as described above.</p>
              <button onClick={cancelAp}>Cancel (set back to 0)</button>
            </>
          ) : (
            <button className="primary" disabled={!propsOff || armed} title={armed ? "Disarm first" : undefined} onClick={scheduleAp}>
              Prepare ESC calibration
            </button>
          )}
        </>
      )}
    </section>
  );
}
