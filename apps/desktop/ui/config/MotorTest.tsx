import { useState } from "react";
import { api, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

const LETTERS = "ABCDEFGH";

/** Spin each motor briefly to check position and direction. Props off; vehicle disarmed. */
export function MotorTest({ status, motors }: { status: VehicleStatus; motors: number }) {
  const toast = useToast();
  const [percent, setPercent] = useState(5);
  const [seconds, setSeconds] = useState(2);
  const [safe, setSafe] = useState(false);
  const armed = !!status.vehicle?.armed;
  const ok = safe && !armed;

  const run = (motor: number, count: number) => api.motorTest(motor, percent, seconds, count).catch((e) => toast("error", String(e)));

  return (
    <section className="tune-group motor-test">
      <h3>Motor test</h3>
      <p className="dim small">
        Spins one motor at a time so you can check that it is wired to the right output and turns the right way (compare with the
        frame diagram on ardupilot.org). The vehicle must be disarmed, and ArduPilot may need its safety switch pressed first.
      </p>
      <label className="motor-safe">
        <input type="checkbox" checked={safe} onChange={(e) => setSafe(e.target.checked)} />
        <b>The propellers are removed</b>
      </label>
      {armed && <div className="tune-err">The vehicle is armed: disarm it first.</div>}
      <div className="tune-field" style={{ gridTemplateColumns: "140px 1fr 70px" }}>
        <span>Throttle</span>
        <input type="range" min={1} max={30} step={1} value={percent} onChange={(e) => setPercent(Number(e.target.value))} />
        <span className="mono">{percent} %</span>
        <span>Duration</span>
        <input type="range" min={1} max={10} step={1} value={seconds} onChange={(e) => setSeconds(Number(e.target.value))} />
        <span className="mono">{seconds} s</span>
      </div>
      <div className="motor-grid">
        {Array.from({ length: motors }, (_, i) => (
          <button key={i} disabled={!ok} onClick={() => run(i + 1, 1)} title={`Spin motor ${i + 1}`}>
            <b>{LETTERS[i]}</b>
            <span className="dim small">motor {i + 1}</span>
          </button>
        ))}
      </div>
      <div className="actions-row" style={{ display: "flex", gap: 8 }}>
        <button disabled={!ok} onClick={() => run(1, motors)}>Test all in order</button>
        <button onClick={() => api.motorTest(1, 0, 0.1, 8).catch(() => {})}>Stop</button>
      </div>
    </section>
  );
}
