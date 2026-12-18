import { useState } from "react";
import { ask } from "@tauri-apps/plugin-dialog";
import { api, type VehicleOp, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { useTelemetry } from "../flight/telemetryStore";

const num = (s: string, d = 0) => (s.trim() === "" || Number.isNaN(Number(s)) ? d : Number(s));

/**
 * Vehicle actions that do not belong on the flight screen: home / EKF origin, servo and relay
 * outputs, RC-switch functions, reboots, and an expert "send any command" box. Every action shows
 * the vehicle's own answer (accepted / denied / unsupported).
 */
export function ActionsPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const t = useTelemetry(500);
  const [busy, setBusy] = useState(false);
  const [lat, setLat] = useState("");
  const [lon, setLon] = useState("");
  const [alt, setAlt] = useState("0");
  const [servo, setServo] = useState({ ch: "9", pwm: "1500", count: "3", cycle: "1" });
  const [relay, setRelay] = useState({ idx: "0", count: "3", cycle: "1" });
  const [aux, setAux] = useState({ fn: "", pos: "2" });
  const [custom, setCustom] = useState({ cmd: "", p: ["0", "0", "0", "0", "0", "0", "0"] });

  if (!status.vehicle_alive) return <div className="tune-empty">Connect to the vehicle to use its actions.</div>;
  const armed = !!status.vehicle?.armed;

  const run = async (op: VehicleOp, confirm?: { title: string; text: string; again?: string }) => {
    if (confirm) {
      if (!(await ask(confirm.text, { title: confirm.title, kind: "warning" }))) return;
      if (confirm.again && !(await ask(confirm.again, { title: confirm.title, kind: "warning" }))) return;
    }
    setBusy(true);
    try {
      toast("ok", await api.vehicleOperate(op));
    } catch (e) {
      toast("error", String(e));
    } finally {
      setBusy(false);
    }
  };
  const here = () => {
    if (!t || !t.lat) return toast("error", "No GPS position yet");
    setLat(t.lat.toFixed(7));
    setLon(t.lon.toFixed(7));
    setAlt(t.alt_amsl.toFixed(1));
  };
  const pos = () => ({ lat: num(lat, NaN), lon: num(lon, NaN), alt: num(alt) });

  return (
    <div className="actions">
      <section className="tune-group">
        <h3>Home and origin</h3>
        <p className="dim small">Home is where Return-to-Launch goes and the zero of "height above home". Set it before takeoff if the GPS drifted.</p>
        <div className="act-row">
          <button disabled={busy} onClick={() => run({ op: "set_home_here" }, { title: "Set home", text: "Make the vehicle's current position the new home?" })}>Set home here</button>
        </div>
        <div className="act-row">
          <label>Latitude <input value={lat} onChange={(e) => setLat(e.target.value)} inputMode="decimal" placeholder="23.8103" /></label>
          <label>Longitude <input value={lon} onChange={(e) => setLon(e.target.value)} inputMode="decimal" placeholder="90.4125" /></label>
          <label>Altitude (m, sea level) <input value={alt} onChange={(e) => setAlt(e.target.value)} inputMode="decimal" /></label>
          <button onClick={here}>Use vehicle position</button>
        </div>
        <div className="act-row">
          <button disabled={busy} onClick={() => run({ op: "set_home", ...pos() }, { title: "Set home", text: `Move home to ${lat}, ${lon}?` })}>Set home to these coordinates</button>
          <button disabled={busy} onClick={() => run({ op: "set_ekf_origin", ...pos() })} title="Only accepted before the vehicle has a GPS lock">Set EKF origin</button>
        </div>
        <p className="dim small">The EKF origin is the filter's own zero. The vehicle accepts it only before it has one (no GPS lock yet), which is how GPS-free indoor setups get a position; it sends no answer.</p>
      </section>

      <section className="tune-group">
        <h3>Servo and relay outputs</h3>
        <p className="dim small">Drives a spare output directly (a sprayer pump, a latch, a light). The output must be set to "Disabled/GPIO" (servo function 0) in Config → Servo outputs, or the autopilot takes it back.</p>
        <div className="act-row">
          <label>Servo channel <input value={servo.ch} onChange={(e) => setServo({ ...servo, ch: e.target.value })} inputMode="numeric" style={{ width: 70 }} /></label>
          <label>Pulse (µs) <input value={servo.pwm} onChange={(e) => setServo({ ...servo, pwm: e.target.value })} inputMode="numeric" style={{ width: 90 }} /></label>
          <input type="range" min={1000} max={2000} step={10} value={num(servo.pwm, 1500)} onChange={(e) => setServo({ ...servo, pwm: e.target.value })} aria-label="Pulse width" />
          <button disabled={busy} onClick={() => run({ op: "set_servo", channel: num(servo.ch), pwm: num(servo.pwm) })}>Move</button>
        </div>
        <div className="act-row">
          <label>Repeat <input value={servo.count} onChange={(e) => setServo({ ...servo, count: e.target.value })} inputMode="numeric" style={{ width: 60 }} /> times</label>
          <label>every <input value={servo.cycle} onChange={(e) => setServo({ ...servo, cycle: e.target.value })} inputMode="decimal" style={{ width: 60 }} /> s</label>
          <button disabled={busy} onClick={() => run({ op: "repeat_servo", channel: num(servo.ch), pwm: num(servo.pwm), count: num(servo.count), cycle_s: num(servo.cycle, 1) })}>Repeat servo</button>
        </div>
        <div className="act-row">
          <label>Relay number <input value={relay.idx} onChange={(e) => setRelay({ ...relay, idx: e.target.value })} inputMode="numeric" style={{ width: 70 }} /></label>
          <button disabled={busy} onClick={() => run({ op: "set_relay", index: num(relay.idx), on: true })}>On</button>
          <button disabled={busy} onClick={() => run({ op: "set_relay", index: num(relay.idx), on: false })}>Off</button>
          <label>Repeat <input value={relay.count} onChange={(e) => setRelay({ ...relay, count: e.target.value })} inputMode="numeric" style={{ width: 60 }} /> times every <input value={relay.cycle} onChange={(e) => setRelay({ ...relay, cycle: e.target.value })} inputMode="decimal" style={{ width: 60 }} /> s</label>
          <button disabled={busy} onClick={() => run({ op: "repeat_relay", index: num(relay.idx), count: num(relay.count), cycle_s: num(relay.cycle, 1) })}>Repeat relay</button>
        </div>
      </section>

      <section className="tune-group">
        <h3>RC switch function</h3>
        <p className="dim small">Does what flipping an RC switch would. Use the function number from the vehicle's <code>RCx_OPTION</code> list (Config → Switches shows the choices for your firmware).</p>
        <div className="act-row">
          <label>Function number <input value={aux.fn} onChange={(e) => setAux({ ...aux, fn: e.target.value })} inputMode="numeric" style={{ width: 90 }} /></label>
          <label>Switch position
            <select value={aux.pos} onChange={(e) => setAux({ ...aux, pos: e.target.value })}>
              <option value="0">Low</option><option value="1">Middle</option><option value="2">High</option>
            </select>
          </label>
          <button disabled={busy || aux.fn.trim() === ""} onClick={() => run({ op: "aux_function", function: num(aux.fn), position: num(aux.pos) }, { title: "RC switch function", text: `Run switch function ${aux.fn} (position ${["low", "middle", "high"][num(aux.pos)]})? Some functions arm, disarm or change the flight mode.` })}>Run</button>
        </div>
      </section>

      <section className="tune-group">
        <h3>Vehicle</h3>
        {armed && <p className="warn-text small">Armed: reboot, calibration, format and script actions are refused until it is disarmed.</p>}
        <div className="act-row wrap">
          <button disabled={busy} onClick={() => run({ op: "mission_start" })}>Start mission</button>
          <button disabled={busy || armed} onClick={() => run({ op: "calibrate_baro" })} title="Keep the vehicle still">Calibrate barometer</button>
          <button disabled={busy} onClick={() => run({ op: "battery_reset" }, { title: "Battery reset", text: "Tell the vehicle the battery is full (100 %)? Only do this after fitting a fully charged pack." })}>Battery full</button>
          <button disabled={busy} onClick={() => run({ op: "system_time" })}>Set vehicle clock</button>
          <button disabled={busy || armed} onClick={() => run({ op: "script_restart" })}>Restart scripts</button>
          <button disabled={busy || armed} onClick={() => run({ op: "script_stop" })}>Stop scripts</button>
          <button disabled={busy || armed} onClick={() => run({ op: "reboot_autopilot" }, { title: "Reboot", text: "Reboot the flight controller? The link drops for about 10 seconds." })}>Reboot autopilot</button>
          <button disabled={busy || armed} onClick={() => run({ op: "reboot_mass_storage" }, { title: "Reboot", text: "Reboot so the SD card appears as a USB drive? Use a USB cable to the board." })}>Reboot as USB drive</button>
          <button disabled={busy || armed} onClick={() => run({ op: "format_sd" }, { title: "Format SD card", text: "Erase EVERYTHING on the vehicle's SD card (logs, terrain, scripts)? This cannot be undone." })}>Format SD card</button>
        </div>
      </section>

      <section className="tune-group danger">
        <h3>Emergency</h3>
        <p className="dim small">These work in flight and cannot be undone.</p>
        <div className="act-row">
          <button className="danger-btn" disabled={busy} onClick={() => run({ op: "parachute_release" }, { title: "Release parachute", text: "Release the parachute now?" })}>Release parachute</button>
          <button className="danger-btn" disabled={busy} onClick={() => run({ op: "terminate_flight" }, { title: "Terminate flight", text: "Stop all motors NOW? The vehicle will fall out of the sky.", again: "Are you really sure? Terminating in flight destroys the vehicle and can hurt people below." })}>Terminate flight (stop motors)</button>
        </div>
      </section>

      <details className="tune-group">
        <summary><b>Send any command (experts)</b></summary>
        <p className="dim small">Sends a MAVLink command by its number with up to 7 parameters and shows the vehicle's answer. A wrong command can do anything the vehicle supports.</p>
        <div className="act-row wrap">
          <label>Command <input value={custom.cmd} onChange={(e) => setCustom({ ...custom, cmd: e.target.value })} inputMode="numeric" style={{ width: 90 }} /></label>
          {custom.p.map((v, i) => (
            <label key={i}>p{i + 1} <input value={v} onChange={(e) => setCustom({ ...custom, p: custom.p.map((x, j) => (j === i ? e.target.value : x)) })} inputMode="decimal" style={{ width: 80 }} /></label>
          ))}
          <button disabled={busy || custom.cmd.trim() === ""} onClick={() => run({ op: "custom", command: num(custom.cmd), params: custom.p.map((x) => num(x)) }, { title: "Send command", text: `Send command ${custom.cmd} to the vehicle?` })}>Send</button>
        </div>
      </details>
    </div>
  );
}
