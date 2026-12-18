import { useRef, useState } from "react";
import { api, type ParamRow, type PayloadAction, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

/** Gimbal aiming and camera / video triggers (MAVLink commands; the vehicle must have a mount / camera configured). */
export function PayloadPage({ status, rows }: { status: VehicleStatus; rows: ParamRow[] }) {
  const toast = useToast();
  const [pitch, setPitch] = useState(0);
  const [yaw, setYaw] = useState(0);
  const [interval, setIntervalS] = useState(2);
  const [count, setCount] = useState(0);
  const [recording, setRecording] = useState(false);
  const [shooting, setShooting] = useState(false);
  const lastSend = useRef(0);

  const send = (a: PayloadAction) => api.payload(a).catch((e) => toast("error", String(e)));
  const aim = (p: number, y: number, force = false) => {
    // Dragging sends at most ~8/s; releasing always sends the final angle.
    const now = performance.now();
    if (!force && now - lastSend.current < 120) return;
    lastSend.current = now;
    send({ kind: "gimbal", pitch: p, yaw: y });
  };

  const mnt = rows.find((r) => r.name === "MNT1_TYPE" || r.name === "MNT_TYPE");
  const noMount = mnt && Number(mnt.value) === 0;

  if (!status.vehicle_alive) return <div className="tune-empty">Connect to the vehicle to control its gimbal and camera.</div>;

  return (
    <div className="payload">
      {noMount && <div className="payload-hint">No gimbal is configured on this vehicle ({mnt!.name} = 0). Set it in Config → Gimbal / camera and reboot.</div>}
      <section className="tune-group">
        <h3>Gimbal</h3>
        <div className="payload-aim">
          <div className="payload-pad" role="group" aria-label="Quick angles">
            <button onClick={() => (setPitch(0), setYaw(0), aim(0, 0, true))}>Level, forward</button>
            <button onClick={() => (setPitch(-90), aim(-90, yaw, true))}>Straight down</button>
            <button onClick={() => (setPitch(-45), aim(-45, yaw, true))}>Down 45°</button>
          </div>
          <div className="tune-field" style={{ gridTemplateColumns: "90px 1fr 70px" }}>
            <span>Tilt</span>
            <input type="range" min={-90} max={30} value={pitch} onChange={(e) => (setPitch(Number(e.target.value)), aim(Number(e.target.value), yaw))} onPointerUp={() => aim(pitch, yaw, true)} onKeyUp={() => aim(pitch, yaw, true)} />
            <span className="mono">{pitch}°</span>
            <span>Pan</span>
            <input type="range" min={-180} max={180} value={yaw} onChange={(e) => (setYaw(Number(e.target.value)), aim(pitch, Number(e.target.value)))} onPointerUp={() => aim(pitch, yaw, true)} onKeyUp={() => aim(pitch, yaw, true)} />
            <span className="mono">{yaw}°</span>
          </div>
        </div>
      </section>
      <section className="tune-group">
        <h3>Camera</h3>
        <div className="payload-row">
          <button className="primary" onClick={() => send({ kind: "photo" })}>Take photo</button>
          <button className={recording ? "rec" : ""} onClick={() => (send({ kind: recording ? "video_stop" : "video_start" }), setRecording(!recording))}>
            {recording ? "■ Stop video" : "● Start video"}
          </button>
        </div>
        <div className="payload-row">
          <label className="inline">Every <input type="number" min={0.5} step={0.5} value={interval} onChange={(e) => setIntervalS(Number(e.target.value))} style={{ width: 64 }} /> s</label>
          <label className="inline">Count <input type="number" min={0} value={count} onChange={(e) => setCount(Number(e.target.value))} style={{ width: 64 }} /> <span className="dim small">(0 = until stopped)</span></label>
          <button onClick={() => (send(shooting ? { kind: "stop_photos" } : { kind: "interval", seconds: interval, count }), setShooting(!shooting))}>
            {shooting ? "Stop photos" : "Start interval photos"}
          </button>
        </div>
        <p className="dim small">
          Commands are sent and forgotten: the buttons show what you asked for, not what the camera did. Check the camera or the vehicle's
          messages. Mapping runs can trigger photos by distance from a mission instead (Plan → Camera trigger distance).
        </p>
      </section>
    </div>
  );
}
