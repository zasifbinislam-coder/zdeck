import { useCallback, useEffect, useState } from "react";
import { api, type P2Check, type P2FlyFeeling, type P2Frame, type P2Info, type P2RcType, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { AccelCal } from "../setup/AccelCal";
import { useCalib } from "../setup/useSetup";

/** True once the connected vehicle owns the P2's own `JIYIVERSION` parameter. Other boards never match. */
export function useP2Detected(status: VehicleStatus): boolean {
  const [detected, setDetected] = useState(false);
  const alive = status.connected && status.vehicle_alive;
  useEffect(() => {
    if (!alive) {
      setDetected(false);
      return;
    }
    let live = true;
    const poll = () =>
      api.p2Info().then(
        (i) => live && setDetected(i.settings.detected),
        () => live && setDetected(false),
      );
    poll();
    // The parameter arrives with the parameter download; keep asking until it does (cheap, local).
    const t = setInterval(poll, 3000);
    return () => {
      live = false;
      clearInterval(t);
    };
  }, [alive, status.vehicle?.system_id]);
  return detected;
}

function useP2Info(): { info: P2Info | null; reload: () => void } {
  const [info, setInfo] = useState<P2Info | null>(null);
  const reload = useCallback(() => {
    api.p2Info().then(setInfo, () => setInfo(null));
  }, []);
  useEffect(() => {
    api.p2Refresh().catch(() => {});
    reload();
    const t = setInterval(reload, 700);
    return () => clearInterval(t);
  }, [reload]);
  return { info, reload };
}

// ---- airframe pictures ----------------------------------------------------------------------

/** Motor angles (degrees clockwise from the nose) and how many motors stack on one arm. */
function layout(f: P2Frame): { arms: number[]; stacked: boolean } {
  switch (f.id) {
    case "x4": return { arms: [45, 135, 225, 315], stacked: false };
    case "plus4": return { arms: [0, 90, 180, 270], stacked: false };
    case "x6": return { arms: [30, 90, 150, 210, 270, 330], stacked: false };
    case "plus6": return { arms: [0, 60, 120, 180, 240, 300], stacked: false };
    case "y6a": return { arms: [0, 120, 240], stacked: true };
    case "y6b": return { arms: [180, 300, 60], stacked: true };
    case "x8": return { arms: [22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5], stacked: false };
    case "plus8": return { arms: [0, 45, 90, 135, 180, 225, 270, 315], stacked: false };
    default: return { arms: [30, 60, 90, 120, 150, 210, 240, 270, 300, 330].filter((_, i) => i !== 4 && i !== 5), stacked: false }; // v8: a V that opens to the rear
  }
}

function FramePicture({ f, size = 84 }: { f: P2Frame; size?: number }) {
  const { arms, stacked } = layout(f);
  const c = size / 2;
  const r = size * (f.motors >= 8 ? 0.36 : 0.34);
  const rotor = size * (f.motors >= 8 || stacked ? 0.065 : 0.1);
  const pt = (deg: number, k = 1) => [c + Math.sin((deg * Math.PI) / 180) * r * k, c - Math.cos((deg * Math.PI) / 180) * r * k];
  return (
    <svg width={size} height={size} viewBox={`0 0 ${size} ${size}`} aria-hidden>
      {arms.map((a) => {
        const [x, y] = pt(a);
        return <line key={`l${a}`} x1={c} y1={c} x2={x} y2={y} stroke="currentColor" strokeWidth={2} opacity={0.6} />;
      })}
      {arms.flatMap((a) => {
        const [x, y] = pt(a);
        return stacked
          ? [<circle key={`a${a}`} cx={x} cy={y - 4} r={rotor} fill="none" stroke="currentColor" strokeWidth={1.5} />, <circle key={`b${a}`} cx={x} cy={y + 4} r={rotor} fill="none" stroke="currentColor" strokeWidth={1.5} />]
          : [<circle key={a} cx={x} cy={y} r={rotor} fill="none" stroke="currentColor" strokeWidth={1.5} />];
      })}
      <circle cx={c} cy={c} r={size * 0.07} fill="currentColor" />
      <polygon points={`${c},${size * 0.02} ${c - 4},${size * 0.1} ${c + 4},${size * 0.1}`} fill="var(--accent, currentColor)" />
    </svg>
  );
}

// ---- small helpers ----------------------------------------------------------------------------

function num(t: string): number | null {
  const v = Number(t);
  return t.trim() !== "" && Number.isFinite(v) ? v : null;
}

function Pending({ what }: { what: string }) {
  return <p className="dim">{what} has not been read from the board yet — it appears after the parameters download.</p>;
}

// ---- tabs -------------------------------------------------------------------------------------

function Airframe({ info, reload }: { info: P2Info; reload: () => void }) {
  const toast = useToast();
  const pro = info.settings.version === 20;
  const pick = (f: P2Frame) =>
    api.p2SetFrame(f.id).then(
      () => {
        toast("ok", `Airframe set to ${f.label}. Power-cycle the board to apply it.`);
        reload();
      },
      (e) => toast("error", String(e)),
    );
  return (
    <section className="card">
      <h3>Airframe</h3>
      <p className="dim">Pick the layout that matches your aircraft and motor numbering. Eight-motor frames need a P2 Pro. Power-cycle the board after changing it.</p>
      <div style={{ display: "flex", flexWrap: "wrap", gap: 10 }}>
        {info.frames.map((f) => {
          const locked = f.pro_only && !pro;
          return (
            <button key={f.id} className={info.settings.frame === f.id ? "sel" : ""} disabled={locked} title={locked ? "P2 Pro only" : ""} onClick={() => pick(f)} style={{ display: "grid", justifyItems: "center", gap: 4, padding: 8, ...(info.settings.frame === f.id ? { borderColor: "var(--accent)", boxShadow: "0 0 0 1px var(--accent)", background: "color-mix(in srgb, var(--accent) 16%, transparent)" } : {}) }}>
              <FramePicture f={f} />
              <span>{f.label}</span>
            </button>
          );
        })}
      </div>
      {info.settings.frame === null && <p className="dim">The current airframe is not one of the P2 layouts (or has not been read yet).</p>}
    </section>
  );
}

function Receiver({ info, reload }: { info: P2Info; reload: () => void }) {
  const toast = useToast();
  const set = (t: P2RcType) =>
    api.p2SetRcType(t).then(
      () => {
        toast("ok", "Receiver type saved. Power-cycle the board, then calibrate the radio in Setup → Radio.");
        reload();
      },
      (e) => toast("error", String(e)),
    );
  return (
    <section className="card">
      <h3>Receiver type</h3>
      {info.settings.rc_type === null && <Pending what="RC_TYPE" />}
      <div className="seg">
        {(["Pwm", "Ppm", "Sbus"] as P2RcType[]).map((t) => (
          <button key={t} className={info.settings.rc_type === t ? "sel" : ""} onClick={() => set(t)}>
            {t === "Sbus" ? "S.BUS" : t.toUpperCase()}
          </button>
        ))}
      </div>
    </section>
  );
}

function Battery({ info, reload }: { info: P2Info; reload: () => void }) {
  const toast = useToast();
  const s = info.settings;
  const [landing, setLanding] = useState(true);
  const [first, setFirst] = useState("");
  const [critical, setCritical] = useState("");
  const [measured, setMeasured] = useState("");
  const [shown, setShown] = useState("");
  const [seeded, setSeeded] = useState(false);
  useEffect(() => {
    if (!seeded && s.battery_first_alarm !== null && s.battery_alarm !== null && s.battery_landing !== null) {
      setFirst(String(s.battery_first_alarm));
      setCritical(String(s.battery_alarm));
      setLanding(s.battery_landing);
      setSeeded(true);
    }
  }, [seeded, s.battery_first_alarm, s.battery_alarm, s.battery_landing]);
  const save = () => {
    const f = num(first), c = num(critical);
    if (f === null || c === null) return toast("error", "Enter both voltages as numbers.");
    api.p2SetBattery(landing, f, c).then(() => { toast("ok", "Battery protection saved."); reload(); }, (e) => toast("error", String(e)));
  };
  const calibrate = () => {
    const m = num(measured), d = num(shown);
    if (m === null || d === null) return toast("error", "Enter the measured and the displayed voltage.");
    api.p2CalibrateBattery(m, d).then((v) => { toast("ok", `Voltage multiplier set to ${v.toFixed(4)}.`); setMeasured(""); setShown(""); reload(); }, (e) => toast("error", String(e)));
  };
  return (
    <>
      <section className="card">
        <h3>Low-battery protection</h3>
        {s.battery_alarm === null && <Pending what="The battery settings" />}
        <label><input type="checkbox" checked={landing} onChange={(e) => setLanding(e.target.checked)} /> Land automatically at the critical voltage (otherwise only sound the alarm)</label>
        <label>First alarm (V) <input value={first} onChange={(e) => setFirst(e.target.value)} inputMode="decimal" style={{ width: 90 }} /></label>
        <label>Critical voltage (V) <input value={critical} onChange={(e) => setCritical(e.target.value)} inputMode="decimal" style={{ width: 90 }} /></label>
        <div className="actions-row"><button className="primary" onClick={save}>Save</button></div>
      </section>
      <section className="card">
        <h3>Voltage calibration</h3>
        <p className="dim">Measure the pack with a multimeter and enter what the board displays at the same moment. The multiplier is corrected so they match.</p>
        <label>Measured (V) <input value={measured} onChange={(e) => setMeasured(e.target.value)} inputMode="decimal" style={{ width: 90 }} /></label>
        <label>Displayed (V) <input value={shown} onChange={(e) => setShown(e.target.value)} inputMode="decimal" style={{ width: 90 }} /></label>
        <div className="actions-row"><button onClick={calibrate}>Calibrate</button></div>
        {s.battery_mult !== null && <p className="dim">Current multiplier: {s.battery_mult.toFixed(4)}</p>}
      </section>
    </>
  );
}

function GainSlider({ label, value, onChange }: { label: string; value: number; onChange: (v: number) => void }) {
  return (
    <label style={{ display: "grid", gridTemplateColumns: "90px 1fr 40px", alignItems: "center", gap: 10 }}>
      {label}
      <input type="range" min={1} max={10} step={0.5} value={value} onChange={(e) => onChange(Number(e.target.value))} />
      <span>{value}</span>
    </label>
  );
}

function Flight({ info, reload }: { info: P2Info; reload: () => void }) {
  const toast = useToast();
  const s = info.settings;
  const [roll, setRoll] = useState(5), [pitch, setPitch] = useState(5), [yaw, setYaw] = useState(5);
  const [height, setHeight] = useState("");
  const [seeded, setSeeded] = useState(false);
  useEffect(() => {
    if (!seeded && s.gain_roll !== null && s.gain_pitch !== null && s.gain_yaw !== null) {
      setRoll(Math.round(s.gain_roll * 2) / 2);
      setPitch(Math.round(s.gain_pitch * 2) / 2);
      setYaw(Math.round(s.gain_yaw * 2) / 2);
      if (s.return_height_m !== null) setHeight(String(Math.round(s.return_height_m)));
      setSeeded(true);
    }
  }, [seeded, s.gain_roll, s.gain_pitch, s.gain_yaw, s.return_height_m]);
  const ok = (msg: string) => () => { toast("ok", msg); reload(); };
  const fail = (e: unknown) => toast("error", String(e));
  const feel = (f: P2FlyFeeling) => api.p2SetFlyFeeling(f).then(ok("Fly feeling saved."), fail);
  const sbus = s.rc_type === "Ppm" || s.rc_type === "Sbus";
  return (
    <>
      <section className="card">
        <h3>Stability gains</h3>
        <p className="dim">1 = gentle, 10 = aggressive; 5 is the factory value. Change by small steps and test in a hover.</p>
        <GainSlider label="Roll" value={roll} onChange={setRoll} />
        <GainSlider label="Pitch" value={pitch} onChange={setPitch} />
        <GainSlider label="Yaw" value={yaw} onChange={setYaw} />
        <div className="actions-row"><button className="primary" onClick={() => api.p2SetGains(roll, pitch, yaw).then(ok("Gains saved."), fail)}>Save</button></div>
      </section>
      <section className="card">
        <h3>Fly feeling</h3>
        <div className="seg">
          <button className={s.fly_feeling === "Soft" ? "sel" : ""} onClick={() => feel("Soft")}>Soft</button>
          <button className={s.fly_feeling === "Sport" ? "sel" : ""} onClick={() => feel("Sport")}>Sport</button>
          <button className={s.fly_feeling === "ByRemote" ? "sel" : ""} disabled={!sbus} title={sbus ? "" : "PPM or S.BUS receivers only"} onClick={() => feel("ByRemote")}>By remote switch</button>
        </div>
      </section>
      <section className="card">
        <h3>Return-to-launch height</h3>
        <label>Height (m) <input value={height} onChange={(e) => setHeight(e.target.value)} inputMode="decimal" style={{ width: 90 }} /></label>
        <div className="actions-row">
          <button className="primary" onClick={() => { const m = num(height); if (m === null) return toast("error", "Enter the height in metres."); api.p2SetReturnHeight(m).then(ok("Return height saved."), fail); }}>Save</button>
        </div>
      </section>
    </>
  );
}

function Calibrate({ status }: { status: VehicleStatus }) {
  const snap = useCalib();
  const v = status.vehicle;
  return (
    <>
      <section className="card">
        <h3>Compass</h3>
        <p className="dim">The P2 calibrates its compass from the transmitter: follow the sequence in the P2 manual with the sticks. The board then reports the result itself; nothing is sent from here.</p>
      </section>
      {snap && v ? <AccelCal state={snap.accel} autopilot={v.autopilot} log={snap.log} /> : <div className="empty">Loading…</div>}
    </>
  );
}

const CHECKS: { key: "rc" | "accel" | "baro" | "compass" | "gps"; label: string }[] = [
  { key: "rc", label: "Radio" },
  { key: "accel", label: "Accelerometer" },
  { key: "baro", label: "Barometer" },
  { key: "compass", label: "Compass" },
  { key: "gps", label: "GPS" },
];
const MARK: Record<P2Check, string> = { Pending: "…", Ok: "✓", Problem: "✗" };

function SelfTest({ info }: { info: P2Info }) {
  const toast = useToast();
  const t = info.state.test;
  return (
    <section className="card">
      <h3>Flight-controller self test</h3>
      <p className="dim">Asks the board to run its pre-arm checks and lists what it complains about. Keep the aircraft still, disarmed, with the transmitter on.</p>
      <div className="actions-row">
        <button className="primary" disabled={t.phase === "Running"} onClick={() => api.p2StartTest().catch((e) => toast("error", String(e)))}>{t.phase === "Running" ? "Testing…" : "Start test"}</button>
      </div>
      {t.phase !== "Idle" && (
        <ul style={{ listStyle: "none", padding: 0, margin: 0 }}>
          {CHECKS.map((c) => (
            <li key={c.key} className={t[c.key] === "Problem" ? "warn-text" : t[c.key] === "Ok" ? "ok-text" : "dim"}>{MARK[t[c.key]]} {c.label}</li>
          ))}
        </ul>
      )}
      {t.phase === "Done" && (t.passed ? <p className="ok-text">All checks passed.</p> : <ul>{t.problems.map((p) => <li key={p} className="warn-text">{p}</li>)}</ul>)}
    </section>
  );
}

// ---- page -------------------------------------------------------------------------------------

type Tab = "frame" | "radio" | "battery" | "flight" | "calibrate" | "test";
const TABS: { id: Tab; label: string }[] = [
  { id: "frame", label: "Airframe" },
  { id: "radio", label: "Receiver" },
  { id: "battery", label: "Battery" },
  { id: "flight", label: "Handling" },
  { id: "calibrate", label: "Calibration" },
  { id: "test", label: "Self test" },
];

/** Setup screens for the JIYI P2 flight controller. Shown only when the board identifies itself as one. */
export function P2Page({ status }: { status: VehicleStatus }) {
  const [tab, setTab] = useState<Tab>("frame");
  const { info, reload } = useP2Info();
  if (!status.vehicle_alive || !status.vehicle) return <div className="empty big">Connect to a P2 to configure it.</div>;
  if (!info) return <div className="empty big">Loading…</div>;
  if (!info.settings.detected) return <div className="empty big">This vehicle is not a JIYI P2.</div>;
  return (
    <div className="setup">
      <nav className="setup-tabs">
        {TABS.map((t) => (
          <button key={t.id} className={tab === t.id ? "sel" : ""} onClick={() => setTab(t.id)}>{t.label}</button>
        ))}
        <div className="spacer" />
        <span className="dim">{info.settings.model}</span>
        {status.vehicle.armed && <span className="warn-text">Vehicle is ARMED — changes may be rejected.</span>}
      </nav>
      <div className="setup-body" style={{ display: "grid", gap: 12, padding: 12, alignContent: "start" }}>
        {tab === "frame" && <Airframe info={info} reload={reload} />}
        {tab === "radio" && <Receiver info={info} reload={reload} />}
        {tab === "battery" && <Battery info={info} reload={reload} />}
        {tab === "flight" && <Flight info={info} reload={reload} />}
        {tab === "calibrate" && <Calibrate status={status} />}
        {tab === "test" && <SelfTest info={info} />}
      </div>
    </div>
  );
}
