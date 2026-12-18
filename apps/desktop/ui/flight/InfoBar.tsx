import { useEffect, useState } from "react";
import { api, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { voice } from "../audio/voice";
import { SlideToConfirm } from "./SlideToConfirm";
import { useTelemetry } from "./telemetryStore";
import { VoiceSettingsButton } from "./VoiceSettings";

const FIX = ["No GPS", "No fix", "2D", "3D", "DGPS", "RTK float", "RTK fixed", "Static", "PPP"];

function fmtTime(s: number) {
  const m = Math.floor(s / 60);
  const h = Math.floor(m / 60);
  const ss = String(Math.floor(s % 60)).padStart(2, "0");
  return h ? `${h}:${String(m % 60).padStart(2, "0")}:${ss}` : `${m}:${ss}`;
}

export function InfoBar({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const t = useTelemetry(250);
  const [modes, setModes] = useState<[number, string][]>([]);
  const v = status.vehicle;
  const key = v ? `${v.system_id}/${v.autopilot}/${v.class}` : "";

  useEffect(() => {
    if (!key) return setModes([]);
    api.flightModes().then(setModes, () => setModes([]));
  }, [key]);

  const live = !!t && t.alive && status.vehicle_alive;
  const armed = !!t?.armed;
  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));

  const gps = t?.gps;
  const gpsTone = !gps || gps.fix < 2 ? "bad" : gps.fix < 3 ? "warn" : "good";
  const b = t?.battery;
  const cfg = voice.settings.alerts;
  const battTone = !b || b.remaining === null ? "" : b.remaining <= cfg.critical_battery_pct ? "bad" : b.remaining <= cfg.low_battery_pct ? "warn" : "good";
  const rssiTone = t?.rssi == null ? "" : t.rssi < 30 ? "bad" : t.rssi < 60 ? "warn" : "good";
  const modeKnown = modes.some(([m]) => m === t?.custom_mode);

  return (
    <div className="infobar">
      <SlideToConfirm
        key={armed ? "disarm" : "arm"}
        label={armed ? "Slide to DISARM" : "Slide to ARM"}
        tone={armed ? "danger" : "ok"}
        disabled={!live}
        onConfirm={() => run(api.vehicleArm(!armed))}
      />
      <label className="chip mode-chip">
        <span className="chip-k">Mode</span>
        <select value={t?.custom_mode ?? ""} disabled={!live || !modes.length} onChange={(e) => run(api.vehicleSetMode(Number(e.target.value)))}>
          {!modeKnown && <option value={t?.custom_mode ?? ""}>{t?.mode || "—"}</option>}
          {modes.map(([m, n]) => (
            <option key={m} value={m}>
              {n}
            </option>
          ))}
        </select>
      </label>
      <div className={`chip ${gpsTone}`} title="GPS fix · satellites · HDOP">
        <span className="chip-k">GPS</span>
        <b>{gps ? FIX[gps.fix] ?? gps.fix : "—"}</b>
        <span>{gps?.sats ?? "–"} sats</span>
        <span>HDOP {gps?.hdop?.toFixed(1) ?? "–"}</span>
      </div>
      <div className={`chip ${battTone}`} title="Battery voltage · current · remaining">
        <span className="chip-k">BATT</span>
        <b>{b?.voltage != null ? `${b.voltage.toFixed(1)} V` : "—"}</b>
        <span>{b?.current != null ? `${b.current.toFixed(1)} A` : "– A"}</span>
        <span>{b?.remaining != null ? `${b.remaining}%` : "–%"}</span>
      </div>
      <div className={`chip ${rssiTone}`} title="Telemetry radio signal (RADIO_STATUS)">
        <span className="chip-k">RSSI</span>
        <b>{t?.rssi != null ? `${t.rssi}%` : "—"}</b>
      </div>
      <div className="chip" title="Time armed (this session)">
        <span className="chip-k">TIME</span>
        <b className="mono">{fmtTime(t?.flight_time_s ?? 0)}</b>
      </div>
      <div className="spacer" />
      <VoiceSettingsButton />
    </div>
  );
}
