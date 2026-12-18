import { useState } from "react";
import { api } from "../api";
import { saveVoiceSettings, voice, type VoiceSettings } from "../audio/voice";

export function VoiceSettingsButton() {
  const [open, setOpen] = useState(false);
  const [s, setS] = useState<VoiceSettings>(voice.settings);
  const update = (patch: Partial<VoiceSettings>) => {
    const next = { ...s, ...patch };
    setS(next);
    voice.settings = next;
    saveVoiceSettings(next);
    if (patch.alerts) api.alertConfig(next.alerts).catch(() => {});
  };
  const num = (v: string) => Math.max(0, Number(v) || 0);

  return (
    <div className="menu-wrap">
      <button onClick={() => setOpen((o) => !o)} title="Voice alerts" aria-label="Voice alert settings">
        {s.enabled ? "🔊" : "🔇"} Voice
      </button>
      {open && (
        <div className="menu voice-menu">
          <label className="inline">
            <input type="checkbox" checked={s.enabled} onChange={(e) => update({ enabled: e.target.checked })} /> Voice alerts
          </label>
          <div className="form">
            <label>Altitude every</label>
            <span className="row">
              <input type="number" value={s.altitudeEvery} onChange={(e) => update({ altitudeEvery: num(e.target.value) })} style={{ width: 64 }} /> s
            </span>
            <label>Battery every</label>
            <span className="row">
              <input type="number" value={s.batteryEvery} onChange={(e) => update({ batteryEvery: num(e.target.value) })} style={{ width: 64 }} /> s
            </span>
            <label>Low battery</label>
            <span className="row">
              <input type="number" value={s.alerts.low_battery_pct} onChange={(e) => update({ alerts: { ...s.alerts, low_battery_pct: num(e.target.value) } })} style={{ width: 64 }} /> %
            </span>
            <label>Critical battery</label>
            <span className="row">
              <input type="number" value={s.alerts.critical_battery_pct} onChange={(e) => update({ alerts: { ...s.alerts, critical_battery_pct: num(e.target.value) } })} style={{ width: 64 }} /> %
            </span>
            <label>Speech rate</label>
            <input type="range" min={0.7} max={1.5} step={0.05} value={s.rate} onChange={(e) => update({ rate: Number(e.target.value) })} />
          </div>
          <p className="dim small">Callouts run only while armed. 0 = off.</p>
          <button onClick={() => voice.say("Voice alerts test. Altitude 50 meters.")}>Test voice</button>
        </div>
      )}
    </div>
  );
}
