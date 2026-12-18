import { api, type FlightModeConfig, type RcState, type SetupInfo } from "../api";
import { useToast } from "../components/Toasts";
import { useRcStream } from "./useSetup";

/** Mirrors gcs-core `flightmodes::active_slot`. */
function activeSlot(cfg: FlightModeConfig, pwm: number): number | null {
  if (!pwm || !cfg.slots.length) return null;
  const first = cfg.slots[0];
  const last = cfg.slots[cfg.slots.length - 1];
  if (pwm < first.pwm_min) return first.slot;
  if (pwm > last.pwm_max) return last.slot;
  return cfg.slots.find((s) => pwm >= s.pwm_min && pwm <= s.pwm_max)?.slot ?? null;
}

export function FlightModes({ rc, info, error, currentMode }: { rc: RcState; info: SetupInfo | null; error: string | null; currentMode: string | null }) {
  useRcStream();
  const toast = useToast();
  if (!info) return <div className="empty big">{error ?? "Loading…"}</div>;

  const fm = info.flight_modes;
  const write = (name: string, value: number) => api.paramWrite(name, String(value)).catch((e) => toast("error", String(e)));
  const pwm = fm.channel ? (rc.channels[fm.channel - 1] ?? 0) : 0;
  const active = fm.channel ? activeSlot(fm, pwm) : null;
  const firmware = info.autopilot === "Px4" ? "PX4" : `ArduPilot ${info.class}`;

  return (
    <div className="cal">
      <section className="cal-main">
        <h2>Flight modes</h2>
        <p className="dim">
          {firmware}: the mode switch channel's PWM selects one of six slots. Changes are written to the vehicle immediately.
        </p>
        {fm.note && <div className="warn-text">{fm.note}</div>}

        <div className="fm-head">
          <label>
            Mode channel{" "}
            <select value={fm.channel ?? 0} disabled={!info.params_loaded} onChange={(e) => write(fm.channel_param, Number(e.target.value))}>
              {!fm.channel_choices.includes(fm.channel ?? 0) && <option value={fm.channel ?? 0}>{fm.channel ?? "—"}</option>}
              {fm.channel_choices.map((c) => (
                <option key={c} value={c}>
                  {c === 0 ? "Disabled" : `Channel ${c}`}
                </option>
              ))}
            </select>
          </label>
          <span className="mono">
            PWM <b>{pwm || "—"}</b>
          </span>
          <span>
            Current mode: <b className="accent">{currentMode ?? "—"}</b>
          </span>
          {!rc.receiving && <span className="warn-text">No RC data</span>}
        </div>

        <table className="ptable fm-table">
          <thead>
            <tr>
              <th style={{ width: 70 }}>Slot</th>
              <th style={{ width: 150 }}>PWM</th>
              <th>Flight mode</th>
              <th style={{ width: 140 }}>Parameter</th>
            </tr>
          </thead>
          <tbody>
            {fm.slots.map((s) => {
              const known = s.mode === null || fm.options.some(([n]) => n === s.mode);
              return (
                <tr key={s.slot} className={active === s.slot ? "fm-active" : ""}>
                  <td>
                    {active === s.slot && <span className="live-dot" />}
                    {s.slot}
                  </td>
                  <td className="mono">
                    {s.pwm_min} – {s.pwm_max}
                  </td>
                  <td>
                    <select className="val" value={s.mode ?? ""} disabled={!info.params_loaded || s.mode === null} onChange={(e) => write(s.param, Number(e.target.value))}>
                      {s.mode === null && <option value="">(not loaded)</option>}
                      {!known && <option value={s.mode ?? ""}>Mode {s.mode}</option>}
                      {fm.options.map(([n, label]) => (
                        <option key={n} value={n}>
                          {label}
                        </option>
                      ))}
                    </select>
                  </td>
                  <td className="mono dim">{s.param}</td>
                </tr>
              );
            })}
          </tbody>
        </table>
      </section>
    </div>
  );
}
