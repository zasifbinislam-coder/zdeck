import { useEffect, useState } from "react";
import { api, type EnergyConfig, type HealthReport, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { useTelemetry } from "../flight/telemetryStore";
import { EnergyCard } from "./EnergyCard";

const KEY = "gcs.energyCfg";
const ICON = { good: "✓", check: "!", bad: "✕", unknown: "…" } as const;
const LABEL = { good: "Good", check: "Check", bad: "Fix", unknown: "No data" } as const;

function loadCfg(): EnergyConfig | null {
  try {
    const v = localStorage.getItem(KEY);
    return v ? (JSON.parse(v) as EnergyConfig) : null;
  } catch {
    return null;
  }
}

/** Applies saved energy settings on startup (call once). */
export function restoreEnergyConfig() {
  const c = loadCfg();
  if (c) api.energyConfig(c).catch(() => {});
}

function ScoreRing({ h }: { h: HealthReport | undefined }) {
  const s = h?.score ?? null;
  const tone = s == null ? "none" : h!.items.some((i) => i.state === "bad") || s < 60 ? "bad" : s < 85 ? "warn" : "ok";
  const r = 52;
  const c = 2 * Math.PI * r;
  return (
    <div className={`score score-${tone}`}>
      <svg viewBox="0 0 120 120" width="132" height="132" aria-hidden>
        <circle cx="60" cy="60" r={r} className="score-track" />
        <circle cx="60" cy="60" r={r} className="score-val" strokeDasharray={`${((s ?? 0) / 100) * c} ${c}`} transform="rotate(-90 60 60)" />
      </svg>
      <div className="score-num">
        <b>{s ?? "—"}</b>
        <span>/ 100</span>
      </div>
    </div>
  );
}

/**
 * Health check: a score with plain advice (vibration, compass interference, battery sag,
 * position estimate, GPS, link), plus the live battery-range model and its settings.
 */
export function HealthPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const t = useTelemetry(500);
  const [cfg, setCfg] = useState<EnergyConfig | null>(null);
  const custom = loadCfg() != null;

  useEffect(() => {
    api.energyConfig(loadCfg()).then(setCfg, () => {});
  }, [status.vehicle_alive]);

  const save = (c: EnergyConfig | null) => {
    try {
      c ? localStorage.setItem(KEY, JSON.stringify(c)) : localStorage.removeItem(KEY);
    } catch {
      /* storage blocked: applies for this session only */
    }
    api.energyConfig(c).then(setCfg, (e) => toast("error", String(e)));
  };
  const field = (k: keyof EnergyConfig, label: string, unit: string, min: number, max: number, step: number) => (
    <label className="cfg-field">
      <span>{label}</span>
      <input
        type="number"
        min={min}
        max={max}
        step={step}
        value={cfg?.[k] ?? ""}
        onChange={(e) => cfg && setCfg({ ...cfg, [k]: Number(e.target.value) })}
        onBlur={() => cfg && save({ ...cfg, [k]: Math.min(max, Math.max(min, cfg[k])) })}
      />
      <span className="dim">{unit}</span>
    </label>
  );

  if (!status.vehicle_alive) {
    return <div className="empty big">Connect your drone to run the health check.</div>;
  }
  const h = t?.health;
  return (
    <div className="health">
      <section className="health-main">
        <div className="health-head">
          <ScoreRing h={h} />
          <div>
            <h2>{h?.grade ?? "Collecting data…"}</h2>
            <p className="dim">
              Some checks (compass interference, battery) need a short hover to measure. They update live and reset each time you arm.
            </p>
          </div>
        </div>
        <ul className="health-list">
          {h?.items.map((i) => (
            <li key={i.id} className={`hi hi-${i.state}`}>
              <span className="hi-icon" aria-hidden>
                {ICON[i.state]}
              </span>
              <div className="hi-body">
                <div className="hi-top">
                  <b>{i.name}</b>
                  <span className="mono">{i.value}</span>
                  <span className={`hi-tag`}>{LABEL[i.state]}</span>
                </div>
                <p>{i.advice}</p>
              </div>
            </li>
          ))}
        </ul>
      </section>
      <aside className="health-side">
        <EnergyCard t={t} />
        <div className="card">
          <h3>Battery range settings</h3>
          {field("reserve_pct", "Land with at least", "%", 5, 60, 1)}
          {field("cruise_mps", "Return speed", "m/s", 1, 30, 0.5)}
          {field("descent_mps", "Landing descent", "m/s", 0.3, 5, 0.1)}
          {field("typical_flight_min", "Full battery lasts about", "min", 2, 120, 1)}
          <p className="dim small">
            {custom ? "Using your settings." : "Return speed comes from the vehicle (RTL_SPEED / WPNAV_SPEED / MPC_XY_CRUISE) when available."}
            {t?.energy.capacity_mah ? ` Pack: ${Math.round(t.energy.capacity_mah)} mAh.` : ""}
          </p>
          {custom && (
            <button className="ghost" onClick={() => save(null)}>
              Reset to vehicle defaults
            </button>
          )}
        </div>
      </aside>
    </div>
  );
}
