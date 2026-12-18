import type { FlightTelemetry } from "../api";

export function fmtDur(s: number | null | undefined) {
  if (s == null || !isFinite(s)) return "—";
  const m = Math.floor(s / 60);
  return m >= 1 ? `${m}:${String(Math.floor(s % 60)).padStart(2, "0")}` : `${Math.round(s)} s`;
}

export function fmtDist(m: number | null | undefined) {
  if (m == null) return "—";
  return m < 1000 ? `${Math.round(m)} m` : `${(m / 1000).toFixed(m < 10_000 ? 2 : 1)} km`;
}

/** Map ring for the return range around home, or null when unknown. */
export function ringFor(t: FlightTelemetry | null) {
  const e = t?.energy;
  if (!e?.home || e.return_range_m == null) return null;
  const tone = e.state === "return_now" ? "bad" : e.state === "return_soon" ? "warn" : "ok";
  return { lat: e.home[0], lon: e.home[1], radius_m: e.return_range_m, tone } as const;
}

const TITLE = {
  unknown: "Battery range",
  ok: "Enough battery to get home",
  return_soon: "Head home soon",
  return_now: "Return home now",
} as const;

/** "Can I still get home?" — live from the energy model. */
export function EnergyCard({ t, compact = false }: { t: FlightTelemetry | null; compact?: boolean }) {
  const e = t?.energy;
  const state = e?.state ?? "unknown";
  const hint =
    !t?.armed
      ? "Shown once the motors are armed."
      : e?.burn_pct_min == null
        ? "Measuring battery use… (about a minute without a current sensor)"
        : null;
  return (
    <div className={`energy energy-${state} ${compact ? "compact" : ""}`}>
      <div className="energy-title">
        <b>{TITLE[state]}</b>
        {e?.margin_pct != null && <span className="mono">{e.margin_pct > 0 ? `+${e.margin_pct.toFixed(0)}%` : `${e.margin_pct.toFixed(0)}%`} margin</span>}
      </div>
      {hint ? (
        <div className="dim small">{hint}</div>
      ) : (
        <div className="energy-grid">
          <span>Flight time left</span>
          <b>{fmtDur(e?.time_left_s)}</b>
          <span>Trip home</span>
          <b>
            {fmtDur(e?.return_time_s)} · {e?.return_cost_pct != null ? `${e.return_cost_pct.toFixed(0)}%` : "—"}
          </b>
          <span>Safe range</span>
          <b>{fmtDist(e?.return_range_m)}</b>
          {!compact && (
            <>
              <span>Using</span>
              <b>{e?.burn_pct_min != null ? `${e.burn_pct_min.toFixed(1)} %/min` : "—"}</b>
              <span>Wind</span>
              <b>{e?.wind ? `${e.wind[1].toFixed(1)} m/s from ${Math.round(e.wind[0])}°` : "not reported"}</b>
            </>
          )}
        </div>
      )}
    </div>
  );
}
