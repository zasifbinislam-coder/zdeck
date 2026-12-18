import type { FlightAnalysis, FlightRecord } from "../api";
import { fmtDist, fmtDur } from "../health/EnergyCard";

const ICON = { good: "✓", info: "i", warn: "!", bad: "✕" } as const;

/** Each motor's share of the load vs. the average: a diverging bar around 0 %. */
function MotorBars({ a }: { a: FlightAnalysis }) {
  if (!a.motors.length) return null;
  const lim = Math.max(10, ...a.motor_dev_pct.map(Math.abs));
  return (
    <div className="mbars" role="table" aria-label="Motor load versus average">
      {a.motors.map(([m, pwm], i) => {
        const d = a.motor_dev_pct[i];
        const w = (Math.abs(d) / lim) * 50;
        const tone = Math.abs(d) >= 10 ? "bad" : Math.abs(d) >= 5 ? "warn" : "ok";
        return (
          <div className="mbar" role="row" key={m} title={`Motor ${m}: ${Math.round(pwm)} µs average in hover`}>
            <span role="cell">M{m}</span>
            <div className="mbar-track" role="cell">
              <div className="mbar-zero" />
              <div className={`mbar-fill tone-${tone}`} style={d >= 0 ? { left: "50%", width: `${w}%` } : { right: "50%", width: `${w}%` }} />
            </div>
            <span role="cell" className="mono">
              {d >= 0 ? "+" : ""}
              {d.toFixed(0)}%
            </span>
          </div>
        );
      })}
    </div>
  );
}

export function Findings({ a }: { a: FlightAnalysis }) {
  return (
    <>
      <ul className="findings">
        {a.findings.map((f) => (
          <li key={f.id} className={`fd fd-${f.level}`}>
            <span className="fd-icon" aria-hidden>
              {ICON[f.level]}
            </span>
            <div>
              <b>{f.title}</b>
              {f.detail && <div className="dim small">{f.detail}</div>}
              {f.advice && <p>{f.advice}</p>}
            </div>
          </li>
        ))}
      </ul>
      {a.motors.length > 0 && (
        <div className="report-motors">
          <div className="easy-label">Motor load in hover (vs. average)</div>
          <MotorBars a={a} />
        </div>
      )}
      {a.findings.length === 0 && <p className="dim">Not enough hover time to analyse (hover still for ~20 s next time).</p>}
    </>
  );
}

/** Pops up after landing: what happened, and what to look at before the next flight. */
export function FlightReport({ f, onClose }: { f: FlightRecord; onClose: () => void }) {
  const a = f.analysis;
  const problems = a?.findings.filter((x) => x.level === "warn" || x.level === "bad").length ?? 0;
  return (
    <div className="modal-bg" onClick={onClose}>
      <div className="modal report" role="dialog" aria-modal aria-label="Flight report" onClick={(e) => e.stopPropagation()}>
        <header>
          <h2>Flight report</h2>
          <span className={problems ? "warn-text" : "ok-text"}>{problems ? `${problems} thing${problems > 1 ? "s" : ""} to check` : "All good"}</span>
        </header>
        <div className="modal-body report-body">
          <div className="report-stats">
            <div className="stat"><span>Time</span><b>{fmtDur(f.duration_s)}</b></div>
            <div className="stat"><span>Battery</span><b>{f.start_pct != null && f.end_pct != null ? `${Math.round(f.start_pct)}→${Math.round(f.end_pct)}%` : "—"}</b></div>
            <div className="stat"><span>Farthest</span><b>{fmtDist(f.max_dist_m)}</b></div>
            <div className="stat"><span>Highest</span><b>{Math.round(f.max_alt_m)} m</b></div>
            <div className="stat"><span>Health</span><b>{f.health_score ?? "—"}</b></div>
          </div>
          {a ? <Findings a={a} /> : <p className="dim">No analysis for this flight (the connection ended before landing).</p>}
        </div>
        <footer>
          <span className="dim">Saved in the logbook.</span>
          <button className="primary" onClick={onClose}>
            OK
          </button>
        </footer>
      </div>
    </div>
  );
}
