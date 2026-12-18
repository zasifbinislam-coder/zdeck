import { useCallback, useEffect, useState } from "react";
import { api, type CalCheck, type CalFix, type ParamsSummary } from "../api";

const ICON: Record<CalCheck["state"], string> = { ok: "✓", warn: "!", fail: "✕", unknown: "?" };

/** Pre-flight calibration check from the vehicle's parameters, with a one-tap jump to the right wizard. */
export function CalCheckCard({ params, onFix }: { params: ParamsSummary | null; onFix: (f: CalFix) => void }) {
  const [list, setList] = useState<CalCheck[] | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const ready = !!params && params.count > 0 && !params.progress?.active;

  const run = useCallback(() => {
    setBusy(true);
    api
      .calibrationCheck()
      .then((l) => (setList(l), setError(null)))
      .catch((e) => setError(String(e)))
      .finally(() => setBusy(false));
  }, []);

  // Re-run when the parameter set (or a value) changes, e.g. right after a calibration finishes.
  useEffect(() => {
    if (ready) run();
  }, [ready, params?.version, run]);

  const bad = list?.filter((c) => c.state === "fail" || c.state === "warn").length ?? 0;
  return (
    <section className={`calcheck ${list && bad === 0 ? "good" : ""}`}>
      <header>
        <b>Calibration check</b>
        <span className="dim small">
          {error ? "" : !list ? "Checking…" : bad === 0 ? "Everything checked is calibrated." : `${bad} thing${bad === 1 ? "" : "s"} to look at`}
        </span>
        <div className="spacer" />
        <button className="ghost" onClick={run} disabled={busy || !ready}>Re-check</button>
      </header>
      {error && <div className="dim small">{error}</div>}
      {list && (
        <ul>
          {list.map((c, i) => (
            <li key={`${c.id}${i}`} className={`cc-${c.state}`}>
              <span className="cc-icon" aria-hidden>{ICON[c.state]}</span>
              <div className="cc-text">
                <b>{c.label}</b>
                <span className="dim small">{c.detail}</span>
              </div>
              {c.fix && c.state !== "ok" && <button onClick={() => onFix(c.fix!)}>Fix</button>}
            </li>
          ))}
        </ul>
      )}
    </section>
  );
}
