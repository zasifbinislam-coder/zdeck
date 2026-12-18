import { api } from "../api";

export function CalLog({ log }: { log: { severity: string; text: string }[] }) {
  if (!log.length) return null;
  return (
    <details className="cal-log" open>
      <summary>
        Vehicle messages ({log.length})
        <button className="ghost" onClick={(e) => (e.preventDefault(), api.calib({ type: "ClearLog" }))}>
          clear
        </button>
      </summary>
      <div className="lines mono">
        {log
          .slice()
          .reverse()
          .map((l, i) => (
            <div key={i} className={`sev-${l.severity.toLowerCase()}`}>
              {l.text}
            </div>
          ))}
      </div>
    </details>
  );
}
