import { useState } from "react";
import type { CalFix, Readiness } from "../api";
import { IconAlert, IconCheck, IconChevron } from "../components/Icons";

const FIX_LABEL: Record<CalFix, string> = { accel: "Calibrate level", compass: "Calibrate compass", radio: "Calibrate remote" };

/** Compact "Ready to fly / Not ready: why" chip for the flight screen, with a dropdown of checks and one-tap fixes. */
export function ReadyBanner({ r, onFix }: { r: Readiness | undefined; onFix: (f: CalFix) => void }) {
  const [open, setOpen] = useState(false);
  if (!r || r.level === "no_vehicle") {
    return (
      <div className="ready-chip tone-none">
        <span className="rc-badge">•</span>
        <div className="rc-text">
          <b>Not connected</b>
          <span>Turn on your drone, then press “Connect drone”.</span>
        </div>
      </div>
    );
  }
  const fix = r.checks.find((c) => c.state === "fail" && c.fix)?.fix ?? null;
  const problems = r.checks.filter((c) => c.state !== "ok").length;
  const tone = r.level === "ready" || r.level === "flying" ? "ok" : r.level === "caution" ? "warn" : "bad";
  const title = r.level === "flying" ? "In flight" : r.level === "ready" ? "Ready to fly" : r.level === "caution" ? "Caution" : "Not ready";
  const sub = r.level === "flying" ? "Motors armed" : r.headline.replace(/^Ready to fly\s*/, "") || `${r.checks.length} checks passed`;
  return (
    <div className={`ready-chip tone-${tone}`}>
      <button className="rc-main" onClick={() => setOpen(!open)} aria-expanded={open}>
        <span className="rc-badge">{tone === "ok" ? <IconCheck size={16} /> : <IconAlert size={16} />}</span>
        <span className="rc-text">
          <b>{title}</b>
          <span>{sub}</span>
        </span>
        <IconChevron size={16} open={open} />
      </button>
      {fix && r.level !== "flying" && (
        <button className="primary rc-fix" onClick={() => onFix(fix)}>
          {FIX_LABEL[fix]}
        </button>
      )}
      {open && (
        <ul className="rc-list">
          {r.checks.map((c, i) => (
            <li key={i} className={`rc-${c.state}`}>
              <span className="rc-dot" />
              <span>{c.label}</span>
              {c.fix && c.state === "fail" && (
                <button className="ghost" onClick={() => onFix(c.fix!)}>
                  Fix →
                </button>
              )}
            </li>
          ))}
          <li className="rc-foot dim small">{problems ? `${problems} of ${r.checks.length} need attention` : `All ${r.checks.length} checks passed`}</li>
        </ul>
      )}
    </div>
  );
}
