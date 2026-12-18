import type { AccelPose } from "../api";

/**
 * 2D orientation diagram. Roll poses (level / left / right / back) are drawn from BEHIND the
 * vehicle (as the pilot sees it); pitch poses (nose up / down) from its LEFT side with the nose
 * pointing right. Propellers are on top, so "on its back" is unambiguous.
 */
const POSES: Record<AccelPose, { view: "rear" | "side"; rot: number; label: string }> = {
  Level: { view: "rear", rot: 0, label: "Level" },
  Left: { view: "rear", rot: -90, label: "Left side down" },
  Right: { view: "rear", rot: 90, label: "Right side down" },
  Back: { view: "rear", rot: 180, label: "Upside down" },
  NoseDown: { view: "side", rot: 90, label: "Nose down" },
  NoseUp: { view: "side", rot: -90, label: "Nose up" },
};

export function poseLabel(p: AccelPose) {
  return POSES[p].label;
}

export function PoseDiagram({ pose, size = 160, state = "current" }: { pose: AccelPose; size?: number; state?: "current" | "done" | "pending" }) {
  const { view, rot } = POSES[pose];
  const color = state === "done" ? "var(--ok)" : state === "pending" ? "var(--dim)" : "var(--accent)";
  return (
    <svg viewBox="-60 -60 120 120" width={size} height={size} className={`pose pose-${state}`} role="img" aria-label={POSES[pose].label}>
      {/* ground */}
      <line x1="-52" y1="48" x2="52" y2="48" stroke="var(--line)" strokeWidth="2" />
      {Array.from({ length: 9 }, (_, i) => (
        <line key={i} x1={-48 + i * 12} y1="48" x2={-54 + i * 12} y2="55" stroke="var(--line)" strokeWidth="1.5" />
      ))}
      <g transform={`rotate(${rot}) scale(0.8)`} stroke={color} fill="none" strokeWidth="3" strokeLinecap="round">
        {view === "rear" ? (
          <>
            {/* arms + body seen from behind */}
            <line x1="-40" y1="0" x2="40" y2="0" />
            <rect x="-12" y="-7" width="24" height="16" rx="3" fill={color} fillOpacity="0.15" />
            {/* motors + props (top) */}
            <line x1="-40" y1="0" x2="-40" y2="-9" />
            <line x1="40" y1="0" x2="40" y2="-9" />
            <line x1="-54" y1="-10" x2="-26" y2="-10" strokeWidth="2.5" />
            <line x1="26" y1="-10" x2="54" y2="-10" strokeWidth="2.5" />
            {/* landing legs (bottom) */}
            <line x1="-10" y1="9" x2="-16" y2="20" strokeWidth="2" />
            <line x1="10" y1="9" x2="16" y2="20" strokeWidth="2" />
            {/* L / R markers */}
            <text x="-40" y="16" fill={color} stroke="none" fontSize="10" textAnchor="middle" transform={`rotate(${-rot} -40 13)`}>
              L
            </text>
            <text x="40" y="16" fill={color} stroke="none" fontSize="10" textAnchor="middle" transform={`rotate(${-rot} 40 13)`}>
              R
            </text>
          </>
        ) : (
          <>
            {/* side view, nose → right */}
            <line x1="-40" y1="0" x2="40" y2="0" />
            <rect x="-14" y="-7" width="28" height="16" rx="3" fill={color} fillOpacity="0.15" />
            <line x1="-40" y1="0" x2="-40" y2="-9" />
            <line x1="40" y1="0" x2="40" y2="-9" />
            <line x1="-54" y1="-10" x2="-26" y2="-10" strokeWidth="2.5" />
            <line x1="26" y1="-10" x2="54" y2="-10" strokeWidth="2.5" />
            <line x1="-10" y1="9" x2="-16" y2="20" strokeWidth="2" />
            <line x1="10" y1="9" x2="16" y2="20" strokeWidth="2" />
            {/* nose marker */}
            <path d="M14 -4 L24 1 L14 6 Z" fill="var(--err)" stroke="none" />
          </>
        )}
      </g>
      <text x="0" y="-50" fill="var(--dim)" fontSize="8" textAnchor="middle">
        {view === "rear" ? "view from behind" : "view from left · nose ▶"}
      </text>
    </svg>
  );
}
