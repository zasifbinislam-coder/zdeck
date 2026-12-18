export function ProgressRing({ pct, label, sub, tone = "accent", size = 112 }: { pct: number; label: string; sub?: string; tone?: "accent" | "ok" | "err"; size?: number }) {
  const r = 44;
  const c = 2 * Math.PI * r;
  const p = Math.max(0, Math.min(100, pct));
  return (
    <div className="ring" style={{ width: size }}>
      <svg viewBox="0 0 100 100" width={size} height={size}>
        <circle cx="50" cy="50" r={r} fill="none" stroke="var(--line)" strokeWidth="8" />
        <circle
          cx="50"
          cy="50"
          r={r}
          fill="none"
          stroke={`var(--${tone})`}
          strokeWidth="8"
          strokeLinecap="round"
          strokeDasharray={c}
          strokeDashoffset={c * (1 - p / 100)}
          transform="rotate(-90 50 50)"
          style={{ transition: "stroke-dashoffset 0.25s linear" }}
        />
        <text x="50" y="55" textAnchor="middle" fontSize="20" fill="var(--text)" fontWeight="600">
          {Math.round(p)}%
        </text>
      </svg>
      <div className="ring-label">{label}</div>
      {sub && <div className="ring-sub">{sub}</div>}
    </div>
  );
}
