import type { ReactNode, SVGProps } from "react";

/** Small line icons (24×24, currentColor) so the flight screen reads at a glance, like a consumer drone app. */
function Svg({ children, size = 20, ...p }: { children: ReactNode; size?: number } & SVGProps<SVGSVGElement>) {
  return (
    <svg viewBox="0 0 24 24" width={size} height={size} fill="none" stroke="currentColor" strokeWidth={1.8} strokeLinecap="round" strokeLinejoin="round" aria-hidden {...p}>
      {children}
    </svg>
  );
}
type P = { size?: number };

export const IconSatellite = (p: P) => (
  <Svg {...p}>
    <path d="M13 7 9 3 5 7l4 4" />
    <path d="m17 11 4 4-4 4-4-4" />
    <path d="m8 12 4 4" />
    <path d="m16 8-8 8" />
    <path d="M3 21a9 9 0 0 0 9-9" />
    <path d="M3 17a5 5 0 0 0 5-5" />
  </Svg>
);
export const IconBattery = ({ pct, ...p }: P & { pct?: number | null }) => (
  <Svg {...p}>
    <rect x="2" y="7" width="17" height="10" rx="2.5" />
    <path d="M22 11v2" />
    {pct != null && <rect x="4.5" y="9.5" width={Math.max(0.5, (pct / 100) * 12)} height="5" rx="1" fill="currentColor" stroke="none" />}
  </Svg>
);
export const IconSignal = ({ level = 4, ...p }: P & { level?: number }) => (
  <Svg {...p} strokeWidth={2.4}>
    {[0, 1, 2, 3].map((i) => (
      <path key={i} d={`M${5 + i * 4.5} 20V${16 - i * 3.6}`} opacity={i < level ? 1 : 0.25} />
    ))}
  </Svg>
);
export const IconHome = (p: P) => (
  <Svg {...p}>
    <path d="m3 11 9-8 9 8" />
    <path d="M5 10v10h14V10" />
    <path d="M10 20v-6h4v6" />
  </Svg>
);
export const IconPause = (p: P) => (
  <Svg {...p}>
    <rect x="6" y="5" width="4" height="14" rx="1" fill="currentColor" />
    <rect x="14" y="5" width="4" height="14" rx="1" fill="currentColor" />
  </Svg>
);
export const IconPlay = (p: P) => (
  <Svg {...p}>
    <path d="M8 5v14l11-7z" fill="currentColor" />
  </Svg>
);
export const IconTarget = (p: P) => (
  <Svg {...p}>
    <circle cx="12" cy="12" r="8" />
    <circle cx="12" cy="12" r="2.5" />
    <path d="M12 2v3M12 19v3M2 12h3M19 12h3" />
  </Svg>
);
export const IconFollow = (p: P) => (
  <Svg {...p}>
    <circle cx="12" cy="7" r="3" />
    <path d="M6 21v-2a6 6 0 0 1 12 0v2" />
  </Svg>
);
export const IconLand = (p: P) => (
  <Svg {...p}>
    <path d="M12 4v12" />
    <path d="m6 11 6 6 6-6" />
    <path d="M4 21h16" />
  </Svg>
);
export const IconTakeoff = (p: P) => (
  <Svg {...p}>
    <path d="M12 20V8" />
    <path d="m6 13 6-6 6 6" />
    <path d="M4 3h16" />
  </Svg>
);
export const IconCheck = (p: P) => (
  <Svg {...p} strokeWidth={2.6}>
    <path d="m5 12 5 5 9-10" />
  </Svg>
);
export const IconAlert = (p: P) => (
  <Svg {...p}>
    <path d="M12 3 2 21h20z" />
    <path d="M12 10v5M12 18v.5" />
  </Svg>
);
export const IconChevron = ({ open, ...p }: P & { open?: boolean }) => (
  <Svg {...p} style={{ transform: open ? "rotate(180deg)" : undefined, transition: "transform .2s" }}>
    <path d="m6 9 6 6 6-6" />
  </Svg>
);
export const IconHeart = (p: P) => (
  <Svg {...p}>
    <path d="M20.8 5.6a5 5 0 0 0-7.1 0L12 7.3l-1.7-1.7a5 5 0 0 0-7.1 7.1L12 21l8.8-8.3a5 5 0 0 0 0-7.1z" />
  </Svg>
);
export const IconCamera = (p: P) => (
  <Svg {...p}>
    <path d="M4 8h3l1.5-2.5h7L17 8h3a1 1 0 0 1 1 1v9a1 1 0 0 1-1 1H4a1 1 0 0 1-1-1V9a1 1 0 0 1 1-1z" />
    <circle cx="12" cy="13" r="3.5" />
  </Svg>
);
export const IconMap = (p: P) => (
  <Svg {...p}>
    <path d="m3 6 6-2 6 2 6-2v14l-6 2-6-2-6 2z" />
    <path d="M9 4v14M15 6v14" />
  </Svg>
);
