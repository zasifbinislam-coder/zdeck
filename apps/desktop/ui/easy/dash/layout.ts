import { useCallback, useState } from "react";
import { BOX_BY_ID } from "./boxes";

export interface DashPage {
  id: string;
  name: string;
  boxes: string[];
}
export interface DashLayout {
  pages: DashPage[];
}

export const MAX_PAGES = 8;
export const MAX_BOXES = 9;
const KEY = "gcs.dash.layout.v1";

/** The stock layout. Planes get airspeed where multirotors get the throttle dial. */
export function defaultLayout(plane: boolean): DashLayout {
  return {
    pages: [
      { id: "flight", name: "Flight", boxes: ["attitude", "altitude", "groundspeed", "heading", "vspeed", plane ? "airspeed" : "throttle"] },
      { id: "power", name: "Power", boxes: ["battery", "pack", "throttlebar", "consumed", "rth", "endurance"] },
      { id: "nav", name: "Navigation", boxes: ["gps", "position", "home", "waypoint", "heading", "speed"] },
      { id: "system", name: "System", boxes: ["status", "link", "health", "flighttime", "readiness", "vehicle"] },
    ],
  };
}

/** Throws the parts of saved data away that no longer make sense (unknown boxes, too many, empty). */
export function sanitize(raw: unknown): DashLayout | null {
  const pages = (raw as DashLayout | null)?.pages;
  if (!Array.isArray(pages)) return null;
  const clean = pages
    .slice(0, MAX_PAGES)
    .filter((p) => p && typeof p.id === "string" && typeof p.name === "string" && Array.isArray(p.boxes))
    .map((p) => ({ id: p.id, name: p.name.slice(0, 24), boxes: p.boxes.filter((b) => BOX_BY_ID.has(b)).slice(0, MAX_BOXES) }));
  return clean.length ? { pages: clean } : null;
}

function load(): DashLayout | null {
  try {
    return sanitize(JSON.parse(localStorage.getItem(KEY) ?? "null"));
  } catch {
    return null;
  }
}

/** The saved layout (or the default), plus ways to change it. Changes are saved at once. */
export function useDashLayout(plane: boolean) {
  const [saved, setSaved] = useState<DashLayout | null>(load);
  const layout = saved ?? defaultLayout(plane);
  const commit = useCallback((next: DashLayout | null) => {
    setSaved(next);
    try {
      if (next) localStorage.setItem(KEY, JSON.stringify(next));
      else localStorage.removeItem(KEY);
    } catch {
      /* private mode: the change lasts until the app closes */
    }
  }, []);
  return { layout, customized: saved != null, commit, reset: () => commit(null) };
}
