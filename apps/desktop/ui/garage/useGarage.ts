import { useCallback, useEffect, useState } from "react";
import { api, on, type GarageView } from "../api";

/** Garage state, refetched whenever the backend says it changed (flight saved, battery seen…). */
export function useGarage() {
  const [g, setG] = useState<GarageView | null>(null);
  const reload = useCallback(() => {
    api.garageState().then(setG, () => setG(null));
  }, []);
  useEffect(() => {
    reload();
    return on("garage-changed", reload);
  }, [reload]);
  return { garage: g, reload };
}

export const fmtDate = (unix: number) =>
  new Date(unix * 1000).toLocaleString(undefined, { year: "numeric", month: "short", day: "numeric", hour: "2-digit", minute: "2-digit" });

export const fmtHours = (s: number) => (s < 3600 ? `${Math.round(s / 60)} min` : `${(s / 3600).toFixed(1)} h`);
