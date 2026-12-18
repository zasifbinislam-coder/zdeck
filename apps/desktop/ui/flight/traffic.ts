import { useEffect, useState } from "react";
import { api, type Aircraft } from "../api";

/** ADS-B aircraft reported by the vehicle, refreshed every 2 s while `active` (empty without a receiver). */
export function useTraffic(active: boolean): Aircraft[] {
  const [list, setList] = useState<Aircraft[]>([]);
  useEffect(() => {
    if (!active) {
      setList([]);
      return;
    }
    let alive = true;
    const tick = () =>
      api.trafficList().then(
        (l) => alive && setList((prev) => (prev.length === 0 && l.length === 0 ? prev : l)),
        () => alive && setList((prev) => (prev.length ? [] : prev)),
      );
    tick();
    const id = setInterval(tick, 2000);
    return () => {
      alive = false;
      clearInterval(id);
    };
  }, [active]);
  return list;
}

/** True when the aircraft is close enough to the vehicle to matter: < 3 km and within 300 m of height. */
export function isThreat(a: Aircraft, v: { lat: number; lon: number; alt_amsl: number } | null | undefined): boolean {
  if (!v) return false;
  const dLat = (a.lat - v.lat) * 111_320;
  const dLon = (a.lon - v.lon) * 111_320 * Math.cos((v.lat * Math.PI) / 180);
  return Math.hypot(dLat, dLon) < 3000 && Math.abs(a.alt - v.alt_amsl) < 300;
}
