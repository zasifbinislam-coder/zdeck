import { useEffect, useState } from "react";
import { on, type FlightTelemetry } from "../api";

/**
 * App-wide telemetry store. One Tauri listener feeds it; the HUD reads `latest` directly in its
 * animation loop (no React re-render per frame), widgets use the throttled hook.
 */
type Sub = (t: FlightTelemetry) => void;
let latest: FlightTelemetry | null = null;
let receivedAt = 0;
const subs = new Set<Sub>();
let started = false;

export function startTelemetry() {
  if (started) return;
  started = true;
  on<FlightTelemetry>("telemetry", (t) => {
    latest = t;
    receivedAt = performance.now();
    subs.forEach((s) => s(t));
  });
}

export const telemetry = {
  get latest() {
    return latest;
  },
  /** ms since the last update (for "stale" indication). */
  get age() {
    return latest ? performance.now() - receivedAt : Infinity;
  },
  subscribe(s: Sub) {
    subs.add(s);
    return () => {
      subs.delete(s);
    };
  },
};

/** React view of telemetry, re-rendering at most every `ms`. */
export function useTelemetry(ms = 200): FlightTelemetry | null {
  const [t, setT] = useState<FlightTelemetry | null>(latest);
  useEffect(() => {
    let last = 0;
    let timer: ReturnType<typeof setTimeout> | null = null;
    const unsub = telemetry.subscribe((v) => {
      const now = performance.now();
      if (now - last >= ms) {
        last = now;
        setT(v);
      } else if (!timer) {
        timer = setTimeout(() => {
          timer = null;
          last = performance.now();
          setT(telemetry.latest);
        }, ms - (now - last));
      }
    });
    return () => {
      unsub();
      if (timer) clearTimeout(timer);
    };
  }, [ms]);
  return t;
}
