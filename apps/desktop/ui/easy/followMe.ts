import { useEffect, useRef, useState } from "react";
import { api } from "../api";

export type FollowState = "off" | "waiting" | "no_fix" | "following" | "lost";

interface Pt {
  lat: number;
  lon: number;
}

const RAD = Math.PI / 180;
const M_PER_DEG = 111_320;
const SEND_EVERY_MS = 2000;
const MIN_MOVE_M = 3; // don't spam the vehicle for GPS jitter
const MAX_ACCURACY_M = 25; // ignore a poor phone/remote fix
const NO_FIX_MS = 15_000; // no usable fix this long after starting = tell the pilot
const STALE_MS = 6000; // no fresh remote position for this long = hover

function metersBetween(a: Pt, b: Pt) {
  const dy = (b.lat - a.lat) * M_PER_DEG;
  const dx = (b.lon - a.lon) * M_PER_DEG * Math.cos(a.lat * RAD);
  return Math.hypot(dx, dy);
}

/** A point `dist` m from `from`, on the side of `toward` (so the vehicle stays on its own side of the pilot). */
function standoffPoint(from: Pt, toward: Pt, dist: number): Pt {
  const dy = (toward.lat - from.lat) * M_PER_DEG;
  const dx = (toward.lon - from.lon) * M_PER_DEG * Math.cos(from.lat * RAD);
  const len = Math.hypot(dx, dy);
  const [ux, uy] = len < 1 ? [0, -1] : [dx / len, dy / len]; // directly on the pilot: fall back to "south"
  return { lat: from.lat + (uy * dist) / M_PER_DEG, lon: from.lon + (ux * dist) / (M_PER_DEG * Math.cos(from.lat * RAD)) };
}

/**
 * Follow-me: the remote's own GPS is the target. Every couple of seconds the vehicle is sent
 * a "fly here" point `distance` m from the pilot, at `alt` m. If the remote loses its fix the
 * vehicle is told to hover and follow-me reports "lost" until the fix returns.
 */
export function useFollowMe(opts: {
  active: boolean;
  distance: number;
  alt: number;
  vehicle: Pt | null;
  onError: (msg: string) => void;
}) {
  const { active, distance, alt, onError } = opts;
  const [state, setState] = useState<FollowState>("off");
  const [accuracy, setAccuracy] = useState<number | null>(null);
  const me = useRef<{ pt: Pt; at: number } | null>(null);
  const veh = useRef<Pt | null>(null);
  const cfg = useRef({ distance, alt, onError });
  veh.current = opts.vehicle;
  cfg.current = { distance, alt, onError };

  useEffect(() => {
    if (!active) {
      me.current = null;
      setState("off");
      setAccuracy(null);
      return;
    }
    setState("waiting");
    if (!("geolocation" in navigator)) {
      cfg.current.onError("This device has no location service, so follow-me can't work.");
      return;
    }
    let lastSent: Pt | null = null;
    let hovering = false;
    const startedAt = Date.now();
    const watch = navigator.geolocation.watchPosition(
      (p) => {
        setAccuracy(p.coords.accuracy);
        if (p.coords.accuracy <= MAX_ACCURACY_M) me.current = { pt: { lat: p.coords.latitude, lon: p.coords.longitude }, at: Date.now() };
      },
      (e) => {
        if (e.code === e.TIMEOUT) return; // no fix yet: the on-screen state already says so
        cfg.current.onError(e.code === e.PERMISSION_DENIED ? "Allow location for this app to use follow-me." : `Location error: ${e.message}`);
      },
      { enableHighAccuracy: true, maximumAge: 1000, timeout: 10_000 },
    );
    const timer = setInterval(() => {
      const m = me.current;
      const v = veh.current;
      if (!m) {
        // Never got a usable fix: say so instead of waiting forever (indoors, or a remote without GPS).
        if (Date.now() - startedAt > NO_FIX_MS) setState("no_fix");
        return;
      }
      if (!v) return;
      if (Date.now() - m.at > STALE_MS) {
        setState("lost");
        if (!hovering) {
          hovering = true;
          api.vehicleAction({ kind: "pause" }).catch((e) => cfg.current.onError(String(e)));
        }
        return;
      }
      hovering = false;
      setState("following");
      const goal = standoffPoint(m.pt, v, cfg.current.distance);
      if (lastSent && metersBetween(lastSent, goal) < MIN_MOVE_M) return;
      lastSent = goal;
      api.vehicleAction({ kind: "go_to", lat: goal.lat, lon: goal.lon, alt: cfg.current.alt }).catch((e) => cfg.current.onError(String(e)));
    }, SEND_EVERY_MS);
    return () => {
      navigator.geolocation.clearWatch(watch);
      clearInterval(timer);
    };
  }, [active]);

  return { state, accuracy };
}
