import { useEffect } from "react";
import { on, type Alert } from "../api";
import { useToast } from "../components/Toasts";
import { telemetry } from "../flight/telemetryStore";
import { voice } from "./voice";

/** Recent alerts, shown on the flight page. */
export type TimedAlert = Alert & { at: number };
type Listener = (a: TimedAlert[]) => void;
let history: TimedAlert[] = [];
const listeners = new Set<Listener>();
export const alertHistory = {
  get all() {
    return history;
  },
  subscribe(l: Listener) {
    listeners.add(l);
    return () => {
      listeners.delete(l);
    };
  },
};

/**
 * Global (mounted once in App): speaks alerts from the Rust alert engine, toasts warnings,
 * and runs the periodic altitude / battery callouts while armed.
 */
export function AlertCenter() {
  const toast = useToast();

  useEffect(
    () =>
      on<Alert>("alert", (a) => {
        voice.say(a.speech, a.severity === "Critical");
        if (a.severity !== "Info") toast(a.severity === "Critical" ? "error" : "warn", a.text);
        history = [{ ...a, at: Date.now() }, ...history].slice(0, 100);
        listeners.forEach((l) => l(history));
      }),
    [toast],
  );

  useEffect(() => {
    let lastAlt = 0;
    let lastBatt = 0;
    const id = setInterval(() => {
      const t = telemetry.latest;
      const s = voice.settings;
      const now = Date.now();
      if (!t || !t.alive || !t.armed) {
        lastAlt = lastBatt = now; // first callout one interval after arming
        return;
      }
      if (s.altitudeEvery > 0 && now - lastAlt >= s.altitudeEvery * 1000) {
        lastAlt = now;
        voice.say(`Altitude ${Math.round(t.alt_rel)} meters`);
      }
      if (s.batteryEvery > 0 && now - lastBatt >= s.batteryEvery * 1000) {
        lastBatt = now;
        const b = t.battery;
        if (b.remaining !== null) voice.say(`Battery ${b.remaining} percent`);
        else if (b.voltage !== null) voice.say(`Battery ${b.voltage.toFixed(1)} volts`);
      }
    }, 1000);
    return () => clearInterval(id);
  }, []);

  return null;
}
