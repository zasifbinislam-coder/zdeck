import { useEffect, useState } from "react";

/**
 * Easy mode: guided, one-tap UI (connect, ready-to-fly, takeoff/return home, calibration wizard).
 * Advanced mode: everything (parameters, firmware, full mission editor, raw connection settings).
 * The choice is per machine; new installs start in Easy.
 */
export type UiMode = "easy" | "advanced";
const KEY = "gcs.uiMode";

function load(): UiMode {
  try {
    return localStorage.getItem(KEY) === "advanced" ? "advanced" : "easy";
  } catch {
    return "easy";
  }
}

let current: UiMode = load();
const subs = new Set<(m: UiMode) => void>();

export const uiMode = {
  get value() {
    return current;
  },
  set(m: UiMode) {
    current = m;
    try {
      localStorage.setItem(KEY, m);
    } catch {
      /* private mode: keep it for this session only */
    }
    subs.forEach((s) => s(m));
  },
};

export function useUiMode(): [UiMode, (m: UiMode) => void] {
  const [m, setM] = useState(current);
  useEffect(() => {
    subs.add(setM);
    return () => {
      subs.delete(setM);
    };
  }, []);
  return [m, uiMode.set];
}
