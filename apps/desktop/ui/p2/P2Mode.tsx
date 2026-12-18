import { useEffect, useState } from "react";
import { api } from "../api";

const KEY = "gcs.p2mode";

/** Applies the saved choice at startup. Default is Auto. */
export function restoreP2Mode() {
  api.p2SetMode(localStorage.getItem(KEY) !== "off").catch(() => {});
}

/**
 * JIYI P2 support switch. Auto: a P2 is recognised by its own frames and gets the P2 pages.
 * Off: the P2 dialect is never used, so every board is handled exactly like a standard one.
 * Takes effect immediately; reconnect if a P2 was already connected.
 */
export function P2Mode() {
  const [auto, setAuto] = useState(() => localStorage.getItem(KEY) !== "off");
  useEffect(() => {
    api.p2SetMode(auto).catch(() => {});
  }, [auto]);
  return (
    <button
      className={auto ? "" : "sel"}
      title={auto ? "JIYI P2 support is on (a P2 is recognised by its frames). Click to switch it off." : "JIYI P2 support is OFF: every board is treated as a standard one. Click to switch it on."}
      onClick={() => {
        localStorage.setItem(KEY, auto ? "off" : "auto");
        setAuto(!auto);
      }}
      style={{ whiteSpace: "nowrap" }}
    >
      P2 {auto ? "auto" : "off"}
    </button>
  );
}
