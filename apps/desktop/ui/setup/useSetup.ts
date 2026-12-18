import { useEffect, useState } from "react";
import { api, on, type CalibSnapshot, type SetupInfo } from "../api";

/** Live calibration snapshot (pushed by Rust at ≤30 Hz, only when it changes). */
export function useCalib() {
  const [snap, setSnap] = useState<CalibSnapshot | null>(null);
  useEffect(() => {
    api.calibState().then(setSnap, () => {});
    return on<CalibSnapshot>("calib-state", setSnap);
  }, []);
  return snap;
}

/** Param-derived setup info; refetched whenever the param store version or vehicle changes. */
export function useSetupInfo(paramsVersion: number | undefined, vehicleKey: string) {
  const [info, setInfo] = useState<SetupInfo | null>(null);
  const [error, setError] = useState<string | null>(null);
  useEffect(() => {
    let live = true;
    api.setupInfo().then(
      (i) => {
        if (!live) return;
        setInfo(i);
        setError(null);
      },
      (e) => {
        if (!live) return;
        setInfo(null);
        setError(String(e));
      },
    );
    return () => {
      live = false;
    };
  }, [paramsVersion, vehicleKey]);
  return { info, error };
}

/** Ask for RC_CHANNELS at 20 Hz while a page using it is mounted. */
export function useRcStream() {
  useEffect(() => {
    api.calib({ type: "RcStream", on: true }).catch(() => {});
    return () => {
      api.calib({ type: "RcStream", on: false }).catch(() => {});
    };
  }, []);
}
