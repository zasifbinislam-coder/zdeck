import { useEffect, useState } from "react";
import { api, on, type MissionItem, type MissionSnapshot, type Plan } from "../api";

/** The mission most recently started from Easy mode (shown on the Fly map with progress). */
let active: { name: string; items: MissionItem[] } | null = null;
const subs = new Set<(m: typeof active) => void>();

export const activeMission = {
  get value() {
    return active;
  },
  set(m: typeof active) {
    active = m;
    subs.forEach((s) => s(m));
  },
};

export function useActiveMission() {
  const [m, setM] = useState(active);
  useEffect(() => {
    subs.add(setM);
    return () => {
      subs.delete(setM);
    };
  }, []);
  return m;
}

/** Uploads and resolves once the vehicle acknowledged it (rejects with the reason otherwise). */
export async function uploadAndWait(plan: Plan, timeoutMs = 30_000): Promise<void> {
  const before = (await api.missionState()).result_seq;
  await new Promise<void>((resolve, reject) => {
    let done = false;
    const finish = (err?: string) => {
      if (done) return;
      done = true;
      clearTimeout(timer);
      unlisten();
      err ? reject(new Error(err)) : resolve();
    };
    const unlisten = on<MissionSnapshot>("mission-state", (s) => {
      if (s.result_seq !== before && s.last?.kind === "Upload") finish(s.last.ok ? undefined : s.last.message || "upload failed");
    });
    const timer = setTimeout(() => finish("The drone didn't confirm the mission (timeout)"), timeoutMs);
    api.missionUpload(plan).catch((e) => finish(String(e)));
  });
}
