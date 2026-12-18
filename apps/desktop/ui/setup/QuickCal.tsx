import { api, type QuickCalState } from "../api";
import { useToast } from "../components/Toasts";

const KINDS = [
  { type: "Level" as const, id: "level", title: "Level horizon", text: "Stand the vehicle on a level surface so it hovers flat. Takes about a second." },
  { type: "Gyro" as const, id: "gyro", title: "Gyroscope", text: "Keep the vehicle completely still for a few seconds. Do this after a big temperature change." },
];

/** One-shot calibrations: the vehicle runs them itself and answers once. */
export function QuickCal({ state, armed }: { state: QuickCalState; armed: boolean }) {
  const toast = useToast();
  const busy = state.phase === "Starting";
  const run = (type: "Level" | "Gyro") => api.calib({ type }).catch((e) => toast("error", String(e)));
  return (
    <section className="cal-quick">
      {KINDS.map((k) => {
        const mine = state.kind === k.id;
        return (
          <div key={k.id} className="cal-quick-item">
            <div>
              <b>{k.title}</b>
              <p className="dim small">{k.text}</p>
              {mine && state.phase !== "Idle" && <p className={`phase phase-${state.phase.toLowerCase()}`}>{state.message}</p>}
            </div>
            <button className="primary" disabled={busy || armed} title={armed ? "Disarm first" : undefined} onClick={() => run(k.type)}>
              {mine && busy ? "Working…" : "Calibrate"}
            </button>
          </div>
        );
      })}
    </section>
  );
}
