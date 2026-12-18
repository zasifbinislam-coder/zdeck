import { api, type RcMap, type RcState } from "../api";
import { useToast } from "../components/Toasts";
import { useRcStream } from "./useSetup";

const LO = 800;
const HI = 2200;
const pos = (v: number) => `${(100 * (Math.min(HI, Math.max(LO, v)) - LO)) / (HI - LO)}%`;

function channelName(ch: number, map: RcMap | null) {
  if (!map) return "";
  if (ch === map.roll) return "Roll";
  if (ch === map.pitch) return "Pitch";
  if (ch === map.throttle) return "Throttle";
  if (ch === map.yaw) return "Yaw";
  return "Aux";
}

const STEPS: Record<RcState["step"], string> = {
  Idle: "Turn the transmitter on. Remove propellers. Press Start when the bars move with your sticks.",
  Recording: "Move every stick and switch to BOTH extremes, several times. The shaded range grows as you go.",
  Centering: "Center the sticks, put throttle at MINIMUM and switches in their normal position, then press Finish.",
  Done: "Review the recorded limits below, then save them to the vehicle.",
};

export function RadioCal({ rc, map }: { rc: RcState; map: RcMap | null }) {
  useRcStream();
  const toast = useToast();
  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));
  const n = Math.min(16, Math.max(8, rc.count));
  const showRange = rc.step !== "Idle" && rc.ranges.length > 0;

  const save = () =>
    api.rcSave().then(
      (count) => {
        toast("info", `Writing ${count} RC parameters…`);
        api.calib({ type: "RcCancel" });
      },
      (e) => toast("error", String(e)),
    );

  return (
    <div className="cal">
      <section className="cal-main">
        <h2>Radio calibration</h2>
        <div className={`rc-status ${rc.receiving ? "ok" : "bad"}`}>
          {rc.receiving
            ? `Receiving ${rc.count} channels${rc.rssi !== 255 ? ` · RSSI ${Math.round((rc.rssi / 254) * 100)}%` : ""}`
            : "No RC data — check that the receiver is bound and the transmitter is on."}
        </div>

        <div className="rc-bars">
          {Array.from({ length: n }, (_, i) => {
            const ch = i + 1;
            const v = rc.channels[i] ?? 0;
            const r = rc.ranges[i];
            const name = channelName(ch, map);
            const isThr = map?.throttle === ch;
            const fillFrom = isThr ? LO : 1500;
            return (
              <div key={ch} className={`rc-row ${v ? "" : "absent"}`}>
                <span className="rc-label">
                  <b>{ch}</b> {name}
                </span>
                <div className="rc-track">
                  {showRange && r && r.max > r.min && <div className="rc-range" style={{ left: pos(r.min), width: `calc(${pos(r.max)} - ${pos(r.min)})` }} />}
                  {v > 0 && (
                    <div
                      className="rc-fill"
                      style={{
                        left: v < fillFrom ? pos(v) : pos(fillFrom),
                        width: `calc(${pos(Math.max(v, fillFrom))} - ${pos(Math.min(v, fillFrom))})`,
                      }}
                    />
                  )}
                  <div className="rc-center" style={{ left: pos(1500) }} />
                  {rc.step === "Done" && r && <div className="rc-trim" style={{ left: pos(r.trim) }} title={`trim ${r.trim}`} />}
                </div>
                <span className="rc-val mono">{v || "—"}</span>
                <span className="rc-minmax mono dim">{showRange && r && r.max > r.min ? `${r.min}–${r.max}` : ""}</span>
              </div>
            );
          })}
        </div>
      </section>

      <section className="wizard">
        <ol className="steps">
          {(["Recording", "Centering", "Done"] as const).map((s, i) => (
            <li key={s} className={rc.step === s ? "cur" : ["Recording", "Centering", "Done"].indexOf(rc.step) > i ? "done" : ""}>
              {s === "Recording" ? "Move to extremes" : s === "Centering" ? "Center sticks" : "Review & save"}
            </li>
          ))}
        </ol>
        <p>{STEPS[rc.step]}</p>
        <div className="actions-row">
          {rc.step === "Idle" && (
            <button className="primary" disabled={!rc.receiving} onClick={() => run(api.calib({ type: "RcStart" }))}>
              Start
            </button>
          )}
          {rc.step === "Recording" && (
            <button className="primary" onClick={() => run(api.calib({ type: "RcNext" }))}>
              Next
            </button>
          )}
          {rc.step === "Centering" && (
            <button className="primary" disabled={!map} onClick={() => map && run(api.calib({ type: "RcFinish", map }))}>
              Finish
            </button>
          )}
          {rc.step === "Done" && (
            <button className="commit" onClick={save}>
              Save to vehicle
            </button>
          )}
          {rc.step !== "Idle" && <button onClick={() => run(api.calib({ type: "RcCancel" }))}>Cancel</button>}
        </div>
        {rc.step === "Done" && (
          <table className="ptable small-table">
            <thead>
              <tr>
                <th>Ch</th>
                <th>Min</th>
                <th>Trim</th>
                <th>Max</th>
              </tr>
            </thead>
            <tbody>
              {rc.ranges.slice(0, n).map((r, i) => (
                <tr key={i} className={r.max - r.min >= 300 ? "" : "dim"}>
                  <td>
                    {i + 1} {channelName(i + 1, map)}
                  </td>
                  <td className="mono">{r.min || "—"}</td>
                  <td className="mono">{r.trim || "—"}</td>
                  <td className="mono">{r.max || "—"}</td>
                </tr>
              ))}
            </tbody>
          </table>
        )}
        {rc.step === "Done" && <p className="dim small">Channels that didn't move at least 300 µs are skipped.</p>}
      </section>
    </div>
  );
}
