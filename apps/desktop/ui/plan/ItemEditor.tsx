import { useState } from "react";
import type { Autopilot, MissionItem } from "../api";
import { CMD, cmdInfo, groupedCommands, FRAME, FRAMES, makeItem } from "./commands";
import type { EditItem } from "./PlanPage";

/** Number input that only commits valid numbers (on blur / Enter). */
function Num({ value, onCommit, step = "any", width = 90 }: { value: number; onCommit: (v: number) => void; step?: string; width?: number }) {
  const [draft, setDraft] = useState<string | null>(null);
  const commit = () => {
    if (draft === null) return;
    const v = Number(draft);
    if (draft.trim() !== "" && Number.isFinite(v)) onCommit(v);
    setDraft(null);
  };
  return (
    <input
      className="mono"
      style={{ width }}
      inputMode="decimal"
      step={step}
      value={draft ?? String(value)}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => {
        if (e.key === "Enter") (e.target as HTMLInputElement).blur();
        if (e.key === "Escape") setDraft(null);
      }}
    />
  );
}

export function ItemEditor({
  item,
  index,
  prev,
  autopilot,
  canSetCurrent,
  onChange,
  onSpeed,
  onSetCurrent,
  onDelete,
}: {
  item: EditItem;
  index: number;
  prev: EditItem | null;
  autopilot: Autopilot | undefined;
  canSetCurrent: boolean;
  onChange: (patch: Partial<MissionItem>) => void;
  onSpeed: (speed: number | null) => void;
  onSetCurrent: () => void;
  onDelete: () => void;
}) {
  const info = cmdInfo(item.command);
  const speed = prev && prev.command === CMD.CHANGE_SPEED ? prev.params[1] : null;
  const groups = groupedCommands(autopilot);
  const listed = groups.some(([, cs]) => cs.includes(item.command));

  const changeCommand = (c: number) => {
    // keep position/altitude where both commands use them
    const fresh = makeItem(c, item.lat, item.lon, item.alt || 50, item.frame === FRAME.MISSION ? FRAME.RELATIVE : item.frame);
    onChange({ command: c, frame: fresh.frame, params: fresh.params, lat: fresh.lat, lon: fresh.lon, alt: fresh.alt });
  };
  const setParam = (i: number, v: number) => {
    const p = [...item.params] as MissionItem["params"];
    p[i] = v;
    onChange({ params: p });
  };

  return (
    <section className="item-editor">
      <header>
        <b>
          #{index + 1} {info.name}
        </b>
        <div className="spacer" />
        <button className="ghost" onClick={onDelete} title="Delete (Del)">
          Delete
        </button>
      </header>
      <div className="form">
        <label>Command</label>
        <select value={item.command} onChange={(e) => changeCommand(Number(e.target.value))}>
          {!listed && <option value={item.command}>{cmdInfo(item.command).name}</option>}
          {groups.map(([g, cs]) => (
            <optgroup key={g} label={g}>
              {cs.map((c) => (
                <option key={c} value={c}>
                  {cmdInfo(c).name}
                </option>
              ))}
            </optgroup>
          ))}
        </select>

        {info.altitude && (
          <>
            <label>Altitude</label>
            <span className="row">
              <Num value={item.alt} onCommit={(v) => onChange({ alt: v })} width={80} /> m
              <select value={item.frame} onChange={(e) => onChange({ frame: Number(e.target.value) })}>
                {FRAMES.map((f) => (
                  <option key={f.value} value={f.value}>
                    {f.label}
                  </option>
                ))}
              </select>
            </span>
          </>
        )}

        {info.position && (
          <>
            <label>Latitude</label>
            <Num value={Number(item.lat.toFixed(7))} onCommit={(v) => onChange({ lat: Math.max(-90, Math.min(90, v)) })} width={130} />
            <label>Longitude</label>
            <Num value={Number(item.lon.toFixed(7))} onCommit={(v) => onChange({ lon: Math.max(-180, Math.min(180, v)) })} width={130} />
            {item.command === CMD.LAND && item.lat === 0 && item.lon === 0 && <span className="dim small span2">Lands at the current position.</span>}
          </>
        )}

        {info.params.map((f) => (
          <span key={f.i} className="contents">
            <label>{f.label}</label>
            <span className="row">
              {f.options ? (
                <select value={item.params[f.i]} onChange={(e) => setParam(f.i, Number(e.target.value))}>
                  {!f.options.some(([v]) => v === item.params[f.i]) && <option value={item.params[f.i]}>{item.params[f.i]}</option>}
                  {f.options.map(([v, l]) => (
                    <option key={v} value={v}>
                      {l}
                    </option>
                  ))}
                </select>
              ) : (
                <>
                  <Num value={item.params[f.i]} onCommit={(v) => setParam(f.i, v)} width={80} /> {f.unit}
                </>
              )}
            </span>
          </span>
        ))}

        {item.command === CMD.WAYPOINT && (
          <>
            <label title="Inserts/edits a DO_CHANGE_SPEED item just before this waypoint">Speed</label>
            <span className="row">
              {speed === null ? (
                <button onClick={() => onSpeed(5)}>Set speed…</button>
              ) : (
                <>
                  <Num value={speed} onCommit={(v) => onSpeed(v > 0 ? v : null)} width={80} /> m/s
                  <button className="ghost" onClick={() => onSpeed(null)}>
                    remove
                  </button>
                </>
              )}
            </span>
          </>
        )}

        <label>Continue</label>
        <input type="checkbox" checked={item.autocontinue} onChange={(e) => onChange({ autocontinue: e.target.checked })} />
      </div>
      <div className="actions-row">
        <button onClick={onSetCurrent} disabled={!canSetCurrent} title="Make the vehicle fly to this item next (mission must be uploaded)">
          Set as current on vehicle
        </button>
      </div>
    </section>
  );
}
