import { useEffect, useState } from "react";
import { api, type CameraSpec, type MissionItem, type SurveyResult } from "../api";

export const CAMERAS: { name: string; spec: CameraSpec }[] = [
  { name: "Sony α6000 · 16 mm", spec: { sensor_width_mm: 23.5, sensor_height_mm: 15.6, image_width_px: 6000, image_height_px: 4000, focal_length_mm: 16 } },
  { name: "DJI Phantom 4 Pro", spec: { sensor_width_mm: 13.2, sensor_height_mm: 8.8, image_width_px: 5472, image_height_px: 3648, focal_length_mm: 8.8 } },
  { name: "DJI Mavic 3E", spec: { sensor_width_mm: 17.3, sensor_height_mm: 13.0, image_width_px: 5280, image_height_px: 3956, focal_length_mm: 12.29 } },
  { name: "Sony RX100 III", spec: { sensor_width_mm: 13.2, sensor_height_mm: 8.8, image_width_px: 5472, image_height_px: 3648, focal_length_mm: 8.8 } },
];

function Field({ label, value, onChange, unit, step = 1 }: { label: string; value: number; onChange: (v: number) => void; unit?: string; step?: number }) {
  return (
    <>
      <label>{label}</label>
      <span className="row">
        <input type="number" step={step} value={value} onChange={(e) => onChange(Number(e.target.value))} style={{ width: 90 }} /> {unit}
      </span>
    </>
  );
}

export function SurveyPanel({
  polygon,
  setPolygon,
  result,
  setResult,
  frame,
  onInsert,
  onClose,
}: {
  polygon: [number, number][];
  setPolygon: (p: [number, number][]) => void;
  result: SurveyResult | null;
  setResult: (r: SurveyResult | null) => void;
  frame: number;
  onInsert: (items: MissionItem[]) => void;
  onClose: () => void;
}) {
  const [alt, setAlt] = useState(80);
  const [cam, setCam] = useState<CameraSpec>(CAMERAS[0].spec);
  const [front, setFront] = useState(75);
  const [side, setSide] = useState(65);
  const [autoAngle, setAutoAngle] = useState(true);
  const [bearing, setBearing] = useState(0);
  const [turn, setTurn] = useState(15);
  const [trigger, setTrigger] = useState(true);
  const [error, setError] = useState<string | null>(null);

  // Live preview (debounced) whenever the polygon or settings change.
  useEffect(() => {
    if (polygon.length < 3) {
      setResult(null);
      setError(null);
      return;
    }
    const t = setTimeout(() => {
      api
        .surveyGenerate({
          polygon,
          altitude_m: alt,
          frame,
          camera: cam,
          front_overlap_pct: front,
          side_overlap_pct: side,
          bearing_deg: autoAngle ? null : bearing,
          turnaround_m: turn,
          trigger,
        })
        .then(
          (r) => {
            setResult(r);
            setError(null);
          },
          (e) => {
            setResult(null);
            setError(String(e));
          },
        );
    }, 150);
    return () => clearTimeout(t);
  }, [polygon, alt, cam, front, side, autoAngle, bearing, turn, trigger, frame, setResult]);

  const preset = CAMERAS.findIndex((c) => JSON.stringify(c.spec) === JSON.stringify(cam));
  const s = result?.stats;

  return (
    <section className="survey">
      <header>
        <b>Survey grid</b>
        <div className="spacer" />
        <button className="ghost" onClick={onClose}>
          Close
        </button>
      </header>
      <p className="dim small">
        Click the map to place polygon corners ({polygon.length} so far). Drag corners to adjust.
        {polygon.length > 0 && (
          <>
            {" "}
            <button className="ghost" onClick={() => setPolygon(polygon.slice(0, -1))}>
              undo
            </button>
            <button className="ghost" onClick={() => setPolygon([])}>
              clear
            </button>
          </>
        )}
      </p>

      <div className="form">
        <Field label="Altitude" value={alt} onChange={setAlt} unit="m" />
        <label>Camera</label>
        <select value={preset} onChange={(e) => Number(e.target.value) >= 0 && setCam(CAMERAS[Number(e.target.value)].spec)}>
          {CAMERAS.map((c, i) => (
            <option key={c.name} value={i}>
              {c.name}
            </option>
          ))}
          {preset < 0 && <option value={-1}>Custom</option>}
        </select>
        <Field label="Sensor W" value={cam.sensor_width_mm} onChange={(v) => setCam({ ...cam, sensor_width_mm: v })} unit="mm" step={0.1} />
        <Field label="Sensor H" value={cam.sensor_height_mm} onChange={(v) => setCam({ ...cam, sensor_height_mm: v })} unit="mm" step={0.1} />
        <Field label="Image W" value={cam.image_width_px} onChange={(v) => setCam({ ...cam, image_width_px: v })} unit="px" />
        <Field label="Image H" value={cam.image_height_px} onChange={(v) => setCam({ ...cam, image_height_px: v })} unit="px" />
        <Field label="Focal length" value={cam.focal_length_mm} onChange={(v) => setCam({ ...cam, focal_length_mm: v })} unit="mm" step={0.1} />
        <Field label="Front overlap" value={front} onChange={setFront} unit="%" />
        <Field label="Side overlap" value={side} onChange={setSide} unit="%" />
        <label>Line angle</label>
        <span className="row">
          <label className="inline">
            <input type="checkbox" checked={autoAngle} onChange={(e) => setAutoAngle(e.target.checked)} /> optimise
          </label>
          {!autoAngle && <input type="number" value={bearing} onChange={(e) => setBearing(Number(e.target.value))} style={{ width: 70 }} />}
          {!autoAngle && "°"}
        </span>
        <Field label="Turnaround" value={turn} onChange={setTurn} unit="m" />
        <label>Camera trigger</label>
        <input type="checkbox" checked={trigger} onChange={(e) => setTrigger(e.target.checked)} />
      </div>

      {error && <div className="err">{error}</div>}
      {s && (
        <dl className="fw-info survey-stats">
          <dt>GSD</dt>
          <dd>{s.gsd_cm.toFixed(2)} cm/px</dd>
          <dt>Lines</dt>
          <dd>
            {s.lines} @ {s.bearing_deg.toFixed(0)}°, {s.line_spacing_m.toFixed(1)} m apart
          </dd>
          <dt>Trigger</dt>
          <dd>every {s.trigger_distance_m.toFixed(1)} m</dd>
          <dt>Photos</dt>
          <dd>≈ {s.photos}</dd>
          <dt>Area</dt>
          <dd>{(s.area_m2 / 10000).toFixed(2)} ha</dd>
          <dt>Distance</dt>
          <dd>{(s.distance_m / 1000).toFixed(2)} km</dd>
          <dt>Footprint</dt>
          <dd>
            {s.footprint_w_m.toFixed(0)} × {s.footprint_h_m.toFixed(0)} m
          </dd>
        </dl>
      )}
      <div className="actions-row">
        <button className="commit" disabled={!result} onClick={() => result && onInsert(result.items)}>
          Add {result ? result.items.length : ""} items to mission
        </button>
      </div>
    </section>
  );
}
