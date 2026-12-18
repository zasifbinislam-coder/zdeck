import { useState } from "react";
import { open } from "@tauri-apps/plugin-dialog";
import { api, type MissionItem } from "../api";
import { useToast } from "../components/Toasts";
import { dialogFilters } from "../platform";
import { makeItem, onMap } from "./commands";
import { areaM2, parseKml, parseShp, type Feature } from "./geoImport";
import { circleSurvey, reverseMission, shiftAltitudes, validateCircle, type CircleOptions } from "./planTools";

const num = (s: string, d = 0) => (s.trim() === "" || Number.isNaN(Number(s)) ? d : Number(s));

/**
 * Mission editing tools beyond clicking the map: import a field from KML/Shapefile, set or shift
 * every altitude, reverse the route, and generate concentric-circle surveys.
 */
export function PlanToolsPanel({
  items, frame, defaultAlt, mapCenter, selectedPos, onItems, onInsert, onPolygon, onClose,
}: {
  items: MissionItem[];
  frame: number;
  defaultAlt: number;
  mapCenter: () => { lat: number; lon: number } | null;
  selectedPos: { lat: number; lon: number } | null;
  onItems: (items: MissionItem[]) => void;
  onInsert: (items: MissionItem[]) => void;
  onPolygon: (ring: [number, number][]) => void;
  onClose: () => void;
}) {
  const toast = useToast();
  const [feats, setFeats] = useState<Feature[] | null>(null);
  const [fileName, setFileName] = useState("");
  const [altMode, setAltMode] = useState<"set" | "offset">("set");
  const [altVal, setAltVal] = useState(String(defaultAlt));
  const [c, setC] = useState({ lat: "", lon: "", radius: "60", rings: "1", spacing: "15", step: "20", alt: String(defaultAlt), cw: true, trig: "0", start: "0" });

  const importFile = async () => {
    const p = await open({ multiple: false, filters: dialogFilters([{ name: "KML or Shapefile", extensions: ["kml", "shp"] }]) });
    if (typeof p !== "string") return;
    try {
      const bytes = new Uint8Array(await api.fileReadBytes(p));
      const isShp = bytes.length > 4 && bytes[0] === 0 && bytes[1] === 0 && bytes[2] === 0x27 && bytes[3] === 0x0a;
      const f = isShp ? parseShp(bytes) : parseKml(new TextDecoder().decode(bytes));
      setFileName(p.split(/[\\/]/).pop() ?? p);
      setFeats(f);
      if (!f.length) toast("warn", "No areas, lines or points found in that file");
      else if (f.filter((x) => x.kind === "polygon").length === 1 && f.length === 1) onPolygon(f[0].coords);
    } catch (e) {
      toast("error", String(e instanceof Error ? e.message : e));
    }
  };
  const asWaypoints = (f: Feature) => {
    const its = f.coords.map(([lon, lat]) => makeItem(16, lat, lon, num(altVal, defaultAlt), frame));
    onInsert(its);
    toast("ok", `Added ${its.length} waypoint${its.length > 1 ? "s" : ""}`);
  };

  const shift = () => {
    const r = shiftAltitudes(items, altMode, num(altVal));
    if (!r.changed) return toast("warn", "No altitude changed");
    onItems(r.items);
    toast(r.warnings.length ? "warn" : "ok", `Changed ${r.changed} altitude${r.changed > 1 ? "s" : ""}${r.warnings.length ? ". " + r.warnings[0] : ""}`);
  };
  const reverse = () => {
    const r = reverseMission(items);
    if (!r.changed) return toast("warn", r.warnings[0] ?? "Nothing to reverse");
    onItems(r.items);
    toast(r.warnings.length ? "warn" : "ok", `Route reversed${r.warnings.length ? ". " + r.warnings[0] : ""}`);
  };

  const opts = (): CircleOptions => ({
    center: { lat: num(c.lat, NaN), lon: num(c.lon, NaN) },
    radius: num(c.radius), rings: Math.round(num(c.rings, 1)), spacing: num(c.spacing), step: num(c.step),
    altitude: num(c.alt), frame, clockwise: c.cw, triggerDist: num(c.trig), startBearing: num(c.start),
  });
  const circleErr = (() => {
    const o = opts();
    if (!Number.isFinite(o.center.lat) || !Number.isFinite(o.center.lon) || (o.center.lat === 0 && o.center.lon === 0)) return "Set the centre first.";
    return validateCircle(o);
  })();
  const useMap = () => {
    const m = mapCenter();
    if (m) setC({ ...c, lat: m.lat.toFixed(7), lon: m.lon.toFixed(7) });
  };
  const useSel = () => selectedPos && setC({ ...c, lat: selectedPos.lat.toFixed(7), lon: selectedPos.lon.toFixed(7) });
  const makeCircle = () => {
    try {
      const its = circleSurvey(opts(), (cmd, lat, lon, alt, fr) => makeItem(cmd, lat, lon, alt, fr));
      onInsert(its);
      toast("ok", `Added ${its.length} circle items`);
    } catch (e) {
      toast("error", String(e instanceof Error ? e.message : e));
    }
  };
  const nav = items.filter(onMap).length;

  return (
    <div className="plan-tools">
      <header className="row" style={{ display: "flex", alignItems: "center", gap: 8 }}>
        <b>Mission tools</b>
        <div style={{ flex: 1 }} />
        <button className="ghost" onClick={onClose} aria-label="Close tools">✕</button>
      </header>

      <section className="tune-group">
        <h3>Import an area (KML / Shapefile)</h3>
        <p className="dim small">A field outline becomes the survey area. A path or points become waypoints. Files must be in latitude/longitude (WGS 84).</p>
        <div className="act-row"><button onClick={importFile}>Open file…</button>{fileName && <span className="dim small">{fileName}</span>}</div>
        {feats && feats.length > 0 && (
          <div className="feat-list">
            {feats.slice(0, 40).map((f, i) => (
              <div key={i} className="feat">
                <span>{f.kind === "polygon" ? "Area" : f.kind === "line" ? "Path" : "Point"} {f.name && <b>{f.name}</b>}</span>
                <span className="dim small">{f.kind === "polygon" ? `${(areaM2(f.coords) / 10000).toFixed(2)} ha · ${f.coords.length} corners` : `${f.coords.length} point${f.coords.length > 1 ? "s" : ""}`}</span>
                {f.kind === "polygon" ? <button onClick={() => onPolygon(f.coords)}>Use as survey area</button> : <button onClick={() => asWaypoints(f)}>Add as waypoints</button>}
              </div>
            ))}
            {feats.length > 40 && <span className="dim small">…and {feats.length - 40} more</span>}
          </div>
        )}
      </section>

      <section className="tune-group">
        <h3>Altitudes</h3>
        <div className="act-row">
          <select value={altMode} onChange={(e) => setAltMode(e.target.value as "set" | "offset")}>
            <option value="set">Set every waypoint to</option>
            <option value="offset">Move every waypoint by</option>
          </select>
          <input value={altVal} onChange={(e) => setAltVal(e.target.value)} inputMode="decimal" style={{ width: 80 }} /> m
          <button onClick={shift} disabled={!nav}>Apply</button>
        </div>
        <div className="act-row"><button onClick={reverse} disabled={nav < 2}>Reverse route</button><span className="dim small">fly the same path the other way; takeoff and landing stay</span></div>
      </section>

      <section className="tune-group">
        <h3>Circle survey</h3>
        <p className="dim small">Concentric circles flown from the outside in: inspecting a tower, a tank or a round field.</p>
        <div className="act-row">
          <label>Centre latitude <input value={c.lat} onChange={(e) => setC({ ...c, lat: e.target.value })} inputMode="decimal" /></label>
          <label>Centre longitude <input value={c.lon} onChange={(e) => setC({ ...c, lon: e.target.value })} inputMode="decimal" /></label>
          <button onClick={useMap}>Map centre</button>
          <button onClick={useSel} disabled={!selectedPos}>Selected item</button>
        </div>
        <div className="act-row">
          <label>Radius (m) <input value={c.radius} onChange={(e) => setC({ ...c, radius: e.target.value })} inputMode="decimal" style={{ width: 70 }} /></label>
          <label>Rings <input value={c.rings} onChange={(e) => setC({ ...c, rings: e.target.value })} inputMode="numeric" style={{ width: 60 }} /></label>
          <label>Ring gap (m) <input value={c.spacing} onChange={(e) => setC({ ...c, spacing: e.target.value })} inputMode="decimal" style={{ width: 70 }} /></label>
          <label>Point gap (m) <input value={c.step} onChange={(e) => setC({ ...c, step: e.target.value })} inputMode="decimal" style={{ width: 70 }} /></label>
          <label>Altitude (m) <input value={c.alt} onChange={(e) => setC({ ...c, alt: e.target.value })} inputMode="decimal" style={{ width: 70 }} /></label>
        </div>
        <div className="act-row">
          <label>Start bearing (°) <input value={c.start} onChange={(e) => setC({ ...c, start: e.target.value })} inputMode="decimal" style={{ width: 70 }} /></label>
          <label>Camera every (m, 0 = off) <input value={c.trig} onChange={(e) => setC({ ...c, trig: e.target.value })} inputMode="decimal" style={{ width: 70 }} /></label>
          <label className="inline"><input type="checkbox" checked={c.cw} onChange={(e) => setC({ ...c, cw: e.target.checked })} /> Clockwise</label>
          <button className="primary" onClick={makeCircle} disabled={!!circleErr} title={circleErr ?? ""}>Add circle to mission</button>
        </div>
        {circleErr && <span className="dim small">{circleErr}</span>}
      </section>
    </div>
  );
}
