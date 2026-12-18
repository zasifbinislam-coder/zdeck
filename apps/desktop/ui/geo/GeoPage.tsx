import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { ask } from "@tauri-apps/plugin-dialog";
import { api, type MissionSnapshot, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { GeoMap } from "./GeoMap";
import {
  fenceFromItems, fenceToItems, isCircle, KIND_LABEL, newId, rallyFromItems, rallyToItems, validateFence,
  type FenceModel, type LonLat, type RallyPoint, type Shape, type ShapeKind,
} from "./model";

type Tab = "fence" | "rally";
type Tool = ShapeKind | "return" | null;

const TOOLS: { id: ShapeKind | "return"; label: string }[] = [
  { id: "poly-in", label: "Stay-inside area" },
  { id: "poly-out", label: "No-fly area" },
  { id: "circle-in", label: "Stay-inside circle" },
  { id: "circle-out", label: "No-fly circle" },
  { id: "return", label: "Return point" },
];

/** Geofence and rally points: draw on the map, send to / read from the vehicle. */
export function GeoPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [tab, setTab] = useState<Tab>("fence");
  const [fence, setFence] = useState<FenceModel>({ shapes: [], ret: null });
  const [rally, setRally] = useState<RallyPoint[]>([]);
  const [tool, setTool] = useState<Tool>(null);
  const [draft, setDraft] = useState<LonLat[]>([]);
  const [selected, setSelected] = useState<number | null>(null);
  const [busy, setBusy] = useState(false);
  const [dirty, setDirty] = useState(false);
  const [center, setCenter] = useState<LonLat | null>(null);
  const [rallyAlt, setRallyAlt] = useState(30);
  const loadedOnce = useRef(false);
  const live = status.vehicle_alive;

  // Centre on home / the vehicle.
  useEffect(() => {
    if (!live) return;
    api.missionState().then((s: MissionSnapshot) => {
      const p = s.home ?? s.vehicle;
      if (p) setCenter([p.lon, p.lat]);
    }).catch(() => {});
  }, [live]);

  const run = useCallback(async (label: string, f: () => Promise<void>) => {
    setBusy(true);
    try {
      await f();
    } catch (e) {
      toast("error", `${label}: ${e}`);
    } finally {
      setBusy(false);
    }
  }, [toast]);

  const read = () =>
    run("Read", async () => {
      // One transfer at a time: the vehicle's mission protocol is single-channel.
      const f = await api.geoDownload("fence");
      const r = await api.geoDownload("rally");
      const fm = fenceFromItems(f);
      setFence(fm);
      setRally(rallyFromItems(r));
      setDirty(false);
      setDraft([]);
      setTool(null);
      const first = fm.shapes[0]?.pts[0] ?? fm.ret;
      if (first) setCenter(first);
      toast("ok", `Read ${fm.shapes.length} fence shape(s) and ${r.length} rally point(s) from the vehicle`);
    });

  useEffect(() => {
    if (live && !loadedOnce.current) {
      loadedOnce.current = true;
      read();
    }
    if (!live) loadedOnce.current = false;
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [live]);

  const send = () => {
    const problem = tab === "fence" ? validateFence(fence) : null;
    if (problem) return toast("warn", problem);
    run("Send", async () => {
      if (tab === "fence") await api.geoUpload("fence", fenceToItems(fence));
      else await api.geoUpload("rally", rallyToItems(rally));
      setDirty(false);
      toast("ok", tab === "fence" ? "Geofence sent to the vehicle. Make sure FENCE_ENABLE is on (Config → Geofence)." : "Rally points sent to the vehicle");
    });
  };

  const clearVehicle = async () => {
    if (!(await ask(`Remove the ${tab === "fence" ? "geofence" : "rally points"} stored on the vehicle?`, { title: "Clear on vehicle", kind: "warning" }))) return;
    run("Clear", async () => {
      await api.geoClear(tab);
      if (tab === "fence") setFence({ shapes: [], ret: null });
      else setRally([]);
      setDirty(false);
    });
  };

  // ---- editing
  const edit = <T,>(set: (f: (x: T) => T) => void, f: (x: T) => T) => {
    set(f);
    setDirty(true);
  };

  const mapClick = (lon: number, lat: number) => {
    if (tab === "rally") {
      const p: RallyPoint = { id: newId(), lon, lat, alt: rallyAlt };
      edit(setRally, (r) => [...r, p]);
      setSelected(p.id);
      return;
    }
    if (tool === "poly-in" || tool === "poly-out") setDraft((d) => [...d, [lon, lat] as LonLat]);
    else if (tool === "circle-in" || tool === "circle-out") {
      const s: Shape = { id: newId(), kind: tool, pts: [[lon, lat] as LonLat], radius: 100 };
      edit(setFence, (f) => ({ ...f, shapes: [...f.shapes, s] }));
      setSelected(s.id);
      setTool(null);
    } else if (tool === "return") {
      edit(setFence, (f) => ({ ...f, ret: [lon, lat] as LonLat }));
      setTool(null);
    }
  };

  const finishPolygon = () => {
    if (draft.length < 3 || (tool !== "poly-in" && tool !== "poly-out")) return;
    const s: Shape = { id: newId(), kind: tool, pts: [...draft], radius: 0 };
    edit(setFence, (f) => ({ ...f, shapes: [...f.shapes, s] }));
    setSelected(s.id);
    setDraft([]);
    setTool(null);
  };

  const movePoint = (id: number, idx: number, lon: number, lat: number) =>
    edit(setFence, (f) => ({ ...f, shapes: f.shapes.map((s) => (s.id === id ? { ...s, pts: s.pts.map((p, i): LonLat => (i === idx ? [lon, lat] : p)) } : s)) }));

  const shapes = fence.shapes;
  const sel = useMemo(() => shapes.find((s) => s.id === selected) ?? null, [shapes, selected]);

  if (!live) return <div className="tune-empty">Connect to the vehicle to edit its geofence and rally points.</div>;

  return (
    <div className="geo">
      <div className="geo-bar">
        <div className="seg">
          <button className={tab === "fence" ? "sel" : ""} onClick={() => (setTab("fence"), setTool(null), setDraft([]))}>Geofence</button>
          <button className={tab === "rally" ? "sel" : ""} onClick={() => (setTab("rally"), setTool(null), setDraft([]))}>Rally points</button>
        </div>
        {tab === "fence" &&
          TOOLS.map((t) => (
            <button key={t.id} className={tool === t.id ? "primary" : ""} onClick={() => (setTool(tool === t.id ? null : t.id), setDraft([]))}>
              {t.label}
            </button>
          ))}
        {tab === "rally" && (
          <label className="inline">
            New point height
            <input type="number" value={rallyAlt} onChange={(e) => setRallyAlt(Number(e.target.value))} style={{ width: 64 }} /> m
          </label>
        )}
        {draft.length > 0 && (
          <>
            <button className="primary" onClick={finishPolygon} disabled={draft.length < 3}>Finish area ({draft.length})</button>
            <button onClick={() => setDraft([])}>Cancel</button>
          </>
        )}
        <div className="spacer" />
        {dirty && <span className="badge-mod">unsent changes</span>}
        <button onClick={read} disabled={busy}>Read from vehicle</button>
        <button className="primary" onClick={send} disabled={busy}>Send to vehicle</button>
        <button onClick={clearVehicle} disabled={busy}>Clear on vehicle</button>
      </div>
      <div className="geo-body">
        <GeoMap
          shapes={tab === "fence" ? shapes : []}
          ret={tab === "fence" ? fence.ret : null}
          rally={tab === "rally" ? rally : []}
          draft={draft}
          selected={selected}
          center={center}
          onClick={mapClick}
          onMovePoint={movePoint}
          onMoveRet={(lon, lat) => edit(setFence, (f) => ({ ...f, ret: [lon, lat] as LonLat }))}
          onMoveRally={(id, lon, lat) => edit(setRally, (r) => r.map((p) => (p.id === id ? { ...p, lon, lat } : p)))}
          onSelect={setSelected}
        />
        <aside className="geo-side">
          {tab === "fence" ? (
            <>
              <p className="dim small">
                {tool
                  ? tool === "return" ? "Click the map to place the return point." : isCircle(tool) ? "Click the map for the circle centre." : "Click each corner on the map, then Finish area."
                  : "Pick a shape above, then click the map. Drag a handle to move it. The vehicle must stay inside green and out of red."}
              </p>
              {shapes.length === 0 && !fence.ret && <div className="dim">No fence on the map.</div>}
              {shapes.map((s) => (
                <div key={s.id} className={`geo-item ${s.id === selected ? "sel" : ""}`} onClick={() => setSelected(s.id)}>
                  <b style={{ color: s.kind.endsWith("in") ? "var(--ok)" : "var(--err)" }}>{KIND_LABEL[s.kind]}</b>
                  <span className="dim small">{isCircle(s.kind) ? "" : `${s.pts.length} corners`}</span>
                  {isCircle(s.kind) && (
                    <label className="inline small">
                      radius
                      <input type="number" min={1} value={s.radius} style={{ width: 70 }}
                        onChange={(e) => edit(setFence, (f) => ({ ...f, shapes: f.shapes.map((x) => (x.id === s.id ? { ...x, radius: Number(e.target.value) } : x)) }))} /> m
                    </label>
                  )}
                  <button className="ghost" title="Delete" onClick={(e) => (e.stopPropagation(), edit(setFence, (f) => ({ ...f, shapes: f.shapes.filter((x) => x.id !== s.id) })))}>×</button>
                </div>
              ))}
              {fence.ret && (
                <div className="geo-item">
                  <b style={{ color: "var(--accent)" }}>Return point</b>
                  <button className="ghost" title="Delete" onClick={() => edit(setFence, (f) => ({ ...f, ret: null }))}>×</button>
                </div>
              )}
              {sel && <div className="dim small">Selected: {KIND_LABEL[sel.kind]}</div>}
            </>
          ) : (
            <>
              <p className="dim small">Click the map to add a rally point. When RTL is triggered the vehicle flies to the nearest rally point instead of home.</p>
              {rally.length === 0 && <div className="dim">No rally points.</div>}
              {rally.map((r, i) => (
                <div key={r.id} className={`geo-item ${r.id === selected ? "sel" : ""}`} onClick={() => setSelected(r.id)}>
                  <b style={{ color: "#a78bfa" }}>Rally {i + 1}</b>
                  <label className="inline small">
                    height
                    <input type="number" value={r.alt} style={{ width: 64 }} onChange={(e) => edit(setRally, (x) => x.map((p) => (p.id === r.id ? { ...p, alt: Number(e.target.value) } : p)))} /> m
                  </label>
                  <button className="ghost" title="Delete" onClick={(e) => (e.stopPropagation(), edit(setRally, (x) => x.filter((p) => p.id !== r.id)))}>×</button>
                </div>
              ))}
            </>
          )}
        </aside>
      </div>
    </div>
  );
}
