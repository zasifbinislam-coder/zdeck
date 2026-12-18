import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { Map as MLMap } from "maplibre-gl";
import { ask, open, save } from "@tauri-apps/plugin-dialog";
import { api, on, type MissionEstimate, type MissionItem, type MissionSnapshot, type SurveyResult, type VehicleStatus } from "../api";
import { fmtDist, fmtDur } from "../health/EnergyCard";
import { TerrainChip, TerrainProfile, useTerrain } from "../terrain/TerrainProfile";
import { useToast } from "../components/Toasts";
import { CMD, cmdInfo, FRAME, FRAMES, groupedCommands, haversine, makeItem, onMap, roiCommand } from "./commands";
import { ItemEditor } from "./ItemEditor";
import { ItemList } from "./ItemList";
import { MapView, type BaseLayer, type MapMode } from "./MapView";
import { OfflinePanel } from "./OfflinePanel";
import { PlanToolsPanel } from "./PlanToolsPanel";
import { SurveyPanel } from "./SurveyPanel";
import { dialogFilters } from "../platform";

export type EditItem = MissionItem & { id: number };

let nextId = 1;
export const withId = (it: MissionItem): EditItem => ({ ...it, id: nextId++ });
const strip = ({ id: _id, ...it }: EditItem): MissionItem => it;

const load = (k: string, d: string) => {
  try {
    return localStorage.getItem(k) ?? d;
  } catch {
    return d;
  }
};
const store = (k: string, v: string) => {
  try {
    localStorage.setItem(k, v);
  } catch {
    /* private mode */
  }
};

export function PlanPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const ap = status.vehicle?.autopilot;
  const [items, setItems] = useState<EditItem[]>([]);
  const [selectedId, setSelectedId] = useState<number | null>(null);
  const [mode, setMode] = useState<MapMode>("select");
  const [addCmd, setAddCmd] = useState<number>(CMD.WAYPOINT);
  const [defaultAlt, setDefaultAlt] = useState(50);
  const [defaultFrame, setDefaultFrame] = useState<number>(FRAME.RELATIVE);
  const [layer, setLayer] = useState<BaseLayer>(load("gcs.map.layer", "satellite") as BaseLayer);
  const [token, setToken] = useState(load("gcs.map.mapboxToken", ""));
  const [polygon, setPolygon] = useState<[number, number][]>([]);
  const [survey, setSurvey] = useState<SurveyResult | null>(null);
  const [snap, setSnap] = useState<MissionSnapshot | null>(null);
  const [offline, setOffline] = useState(false);
  const [tools, setTools] = useState(false);
  const mapRef = useRef<MLMap | null>(null);
  const seen = useRef<{ result: number; download: number } | null>(null);

  useEffect(() => store("gcs.map.layer", layer), [layer]);
  useEffect(() => store("gcs.map.mapboxToken", token), [token]);

  // Mission service state: transfer progress/results, downloaded plans, vehicle position.
  useEffect(() => {
    const handle = (s: MissionSnapshot) => {
      setSnap(s);
      if (!seen.current) {
        seen.current = { result: s.result_seq, download: s.download_seq };
        return;
      }
      if (s.result_seq > seen.current.result && s.last) {
        toast(s.last.ok ? "ok" : "error", `${s.last.kind}: ${s.last.message}`);
      }
      if (s.download_seq > seen.current.download) {
        api.missionDownloaded().then((p) => {
          if (!p) return;
          setItems(p.items.map(withId));
          setSelectedId(null);
        });
      }
      seen.current = { result: s.result_seq, download: s.download_seq };
    };
    api.missionState().then(handle, () => {});
    const off = on<MissionSnapshot>("mission-state", handle);
    if (status.connected) api.missionStream(true).catch(() => {});
    return () => {
      off();
      api.missionStream(false).catch(() => {});
    };
  }, [toast, status.connected]);

  const home = snap?.home ?? null;
  const busy = snap?.busy ?? null;
  const selectedIdx = items.findIndex((i) => i.id === selectedId);
  const selected = selectedIdx >= 0 ? items[selectedIdx] : null;

  const insertAt = useCallback(
    (its: MissionItem[], after: number | null = selectedIdx >= 0 ? selectedIdx : null) => {
      const added = its.map(withId);
      setItems((cur) => {
        const at = after === null ? cur.length : after + 1;
        return [...cur.slice(0, at), ...added, ...cur.slice(at)];
      });
      if (added.length) setSelectedId(added[added.length - 1].id);
    },
    [selectedIdx],
  );

  const updateItem = useCallback((id: number, patch: Partial<MissionItem>) => {
    setItems((cur) => cur.map((it) => (it.id === id ? { ...it, ...patch } : it)));
  }, []);

  const onMapClick = (lon: number, lat: number) => {
    if (mode === "add") insertAt([makeItem(addCmd, lat, lon, defaultAlt, defaultFrame)]);
    else if (mode === "polygon") setPolygon((p) => [...p, [lon, lat]]);
    else setSelectedId(null);
  };

  const plan = () => ({ home, items: items.map(strip) });

  const [showTerrain, setShowTerrain] = useState(false);
  const terrain = useTerrain({ home, items }, () => api.terrainCheck(plan()), [items, home]);

  // Battery estimate, recomputed shortly after edits stop.
  const [est, setEst] = useState<MissionEstimate | null>(null);
  useEffect(() => {
    const h = setTimeout(() => {
      api.missionEstimate(plan()).then(setEst, () => setEst(null));
    }, 300);
    return () => clearTimeout(h);
  }, [items, home]);

  const run = (p: Promise<unknown>) => p.catch((e) => toast("error", String(e)));

  const upload = async () => {
    if (!items.length) return toast("warn", "Mission is empty");
    if (
      est?.verdict === "too_long" &&
      !(await ask(
        `This mission needs about ${Math.round(est.battery_use_pct)}% of the battery and would land with ${Math.round(est.end_pct)}%. Write it anyway?`,
        { title: "Mission may be too long", kind: "warning" },
      ))
    )
      return;
    run(api.missionUpload(plan()));
  };
  const download = async () => {
    if (items.length && !(await ask("Replace the mission in the editor with the one on the vehicle?", { title: "Download mission", kind: "warning" }))) return;
    run(api.missionDownload());
  };
  const clearVehicle = async () => {
    if (await ask("Delete the mission stored on the vehicle?", { title: "Clear vehicle mission", kind: "warning" })) run(api.missionClear());
  };
  const loadFile = async () => {
    const p = await open({ multiple: false, filters: dialogFilters([{ name: "Mission files (.waypoints, QGroundControl .plan)", extensions: ["waypoints", "txt", "plan"] }]) });
    if (typeof p !== "string") return;
    try {
      const pl = await api.planLoad(p);
      setItems(pl.items.map(withId));
      setSelectedId(null);
      toast("ok", `Loaded ${pl.items.length} items`);
    } catch (e) {
      toast("error", String(e));
    }
  };
  const saveFile = async () => {
    const p = await save({ defaultPath: "mission.waypoints", filters: dialogFilters([{ name: "Waypoints (Mission Planner)", extensions: ["waypoints"] }, { name: "QGroundControl plan", extensions: ["plan"] }]) });
    if (p) run(api.planSave(p, plan()).then(() => toast("ok", `Saved ${items.length} items`)));
  };

  const fit = () => {
    const pts = items.filter(onMap).map((i) => [i.lon, i.lat] as [number, number]);
    if (home && (home.lat || home.lon)) pts.push([home.lon, home.lat]);
    polygon.forEach((p) => pts.push(p));
    if (!pts.length && snap?.vehicle) pts.push([snap.vehicle.lon, snap.vehicle.lat]);
    if (!pts.length || !mapRef.current) return;
    const lons = pts.map((p) => p[0]);
    const lats = pts.map((p) => p[1]);
    mapRef.current.fitBounds(
      [
        [Math.min(...lons), Math.min(...lats)],
        [Math.max(...lons), Math.max(...lats)],
      ],
      { padding: 80, maxZoom: 18, duration: 400 },
    );
  };

  const stats = useMemo(() => {
    let d = 0;
    let prev = home && (home.lat || home.lon) ? home : null;
    for (const it of items) {
      if (!onMap(it) || it.command === CMD.ROI || it.command === CMD.ROI_LOCATION) continue;
      if (prev) d += haversine(prev, it);
      prev = it;
    }
    return { distance: d, waypoints: items.filter(onMap).length };
  }, [items, home]);

  const toggleMode = (m: MapMode) => setMode((cur) => (cur === m ? "select" : m));

  // keyboard: Delete removes the selected item, Esc leaves add/draw mode
  useEffect(() => {
    const k = (e: KeyboardEvent) => {
      if ((e.target as HTMLElement)?.tagName?.match(/INPUT|SELECT|TEXTAREA/)) return;
      if (e.key === "Escape") setMode("select");
      if ((e.key === "Delete" || e.key === "Backspace") && selectedId !== null) {
        setItems((cur) => cur.filter((i) => i.id !== selectedId));
        setSelectedId(null);
      }
    };
    window.addEventListener("keydown", k);
    return () => window.removeEventListener("keydown", k);
  }, [selectedId]);

  return (
    <div className="plan">
      <div className="toolbar plan-toolbar">
        <div className="seg">
          <button className={mode === "add" ? "sel" : ""} onClick={() => toggleMode("add")} title="Click the map to add items (Esc to stop)">
            + Add
          </button>
          <select value={addCmd} onChange={(e) => setAddCmd(Number(e.target.value))} disabled={mode !== "add"}>
            <option value={CMD.WAYPOINT}>Waypoint</option>
            <option value={82}>Spline waypoint</option>
            <option value={CMD.LOITER_TIME}>Loiter (time)</option>
            <option value={18}>Loiter (turns)</option>
            <option value={17}>Loiter (unlimited)</option>
            <option value={CMD.LAND}>Land</option>
            <option value={roiCommand(ap)}>ROI</option>
          </select>
        </div>
        <label className="inline">
          Alt
          <input type="number" value={defaultAlt} onChange={(e) => setDefaultAlt(Number(e.target.value))} style={{ width: 64 }} />
        </label>
        <select value={defaultFrame} onChange={(e) => setDefaultFrame(Number(e.target.value))} title="Altitude reference for new items">
          {FRAMES.map((f) => (
            <option key={f.value} value={f.value}>
              {f.label}
            </option>
          ))}
        </select>
        <button onClick={() => insertAt([makeItem(CMD.TAKEOFF, 0, 0, defaultAlt, defaultFrame)], -1)} title="Insert takeoff as the first item">
          + Takeoff
        </button>
        <button onClick={() => insertAt([makeItem(CMD.RTL)], items.length - 1)}>+ RTL</button>
        <select
          value=""
          title="Insert any other mission command (jump, servo, relay, yaw, delay…) at the end"
          onChange={(e) => {
            const c = Number(e.target.value);
            if (c) insertAt([makeItem(c, 0, 0, defaultAlt, defaultFrame)], items.length - 1);
          }}
        >
          <option value="">+ Command…</option>
          {groupedCommands(ap).map(([g, cs]) => (
            <optgroup key={g} label={g}>
              {cs.filter((c) => !cmdInfo(c).position).map((c) => (
                <option key={c} value={c}>
                  {cmdInfo(c).name}
                </option>
              ))}
            </optgroup>
          ))}
        </select>
        <button className={mode === "polygon" ? "sel" : ""} onClick={() => toggleMode("polygon")}>
          Survey
        </button>
        <button className={tools ? "sel" : ""} onClick={() => setTools((t) => !t)} title="Import KML/Shapefile, shift altitudes, reverse, circle survey">
          Tools
        </button>
        <div className="spacer" />
        {est && (
          <span
            className={`est est-${est.verdict}`}
            title={`${est.measured_burn ? "Based on battery use measured this session" : "Based on the 'full battery lasts' setting (Health page)"}; includes the trip back home.`}
          >
            ≈ {fmtDur(est.time_s)} · {fmtDist(est.distance_m)} · uses {Math.round(est.battery_use_pct)}% · lands with {Math.round(est.end_pct)}%
          </span>
        )}
        {terrain && <TerrainChip r={terrain} onClick={() => setShowTerrain((v) => !v)} />}
        <button onClick={loadFile}>Open…</button>
        <button onClick={saveFile} disabled={!items.length}>
          Save…
        </button>
        <span className="sep" />
        <button onClick={download} disabled={!status.vehicle_alive || !!busy}>
          Read from vehicle
        </button>
        <button onClick={clearVehicle} disabled={!status.vehicle_alive || !!busy}>
          Clear vehicle
        </button>
        <button className="commit" onClick={upload} disabled={!status.vehicle_alive || !!busy || !items.length}>
          Write to vehicle
        </button>
      </div>

      {busy && (
        <div className="progress">
          <div className="bar" style={{ width: snap && snap.total ? `${(100 * snap.done) / snap.total}%` : "15%" }} />
          <span>
            {busy}… {snap?.total ? `${snap.done} / ${snap.total}` : ""}
          </span>
        </div>
      )}

      <div className="plan-body">
        <div className="map-wrap">
          <MapView
            items={items}
            selectedId={selectedId}
            home={home}
            vehicle={snap?.vehicle ?? null}
            currentIndex={snap?.current ?? null}
            mode={mode}
            polygon={polygon}
            surveyLines={survey?.lines ?? []}
            layer={layer}
            mapboxToken={token}
            onMapClick={onMapClick}
            onMoveItem={(id, lon, lat) => updateItem(id, { lon, lat })}
            onSelect={(id) => setSelectedId(id)}
            onMoveVertex={(i, lon, lat) => setPolygon((p) => p.map((v, k) => (k === i ? [lon, lat] : v)))}
            onReady={(m) => (mapRef.current = m)}
          />
          <div className="map-overlay top-left">
            <select value={layer} onChange={(e) => setLayer(e.target.value as BaseLayer)}>
              <option value="osm">OpenStreetMap</option>
              <option value="satellite">Satellite (Esri)</option>
              <option value="hybrid">Hybrid</option>
              <option value="mapbox">Mapbox satellite</option>
            </select>
            {layer === "mapbox" && (
              <input placeholder="Mapbox token" value={token} onChange={(e) => setToken(e.target.value.trim())} className="mono" style={{ width: 180 }} />
            )}
            <button onClick={fit} title="Zoom to mission">
              ⤢
            </button>
            <button onClick={() => setOffline((o) => !o)} className={offline ? "sel" : ""}>
              Offline maps
            </button>
          </div>
          {mode !== "select" && (
            <div className="map-overlay top-center hint">
              {mode === "add" ? "Click the map to add items · Esc to finish" : "Click to add polygon corners · drag to adjust · Esc to finish"}
            </div>
          )}
          <div className="map-overlay bottom-right stats-chip">
            {stats.waypoints} pts · {(stats.distance / 1000).toFixed(2)} km
            {snap?.vehicle && ` · alt ${snap.vehicle.alt_rel.toFixed(1)} m`}
          </div>
          {offline && <OfflinePanel map={mapRef.current} layer={layer} token={token} onClose={() => setOffline(false)} />}
          {showTerrain && terrain && (
            <div className="terrain-panel">
              <header>
                <b>Terrain profile</b>
                <span className={`dim small`}>{terrain.message}</span>
                <button className="ghost" onClick={() => setShowTerrain(false)} aria-label="Close terrain profile">
                  ✕
                </button>
              </header>
              <TerrainProfile r={terrain} />
              {terrain.issues.length > 0 && (
                <div className="terrain-issues">
                  {terrain.issues.map((i) => (
                    <button key={i.item} className={i.clearance_m < 10 ? "bad" : "warn"} onClick={() => items[i.item] && setSelectedId(items[i.item].id)}>
                      Leg to item {i.item + 1}: {Math.round(i.clearance_m)} m
                    </button>
                  ))}
                </div>
              )}
            </div>
          )}
        </div>

        <aside className="plan-side">
          {mode === "polygon" ? (
            <SurveyPanel
              polygon={polygon}
              setPolygon={setPolygon}
              result={survey}
              setResult={setSurvey}
              frame={defaultFrame}
              onInsert={(its) => {
                insertAt(its, items.length - 1);
                setSurvey(null);
                setPolygon([]);
                setMode("select");
                toast("ok", `Added ${its.length} survey items`);
              }}
              onClose={() => setMode("select")}
            />
          ) : tools ? (
            <PlanToolsPanel
              items={items.map(strip)}
              frame={defaultFrame}
              defaultAlt={defaultAlt}
              mapCenter={() => {
                const c = mapRef.current?.getCenter();
                return c ? { lat: c.lat, lon: c.lng } : null;
              }}
              selectedPos={selected && onMap(selected) ? { lat: selected.lat, lon: selected.lon } : null}
              onItems={(its) => {
                // keep ids stable where the order did not change so the selection survives
                setItems(its.map(withId));
                setSelectedId(null);
              }}
              onInsert={(its) => insertAt(its, items.length ? items.length - 1 : null)}
              onPolygon={(ring) => {
                setPolygon(ring);
                setSurvey(null);
                setTools(false);
                setMode("polygon");
                setTimeout(fit, 50);
                toast("ok", `Survey area with ${ring.length} corners: set the camera and altitude, then add it`);
              }}
              onClose={() => setTools(false)}
            />
          ) : (
            <>
              <ItemList
                items={items}
                selectedId={selectedId}
                current={snap?.current ?? null}
                onSelect={setSelectedId}
                onDelete={(id) => setItems((cur) => cur.filter((i) => i.id !== id))}
                onMove={(id, dir) =>
                  setItems((cur) => {
                    const i = cur.findIndex((x) => x.id === id);
                    const j = i + dir;
                    if (i < 0 || j < 0 || j >= cur.length) return cur;
                    const n = cur.slice();
                    [n[i], n[j]] = [n[j], n[i]];
                    return n;
                  })
                }
                onClearAll={async () => {
                  if (items.length && (await ask("Remove all items from the editor?", { title: "New mission", kind: "warning" }))) {
                    setItems([]);
                    setSelectedId(null);
                  }
                }}
              />
              {selected && (
                <ItemEditor
                  key={selected.id}
                  item={selected}
                  index={selectedIdx}
                  prev={selectedIdx > 0 ? items[selectedIdx - 1] : null}
                  autopilot={ap}
                  canSetCurrent={status.vehicle_alive && !busy}
                  onChange={(patch) => updateItem(selected.id, patch)}
                  onSpeed={(speed) =>
                    setItems((cur) => {
                      const i = cur.findIndex((x) => x.id === selected.id);
                      const prev = cur[i - 1];
                      const hasSpeed = prev && prev.command === CMD.CHANGE_SPEED;
                      if (speed === null) return hasSpeed ? cur.filter((_, k) => k !== i - 1) : cur;
                      if (hasSpeed) return cur.map((x, k) => (k === i - 1 ? { ...x, params: [x.params[0], speed, x.params[2], x.params[3]] } : x));
                      const sp = withId({ ...makeItem(CMD.CHANGE_SPEED), params: [1, speed, -1, 0] });
                      return [...cur.slice(0, i), sp, ...cur.slice(i)];
                    })
                  }
                  onSetCurrent={() => run(api.missionSetCurrent(selectedIdx))}
                  onDelete={() => {
                    setItems((cur) => cur.filter((i) => i.id !== selected.id));
                    setSelectedId(null);
                  }}
                />
              )}
            </>
          )}
        </aside>
      </div>
    </div>
  );
}
