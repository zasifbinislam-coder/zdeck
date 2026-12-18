import { useEffect, useMemo, useState } from "react";
import { api, on, type MissionEstimate, type MissionItem, type MissionSnapshot, type GeoPoint, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { SlideToConfirm } from "../flight/SlideToConfirm";
import { useTelemetry } from "../flight/telemetryStore";
import { fmtDist, fmtDur } from "../health/EnergyCard";
import { haversine } from "../plan/commands";
import { MapView } from "../plan/MapView";
import { CAMERAS } from "../plan/SurveyPanel";
import { activeMission, uploadAndWait } from "./activeMission";
import { TerrainChip, TerrainProfile, useTerrain } from "../terrain/TerrainProfile";
import { areaMission, orbitMission, routeMission, type EndAction, type MissionOpts } from "./missionTemplates";

type Kind = "route" | "orbit" | "area";
type LL = { lat: number; lon: number };

const KINDS: { id: Kind; label: string; how: string }[] = [
  { id: "route", label: "Route", how: "Tap the map to add points. The drone flies through them in order. Drag a point to move it." },
  { id: "orbit", label: "Orbit", how: "Tap the point of interest. The drone circles it, nose pointed at it." },
  { id: "area", label: "Area", how: "Tap the corners of the area. The drone flies back-and-forth lines over it (for photos or mapping)." },
];
const ALTS = [10, 20, 30, 50, 80, 120];
const SPEEDS: { v: number; label: string }[] = [
  { v: 3, label: "Slow" },
  { v: 6, label: "Normal" },
  { v: 10, label: "Fast" },
];
const ENDS: { v: EndAction; label: string }[] = [
  { v: "home", label: "Return home" },
  { v: "land", label: "Land at the end" },
  { v: "hover", label: "Hover at the end" },
];
/** Beyond this many metres from home the drone is hard to keep in sight. */
const FAR_M = 500;
const noop = () => {};

function load<T>(k: string, d: T): T {
  try {
    const v = localStorage.getItem(k);
    return v ? (JSON.parse(v) as T) : d;
  } catch {
    return d;
  }
}

/**
 * DJI-style mission builder: pick a template, tap the map, choose height/speed/what happens
 * at the end, see time and battery, slide to start. Advanced editing stays in the Plan page.
 */
export function EasyMissionPage({ status, onStarted }: { status: VehicleStatus; onStarted: () => void }) {
  const toast = useToast();
  const t = useTelemetry(500);
  const ap = status.vehicle?.autopilot;
  const [kind, setKind] = useState<Kind>("route");
  const [opts, setOpts] = useState<MissionOpts>(() => load("gcs.easy.mission", { alt: 30, speed: 6, end: "home" as EndAction }));
  const [route, setRoute] = useState<LL[]>([]);
  const [center, setCenter] = useState<LL | null>(null);
  const [radius, setRadius] = useState(30);
  const [laps, setLaps] = useState(1);
  const [poly, setPoly] = useState<[number, number][]>([]);
  const [photos, setPhotos] = useState(true);
  const [camIdx, setCamIdx] = useState(() => load("gcs.easy.camera", 1));
  const [survey, setSurvey] = useState<{ items: MissionItem[]; lines: [[number, number], [number, number]][]; photos: number } | null>(null);
  const [est, setEst] = useState<MissionEstimate | null>(null);
  const [home, setHome] = useState<GeoPoint | null>(null);
  const [busy, setBusy] = useState<string | null>(null);

  useEffect(() => localStorage.setItem("gcs.easy.mission", JSON.stringify(opts)), [opts]);
  useEffect(() => localStorage.setItem("gcs.easy.camera", JSON.stringify(camIdx)), [camIdx]);
  useEffect(() => on<MissionSnapshot>("mission-state", (m) => m.home && setHome(m.home)), []);

  // Area: lines come from the survey generator (Rust).
  useEffect(() => {
    if (kind !== "area" || poly.length < 3) return setSurvey(null);
    const h = setTimeout(() => {
      api
        .surveyGenerate({
          polygon: poly,
          altitude_m: opts.alt,
          frame: 3,
          camera: CAMERAS[camIdx]?.spec ?? CAMERAS[0].spec,
          front_overlap_pct: 75,
          side_overlap_pct: 65,
          bearing_deg: null,
          turnaround_m: 10,
          trigger: photos,
        })
        .then((r) => setSurvey({ items: r.items, lines: r.lines, photos: r.stats.photos }), () => setSurvey(null));
    }, 200);
    return () => clearTimeout(h);
  }, [kind, poly, opts.alt, photos, camIdx]);

  const items: MissionItem[] = useMemo(() => {
    if (kind === "route") return routeMission(route, opts);
    if (kind === "orbit") return center ? orbitMission(center, radius, laps, opts, ap) : [];
    return survey ? areaMission(survey.items, opts) : [];
  }, [kind, route, center, radius, laps, survey, opts, ap]);
  const preview = useMemo(() => items.map((it, i) => ({ ...it, id: i + 1 })), [items]);

  useEffect(() => {
    if (!items.length) return setEst(null);
    const h = setTimeout(() => api.missionEstimate({ home, items }).then(setEst, () => setEst(null)), 250);
    return () => clearTimeout(h);
  }, [items, home]);

  const terrain = useTerrain({ home, items }, () => api.terrainCheck({ home, items }), [items, home]);
  const [showProfile, setShowProfile] = useState(false);
  const origin: LL | null = home && (home.lat || home.lon) ? home : t && (t.lat || t.lon) ? { lat: t.lat, lon: t.lon } : null;
  const farthest = origin ? Math.max(0, ...items.filter((i) => i.lat || i.lon).map((i) => haversine(origin, i))) : 0;
  const live = !!t?.alive && status.vehicle_alive;
  const copter = status.vehicle?.class === "Copter";
  const ready = t?.readiness.level === "ready" || t?.readiness.level === "caution" || t?.readiness.level === "flying";
  const blocker = !live
    ? "Connect your drone to start."
    : !copter
      ? "Easy missions are for multirotors — use Advanced mode for planes."
      : !ready
        ? `Not ready: ${t?.readiness.headline}`
        : !items.length
          ? null
          : est?.verdict === "too_long"
            ? "Not enough battery for this mission — make it shorter or use a full battery."
            : terrain?.status === "collision" || terrain?.status === "bad"
              ? "Too close to the ground on the way (hills) — choose a greater height."
              : null;

  const clear = () => {
    setRoute([]);
    setCenter(null);
    setPoly([]);
  };
  const onMapClick = (lon: number, lat: number) => {
    if (kind === "route") setRoute((r) => [...r, { lat, lon }]);
    else if (kind === "orbit") setCenter({ lat, lon });
    else setPoly((p) => [...p, [lon, lat]]);
  };
  const onMoveItem = (id: number, lon: number, lat: number) => {
    // route items are [takeoff, speed, wp0…wpN, end] → wp k has id k + 3
    if (kind === "route") setRoute((r) => r.map((p, k) => (k === id - 3 ? { lat, lon } : p)));
  };

  const startMission = async () => {
    try {
      setBusy("Sending mission to the drone…");
      await uploadAndWait({ home: null, items });
      await api.missionSetCurrent(0);
      setBusy("Starting…");
      await api.vehicleAction({ kind: "start_mission", alt: opts.alt });
      activeMission.set({ name: KINDS.find((k) => k.id === kind)!.label, items });
      toast("ok", "Mission started");
      onStarted();
    } catch (e) {
      toast("error", e instanceof Error ? e.message : String(e));
    } finally {
      setBusy(null);
    }
  };

  const k = KINDS.find((x) => x.id === kind)!;
  const count = kind === "route" ? route.length : kind === "orbit" ? (center ? 1 : 0) : poly.length;

  return (
    <div className="easy-mission">
      <div className="easy-map">
        <MapView
          items={preview}
          selectedId={null}
          home={home}
          vehicle={t && (t.lat || t.lon) ? { lat: t.lat, lon: t.lon, alt_rel: t.alt_rel, alt_amsl: t.alt_amsl, heading: t.heading } : null}
          currentIndex={null}
          mode={kind === "area" ? "polygon" : "add"}
          polygon={kind === "area" ? poly : []}
          surveyLines={kind === "area" ? survey?.lines ?? [] : []}
          layer={(localStorage.getItem("gcs.map.layer") as "satellite") ?? "satellite"}
          mapboxToken={localStorage.getItem("gcs.map.mapboxToken") ?? ""}
          onMapClick={onMapClick}
          onMoveItem={onMoveItem}
          onSelect={noop}
          onMoveVertex={(i, lon, lat) => setPoly((p) => p.map((v, j) => (j === i ? [lon, lat] : v)))}
        />
        {showProfile && terrain && (
          <div className="terrain-panel">
            <header>
              <b>Side view</b>
              <span className="dim small">{terrain.message}</span>
              <button className="ghost" onClick={() => setShowProfile(false)} aria-label="Close">
                ✕
              </button>
            </header>
            <TerrainProfile r={terrain} />
          </div>
        )}
      </div>
      <aside className="easy-actions">
        <div className="seg">
          {KINDS.map((x) => (
            <button key={x.id} className={x.id === kind ? "sel" : ""} onClick={() => setKind(x.id)}>
              {x.label}
            </button>
          ))}
        </div>
        <p className="dim small">{k.how}</p>
        <div className="row">
          <button
            disabled={!count}
            onClick={() => (kind === "route" ? setRoute((r) => r.slice(0, -1)) : kind === "area" ? setPoly((p) => p.slice(0, -1)) : setCenter(null))}
          >
            Undo
          </button>
          <button className="ghost" disabled={!count} onClick={clear}>
            Clear
          </button>
        </div>

        {kind === "orbit" && (
          <>
            <label className="easy-range">
              <span className="easy-label">Radius {radius} m</span>
              <input type="range" min={10} max={150} step={5} value={radius} onChange={(e) => setRadius(Number(e.target.value))} />
            </label>
            <div className="easy-label">Laps</div>
            <div className="seg">
              {[1, 2, 3].map((n) => (
                <button key={n} className={n === laps ? "sel" : ""} onClick={() => setLaps(n)}>
                  {n}
                </button>
              ))}
            </div>
          </>
        )}
        {kind === "area" && (
          <>
            <label className="check">
              <input type="checkbox" checked={photos} onChange={(e) => setPhotos(e.target.checked)} /> Take photos (camera trigger)
            </label>
            {photos && (
              <select value={camIdx} onChange={(e) => setCamIdx(Number(e.target.value))} aria-label="Camera">
                {CAMERAS.map((c, i) => (
                  <option key={c.name} value={i}>
                    {c.name}
                  </option>
                ))}
              </select>
            )}
          </>
        )}

        <div className="easy-label">Height</div>
        <div className="seg wrap">
          {ALTS.map((a) => (
            <button key={a} className={a === opts.alt ? "sel" : ""} onClick={() => setOpts({ ...opts, alt: a })}>
              {a} m
            </button>
          ))}
        </div>
        <div className="easy-label">Speed</div>
        <div className="seg">
          {SPEEDS.map((s) => (
            <button key={s.v} className={s.v === opts.speed ? "sel" : ""} onClick={() => setOpts({ ...opts, speed: s.v })}>
              {s.label}
            </button>
          ))}
        </div>
        <div className="easy-label">At the end</div>
        <select value={opts.end} onChange={(e) => setOpts({ ...opts, end: e.target.value as EndAction })}>
          {ENDS.map((x) => (
            <option key={x.v} value={x.v}>
              {x.label}
            </option>
          ))}
        </select>

        {est && (
          <div className={`est-card est-${est.verdict}`}>
            <b>
              ≈ {fmtDur(est.time_s)} · {fmtDist(est.distance_m)}
            </b>
            <span>
              uses about {Math.round(est.battery_use_pct)}% battery, lands with {Math.round(est.end_pct)}%
            </span>
            {kind === "area" && survey && photos && <span>{survey.photos} photos</span>}
          </div>
        )}
        {terrain && (
          <div className="terrain-easy">
            <TerrainChip r={terrain} onClick={() => setShowProfile((v) => !v)} />
            <span className="dim small">{terrain.message}</span>
          </div>
        )}
        {farthest > FAR_M && <p className="warn-text small">Goes {fmtDist(farthest)} from home — make sure you can still see the drone.</p>}

        <div className="spacer-v" />
        {busy ? (
          <div className="qc">
            <span className="qc-spin" aria-hidden />
            <span>{busy}</span>
          </div>
        ) : (
          <>
            {blocker && <p className="dim small">{blocker}</p>}
            <SlideToConfirm label="Slide to start mission" tone="ok" disabled={!items.length || !!blocker} onConfirm={startMission} />
          </>
        )}
      </aside>
    </div>
  );
}
