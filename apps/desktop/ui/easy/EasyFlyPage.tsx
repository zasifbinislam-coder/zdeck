import { useEffect, useMemo, useState } from "react";
import { api, on, type CalFix, type FlightAction, type GeoPoint, type MissionSnapshot, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { Hud } from "../flight/Hud";
import { SlideToConfirm } from "../flight/SlideToConfirm";
import { useTelemetry } from "../flight/telemetryStore";
import { CMD, makeItem } from "../plan/commands";
import { MapView } from "../plan/MapView";
import { withId } from "../plan/PlanPage";
import { ReadyBanner } from "./ReadyBanner";
import { EnergyCard, ringFor } from "../health/EnergyCard";
import { BatteryPicker } from "../garage/BatteryPicker";
import { useActiveMission } from "./activeMission";
import { useTraffic } from "../flight/traffic";
import { IconBattery, IconCamera, IconFollow, IconHeart, IconHome, IconMap, IconPause, IconPlay, IconSatellite, IconSignal, IconTarget } from "../components/Icons";
import { useFollowMe } from "./followMe";
import { FlyVideo, loadVideoSource, VIDEO_KEY } from "../video/FlyVideo";
import { REMOTE_PRESETS } from "../remotes";
import { InstrumentDeck } from "./dash/InstrumentDeck";

const ALTS = [5, 10, 20, 30, 50];
const noop = () => {};

function distanceM(a: { lat: number; lon: number }, b: { lat: number; lon: number }) {
  const R = 6371e3;
  const rad = Math.PI / 180;
  const dLat = (b.lat - a.lat) * rad;
  const dLon = (b.lon - a.lon) * rad;
  const h = Math.sin(dLat / 2) ** 2 + Math.cos(a.lat * rad) * Math.cos(b.lat * rad) * Math.sin(dLon / 2) ** 2;
  return 2 * R * Math.asin(Math.sqrt(h));
}

/**
 * DJI-style flight screen: big map, small attitude view, a readiness strip, and a handful of
 * large one-tap actions. Everything risky is behind a slider or a confirm.
 */
export function EasyFlyPage({ status, onFix, onHealth }: { status: VehicleStatus; onFix: (f: CalFix) => void; onHealth: () => void }) {
  const toast = useToast();
  const t = useTelemetry(150);
  const [alt, setAlt] = useState(() => Number(localStorage.getItem("gcs.easy.alt")) || 10);
  const [home, setHome] = useState<GeoPoint | null>(null);
  const [tapToFly, setTapToFly] = useState(false);
  const [target, setTarget] = useState<{ lat: number; lon: number } | null>(null);
  // Which picture is the big one: the map, or the camera (the other becomes a small window).
  const [view, setView] = useState<"map" | "video">(() => (localStorage.getItem("gcs.fly.view") === "video" ? "video" : "map"));
  const [cam, setCam] = useState(loadVideoSource);
  useEffect(() => localStorage.setItem("gcs.fly.view", view), [view]);
  const toggleView = () => {
    if (view === "video") return setView("map");
    const src = loadVideoSource();
    setCam(src);
    if (!src.url.trim()) return setPicking(true); // no address yet: ask which remote/camera
    setView("video");
  };
  const [picking, setPicking] = useState(false);
  const [custom, setCustom] = useState("");
  const pickCamera = (url: string, tcp: boolean) => {
    const u = url.trim();
    if (!u) return;
    try {
      localStorage.setItem(VIDEO_KEY, JSON.stringify({ url: u, tcp }));
    } catch {
      /* private mode: works for this session only */
    }
    setCam({ url: u, tcp });
    setPicking(false);
    setView("video");
  };

  const [current, setCurrent] = useState<number | null>(null);
  useEffect(
    () =>
      on<MissionSnapshot>("mission-state", (m) => {
        setHome(m.home);
        setCurrent(m.current);
      }),
    [],
  );
  const mission = useActiveMission();
  const auto = /auto|mission/i.test(t?.mode ?? "");
  useEffect(() => localStorage.setItem("gcs.easy.alt", String(alt)), [alt]);

  const live = !!t?.alive && status.vehicle_alive;
  const armed = !!t?.armed;
  const flying = armed && (t?.alt_rel ?? 0) > 0.5;
  const copter = status.vehicle?.class === "Copter";
  const ready = t?.readiness.level === "ready" || t?.readiness.level === "caution";
  const vehicle = t && (t.lat || t.lon) ? { lat: t.lat, lon: t.lon, alt_rel: t.alt_rel, alt_amsl: t.alt_amsl, heading: t.heading } : null;
  const traffic = useTraffic(!!status.vehicle_alive);
  const fromHome = vehicle && home && (home.lat || home.lon) ? distanceM(vehicle, home) : null;

  const [follow, setFollow] = useState(false);
  const [followDist, setFollowDist] = useState(() => Number(localStorage.getItem("gcs.easy.followDist")) || 10);
  useEffect(() => localStorage.setItem("gcs.easy.followDist", String(followDist)), [followDist]);
  useEffect(() => {
    if (!flying) setFollow(false); // landed / disarmed
  }, [flying]);
  const followAlt = Math.max(10, Math.round(t?.alt_rel ?? alt));
  const fm = useFollowMe({ active: follow, distance: followDist, alt: followAlt, vehicle, onError: (m) => toast("error", m) });
  // Any other flight command takes over from follow-me.
  const act = (a: FlightAction) => {
    setFollow(false);
    return api.vehicleAction(a).catch((e) => toast("error", String(e)));
  };
  const targetItems = useMemo(() => (target ? [withId(makeItem(CMD.WAYPOINT, target.lat, target.lon, t?.alt_rel ?? alt))] : []), [target]);
  const missionItems = useMemo(() => (mission ? mission.items.map((it, i) => ({ ...it, id: i + 1 })) : []), [mission]);
  const wpTotal = mission ? mission.items.filter((i) => i.lat || i.lon).length : 0;
  const wpDone = mission && current != null ? mission.items.slice(0, current + 1).filter((i) => i.lat || i.lon).length : 0;

  const batt = t?.battery.remaining ?? null;
  const battTone = batt == null ? "" : batt < 15 ? "bad" : batt < 30 ? "warn" : "";
  const sats = t?.gps.sats ?? null;
  const gpsTone = !live ? "" : (t?.gps.fix ?? 0) < 3 ? "bad" : sats != null && sats < 8 ? "warn" : "";
  const link = t?.rssi != null ? Math.max(0, Math.min(4, Math.ceil((t.rssi / 255) * 4))) : live ? 4 : 0;
  const fmtDist = (m: number | null) => (m == null ? "—" : m < 1000 ? `${Math.round(m)}` : (m / 1000).toFixed(2));
  const distUnit = fromHome != null && fromHome >= 1000 ? "km" : "m";

  return (
    <div className="fly" data-view={view}>
      {view === "video" && cam.url && (
        <div className="fly-video-layer">
          <FlyVideo source={cam} />
        </div>
      )}
      <div className={`fly-map ${view === "video" ? "pip" : ""}`}>
        <MapView
          items={target ? targetItems : missionItems}
          selectedId={null}
          home={home}
          vehicle={vehicle}
          currentIndex={mission && auto ? current : null}
          mode={tapToFly ? "add" : "select"}
          polygon={[]}
          surveyLines={[]}
          layer={(localStorage.getItem("gcs.map.layer") as "satellite") ?? "satellite"}
          mapboxToken={localStorage.getItem("gcs.map.mapboxToken") ?? ""}
          onMapClick={(lon, lat) => tapToFly && setTarget({ lat, lon })}
          onMoveItem={noop}
          onSelect={noop}
          onMoveVertex={noop}
          ring={armed ? ringFor(t) : null}
          traffic={traffic}
          locate
        />
        {view === "video" && (
          <button className="pip-swap" onClick={() => setView("map")} aria-label="Show the map full screen">
            <IconMap size={16} />
          </button>
        )}
      </div>

      {/* ---- top: readiness + status chips ---- */}
      <div className="fly-top">
        <ReadyBanner r={t?.readiness} onFix={onFix} />
        <div className="fly-chips glass">
          <span className="chip" title="Flight mode">
            <b>{t?.mode || "—"}</b>
          </span>
          <span className={`chip ${gpsTone}`} title="GPS satellites">
            <IconSatellite size={16} />
            <b>{sats ?? "—"}</b>
          </span>
          <span className="chip" title="Radio link">
            <IconSignal size={16} level={link} />
          </span>
          <span className={`chip ${battTone}`} title="Battery">
            <IconBattery size={18} pct={batt} />
            <b>{batt != null ? `${batt}%` : t?.battery.voltage ? `${t.battery.voltage.toFixed(1)}V` : "—"}</b>
          </span>
          <button className={`chip chip-btn ${view === "video" ? "on" : ""}`} onClick={toggleView} title={view === "video" ? "Show the map" : "Show the camera"} aria-pressed={view === "video"}>
            <IconCamera size={17} />
          </button>
          {t?.health.score != null && (
            <button className="chip chip-btn" onClick={onHealth} title="Open the health check">
              <IconHeart size={16} />
              <b>{t.health.score}</b>
            </button>
          )}
        </div>
      </div>

      <InstrumentDeck t={t} status={status} />

      {picking && (
        <div className="modal-bg" onClick={() => setPicking(false)}>
          <div className="modal confirm" role="dialog" aria-modal onClick={(e) => e.stopPropagation()}>
            <h3>Which camera?</h3>
            <p className="dim small">Pick your remote. You can change the address later on the Video page.</p>
            <div className="cam-pick">
              {REMOTE_PRESETS.map((r) => (
                <button key={r.id} onClick={() => pickCamera(r.video, !!r.tcp)} title={r.link}>
                  {r.label}
                </button>
              ))}
              <input
                className="mono"
                placeholder="or type rtsp://… / http://…"
                value={custom}
                onChange={(e) => setCustom(e.target.value)}
                onKeyDown={(e) => e.key === "Enter" && pickCamera(custom, false)}
                autoCapitalize="off"
                autoCorrect="off"
                spellCheck={false}
              />
            </div>
            <footer>
              <button onClick={() => setPicking(false)}>Cancel</button>
              <button className="primary" disabled={!custom.trim()} onClick={() => pickCamera(custom, false)}>
                Use this address
              </button>
            </footer>
          </div>
        </div>
      )}

      {/* ---- left: attitude view ---- */}
      <div className="fly-hud">
        <Hud useAirspeed={status.vehicle?.class === "Plane"} showFps={false} compact />
      </div>

      {/* ---- bottom: big readouts ---- */}
      <div className="fly-telem glass">
        <Readout k="D" v={fmtDist(fromHome)} u={distUnit} />
        <Readout k="H" v={t ? t.alt_rel.toFixed(1) : "—"} u="m" />
        <Readout k="H.S" v={t ? t.groundspeed.toFixed(1) : "—"} u="m/s" />
        <Readout k="V.S" v={t ? t.climb.toFixed(1) : "—"} u="m/s" />
      </div>

      {/* ---- right: flight actions ---- */}
      {flying && (
        <div className="fly-actions">
          <RoundBtn label="Return" big accent disabled={!live} onClick={() => act({ kind: "return_home" })}>
            <IconHome size={30} />
          </RoundBtn>
          <RoundBtn label="Hover" disabled={!live} onClick={() => act({ kind: "pause" })}>
            <IconPause size={22} />
          </RoundBtn>
          <RoundBtn label="Resume" disabled={!live} onClick={() => act({ kind: "resume" })}>
            <IconPlay size={22} />
          </RoundBtn>
          <RoundBtn label={follow ? "Stop follow" : "Follow me"} disabled={!live} active={follow} onClick={() => setFollow((f) => !f)}>
            <IconFollow size={22} />
          </RoundBtn>
          <RoundBtn label="Fly to" disabled={!live || tapToFly} active={tapToFly} onClick={() => setTapToFly(true)}>
            <IconTarget size={22} />
          </RoundBtn>
        </div>
      )}

      {/* ---- bottom centre: takeoff / land sliders ---- */}
      <div className="fly-bottom">
        {!flying ? (
          <div className="fly-preflight glass">
            <div className="fly-pre-row">
              <BatteryPicker />
              <div className="fly-alt">
                <span className="easy-label">Takeoff height</span>
                <div className="seg">
                  {ALTS.map((a) => (
                    <button key={a} className={a === alt ? "sel" : ""} onClick={() => setAlt(a)}>
                      {a} m
                    </button>
                  ))}
                </div>
              </div>
            </div>
            <div className="fly-slide">
              <SlideToConfirm
                label={copter ? "Slide to take off" : "Takeoff: multirotor only"}
                tone="ok"
                disabled={!live || !copter || !ready}
                onConfirm={() => act({ kind: "takeoff", alt })}
              />
            </div>
            {live && !ready && copter && <p className="dim small fly-note">Open the status chip above and fix the items first.</p>}
            {armed && (
              <div className="fly-slide">
                <SlideToConfirm label="Slide to stop motors" tone="danger" disabled={!live} onConfirm={() => api.vehicleArm(false).catch((e) => toast("error", String(e)))} />
              </div>
            )}
          </div>
        ) : (
          <div className="fly-slide fly-slide-land glass">
            <SlideToConfirm label="Slide to land" tone="danger" disabled={!live} onConfirm={() => act({ kind: "land" })} />
          </div>
        )}
      </div>

      {/* ---- mission progress / energy (top right, only while armed) ---- */}
      {armed && (
        <div className="fly-side glass">
          {mission && (
            <div className="mission-progress">
              <div className="easy-label">
                {mission.name} mission {auto ? "" : "· paused / not in Auto"}
              </div>
              <div className="mp-bar">
                <div style={{ width: `${wpTotal ? (100 * wpDone) / wpTotal : 0}%` }} />
              </div>
              <span className="dim small">
                point {wpDone} of {wpTotal}
              </span>
            </div>
          )}
          <EnergyCard t={t} compact />
        </div>
      )}

      {follow && (
        <div className="fly-follow glass">
          <span>
            {fm.state === "following"
              ? `Following you at ${followDist} m, ${followAlt} m high`
              : fm.state === "no_fix"
                ? "No GPS location from this remote. Go outside with a clear sky, and check Location is on in Android settings."
              : fm.state === "lost"
                ? "Lost your location: vehicle is hovering"
                : `Waiting for a good location fix${fm.accuracy != null ? ` (±${Math.round(fm.accuracy)} m)` : ""}…`}
          </span>
          <div className="seg">
            {[5, 10, 20, 30].map((d) => (
              <button key={d} className={d === followDist ? "sel" : ""} onClick={() => setFollowDist(d)}>
                {d} m
              </button>
            ))}
          </div>
          <button onClick={() => setFollow(false)}>Stop</button>
        </div>
      )}

      {tapToFly && (
        <div className="fly-goto glass">
          {target ? (
            <>
              <span>
                Fly here{vehicle ? ` · ${Math.round(distanceM(vehicle, target))} m away` : ""} at {Math.round(t?.alt_rel ?? alt)} m?
              </span>
              <button
                className="primary"
                onClick={() => {
                  act({ kind: "go_to", lat: target.lat, lon: target.lon, alt: null });
                  setTapToFly(false);
                  setTarget(null);
                }}
              >
                Go
              </button>
              <button onClick={() => setTarget(null)}>Pick again</button>
            </>
          ) : (
            <span>Tap the map where the drone should fly.</span>
          )}
          <button
            className="ghost"
            onClick={() => {
              setTapToFly(false);
              setTarget(null);
            }}
          >
            Cancel
          </button>
        </div>
      )}
    </div>
  );
}

function Readout({ k, v, u }: { k: string; v: string; u: string }) {
  return (
    <div className="readout">
      <span className="ro-k">{k}</span>
      <b className="ro-v">{v}</b>
      <span className="ro-u">{u}</span>
    </div>
  );
}

function RoundBtn({ children, label, big, accent, active, disabled, onClick }: { children: React.ReactNode; label: string; big?: boolean; accent?: boolean; active?: boolean; disabled?: boolean; onClick: () => void }) {
  return (
    <button className={`round ${big ? "round-big" : ""} ${accent ? "round-accent" : ""} ${active ? "on" : ""}`} disabled={disabled} onClick={onClick} aria-label={label}>
      {children}
      <span className="round-label">{label}</span>
    </button>
  );
}
