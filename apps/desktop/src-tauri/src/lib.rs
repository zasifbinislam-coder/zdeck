//! Tauri shell. Owns no MAVLink logic: it wires gcs-core services to the webview.
//!
//! Threading:
//! * Commands are `#[tauri::command(async)]`, so they run on Tauri's async pool, never the main thread.
//! * `ui-emitter` polls core state every 16 ms and emits only diffs (vehicle status at most 60/s,
//!   param summary at most 10/s). The webview pulls full param rows only when `version` changes.
use gcs_core::core::mavlink::modes::{mode_name, mode_options};
use gcs_core::core::telemetry::energy::estimate_mission;
use gcs_core::core::session::{MavlinkBackend, OpenOptions, VehicleBackend, VehicleSession};
use gcs_core::core::sim::SimBackend;
use gcs_core::core::telemetry::{AlertConfig, EnergyConfig, FlightAction, FlightTelemetry, MissionEstimate, StreamProfile};
use gcs_core::core::mavlink::{
    Autopilot, LinkEvent, VehicleClass, VehicleInfo,
};
use gcs_core::core::transport::serial::PortInfo;
use gcs_core::core::transport::{discovery, TransportConfig};
use gcs_core::services::calibration::{
    flight_mode_config, CalCommand, CalibSnapshot, FlightModeConfig, RcMap,
};
use gcs_core::services::flasher::{
    Firmware, FirmwareSummary, FlashHandle, FlashJob, FlashState, PortLister, PortSource, SystemOpener, SystemPorts,
};
use gcs_core::services::mission::{generate_survey, plan_file, MissionSnapshot, Plan, SurveyParams, SurveyResult};
use gcs_core::services::garage::{self, now_unix, DueReminder, FlightRecord, Garage, Recorder, Reminder, SnapshotInfo};
use gcs_core::services::tiles::{count_tiles, parse_tile_path, PrefetchReport, TileCache, TileLayer};
use gcs_core::services::param::{
    diff, DiffEntry, DownloadProgress, ParamFile, ParamFileFormat, ParamMetaDb, ParamRow, ParamValue,
    StageReport,
};
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};
use tauri::{AppHandle, Emitter, Manager, State};

mod files;
#[cfg(mobile)]
mod mobile;

type CmdResult<T> = Result<T, String>;

#[cfg(desktop)]
type Awake = keepawake::KeepAwake;
#[cfg(mobile)]
type Awake = mobile::ScreenOn;

struct Session {
    /// All protocol-neutral service clients plus the link (field order inside handles drop order).
    v: VehicleSession,
    transport: TransportConfig,
    /// Keeps the computer (and screen) awake while connected: a sleeping laptop drops the link
    /// while the drone keeps flying. Released when the session ends. (Found during SITL testing.)
    _awake: Option<Awake>,
}

impl std::ops::Deref for Session {
    type Target = VehicleSession;
    fn deref(&self) -> &VehicleSession {
        &self.v
    }
}

#[derive(Default)]
pub struct AppState {
    session: Mutex<Option<Session>>,
    meta: Mutex<Arc<ParamMetaDb>>,
    /// Vehicle class the current `meta` was auto-downloaded for (None = empty or loaded by hand).
    meta_class: Mutex<Option<VehicleClass>>,
    /// Bumped per session so a stale metadata loader stops.
    session_gen: std::sync::atomic::AtomicU64,
    flash: Mutex<Option<FlashHandle>>,
    prefetch_cancel: Mutex<Option<Arc<AtomicBool>>>,
    autoconnect_cancel: Mutex<Option<Arc<AtomicBool>>>,
    alert_cfg: Mutex<Option<AlertConfig>>,
    /// User's energy settings; None = defaults with cruise speed taken from the vehicle's params.
    energy_cfg: Mutex<Option<EnergyConfig>>,
    /// Drone garage on disk. Lock order: never hold `garage` while taking `session`.
    garage: Mutex<Option<Garage>>,
    /// Garage id of the connected vehicle, once known.
    garage_current: Mutex<Option<String>>,
    /// Spectator (LAN live view) server, when switched on.
    spectator: Mutex<Option<gcs_core::services::spectator::SpectatorServer>>,
    /// Recent alerts for spectators: (unix ms, severity, text).
    recent_alerts: Mutex<std::collections::VecDeque<(u64, String, String)>>,
    /// The DataFlash log open in the log viewer.
    dflog: Mutex<Option<Arc<gcs_core::services::dflog::DfLog>>>,
}

#[derive(Debug, Clone, Serialize)]
struct SpectatorInfo {
    running: bool,
    port: u16,
    /// Links to open on another device (LAN address first).
    urls: Vec<String>,
    /// QR code of the first link, as SVG markup.
    qr_svg: String,
    viewers: usize,
}

fn spectator_info(srv: &gcs_core::services::spectator::SpectatorServer) -> SpectatorInfo {
    let path = format!(":{}/?k={}", srv.port(), srv.token());
    let mut urls = Vec::new();
    if let Some(ip) = gcs_core::services::spectator::lan_ip() {
        urls.push(format!("http://{ip}{path}"));
    }
    urls.push(format!("http://localhost{path}"));
    let qr_svg = qrcode::QrCode::new(urls[0].as_bytes())
        .map(|q| {
            q.render::<qrcode::render::svg::Color>()
                .min_dimensions(200, 200)
                .dark_color(qrcode::render::svg::Color("#000000"))
                .light_color(qrcode::render::svg::Color("#ffffff"))
                .build()
        })
        .unwrap_or_default();
    SpectatorInfo { running: true, port: srv.port(), urls, qr_svg, viewers: srv.clients() }
}

/// What spectators see: a compact, read-only subset of the live state.
fn spectator_frame(state: &AppState, t: Option<&FlightTelemetry>) -> String {
    let alerts: Vec<serde_json::Value> = state
        .recent_alerts
        .lock()
        .map(|q| q.iter().rev().take(8).map(|(at, sev, text)| serde_json::json!({ "at": at, "severity": sev, "text": text })).collect())
        .unwrap_or_default();
    let name = {
        let cur = state.garage_current.lock().ok().and_then(|g| g.clone());
        state.garage.lock().ok().and_then(|g| Some(g.as_ref()?.vehicle(cur.as_deref()?)?.name.clone()))
    };
    let Some(t) = t else {
        return serde_json::json!({ "alive": false, "name": name, "alerts": alerts }).to_string();
    };
    serde_json::json!({
        "name": name,
        "alive": t.alive,
        "armed": t.armed,
        "mode": t.mode,
        "roll": t.roll, "pitch": t.pitch, "heading": t.heading,
        "alt_rel": t.alt_rel, "gs": t.groundspeed, "climb": t.climb,
        "lat": t.lat, "lon": t.lon,
        "home": t.energy.home,
        "batt_pct": t.battery.remaining, "batt_v": t.battery.voltage,
        "gps_fix": t.gps.fix, "sats": t.gps.sats,
        "flight_s": t.flight_time_s,
        "dist_home": t.energy.dist_home_m,
        "energy_state": t.energy.state,
        "margin_pct": t.energy.margin_pct,
        "range_m": t.energy.return_range_m,
        "ready_level": t.readiness.level,
        "ready_headline": t.readiness.headline,
        "alerts": alerts,
    })
    .to_string()
}

#[derive(Debug, Clone, Serialize)]
struct GarageView {
    vehicles: Vec<garage::Vehicle>,
    batteries: Vec<garage::Battery>,
    due: Vec<DueReminder>,
    current: Option<String>,
}

fn with_garage<T>(state: &AppState, f: impl FnOnce(&mut Garage) -> std::io::Result<T>) -> CmdResult<T> {
    let mut g = state.garage.lock().map_err(|_| "state poisoned")?;
    f(g.as_mut().ok_or("garage not available")?).map_err(err)
}

/// Pack capacity for the energy model: the installed battery's (user-entered) capacity wins
/// over the BATT_CAPACITY parameter, which is one value for all packs.
fn capacity_for(state: &AppState, vehicle: Option<&str>, param_cap: Option<f32>) -> Option<f32> {
    let g = state.garage.lock().ok()?;
    let g = g.as_ref();
    let bat = vehicle.and_then(|v| g?.vehicle(v)?.battery_id.clone()).and_then(|b| g?.battery(&b)?.capacity_mah);
    bat.or(param_cap)
}

/// Per-session garage bookkeeping, owned by the ui-emitter thread.
#[derive(Default)]
struct GarageCtx {
    recorder: Recorder,
    vid: Option<String>,
    /// (sysid, autopilot) + when the vehicle appeared: we wait up to 5 s for its board UID.
    seen: Option<((u8, Autopilot), Instant)>,
    snapshot_pending: bool,
    flight_params: Option<String>,
    was_armed: bool,
    smart_serial: Option<String>,
}

fn garage_tick(app: &AppHandle, state: &AppState, s: &Session, t: &FlightTelemetry, ctx: &mut GarageCtx) {
    let link = s.link.state();
    let alive = link.vehicle_alive();
    let Some(v) = link.vehicle.filter(|_| alive) else { return };
    let key = (v.system_id, v.autopilot);
    if ctx.seen.as_ref().map(|s| s.0) != Some(key) {
        ctx.seen = Some((key, Instant::now()));
        ctx.vid = None;
    }
    // 1. Resolve which garage vehicle this is.
    if ctx.vid.is_none() {
        let waited = ctx.seen.as_ref().is_some_and(|s| s.1.elapsed() > Duration::from_secs(5));
        let uid = t.identity.as_ref().map(|i| i.uid).filter(|u| *u != 0);
        if uid.is_some() || waited {
            // A P2 has no board UID and would otherwise share a record with any other ArduPilot copter.
            let is_p2 = s.p2.as_ref().is_some_and(|p| p.snapshot().link_is_p2);
            let vid = if is_p2 && uid.is_none() { format!("jiyi-p2-sys{}", v.system_id) } else { garage::vehicle_key(uid, v.autopilot, v.class, v.system_id) };
            let fw = t.identity.as_ref().map(|i| i.firmware.clone());
            if with_garage(state, |g| g.touch_vehicle(&vid, v.autopilot, v.class, fw, now_unix()).map(|_| ())).is_ok() {
                *state.garage_current.lock().unwrap_or_else(|e| e.into_inner()) = Some(vid.clone());
                ctx.vid = Some(vid);
                let param_cap = energy_from_params(&s.params.store()).0;
                s.telemetry.set_battery_capacity(capacity_for(state, ctx.vid.as_deref(), param_cap));
                let _ = app.emit("garage-changed", ());
            }
        }
    }
    let Some(vid) = ctx.vid.clone() else { return };

    // 2. Parameter snapshot once the download finished (and again at each arm, see below).
    if ctx.snapshot_pending && s.params.store().progress().complete {
        ctx.snapshot_pending = false;
        let file = s.params.store().to_file();
        let _ = with_garage(state, |g| g.snapshot_params(&vid, &file, now_unix()));
        // The P2 never reports its firmware by message; its parameters are the only source.
        if let Some(fw) = gcs_core::services::p2::firmware_label(&s.params.store()) {
            let _ = with_garage(state, |g| g.touch_vehicle(&vid, v.autopilot, v.class, Some(fw), now_unix()).map(|_| ()));
            let _ = app.emit("garage-changed", ());
        }
    }

    // 3. Smart battery: recognise the pack and mark it installed.
    if let Some(sb) = &t.smart_battery {
        if ctx.smart_serial.as_deref() != Some(sb.serial.as_str()) {
            ctx.smart_serial = Some(sb.serial.clone());
            let r = with_garage(state, |g| {
                let id = g.battery_for_serial(&sb.serial, &sb.name, sb.capacity_mah, now_unix())?;
                g.select_battery(&vid, Some(id))
            });
            if r.is_ok() {
                s.telemetry.set_battery_capacity(capacity_for(state, Some(&vid), energy_from_params(&s.params.store()).0));
                let _ = app.emit("garage-changed", ());
            }
        }
    }

    // 4. Arming: remember which parameters this flight uses.
    if t.armed && !ctx.was_armed && s.params.store().progress().complete {
        let file = s.params.store().to_file();
        ctx.flight_params = with_garage(state, |g| g.snapshot_params(&vid, &file, now_unix())).ok().flatten();
    }
    ctx.was_armed = t.armed;

    // 5. Logbook.
    if let Some(summary) = ctx.recorder.on_telemetry(t, now_unix()) {
        save_flight(app, state, &vid, summary, ctx.flight_params.take());
    }
}

fn save_flight(app: &AppHandle, state: &AppState, vid: &str, summary: garage::FlightSummary, params: Option<String>) {
    let res = with_garage(state, |g| {
        let battery = g.vehicle(vid).and_then(|v| v.battery_id.clone());
        g.record_flight(vid, battery, summary, params)
    });
    match res {
        Ok(rec) => {
            let _ = app.emit("garage-flight", &rec);
            let _ = app.emit("garage-changed", ());
        }
        Err(e) => log::error!("saving flight: {e}"),
    }
}

/// Energy settings derived from parameters: pack capacity (mAh) and return cruise speed (m/s).
fn energy_from_params(st: &gcs_core::services::param::ParamStore) -> (Option<f32>, Option<f32>) {
    let cap = ["BATT_CAPACITY", "BAT1_CAPACITY", "BAT_CAPACITY"].iter().find_map(|n| st.value_f64(n)).map(|v| v as f32).filter(|v| *v > 0.0);
    let cruise = match (st.value_f64("RTL_SPEED"), st.value_f64("WPNAV_SPEED"), st.value_f64("MPC_XY_CRUISE")) {
        (Some(rtl), _, _) if rtl > 0.0 => Some(rtl as f32 / 100.0), // ArduPilot: cm/s
        (_, Some(wp), _) if wp > 0.0 => Some(wp as f32 / 100.0),
        (_, _, Some(px4)) if px4 > 0.0 => Some(px4 as f32),         // PX4: m/s
        _ => None,
    };
    (cap, cruise)
}

/// Tile cache, created in `setup` once the app cache dir is known.
static TILES: OnceLock<Arc<TileCache>> = OnceLock::new();

/// Folder where every session is recorded as a `.tlog`, set in `setup`.
static TLOG_DIR: OnceLock<std::path::PathBuf> = OnceLock::new();

#[derive(Debug, Clone, Serialize)]
struct PrefetchProgress {
    report: PrefetchReport,
    done: bool,
    error: Option<String>,
}

/// `tiles://localhost/{layer}/{z}/{x}/{y}?token=…` → cached or freshly downloaded tile.
fn serve_tile(uri: &tauri::http::Uri) -> tauri::http::Response<Vec<u8>> {
    let respond = |status: u16, ct: &str, body: Vec<u8>| {
        tauri::http::Response::builder()
            .status(status)
            .header("Content-Type", ct)
            .header("Access-Control-Allow-Origin", "*")
            .header("Cache-Control", "max-age=86400")
            .body(body)
            .expect("static response parts")
    };
    let (Some(cache), Some((layer, z, x, y))) = (TILES.get(), parse_tile_path(uri.path())) else {
        return respond(400, "text/plain", b"bad tile request".to_vec());
    };
    let token = uri.query().and_then(|q| q.split('&').find_map(|kv| kv.strip_prefix("token=")));
    match cache.get(layer, z, x, y, token) {
        Ok(bytes) => {
            let ct = gcs_core::services::tiles::content_type(&bytes);
            respond(200, ct, bytes)
        }
        Err(e) => respond(404, "text/plain", e.to_string().into_bytes()),
    }
}

/// How to reach the bootloader.
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
enum FlashMode {
    /// Vehicle connected over USB: command it into the bootloader and follow the port.
    Reboot,
    /// User unplugs and replugs the board; catch the bootloader at power-up.
    Plug,
}

fn flashing(state: &AppState) -> bool {
    state.flash.lock().map(|f| f.as_ref().is_some_and(|h| h.active())).unwrap_or(false)
}

/// A DroneCAN firmware update is being served over the current link. Replacing the session would drop
/// the link mid-transfer (the node would be left half-flashed with no one serving the image).
fn can_updating(state: &AppState) -> bool {
    state.session.lock().map(|s| s.as_ref().and_then(|s| s.dronecan.as_ref()).is_some_and(|d| d.update_running())).unwrap_or(false)
}

/// Commands that replace or tear down the session must not run while a firmware transfer depends on it.
fn guard_session(state: &AppState) -> CmdResult<()> {
    if flashing(state) {
        return Err("firmware upload in progress".into());
    }
    if can_updating(state) {
        return Err("a CAN node firmware update is running: cancel it or wait until it finishes".into());
    }
    Ok(())
}

/// Another vehicle on the link, as the fleet view shows it (never commanded unless selected).
#[derive(Debug, Clone, PartialEq, Serialize)]
struct FleetMember {
    #[serde(flatten)]
    live: gcs_core::core::mavlink::lock::OtherLive,
    mode: String,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
struct VehicleStatus {
    /// A connection session exists (the backend may close it, e.g. when flashing).
    connected: bool,
    link_up: bool,
    vehicle_alive: bool,
    vehicle: Option<VehicleInfo>,
    /// Other vehicles heard on the same link; commands go to `vehicle` only.
    others: Vec<VehicleInfo>,
    /// The same vehicles with their last reported position, battery and mode name (fleet view).
    fleet: Vec<FleetMember>,
    /// Decoded flight mode name of the vehicle.
    mode: Option<String>,
    packets_rx: u64,
    /// What we're connected through, e.g. "Bluetooth HC-05 @ 57600" (after auto-baud).
    link: Option<String>,
    low_bandwidth: bool,
    /// Last connect failure while retrying.
    error: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
struct SetupInfo {
    autopilot: Autopilot,
    class: VehicleClass,
    params_loaded: bool,
    rc_map: RcMap,
    flight_modes: FlightModeConfig,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
struct ParamsSummary {
    version: u64,
    count: usize,
    dirty: usize,
    progress: DownloadProgress,
    autopilot: Autopilot,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
enum DiffSource {
    File { path: String },
    Defaults,
}

fn err<E: ToString>(e: E) -> String {
    e.to_string()
}

fn with_session<T>(state: &AppState, f: impl FnOnce(&Session) -> CmdResult<T>) -> CmdResult<T> {
    let guard = state.session.lock().map_err(|_| "state poisoned")?;
    f(guard.as_ref().ok_or("not connected")?)
}

#[tauri::command(async)]
fn list_serial_ports() -> CmdResult<Vec<String>> {
    serialport::available_ports().map(|v| v.into_iter().map(|p| p.port_name).collect()).map_err(err)
}

/// Serial ports with a kind (autopilot USB / radio / Bluetooth SPP / other), best first.
#[tauri::command(async)]
fn list_ports() -> Vec<PortInfo> {
    // Android: paired Bluetooth devices are only visible once the permission is granted.
    #[cfg(mobile)]
    let _ = mobile::request_bluetooth();
    gcs_core::core::transport::serial::list_ports()
}

#[cfg(desktop)]
#[tauri::command(async)]
fn ble_scan(secs: Option<f32>) -> CmdResult<Vec<gcs_core::core::transport::ble::BleDevice>> {
    let d = Duration::from_secs_f32(secs.unwrap_or(4.0).clamp(1.0, 20.0));
    gcs_core::core::transport::ble::scan(d).map_err(err)
}

/// Android: scan through the gcs-android plugin. Ids are `ble:<MAC>` port names, which
/// `TransportConfig::Ble` opens through the platform port provider.
#[cfg(mobile)]
#[tauri::command(async)]
fn ble_scan(secs: Option<f32>) -> CmdResult<Vec<serde_json::Value>> {
    if !mobile::request_bluetooth().map_err(err)? {
        return Err("Bluetooth permission is needed to find Bluetooth telemetry".into());
    }
    let ms = (secs.unwrap_or(4.0).clamp(1.0, 20.0) * 1000.0) as u32;
    let devices = mobile::ble_scan(ms).map_err(err)?;
    Ok(devices
        .into_iter()
        .map(|d| serde_json::json!({ "id": d.name, "name": d.label, "rssi": d.rssi, "likely": d.likely }))
        .collect())
}

#[derive(Debug, Clone, Serialize)]
struct AutoConnectProgress {
    message: String,
    done: bool,
    found: Option<String>,
}

/// Phones and RC remotes: don't probe unidentified Bluetooth devices (each failed RFCOMM
/// connect takes seconds); the manual list still offers them.
fn auto_options() -> discovery::Options {
    let o = discovery::Options::default();
    #[cfg(mobile)]
    let o = discovery::Options { unknown_ports: false, ..o };
    o
}

/// One-tap connect: probes UDP, serial (with auto-baud) and BLE, then connects to the first
/// transport that talks MAVLink. Progress arrives as `autoconnect` events.
#[tauri::command(async)]
fn auto_connect(app: AppHandle, state: State<'_, AppState>) -> CmdResult<TransportConfig> {
    guard_session(&state)?;
    *state.session.lock().map_err(|_| "state poisoned")? = None; // frees ports for probing
    let cancel = Arc::new(AtomicBool::new(false));
    *state.autoconnect_cancel.lock().map_err(|_| "state poisoned")? = Some(cancel.clone());
    let emit = |message: &str, done: bool, found: Option<String>| {
        let _ = app.emit("autoconnect", AutoConnectProgress { message: message.into(), done, found });
    };
    // Android: Bluetooth needs a runtime permission, and BLE devices only show up as ports
    // after a scan. Both are best-effort: USB and UDP work without them.
    #[cfg(mobile)]
    if !cancel.load(Ordering::Acquire) {
        emit("Looking for Bluetooth telemetry…", false, None);
        if mobile::request_bluetooth().unwrap_or(false) {
            if let Err(e) = mobile::ble_scan(2500) {
                log::info!("BLE scan skipped: {e}");
            }
        }
    }
    let found = discovery::find_vehicle(auto_options(), &|m| emit(m, false, None), &|| cancel.load(Ordering::Acquire));
    *state.autoconnect_cancel.lock().map_err(|_| "state poisoned")? = None;
    let Some(transport) = found else {
        let msg = if cancel.load(Ordering::Acquire) {
            "Cancelled"
        } else {
            "No vehicle found. Check that it's powered, the cable or radio is plugged in, and Bluetooth is paired."
        };
        emit(msg, true, None);
        return Err(msg.into());
    };
    emit(&format!("Found: {}", transport.describe()), true, Some(transport.describe()));
    start_session(&state, transport.clone(), false, None)?;
    spawn_meta_loader(app);
    Ok(transport)
}

#[tauri::command(async)]
fn auto_connect_cancel(state: State<'_, AppState>) -> CmdResult<()> {
    if let Some(c) = state.autoconnect_cancel.lock().map_err(|_| "state poisoned")?.as_ref() {
        c.store(true, Ordering::Release);
    }
    Ok(())
}

#[tauri::command(async)]
fn connect(app: AppHandle, state: State<'_, AppState>, transport: TransportConfig) -> CmdResult<()> {
    guard_session(&state)?;
    start_session(&state, transport, false, None)?;
    spawn_meta_loader(app);
    Ok(())
}

/// Several vehicles share this link: reconnect and control the one with this MAVLink system id.
/// (Reconnecting resets every service, so nothing of the previous vehicle's parameters or
/// mission stays on screen.)
#[tauri::command(async)]
fn select_vehicle(app: AppHandle, state: State<'_, AppState>, system_id: u8) -> CmdResult<()> {
    guard_session(&state)?;
    let transport = state.session.lock().map_err(|_| "state poisoned")?.as_ref().map(|s| s.transport.clone()).ok_or("not connected")?;
    start_session(&state, transport, false, Some(system_id))?;
    spawn_meta_loader(app);
    Ok(())
}

/// Demo mode: connect to the built-in simulated vehicle (no hardware, no protocol).
#[tauri::command(async)]
fn connect_sim(state: State<'_, AppState>) -> CmdResult<()> {
    guard_session(&state)?;
    start_session(&state, TransportConfig::udp_default(), true, None)
}

#[derive(Debug, Clone, Serialize)]
struct MetaProgress {
    /// "loading" | "ready" | "failed"
    state: &'static str,
    message: String,
}

/// Once the vehicle identifies itself, fetches its parameter descriptions (ArduPilot pdef / PX4 parameters.xml) (option lists,
/// bitmasks, ranges, help text) for its type, like Mission Planner does. Cached on disk, so it
/// works offline after the first time. A file the user loaded by hand is never replaced.
fn spawn_meta_loader(app: AppHandle) {
    let gen = app.state::<AppState>().session_gen.fetch_add(1, Ordering::AcqRel) + 1;
    let spawn = std::thread::Builder::new().name("param-meta".into()).spawn(move || {
        let state = app.state::<AppState>();
        let emit = |st: &'static str, m: String| {
            let _ = app.emit("param-meta", MetaProgress { state: st, message: m });
        };
        // Wait (up to a minute) for the first vehicle heartbeat.
        let mut vehicle = None;
        for _ in 0..120 {
            if state.session_gen.load(Ordering::Acquire) != gen {
                return;
            }
            if let Some(s) = state.session.lock().ok().and_then(|g| g.as_ref().map(|s| s.link.state())) {
                if let Some(v) = s.vehicle {
                    vehicle = Some((v.autopilot, v.class));
                    break;
                }
            }
            std::thread::sleep(Duration::from_millis(500));
        }
        let Some((autopilot, class)) = vehicle else { return };
        if autopilot == Autopilot::Other {
            return;
        }
        {
            let have = state.meta.lock().map(|m| !m.is_empty()).unwrap_or(false);
            let auto = state.meta_class.lock().ok().and_then(|c| *c);
            if have && auto.is_none_or(|c| c == class) {
                return; // loaded by hand, or already the right one
            }
        }
        emit("loading", "Loading parameter descriptions…".into());
        let dir = app.path().app_cache_dir().map(|d| d.join("param-meta")).unwrap_or_else(|_| std::env::temp_dir().join("gcs-param-meta"));
        match gcs_core::services::param::metafetch::load(autopilot, class, &dir) {
            Ok(db) => {
                if state.session_gen.load(Ordering::Acquire) != gen {
                    return;
                }
                let db = Arc::new(db);
                let n = db.len();
                if let Ok(mut m) = state.meta.lock() {
                    *m = db.clone();
                }
                if let Ok(mut c) = state.meta_class.lock() {
                    *c = Some(class);
                }
                if let Some(s) = state.session.lock().ok().as_deref().and_then(|g| g.as_ref()) {
                    s.params.set_meta(db);
                }
                emit("ready", format!("Parameter descriptions loaded ({n})"));
            }
            Err(e) => emit("failed", e),
        }
    });
    if let Err(e) = spawn {
        log::error!("failed to start param-meta loader: {e}");
    }
}

fn start_session(state: &AppState, transport: TransportConfig, sim: bool, vehicle_id: Option<u8>) -> CmdResult<()> {
    let mut guard = state.session.lock().map_err(|_| "state poisoned")?;
    *guard = None; // tear down any previous session first (frees the serial port / UDP socket)
    let meta = state.meta.lock().map_err(|_| "state poisoned")?.clone();
    let profile = if transport.is_low_bandwidth() { StreamProfile::Low } else { StreamProfile::Normal };
    // Simulator: the "Simulator" button (`connect_sim`), or GCS_BACKEND=sim for the whole run.
    let backend: Box<dyn VehicleBackend> = if sim || std::env::var("GCS_BACKEND").is_ok_and(|b| b == "sim") {
        Box::new(SimBackend::default())
    } else {
        Box::new(MavlinkBackend)
    };
    let v = backend.open(&transport, OpenOptions { meta, profile, record_dir: TLOG_DIR.get().cloned(), vehicle_id }).map_err(err)?;
    if let Some(cfg) = state.alert_cfg.lock().map_err(|_| "state poisoned")?.clone() {
        v.telemetry.set_alert_config(cfg);
    }
    if let Some(c) = *state.energy_cfg.lock().map_err(|_| "state poisoned")? {
        v.telemetry.set_energy_config(c);
    }
    let awake = keep_awake();
    *guard = Some(Session { v, transport, _awake: awake });
    Ok(())
}

/// `GCS_SIM_DEMO=1`: flies one sortie on the simulated vehicle so the UI can be watched without clicking.
fn spawn_sim_demo(app: AppHandle) {
    let _ = std::thread::Builder::new().name("gcs-sim-demo".into()).spawn(move || {
        let state = app.state::<AppState>();
        let act = |a: FlightAction| {
            if let Some(s) = state.session.lock().ok().as_deref().and_then(|g| g.as_ref()) {
                s.telemetry.action(a);
            }
        };
        let snap = || state.session.lock().ok().as_deref().and_then(|g| g.as_ref().map(|s| s.telemetry.snapshot()));
        let wait = |ok: &dyn Fn(&FlightTelemetry) -> bool| {
            for _ in 0..1800 {
                if snap().is_some_and(|t| ok(&t)) {
                    return;
                }
                std::thread::sleep(Duration::from_millis(100));
            }
        };
        std::thread::sleep(Duration::from_secs(8));
        act(FlightAction::Takeoff { alt: 40.0 });
        wait(&|t| t.alt_rel > 38.0);
        let Some(t) = snap() else { return };
        act(FlightAction::GoTo { lat: t.lat + 0.0012, lon: t.lon + 0.0008, alt: None });
        wait(&|t| t.energy.dist_home_m.unwrap_or(0.0) > 140.0);
        act(FlightAction::ReturnHome);
    });
}

#[cfg(desktop)]
fn keep_awake() -> Option<Awake> {
    keepawake::Builder::default()
        .display(true)
        .idle(true)
        .sleep(true)
        .reason("A drone is connected")
        .app_name("GCS")
        .app_reverse_domain("dev.gcs.desktop")
        .create()
        .map_err(|e| log::warn!("can't keep the computer awake: {e}"))
        .ok()
}

#[cfg(mobile)]
fn keep_awake() -> Option<Awake> {
    mobile::ScreenOn::acquire()
}

/// Starts/stops the PID_TUNING stream (~20 Hz). The page also sets `GCS_PID_MASK` so the vehicle
/// actually sends the axes.
#[tauri::command(async)]
fn tuning_stream(state: State<'_, AppState>, on: bool) -> CmdResult<()> {
    with_session(&state, |s| {
        if on {
            s.tuning.clear();
        }
        s.tuning.set_stream(if on { 20.0 } else { 0.0 })
    })
}

#[tauri::command(async)]
fn tuning_samples(state: State<'_, AppState>, axis: String, since: f32) -> CmdResult<gcs_core::services::tuning::AxisData> {
    with_session(&state, |s| Ok(s.tuning.samples(&axis, since)))
}

/// Spins one motor (1-based, as labelled on the frame diagram) or runs a sequence of `count`
/// motors, at `percent` throttle for `seconds` each. ArduPilot only accepts this when disarmed.
/// Props must be off: the UI makes the user confirm that before it calls this.
/// Geofence / rally transfers block until the vehicle answers (≤ ~10 s), so the session lock is
/// released first (telemetry and every other command keep working meanwhile).
fn geo_service(state: &AppState) -> CmdResult<Arc<dyn gcs_core::services::geo::GeoClient>> {
    with_session(state, |s| Ok(s.geo.clone()))
}

#[tauri::command(async)]
fn geo_download(state: State<'_, AppState>, kind: gcs_core::services::geo::GeoKind) -> CmdResult<Vec<gcs_core::services::mission::MissionItem>> {
    geo_service(&state)?.download(kind)
}

#[tauri::command(async)]
fn geo_upload(state: State<'_, AppState>, kind: gcs_core::services::geo::GeoKind, items: Vec<gcs_core::services::mission::MissionItem>) -> CmdResult<()> {
    geo_service(&state)?.upload(kind, &items)
}

#[tauri::command(async)]
fn geo_clear(state: State<'_, AppState>, kind: gcs_core::services::geo::GeoKind) -> CmdResult<()> {
    geo_service(&state)?.clear(kind)
}

#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum PayloadAction {
    Gimbal { pitch: f32, yaw: f32 },
    Photo,
    Interval { seconds: f32, count: u16 },
    StopPhotos,
    VideoStart,
    VideoStop,
}

/// Gimbal and camera control. Fire-and-forget: the vehicle's answer shows up as a message/alert.
#[tauri::command(async)]
fn payload(state: State<'_, AppState>, action: PayloadAction) -> CmdResult<()> {
    with_session(&state, |s| match action {
        PayloadAction::Gimbal { pitch, yaw } => s.commands.gimbal(pitch.clamp(-90.0, 90.0), yaw.clamp(-180.0, 180.0)),
        PayloadAction::Photo => s.commands.photo(),
        PayloadAction::Interval { seconds, count } => s.commands.photo_interval(seconds.clamp(0.5, 3600.0), count),
        PayloadAction::StopPhotos => s.commands.stop_photos(),
        PayloadAction::VideoStart => s.commands.video(true),
        PayloadAction::VideoStop => s.commands.video(false),
    })
}

/// Aircraft reported by the vehicle's ADS-B receiver (empty without one).
#[tauri::command(async)]
fn traffic_list(state: State<'_, AppState>) -> CmdResult<Vec<gcs_core::services::traffic::Aircraft>> {
    with_session(&state, |s| Ok(s.traffic.list()))
}

/// Native video (Android): RTSP / HLS in a player view over the webview. Desktop webviews can't
/// play RTSP, so there the UI uses MJPEG over http instead.
#[cfg(mobile)]
#[tauri::command(async)]
fn video_show(url: String, x: i32, y: i32, w: i32, h: i32, tcp: bool, behind: bool) -> CmdResult<()> {
    let ok = ["rtsp://", "rtsps://", "http://", "https://"].iter().any(|p| url.to_ascii_lowercase().starts_with(p));
    if !ok {
        return Err("the address must start with rtsp:// or http://".into());
    }
    mobile::video_show(&url, [x, y, w, h], tcp, behind).map_err(err)
}

#[cfg(mobile)]
#[tauri::command(async)]
fn video_hide() -> CmdResult<()> {
    mobile::video_hide().map_err(err)
}

#[cfg(mobile)]
#[tauri::command(async)]
fn video_status() -> CmdResult<serde_json::Value> {
    mobile::video_status().map_err(err).and_then(|s| serde_json::to_value(s).map_err(err))
}

#[cfg(desktop)]
#[tauri::command(async)]
fn video_show(url: String, x: i32, y: i32, w: i32, h: i32, tcp: bool, behind: bool) -> CmdResult<()> {
    let _ = (url, x, y, w, h, tcp, behind);
    Err("RTSP video is available in the Android app. On a computer use an MJPEG (http) address.".into())
}

#[cfg(desktop)]
#[tauri::command(async)]
fn video_hide() -> CmdResult<()> {
    Ok(())
}

#[cfg(desktop)]
#[tauri::command(async)]
fn video_status() -> CmdResult<serde_json::Value> {
    Ok(serde_json::json!({ "state": "idle", "error": null, "width": 0, "height": 0 }))
}

#[tauri::command(async)]
fn console_open(state: State<'_, AppState>, open: bool) -> CmdResult<()> {
    with_session(&state, |s| {
        if open {
            s.console.open();
        } else {
            s.console.close();
        }
        Ok(())
    })
}

#[tauri::command(async)]
fn console_send(state: State<'_, AppState>, line: String) -> CmdResult<()> {
    with_session(&state, |s| s.console.send(&line))
}

#[tauri::command(async)]
fn console_read(state: State<'_, AppState>, from: usize) -> CmdResult<gcs_core::services::console::ConsoleRead> {
    with_session(&state, |s| Ok(s.console.read(from)))
}

#[tauri::command(async)]
fn console_clear(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| {
        s.console.clear();
        Ok(())
    })
}

#[tauri::command(async)]
fn motor_test(state: State<'_, AppState>, motor: u8, percent: f32, seconds: f32, count: u8) -> CmdResult<()> {
    if !(0.0..=100.0).contains(&percent) || !(0.0..=30.0).contains(&seconds) {
        return Err("throttle must be 0–100 % and time 0–30 s".into());
    }
    with_session(&state, |s| s.commands.motor_test(motor, percent, seconds, count))
}

#[tauri::command(async)]
fn inspector_list(state: State<'_, AppState>) -> CmdResult<Vec<gcs_core::services::inspector::InspectorRow>> {
    with_session(&state, |s| Ok(s.inspector.snapshot()))
}

#[tauri::command(async)]
fn inspector_message(state: State<'_, AppState>, sys: u8, comp: u8, id: u32) -> CmdResult<Option<serde_json::Value>> {
    with_session(&state, |s| Ok(s.inspector.message(sys, comp, id)))
}

#[tauri::command(async)]
fn inspector_clear(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| {
        s.inspector.clear();
        Ok(())
    })
}

#[tauri::command(async)]
fn log_list(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| s.logs.list())
}

#[tauri::command(async)]
fn log_state(state: State<'_, AppState>) -> CmdResult<gcs_core::services::logs::LogSnapshot> {
    with_session(&state, |s| Ok(s.logs.snapshot()))
}

/// Downloads log `id` into `path` (a file path, or a `content://` URI on Android). The whole log
/// is held in memory until it is complete, so a failed download never leaves a half file.
#[tauri::command(async)]
fn log_download(state: State<'_, AppState>, id: u16, path: String) -> CmdResult<()> {
    with_session(&state, |s| s.logs.download(id, Box::new(move |bytes| files::write(&path, &bytes))))
}

/// The vehicle's file service. Cloned out so a long transfer does not hold the session lock.
fn ftp_service(state: &AppState) -> CmdResult<Arc<gcs_core::services::ftp::FtpService>> {
    with_session(state, |s| s.ftp.clone().ok_or_else(|| "this connection has no file access (the simulator has no storage)".to_string()))
}

#[tauri::command(async)]
fn ftp_list(state: State<'_, AppState>, path: String) -> CmdResult<Vec<gcs_core::services::ftp::FtpEntry>> {
    ftp_service(&state)?.list(&path)
}

/// Downloads a vehicle file to `dest` (a file path or Android `content://` URI).
#[tauri::command(async)]
fn ftp_download(state: State<'_, AppState>, path: String, dest: String) -> CmdResult<u32> {
    let bytes = ftp_service(&state)?.read(&path)?;
    files::write(&dest, &bytes)?;
    Ok(bytes.len() as u32)
}

/// Uploads the local file `src` to the vehicle path `path`.
#[tauri::command(async)]
fn ftp_upload(state: State<'_, AppState>, src: String, path: String) -> CmdResult<u32> {
    let bytes = files::read(&src)?;
    if bytes.len() > 16 << 20 {
        return Err("that file is too big to send over the link (over 16 MB)".into());
    }
    ftp_service(&state)?.write(&path, &bytes)?;
    Ok(bytes.len() as u32)
}

/// Deletes a file or an (empty) folder; refused while armed.
#[tauri::command(async)]
fn ftp_delete(state: State<'_, AppState>, path: String, is_dir: bool) -> CmdResult<()> {
    if with_session(&state, |s| Ok(s.link.state().vehicle.is_some_and(|v| v.armed)))? {
        return Err("the vehicle is armed: disarm before changing its files".into());
    }
    let f = ftp_service(&state)?;
    if is_dir { f.rmdir(&path) } else { f.remove(&path) }
}

#[tauri::command(async)]
fn ftp_mkdir(state: State<'_, AppState>, path: String) -> CmdResult<()> {
    ftp_service(&state)?.mkdir(&path)
}

#[tauri::command]
fn ftp_progress(state: State<'_, AppState>) -> CmdResult<gcs_core::services::ftp::FtpProgress> {
    Ok(ftp_service(&state)?.progress())
}

#[tauri::command]
fn ftp_cancel(state: State<'_, AppState>) -> CmdResult<()> {
    ftp_service(&state)?.cancel();
    Ok(())
}

/// The CAN peripherals service. Cloned out so a slow node does not hold the session lock.
fn dronecan_service(state: &AppState) -> CmdResult<Arc<gcs_core::services::dronecan::DroneCanService>> {
    with_session(state, |s| s.dronecan.clone().ok_or_else(|| "this connection has no CAN bus (the simulator has none)".to_string()))
}

/// Changing a node while flying could drop a GPS or an ESC out of the air.
fn refuse_when_armed(state: &AppState) -> CmdResult<()> {
    if with_session(state, |s| Ok(s.link.state().vehicle.is_some_and(|v| v.armed)))? {
        return Err("the vehicle is armed: disarm before changing a CAN node".into());
    }
    Ok(())
}

/// Starts (or stops) watching CAN bus `bus` (1 or 2) through the autopilot.
#[tauri::command(async)]
fn dronecan_enable(state: State<'_, AppState>, enabled: bool, bus: u8) -> CmdResult<()> {
    dronecan_service(&state)?.set_enabled(enabled, bus)
}

#[tauri::command]
fn dronecan_state(state: State<'_, AppState>) -> CmdResult<gcs_core::services::dronecan::Snapshot> {
    Ok(dronecan_service(&state)?.snapshot())
}

#[tauri::command(async)]
fn dronecan_info(state: State<'_, AppState>, node: u8) -> CmdResult<gcs_core::services::dronecan::dsdl::NodeInfo> {
    dronecan_service(&state)?.fetch_info(node)
}

#[tauri::command(async)]
fn dronecan_params(state: State<'_, AppState>, node: u8) -> CmdResult<Vec<gcs_core::services::dronecan::dsdl::NodeParam>> {
    dronecan_service(&state)?.param_list(node)
}

#[tauri::command(async)]
fn dronecan_set_param(state: State<'_, AppState>, node: u8, name: String, value: gcs_core::services::dronecan::dsdl::ParamValue) -> CmdResult<gcs_core::services::dronecan::dsdl::NodeParam> {
    refuse_when_armed(&state)?;
    dronecan_service(&state)?.param_set(node, &name, &value)
}

#[tauri::command(async)]
fn dronecan_save(state: State<'_, AppState>, node: u8) -> CmdResult<()> {
    refuse_when_armed(&state)?;
    dronecan_service(&state)?.save_params(node)
}

#[tauri::command(async)]
fn dronecan_restart(state: State<'_, AppState>, node: u8) -> CmdResult<()> {
    refuse_when_armed(&state)?;
    dronecan_service(&state)?.restart(node)
}

/// Puts the firmware file `src` (a path, or an Android `content://` URI) on a CAN peripheral. Blocks until
/// the node is running it again (minutes on a slow link); progress is in `dronecan_state().update`.
#[tauri::command(async)]
fn dronecan_update_firmware(state: State<'_, AppState>, node: u8, src: String) -> CmdResult<()> {
    refuse_when_armed(&state)?;
    let image = files::read(&src)?;
    dronecan_service(&state)?.update_firmware(node, image)
}

#[tauri::command]
fn dronecan_cancel_update(state: State<'_, AppState>) -> CmdResult<()> {
    dronecan_service(&state)?.cancel_update();
    Ok(())
}

#[derive(Serialize)]
struct SikBoth {
    local: gcs_core::services::sik::SikRead,
    remote: Option<gcs_core::services::sik::SikRead>,
    /// Why the other end could not be read (the local radio is still usable).
    remote_error: Option<String>,
}

/// A radio on the vehicle link's own port can't be configured: both would fight over it.
fn sik_port_free(state: &AppState, port: &str) -> CmdResult<()> {
    let busy = state.session.lock().map_err(|_| "state poisoned")?.as_ref().is_some_and(|s| matches!(&s.transport, TransportConfig::Serial { port: p, .. } if p == port));
    if busy {
        return Err("that radio is in use by the vehicle connection: disconnect first".into());
    }
    Ok(())
}

fn sik_open(port: &str, baud: u32) -> CmdResult<gcs_core::services::sik::Radio<gcs_core::core::transport::platform::ReadHalf, gcs_core::core::transport::platform::WriteHalf>> {
    let (r, w) = gcs_core::core::transport::serial::open_raw(port, baud).map_err(|e| format!("can't open {port}: {e}"))?;
    let mut radio = gcs_core::services::sik::Radio::new(r, w, gcs_core::services::sik::Timing::REAL);
    radio.enter()?;
    Ok(radio)
}

/// Reads the radio's settings (and the far end's, if it answers).
#[tauri::command(async)]
fn sik_read(state: State<'_, AppState>, port: String, baud: u32, with_remote: bool) -> CmdResult<SikBoth> {
    sik_port_free(&state, &port)?;
    let mut radio = sik_open(&port, baud)?;
    let local = radio.read(false)?;
    let (remote, remote_error) = if with_remote {
        match radio.read(true) {
            Ok(r) => (Some(r), None),
            Err(e) => (None, Some(e)),
        }
    } else {
        (None, None)
    };
    radio.exit();
    Ok(SikBoth { local, remote, remote_error })
}

/// Writes settings. The far radio goes first so the link survives a changed network ID or speed.
#[tauri::command(async)]
fn sik_apply(state: State<'_, AppState>, port: String, baud: u32, local: Vec<gcs_core::services::sik::SikChange>, remote: Vec<gcs_core::services::sik::SikChange>) -> CmdResult<()> {
    sik_port_free(&state, &port)?;
    for c in local.iter().chain(remote.iter()) {
        gcs_core::services::sik::validate(c.id, c.value)?;
    }
    let mut radio = sik_open(&port, baud)?;
    if !remote.is_empty() {
        radio.apply(true, &remote).map_err(|e| format!("far radio: {e}"))?;
        std::thread::sleep(std::time::Duration::from_millis(1500));
    }
    if !local.is_empty() {
        radio.apply(false, &local)?;
    } else {
        radio.exit();
    }
    Ok(())
}

fn tlog_dir() -> CmdResult<&'static std::path::Path> {
    TLOG_DIR.get().map(|p| p.as_path()).ok_or_else(|| "recordings are not available yet".into())
}

/// Recorded sessions (newest first). Every connection is recorded automatically.
#[tauri::command(async)]
fn tlog_list() -> CmdResult<Vec<gcs_core::core::tlog::TlogInfo>> {
    Ok(gcs_core::core::tlog::list(tlog_dir()?))
}

/// Plays a recording back as if the vehicle were connected (`speed` 1 = real time, 0 = fastest).
#[tauri::command(async)]
fn tlog_replay(app: AppHandle, state: State<'_, AppState>, name: String, speed: f32) -> CmdResult<()> {
    guard_session(&state)?;
    let path = gcs_core::core::tlog::resolve(tlog_dir()?, &name)?;
    if !path.is_file() {
        return Err("that recording no longer exists".into());
    }
    let transport = TransportConfig::Tlog { path: path.to_string_lossy().into_owned(), speed: speed.clamp(0.0, 16.0) };
    start_session(&state, transport, false, None)?;
    spawn_meta_loader(app);
    Ok(())
}

#[tauri::command(async)]
fn tlog_delete(name: String) -> CmdResult<()> {
    let path = gcs_core::core::tlog::resolve(tlog_dir()?, &name)?;
    std::fs::remove_file(path).map_err(|e| e.to_string())
}

/// Copies a recording to a place the user chose (to open it in Mission Planner / MAVExplorer).
#[tauri::command(async)]
fn tlog_export(name: String, path: String) -> CmdResult<()> {
    let src = gcs_core::core::tlog::resolve(tlog_dir()?, &name)?;
    std::fs::copy(src, path).map(|_| ()).map_err(|e| e.to_string())
}

#[tauri::command(async)]
fn log_cancel(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| {
        s.logs.cancel();
        Ok(())
    })
}

#[tauri::command(async)]
fn log_erase(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| s.logs.erase_all())
}

fn open_dflog(state: &State<'_, AppState>) -> CmdResult<Arc<gcs_core::services::dflog::DfLog>> {
    state.dflog.lock().map_err(|_| "state poisoned")?.clone().ok_or_else(|| "no log is open".to_string())
}

/// Opens a DataFlash `.bin` log (file path or Android content URI) in the viewer.
#[tauri::command(async)]
fn dflog_open(state: State<'_, AppState>, path: String) -> CmdResult<OpenedLog> {
    let log = gcs_core::services::dflog::DfLog::parse(files::read(&path)?)?;
    let overview = log.overview();
    *state.dflog.lock().map_err(|_| "state poisoned")? = Some(Arc::new(log));
    Ok(OpenedLog { name: files::display_name(&path), overview })
}

#[derive(Serialize)]
struct OpenedLog {
    /// What the user knows the file as (a content URI's provider name, not its URI).
    name: String,
    #[serde(flatten)]
    overview: gcs_core::services::dflog::LogOverview,
}

#[derive(serde::Deserialize)]
struct SeriesReq {
    msg: String,
    field: String,
    instance: Option<u8>,
}

#[tauri::command(async)]
fn dflog_series(state: State<'_, AppState>, items: Vec<SeriesReq>, range: Option<(f64, f64)>, max_points: usize) -> CmdResult<Vec<gcs_core::services::dflog::Series>> {
    let log = open_dflog(&state)?;
    Ok(items.iter().map(|i| log.series(&i.msg, &i.field, i.instance, range, max_points.clamp(100, 20000))).collect())
}

#[tauri::command(async)]
fn dflog_events(state: State<'_, AppState>) -> CmdResult<Vec<gcs_core::services::dflog::LogEvent>> {
    Ok(open_dflog(&state)?.events())
}

#[tauri::command(async)]
fn dflog_params(state: State<'_, AppState>) -> CmdResult<Vec<(String, f64)>> {
    Ok(open_dflog(&state)?.params())
}

#[tauri::command(async)]
fn dflog_analyze(state: State<'_, AppState>) -> CmdResult<Vec<gcs_core::services::dflog_analyze::Check>> {
    Ok(gcs_core::services::dflog_analyze::analyze(&*open_dflog(&state)?))
}

/// Exports the open log: `kml` / `gpx` (flight path) or `csv` (one message type, `msg`).
#[tauri::command(async)]
fn dflog_export(state: State<'_, AppState>, kind: String, msg: Option<String>, path: String) -> CmdResult<()> {
    let log = open_dflog(&state)?;
    let title = files::display_name(&path);
    let text = match kind.as_str() {
        "kml" => log.to_kml(&title).ok_or("this log has no GPS track")?,
        "gpx" => log.to_gpx(&title).ok_or("this log has no GPS track")?,
        "csv" => log.to_csv(&msg.ok_or("pick a message type")?).ok_or("that message is not in this log")?,
        _ => return Err("unknown export format".into()),
    };
    files::write(&path, text.as_bytes())
}

#[tauri::command(async)]
fn dflog_fft_sources(state: State<'_, AppState>) -> CmdResult<Vec<gcs_core::services::dflog_fft::FftSource>> {
    Ok(gcs_core::services::dflog_fft::sources(&*open_dflog(&state)?))
}

#[derive(Serialize)]
struct FftResult {
    spectrum: gcs_core::services::dflog_fft::Spectrum,
    advice: Option<gcs_core::services::dflog_fft::NotchAdvice>,
}

/// Vibration spectrum of one sensor in the open log, with a harmonic-notch starting point.
#[tauri::command(async)]
fn dflog_fft(state: State<'_, AppState>, source: String, window: usize) -> CmdResult<FftResult> {
    let log = open_dflog(&state)?;
    let spectrum = gcs_core::services::dflog_fft::spectrum(&log, &source, window)?;
    let hover = log.params().into_iter().find(|(n, _)| n == "MOT_THST_HOVER").map(|p| p.1);
    let advice = gcs_core::services::dflog_fft::notch_advice(&spectrum, hover);
    Ok(FftResult { spectrum, advice })
}

#[tauri::command(async)]
fn dflog_close(state: State<'_, AppState>) -> CmdResult<()> {
    *state.dflog.lock().map_err(|_| "state poisoned")? = None;
    Ok(())
}

#[tauri::command(async)]
fn disconnect(state: State<'_, AppState>) -> CmdResult<()> {
    *state.session.lock().map_err(|_| "state poisoned")? = None;
    Ok(())
}

#[tauri::command(async)]
fn param_request_all(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.params.request_all()))
}

#[tauri::command(async)]
fn param_rows(state: State<'_, AppState>) -> CmdResult<Vec<ParamRow>> {
    with_session(&state, |s| Ok(s.params.store().rows()))
}

#[tauri::command(async)]
fn param_stage(state: State<'_, AppState>, name: String, value: String) -> CmdResult<()> {
    with_session(&state, |s| s.params.store().stage_str(&name, &value).map_err(err))
}

#[tauri::command(async)]
fn param_discard(state: State<'_, AppState>, name: Option<String>) -> CmdResult<()> {
    with_session(&state, |s| {
        let mut store = s.params.store();
        match name {
            Some(n) => store.discard(&n),
            None => store.discard_all(),
        }
        Ok(())
    })
}

#[tauri::command(async)]
fn param_commit(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.params.commit()))
}

#[tauri::command(async)]
fn param_read(state: State<'_, AppState>, name: String) -> CmdResult<()> {
    with_session(&state, |s| s.params.read(&name).map_err(err))
}

/// Loads a file and stages differing values as unsaved edits (nothing is written yet).
#[tauri::command(async)]
fn param_load_file(state: State<'_, AppState>, path: String) -> CmdResult<StageReport> {
    let file = ParamFile::parse(&files::read_text(&path)?).map_err(err)?;
    with_session(&state, |s| Ok(s.params.store().stage_file(&file)))
}

#[tauri::command(async)]
fn param_save_file(state: State<'_, AppState>, path: String) -> CmdResult<usize> {
    with_session(&state, |s| {
        let (sysid, compid) = s
            .link
            .state()
            .vehicle
            .map(|v| (v.system_id, v.component_id))
            .unwrap_or((1, 1));
        let file = s.params.store().to_file();
        let text = match ParamFileFormat::from_path(Path::new(&files::display_name(&path))) {
            ParamFileFormat::Qgc => file.to_qgc(sysid, compid),
            ParamFileFormat::ArduPilot => file.to_ardupilot(),
        };
        files::write(&path, text.as_bytes())?;
        Ok(file.entries.len())
    })
}

/// Vehicle (left) vs file or metadata defaults (right).
#[tauri::command(async)]
fn param_diff(state: State<'_, AppState>, source: DiffSource) -> CmdResult<Vec<DiffEntry>> {
    let right = match &source {
        DiffSource::File { path } => Some(ParamFile::parse(&files::read_text(path)?).map_err(err)?),
        DiffSource::Defaults => None,
    };
    with_session(&state, |s| {
        let store = s.params.store();
        let right = match right {
            Some(f) => f,
            None if store.meta().is_empty() => {
                return Err("load parameter metadata (.xml) first — defaults come from it".into())
            }
            None => ParamFile::from_defaults(store.meta()),
        };
        Ok(diff(&store.to_file(), &right))
    })
}

/// PX4 `parameters.xml` or ArduPilot `apm.pdef.xml`: descriptions, ranges, enum values, defaults.
#[tauri::command(async)]
fn param_load_metadata(state: State<'_, AppState>, path: String) -> CmdResult<usize> {
    let xml = files::read_text(&path)?;
    let db = Arc::new(ParamMetaDb::from_xml(&xml).map_err(err)?);
    let n = db.len();
    *state.meta.lock().map_err(|_| "state poisoned")? = db.clone();
    *state.meta_class.lock().map_err(|_| "state poisoned")? = None; // by hand: auto-load must not replace it
    if let Some(s) = state.session.lock().map_err(|_| "state poisoned")?.as_ref() {
        s.params.set_meta(db);
    }
    Ok(n)
}

/// Writes one parameter right away (setup pages), independent of staged edits.
#[tauri::command(async)]
fn param_write(state: State<'_, AppState>, name: String, value: String) -> CmdResult<()> {
    with_session(&state, |s| {
        let ptype = s.params.store().get(&name).map(|p| p.ptype).ok_or_else(|| format!("unknown parameter {name}"))?;
        let v = ParamValue::parse(&value, ptype).map_err(err)?;
        s.params.write(&name, v).map_err(err)
    })
}

// ---------- JIYI P2 ----------
// Setup screens for the P2 flight controller. Everything here is inert on other autopilots: the
// UI shows the page only when `detected` (the vehicle owns JIYIVERSION), and the helper service
// sends nothing unless the link speaks the P2 dialect.

#[derive(Serialize)]
struct P2Info {
    settings: gcs_core::services::p2::P2Settings,
    state: gcs_core::services::p2::P2Snapshot,
    frames: &'static [gcs_core::services::p2::FrameDef],
}

fn with_p2<T>(state: &AppState, f: impl FnOnce(&Session, &gcs_core::services::p2::P2Service) -> CmdResult<T>) -> CmdResult<T> {
    with_session(state, |s| {
        let p2 = s.p2.as_ref().ok_or("P2 setup is not available for this vehicle")?;
        f(s, p2)
    })
}

/// "P2 mode": Auto (detect a JIYI P2 by its frames) or Off (never speak the P2 dialect).
/// Applies at once, also to a link that is already open.
#[tauri::command]
fn p2_set_mode(enabled: bool) {
    gcs_core::core::transport::stream::set_p2_enabled(enabled);
}

#[tauri::command]
fn p2_mode() -> bool {
    gcs_core::core::transport::stream::p2_enabled()
}

#[tauri::command(async)]
fn p2_info(state: State<'_, AppState>) -> CmdResult<P2Info> {
    with_p2(&state, |s, p2| {
        Ok(P2Info { settings: gcs_core::services::p2::settings(&s.params.store()), state: p2.snapshot(), frames: &gcs_core::services::p2::FRAMES })
    })
}

/// Re-reads the P2 setup parameters from the vehicle.
#[tauri::command(async)]
fn p2_refresh(state: State<'_, AppState>) -> CmdResult<()> {
    with_p2(&state, |s, _| Ok(gcs_core::services::p2::refresh(&*s.params)))
}

#[tauri::command(async)]
fn p2_command(state: State<'_, AppState>, cmd: gcs_core::services::p2::P2Command) -> CmdResult<()> {
    with_p2(&state, |_, p2| Ok(p2.send(cmd)))
}

#[tauri::command(async)]
fn p2_set_frame(state: State<'_, AppState>, id: String) -> CmdResult<()> {
    with_p2(&state, |s, _| gcs_core::services::p2::write_frame(&*s.params, &id))
}

#[tauri::command(async)]
fn p2_set_rc_type(state: State<'_, AppState>, rc_type: gcs_core::services::p2::RcType) -> CmdResult<()> {
    with_p2(&state, |s, _| gcs_core::services::p2::write_rc_type(&*s.params, rc_type))
}

#[tauri::command(async)]
fn p2_set_battery(state: State<'_, AppState>, landing: bool, first: f32, critical: f32) -> CmdResult<()> {
    with_p2(&state, |s, _| gcs_core::services::p2::write_battery(&*s.params, landing, first, critical))
}

/// Returns the new BATT_VOLT_MULT that was written.
#[tauri::command(async)]
fn p2_calibrate_battery(state: State<'_, AppState>, measured: f32, displayed: f32) -> CmdResult<f32> {
    with_p2(&state, |s, _| gcs_core::services::p2::calibrate_battery(&*s.params, measured, displayed))
}

#[tauri::command(async)]
fn p2_set_gains(state: State<'_, AppState>, roll: f32, pitch: f32, yaw: f32) -> CmdResult<()> {
    with_p2(&state, |s, _| gcs_core::services::p2::write_gains(&*s.params, roll, pitch, yaw))
}

#[tauri::command(async)]
fn p2_set_fly_feeling(state: State<'_, AppState>, feeling: gcs_core::services::p2::FlyFeeling) -> CmdResult<()> {
    with_p2(&state, |s, _| gcs_core::services::p2::write_fly_feeling(&*s.params, feeling))
}

#[tauri::command(async)]
fn p2_set_return_height(state: State<'_, AppState>, meters: f32) -> CmdResult<()> {
    with_p2(&state, |s, _| gcs_core::services::p2::write_return_height(&*s.params, meters))
}

#[tauri::command(async)]
fn calib_command(state: State<'_, AppState>, cmd: CalCommand) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.calib.send(cmd)))
}

#[tauri::command(async)]
fn calib_state(state: State<'_, AppState>) -> CmdResult<CalibSnapshot> {
    with_session(&state, |s| Ok(s.calib.snapshot()))
}

/// Magnetometer samples from index `from` (incremental, for the sphere view).
#[tauri::command(async)]
fn calib_mag_points(state: State<'_, AppState>, from: usize) -> CmdResult<Vec<[f32; 3]>> {
    with_session(&state, |s| Ok(s.calib.mag_points(from)))
}

/// Everything setup pages derive from parameters: RC axis mapping and flight mode slots.
#[tauri::command(async)]
fn setup_info(state: State<'_, AppState>) -> CmdResult<SetupInfo> {
    with_session(&state, |s| {
        let v = s.link.state().vehicle.ok_or("no vehicle detected yet")?;
        let store = s.params.store();
        let get = |n: &str| store.value_f64(n);
        Ok(SetupInfo {
            autopilot: v.autopilot,
            class: v.class,
            params_loaded: store.progress().complete,
            rc_map: RcMap::from_params(v.autopilot, &get),
            flight_modes: flight_mode_config(v.autopilot, v.class, &get),
        })
    })
}

/// Judges accelerometer, compass, radio and arming blockers from the vehicle's parameters.
#[tauri::command(async)]
fn calibration_check(state: State<'_, AppState>) -> CmdResult<Vec<gcs_core::services::calibration::CalCheck>> {
    with_session(&state, |s| {
        let v = s.link.state().vehicle.ok_or("no vehicle detected yet")?;
        let store = s.params.store();
        if !store.progress().complete {
            return Err("parameters are still downloading".into());
        }
        let get = |n: &str| store.value_f64(n);
        Ok(gcs_core::services::calibration::calibration_check(v.autopilot, v.class, &get))
    })
}

/// Saves the recorded RC limits as RCn_MIN/MAX/TRIM. Returns the number of params written.
#[tauri::command(async)]
fn rc_save(state: State<'_, AppState>) -> CmdResult<usize> {
    with_session(&state, |s| {
        let v = s.link.state().vehicle.ok_or("no vehicle detected yet")?;
        let map = {
            let store = s.params.store();
            RcMap::from_params(v.autopilot, &|n: &str| store.value_f64(n))
        };
        let writes = s.calib.rc_param_writes(map)?;
        for (name, value) in &writes {
            s.params.write(name, ParamValue::Int(*value as i64)).map_err(err)?;
        }
        Ok(writes.len())
    })
}

/// Parse a firmware file and return what's inside (shown before flashing).
#[tauri::command(async)]
fn flash_inspect(path: String) -> CmdResult<FirmwareSummary> {
    Firmware::parse(&files::read(&path)?).map(|f| f.summary).map_err(err)
}

#[tauri::command(async)]
fn flash_start(state: State<'_, AppState>, path: String, mode: FlashMode) -> CmdResult<()> {
    if flashing(&state) {
        return Err("a firmware upload is already running".into());
    }
    if can_updating(&state) {
        return Err("a CAN node firmware update is running: cancel it or wait until it finishes".into());
    }
    let firmware = Firmware::parse(&files::read(&path)?).map_err(err)?;
    let lister = Arc::new(SystemPorts);
    let before: Vec<String> = lister.list().into_iter().map(|p| p.name).collect();

    let mut session = state.session.lock().map_err(|_| "state poisoned")?;
    let (source, rebooting, timeout) = match mode {
        FlashMode::Reboot => {
            let s = session.as_ref().ok_or("connect to the vehicle over USB first, or use plug-in mode")?;
            let TransportConfig::Serial { port, .. } = &s.transport else {
                return Err("reboot-to-bootloader needs a USB (serial) connection; use plug-in mode instead".into());
            };
            s.commands.reboot_to_bootloader()?;
            let port = port.clone();
            *session = None; // close our MAVLink connection so the port is free for the bootloader
            (PortSource::Watch { before, previous: Some(port) }, true, Duration::from_secs(10))
        }
        FlashMode::Plug => {
            if session.as_ref().is_some_and(|s| matches!(s.transport, TransportConfig::Serial { .. })) {
                *session = None;
            }
            (PortSource::Watch { before, previous: None }, false, Duration::from_secs(30))
        }
    };
    drop(session);

    let job = FlashJob { firmware, source, timeout, rebooting };
    let handle = FlashHandle::start(job, lister, Arc::new(SystemOpener)).map_err(err)?;
    *state.flash.lock().map_err(|_| "state poisoned")? = Some(handle);
    Ok(())
}

#[tauri::command(async)]
fn flash_cancel(state: State<'_, AppState>) -> CmdResult<()> {
    if let Some(h) = state.flash.lock().map_err(|_| "state poisoned")?.as_ref() {
        h.cancel();
    }
    Ok(())
}

#[tauri::command(async)]
fn flash_state(state: State<'_, AppState>) -> CmdResult<Option<FlashState>> {
    Ok(state.flash.lock().map_err(|_| "state poisoned")?.as_ref().map(|h| h.snapshot()))
}

#[tauri::command(async)]
fn mission_upload(state: State<'_, AppState>, plan: Plan) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.mission.upload(plan)))
}

#[tauri::command(async)]
fn mission_download(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.mission.download()))
}

#[tauri::command(async)]
fn mission_clear(state: State<'_, AppState>) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.mission.clear()))
}

/// `index` in editor numbering (home excluded).
#[tauri::command(async)]
fn mission_set_current(state: State<'_, AppState>, index: u16) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.mission.set_current(index)))
}

#[tauri::command(async)]
fn mission_downloaded(state: State<'_, AppState>) -> CmdResult<Option<Plan>> {
    with_session(&state, |s| Ok(s.mission.downloaded()))
}

#[tauri::command(async)]
fn mission_state(state: State<'_, AppState>) -> CmdResult<MissionSnapshot> {
    with_session(&state, |s| Ok(s.mission.snapshot()))
}

#[tauri::command(async)]
fn mission_stream(state: State<'_, AppState>, on: bool) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.mission.stream(on)))
}

#[tauri::command(async)]
fn survey_generate(params: SurveyParams) -> CmdResult<SurveyResult> {
    generate_survey(&params).map_err(err)
}

#[tauri::command(async)]
fn plan_save(path: String, plan: Plan) -> CmdResult<()> {
    let text = if is_qgc_plan(&path) { plan_file::to_qgc_plan(&plan, false) } else { plan_file::to_wpl(&plan) };
    files::write(&path, text.as_bytes())
}

/// QGroundControl `.plan` (JSON) vs the `.waypoints` text format, by extension.
fn is_qgc_plan(path: &str) -> bool {
    std::path::Path::new(path).extension().is_some_and(|e| e.eq_ignore_ascii_case("plan"))
}

/// Reads a small file the user picked (KML / shapefile areas), at most 32 MB.
#[tauri::command(async)]
fn file_read_bytes(path: String) -> CmdResult<Vec<u8>> {
    let b = files::read(&path)?;
    if b.len() > 32 << 20 {
        return Err("that file is too big (over 32 MB)".into());
    }
    Ok(b)
}

#[tauri::command(async)]
fn plan_load(path: String) -> CmdResult<Plan> {
    let text = files::read_text(&path)?;
    if is_qgc_plan(&path) { plan_file::from_qgc_plan(&text) } else { plan_file::from_wpl(&text) }.map_err(err)
}

#[tauri::command(async)]
fn tiles_estimate(bbox: [f64; 4], zmin: u8, zmax: u8) -> u64 {
    count_tiles(bbox, zmin, zmax)
}

/// Downloads a map area for offline use; progress via `tiles-progress` events.
#[tauri::command(async)]
fn tiles_prefetch(
    app: AppHandle,
    state: State<'_, AppState>,
    layer: TileLayer,
    bbox: [f64; 4],
    zmin: u8,
    zmax: u8,
    token: Option<String>,
) -> CmdResult<()> {
    let cache = TILES.get().ok_or("tile cache not ready")?.clone();
    let cancel = Arc::new(AtomicBool::new(false));
    {
        let mut slot = state.prefetch_cancel.lock().map_err(|_| "state poisoned")?;
        if let Some(prev) = slot.replace(cancel.clone()) {
            prev.store(true, Ordering::Relaxed); // one prefetch at a time
        }
    }
    std::thread::Builder::new()
        .name("tile-prefetch".into())
        .spawn(move || {
            let mut last = Instant::now();
            let result = cache.prefetch(layer, bbox, zmin, zmax, token.as_deref(), &cancel, |report| {
                if last.elapsed() >= Duration::from_millis(200) {
                    last = Instant::now();
                    let _ = app.emit("tiles-progress", PrefetchProgress { report, done: false, error: None });
                }
            });
            let msg = match result {
                Ok(report) => PrefetchProgress { report, done: true, error: None },
                Err(e) => PrefetchProgress { report: PrefetchReport::default(), done: true, error: Some(e.to_string()) },
            };
            let _ = app.emit("tiles-progress", msg);
        })
        .map_err(err)?;
    Ok(())
}

#[tauri::command(async)]
fn tiles_cancel(state: State<'_, AppState>) -> CmdResult<()> {
    if let Some(c) = state.prefetch_cancel.lock().map_err(|_| "state poisoned")?.take() {
        c.store(true, Ordering::Relaxed);
    }
    Ok(())
}

#[tauri::command(async)]
fn telemetry_state(state: State<'_, AppState>) -> CmdResult<FlightTelemetry> {
    with_session(&state, |s| Ok(s.telemetry.snapshot()))
}

/// Energy model settings (reserve %, cruise speed, typical flight time). Applied live.
#[tauri::command(async)]
fn energy_config(state: State<'_, AppState>, cfg: Option<EnergyConfig>) -> CmdResult<EnergyConfig> {
    *state.energy_cfg.lock().map_err(|_| "state poisoned")? = cfg;
    let effective = effective_energy(&state);
    if let Some(s) = state.session.lock().map_err(|_| "state poisoned")?.as_ref() {
        s.telemetry.set_energy_config(effective);
    }
    Ok(effective)
}

fn effective_energy(state: &AppState) -> EnergyConfig {
    if let Some(c) = state.energy_cfg.lock().ok().and_then(|g| *g) {
        return c;
    }
    let mut c = EnergyConfig::default();
    if let Ok(g) = state.session.lock() {
        if let Some(s) = g.as_ref() {
            if let (_, Some(cruise)) = energy_from_params(&s.params.store()) {
                c.cruise_mps = cruise.clamp(1.0, 30.0);
            }
        }
    }
    c
}

/// Pre-flight estimate: flight time and battery use, using this session's measured burn
/// rate when there is one. `start_pct` defaults to the current battery level, else 100.
#[tauri::command(async)]
fn mission_estimate(state: State<'_, AppState>, plan: Plan, start_pct: Option<f32>) -> CmdResult<Option<MissionEstimate>> {
    let cfg = effective_energy(&state);
    let telem = state.session.lock().map_err(|_| "state poisoned")?.as_ref().map(|s| s.telemetry.snapshot());
    let start = start_pct.or_else(|| telem.as_ref().and_then(|t| t.battery.remaining).map(f32::from)).unwrap_or(100.0);
    // Burn rate: live → last flight this session → this drone's recent logbook → (typical-flight guess).
    let garage_burn = || {
        let vid = state.garage_current.lock().ok()?.clone()?;
        let g = state.garage.lock().ok()?;
        let rates: Vec<f32> = g.as_ref()?.flights(&vid, 5).iter().filter_map(|f| f.summary.burn_pct_min).collect();
        (!rates.is_empty()).then(|| rates.iter().sum::<f32>() / rates.len() as f32)
    };
    let burn = telem
        .as_ref()
        .and_then(|t| t.energy.burn_pct_min.or(t.energy.last_flight_burn_pct_min))
        .or_else(garage_burn)
        .map(|b| b / 60.0);
    Ok(estimate_mission(plan.home, &plan.items, &cfg, start, burn))
}

/// Terrain clearance along a mission (downloads/caches elevation tiles as needed).
#[tauri::command(async)]
fn terrain_check(plan: Plan) -> CmdResult<gcs_core::services::terrain::TerrainReport> {
    let cache = TILES.get().ok_or("tile cache not ready")?.clone();
    let t = gcs_core::services::terrain::Terrain::new(cache);
    Ok(gcs_core::services::terrain::check_mission(&|la, lo| t.elevation_max(la, lo), plan.home, &plan.items))
}

/// Starts the LAN live view (new random link each time). Port 8765 unless given.
#[tauri::command(async)]
fn spectator_start(state: State<'_, AppState>, port: Option<u16>) -> CmdResult<SpectatorInfo> {
    let mut g = state.spectator.lock().map_err(|_| "state poisoned")?;
    if g.is_none() {
        let token = gcs_core::services::spectator::new_token();
        let srv = gcs_core::services::spectator::SpectatorServer::start(&format!("0.0.0.0:{}", port.unwrap_or(8765)), token, TILES.get().cloned())
            .or_else(|_| gcs_core::services::spectator::SpectatorServer::start("0.0.0.0:0", gcs_core::services::spectator::new_token(), TILES.get().cloned()))
            .map_err(|e| format!("can't start live view: {e}"))?;
        *g = Some(srv);
    }
    Ok(spectator_info(g.as_ref().expect("just set")))
}

#[tauri::command(async)]
fn spectator_stop(state: State<'_, AppState>) -> CmdResult<()> {
    *state.spectator.lock().map_err(|_| "state poisoned")? = None; // drop stops it; the old link stops working
    Ok(())
}

#[tauri::command(async)]
fn spectator_status(state: State<'_, AppState>) -> CmdResult<Option<SpectatorInfo>> {
    Ok(state.spectator.lock().map_err(|_| "state poisoned")?.as_ref().map(spectator_info))
}

#[tauri::command(async)]
fn garage_state(state: State<'_, AppState>) -> CmdResult<GarageView> {
    let current = state.garage_current.lock().map_err(|_| "state poisoned")?.clone();
    with_garage(&state, |g| Ok(GarageView { vehicles: g.data.vehicles.clone(), batteries: g.data.batteries.clone(), due: g.due(), current }))
}

#[tauri::command(async)]
fn garage_flights(state: State<'_, AppState>, vehicle_id: String, limit: Option<usize>) -> CmdResult<Vec<FlightRecord>> {
    with_garage(&state, |g| Ok(g.flights(&vehicle_id, limit.unwrap_or(200).min(5000))))
}

#[tauri::command(async)]
fn garage_update_vehicle(state: State<'_, AppState>, vehicle_id: String, name: Option<String>, notes: Option<String>) -> CmdResult<()> {
    with_garage(&state, |g| g.update_vehicle(&vehicle_id, name, notes))
}

#[tauri::command(async)]
fn garage_mark_done(state: State<'_, AppState>, vehicle_id: String, reminder_id: String) -> CmdResult<()> {
    with_garage(&state, |g| g.mark_done(&vehicle_id, &reminder_id))
}

#[tauri::command(async)]
fn garage_set_reminders(state: State<'_, AppState>, vehicle_id: String, reminders: Vec<Reminder>) -> CmdResult<()> {
    with_garage(&state, |g| g.set_reminders(&vehicle_id, reminders))
}

#[tauri::command(async)]
fn garage_add_battery(state: State<'_, AppState>, name: String, capacity_mah: Option<f32>, cells: Option<u8>) -> CmdResult<String> {
    with_garage(&state, |g| g.add_battery(&name, capacity_mah, cells, None, now_unix()))
}

#[tauri::command(async)]
fn garage_update_battery(
    state: State<'_, AppState>,
    battery_id: String,
    name: Option<String>,
    capacity_mah: Option<f32>,
    cells: Option<u8>,
    retired: Option<bool>,
) -> CmdResult<()> {
    with_garage(&state, |g| g.update_battery(&battery_id, name, capacity_mah, cells, retired))?;
    apply_capacity(&state);
    Ok(())
}

/// Which battery is installed in a vehicle (None = unknown). Updates the energy model's capacity.
#[tauri::command(async)]
fn garage_select_battery(state: State<'_, AppState>, vehicle_id: String, battery_id: Option<String>) -> CmdResult<()> {
    with_garage(&state, |g| g.select_battery(&vehicle_id, battery_id))?;
    apply_capacity(&state);
    Ok(())
}

/// Re-sends the pack capacity to the live session (garage lock released before taking session).
fn apply_capacity(state: &AppState) {
    let vid = state.garage_current.lock().ok().and_then(|g| g.clone());
    let Ok(guard) = state.session.lock() else { return };
    if let Some(s) = guard.as_ref() {
        let param_cap = energy_from_params(&s.params.store()).0;
        s.telemetry.set_battery_capacity(capacity_for(state, vid.as_deref(), param_cap));
    }
}

#[tauri::command(async)]
fn garage_snapshots(state: State<'_, AppState>, vehicle_id: String) -> CmdResult<Vec<SnapshotInfo>> {
    with_garage(&state, |g| Ok(g.snapshots(&vehicle_id)))
}

/// Easy-mode one-tap actions: takeoff, return home, land, pause/resume, fly here.
#[tauri::command(async)]
fn vehicle_action(state: State<'_, AppState>, action: FlightAction) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.telemetry.action(action)))
}

/// One-off operations from the Actions page (set home, relays, reboot...). Returns the vehicle's answer.
#[tauri::command(async)]
fn vehicle_operate(state: State<'_, AppState>, op: gcs_core::core::ops::VehicleOp) -> CmdResult<String> {
    with_session(&state, |s| s.commands.operate(op))
}

#[tauri::command(async)]
fn vehicle_arm(state: State<'_, AppState>, arm: bool) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.telemetry.arm(arm)))
}

/// `custom_mode` as listed by `flight_modes` (PX4: main << 16 | sub << 24).
#[tauri::command(async)]
fn vehicle_set_mode(state: State<'_, AppState>, custom_mode: u32) -> CmdResult<()> {
    with_session(&state, |s| Ok(s.telemetry.set_mode(custom_mode)))
}

/// Selectable flight modes for the connected autopilot / airframe.
#[tauri::command(async)]
fn flight_modes(state: State<'_, AppState>) -> CmdResult<Vec<(u32, String)>> {
    with_session(&state, |s| {
        let v = s.link.state().vehicle.ok_or("no vehicle detected yet")?;
        Ok(mode_options(v.autopilot, v.class))
    })
}

#[tauri::command(async)]
fn alert_config(state: State<'_, AppState>, cfg: AlertConfig) -> CmdResult<()> {
    *state.alert_cfg.lock().map_err(|_| "state poisoned")? = Some(cfg.clone());
    if let Some(s) = state.session.lock().map_err(|_| "state poisoned")?.as_ref() {
        s.telemetry.set_alert_config(cfg);
    }
    Ok(())
}

/// OS text-to-speech, used when the webview has no Web Speech voices (e.g. WebKitGTK).
/// Text is passed as a process argument (no shell), so it can't inject commands.
#[tauri::command(async)]
fn speak(text: String) -> CmdResult<()> {
    let text: String = text.chars().filter(|c| !c.is_control()).take(300).collect();
    #[cfg(mobile)]
    return mobile::speak(&text).map_err(err);
    #[cfg(desktop)]
    speak_desktop(text)
}

#[cfg(desktop)]
fn speak_desktop(text: String) -> CmdResult<()> {
    let mut cmd = if cfg!(target_os = "macos") {
        let mut c = std::process::Command::new("say");
        c.arg(&text);
        c
    } else if cfg!(target_os = "windows") {
        let mut c = std::process::Command::new("powershell");
        let quoted = text.replace('\'', "''");
        c.args([
            "-NoProfile",
            "-Command",
            &format!("Add-Type -AssemblyName System.Speech; (New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak('{quoted}')"),
        ]);
        c
    } else {
        let mut c = std::process::Command::new("spd-say");
        c.arg("--").arg(&text);
        c
    };
    cmd.spawn().map(|_| ()).map_err(|e| format!("no system text-to-speech available: {e}"))
}

fn spawn_emitter(app: AppHandle) {
    let spawn = std::thread::Builder::new().name("ui-emitter".into()).spawn(move || {
        let mut last_status: Option<VehicleStatus> = None;
        let mut last_params: Option<ParamsSummary> = None;
        let mut last_param_emit = Instant::now();
        let mut last_calib: u64 = u64::MAX;
        let mut last_calib_emit = Instant::now();
        let mut last_flash: u64 = u64::MAX;
        let mut last_mission: u64 = u64::MAX;
        let mut last_telem: u64 = u64::MAX;
        let mut last_telem_emit = Instant::now();
        let mut last_mission_emit = Instant::now();
        let mut last_flash_emit = Instant::now();
        let mut garage_ctx = GarageCtx::default();
        let mut last_spectator = Instant::now();
        loop {
            std::thread::sleep(Duration::from_millis(16));
            let state = app.state::<AppState>();

            // Flasher progress (independent of any MAVLink session), ≤20 Hz.
            if last_flash_emit.elapsed() >= Duration::from_millis(50) {
                if let Ok(f) = state.flash.lock() {
                    if let Some(h) = f.as_ref() {
                        if h.version() != last_flash {
                            let snap = h.snapshot();
                            last_flash = snap.version;
                            last_flash_emit = Instant::now();
                            let _ = app.emit("flash-state", &snap);
                        }
                    }
                }
            }

            // Spectator frames, 5 Hz (only while the live view is on).
            if last_spectator.elapsed() >= Duration::from_millis(200) {
                last_spectator = Instant::now();
                let on = state.spectator.lock().map(|g| g.is_some()).unwrap_or(false);
                if on {
                    let t = state.session.lock().ok().and_then(|g| g.as_ref().map(|s| s.telemetry.snapshot()));
                    let frame = spectator_frame(&state, t.as_ref());
                    if let Ok(g) = state.spectator.lock() {
                        if let Some(srv) = g.as_ref() {
                            srv.publish(frame);
                        }
                    }
                }
            }

            let Ok(guard) = state.session.lock() else { continue };
            let Some(s) = guard.as_ref() else {
                // Session gone: close an open flight, forget the vehicle.
                if let (Some(summary), Some(vid)) = (garage_ctx.recorder.abort(now_unix()), garage_ctx.vid.clone()) {
                    save_flight(&app, &state, &vid, summary, garage_ctx.flight_params.take());
                }
                if garage_ctx.seen.is_some() {
                    garage_ctx = GarageCtx::default();
                    *state.garage_current.lock().unwrap_or_else(|e| e.into_inner()) = None;
                    let _ = app.emit("garage-changed", ());
                }
                if last_status.take().is_some() {
                    let _ = app.emit("vehicle-status", VehicleStatus::default());
                }
                last_params = None;
                last_calib = u64::MAX;
                last_mission = u64::MAX;
                last_telem = u64::MAX;
                continue;
            };

            while let Some(ev) = s.link.try_event() {
                if matches!(ev, LinkEvent::VehicleDetected(_)) {
                    s.params.request_all(); // auto-download on (re)detection
                }
                let _ = app.emit("link-event", &ev);
            }
            while let Some(ev) = s.params.try_event() {
                let _ = app.emit("param-event", &ev);
            }

            let snap = s.link.state();
            let status = VehicleStatus {
                connected: true,
                link_up: snap.link_up,
                vehicle_alive: snap.vehicle_alive(),
                vehicle: snap.vehicle.clone(),
                others: snap.others.clone(),
                fleet: snap
                    .others_live
                    .iter()
                    .map(|l| FleetMember { mode: l.info.as_ref().map(|v| mode_name(v.autopilot, v.class, v.custom_mode)).unwrap_or_default(), live: l.clone() })
                    .collect(),
                mode: snap.vehicle.as_ref().map(|v| mode_name(v.autopilot, v.class, v.custom_mode)),
                packets_rx: snap.packets_rx,
                link: Some(snap.resolved.as_ref().unwrap_or(&s.transport).describe()),
                low_bandwidth: s.transport.is_low_bandwidth() || snap.resolved.as_ref().is_some_and(|r| r.is_low_bandwidth()),
                error: if snap.link_up { None } else { snap.last_error.clone() },
            };
            if last_status.as_ref() != Some(&status) {
                let _ = app.emit("vehicle-status", &status);
                last_status = Some(status);
            }

            // Calibration: RC bars and mag progress want ~30 Hz; skip when nothing changed.
            if last_calib_emit.elapsed() >= Duration::from_millis(33) && s.calib.version() != last_calib {
                let snap = s.calib.snapshot();
                last_calib = snap.version;
                last_calib_emit = Instant::now();
                let _ = app.emit("calib-state", &snap);
            }

            // Flight telemetry for the HUD: ≤30 Hz (the HUD interpolates to 60 FPS).
            if last_telem_emit.elapsed() >= Duration::from_millis(33) && s.telemetry.version() != last_telem {
                let snap = s.telemetry.snapshot();
                last_telem = snap.version;
                last_telem_emit = Instant::now();
                let _ = app.emit("telemetry", &snap);
                garage_tick(&app, &state, s, &snap, &mut garage_ctx);
            }
            for alert in s.telemetry.drain_alerts() {
                if let Ok(mut q) = state.recent_alerts.lock() {
                    let ms = (now_unix() * 1000.0) as u64;
                    q.push_back((ms, format!("{:?}", alert.severity), alert.text.clone()));
                    while q.len() > 20 {
                        q.pop_front();
                    }
                }
                let _ = app.emit("alert", &alert);
            }

            // Mission transfer progress + vehicle position for the map, ≤10 Hz.
            if last_mission_emit.elapsed() >= Duration::from_millis(100) && s.mission.version() != last_mission {
                let snap = s.mission.snapshot();
                last_mission = snap.version;
                last_mission_emit = Instant::now();
                let _ = app.emit("mission-state", &snap);
            }

            if last_param_emit.elapsed() >= Duration::from_millis(100) {
                let summary = {
                    let st = s.params.store();
                    ParamsSummary {
                        version: st.version(),
                        count: st.len(),
                        dirty: st.dirty_count(),
                        progress: st.progress(),
                        autopilot: st.autopilot(),
                    }
                };
                if last_params.as_ref().map(|p| p.version) != Some(summary.version) && summary.progress.complete {
                    // Battery capacity and cruise speed come from parameters.
                    let (cap, cruise) = energy_from_params(&s.params.store());
                    s.telemetry.set_battery_capacity(capacity_for(&state, garage_ctx.vid.as_deref(), cap));
                    garage_ctx.snapshot_pending = true;
                    // Motor outputs + frame geometry for the after-landing motor analysis.
                    let map = {
                        let st = s.params.store();
                        let px4 = st.autopilot() == Autopilot::Px4;
                        gcs_core::core::telemetry::analysis::motor_map(px4, &|n| st.value_f64(n))
                    };
                    s.telemetry.set_motor_map(map);
                    let user = state.energy_cfg.lock().ok().and_then(|g| *g);
                    if let (None, Some(cruise)) = (user, cruise) {
                        s.telemetry.set_energy_config(EnergyConfig { cruise_mps: cruise.clamp(1.0, 30.0), ..EnergyConfig::default() });
                    }
                }
                if last_params.as_ref() != Some(&summary) {
                    let _ = app.emit("params-changed", &summary);
                    last_params = Some(summary);
                    last_param_emit = Instant::now();
                }
            }
        }
    });
    if let Err(e) = spawn {
        log::error!("failed to start ui-emitter: {e}");
    }
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    let _ = env_logger::try_init();
    tauri::Builder::default()
        .plugin(tauri_plugin_dialog::init())
        .plugin(tauri_plugin_gcs_android::init())
        .manage(AppState::default())
        .register_asynchronous_uri_scheme_protocol("tiles", |_ctx, request, responder| {
            // Disk/network I/O off the webview's thread.
            let uri = request.uri().clone();
            std::thread::spawn(move || responder.respond(serve_tile(&uri)));
        })
        .setup(|app| {
            let dir = app.path().app_cache_dir().map(|d| d.join("tiles")).unwrap_or_else(|_| std::env::temp_dir().join("gcs-tiles"));
            let _ = TILES.set(Arc::new(TileCache::new(dir)));
            let _ = TLOG_DIR.set(app.path().app_data_dir().map(|d| d.join("tlogs")).unwrap_or_else(|_| std::env::temp_dir().join("gcs-tlogs")));
            let gdir = app.path().app_data_dir().map(|d| d.join("garage")).unwrap_or_else(|_| std::env::temp_dir().join("gcs-garage"));
            *app.state::<AppState>().garage.lock().unwrap_or_else(|e| e.into_inner()) = Some(Garage::open(gdir));
            #[cfg(mobile)]
            mobile::init(app.handle());
            spawn_emitter(app.handle().clone());
            if std::env::var("GCS_BACKEND").is_ok_and(|b| b == "sim") {
                // Demo mode: connect to the simulated vehicle at once (no click, no hardware).
                let state = app.state::<AppState>();
                if let Err(e) = start_session(&state, TransportConfig::udp_default(), true, None) {
                    log::error!("simulator start failed: {e}");
                } else if std::env::var("GCS_SIM_DEMO").is_ok() {
                    spawn_sim_demo(app.handle().clone());
                }
            }
            Ok(())
        })
        .invoke_handler(tauri::generate_handler![
            list_serial_ports,
            list_ports,
            ble_scan,
            auto_connect,
            auto_connect_cancel,
            vehicle_action,
            energy_config,
            mission_estimate,
            terrain_check,
            spectator_start,
            spectator_stop,
            spectator_status,
            garage_state,
            garage_flights,
            garage_update_vehicle,
            garage_mark_done,
            garage_set_reminders,
            garage_add_battery,
            garage_update_battery,
            garage_select_battery,
            garage_snapshots,
            connect,
            select_vehicle,
            connect_sim,
            disconnect,
            geo_download,
            geo_upload,
            geo_clear,
            video_show,
            video_hide,
            video_status,
            traffic_list,
            payload,
            console_open,
            console_send,
            console_read,
            console_clear,
            motor_test,
            inspector_list,
            inspector_message,
            inspector_clear,
            log_list,
            log_state,
            log_download,
            log_cancel,
            tlog_list,
            tlog_replay,
            tlog_delete,
            tlog_export,
            log_erase,
            dflog_open,
            dflog_series,
            dflog_events,
            dflog_params,
            dflog_analyze,
            dflog_export,
            dflog_close,
            dflog_fft_sources,
            dflog_fft,
            tuning_stream,
            tuning_samples,
            param_request_all,
            param_rows,
            param_stage,
            param_discard,
            param_commit,
            param_read,
            param_load_file,
            param_save_file,
            param_diff,
            param_load_metadata,
            param_write,
            p2_set_mode,
            p2_mode,
            p2_info,
            p2_refresh,
            p2_command,
            p2_set_frame,
            p2_set_rc_type,
            p2_set_battery,
            p2_calibrate_battery,
            p2_set_gains,
            p2_set_fly_feeling,
            p2_set_return_height,
            calib_command,
            calib_state,
            calib_mag_points,
            setup_info,
            calibration_check,
            rc_save,
            flash_inspect,
            flash_start,
            flash_cancel,
            flash_state,
            mission_upload,
            mission_download,
            mission_clear,
            mission_set_current,
            mission_downloaded,
            mission_state,
            mission_stream,
            survey_generate,
            plan_save,
            plan_load,
            file_read_bytes,
            sik_read,
            sik_apply,
            ftp_list,
            ftp_download,
            ftp_upload,
            ftp_delete,
            ftp_mkdir,
            ftp_progress,
            ftp_cancel,
            dronecan_enable,
            dronecan_state,
            dronecan_info,
            dronecan_params,
            dronecan_set_param,
            dronecan_save,
            dronecan_restart,
            dronecan_update_firmware,
            dronecan_cancel_update,
            tiles_estimate,
            tiles_prefetch,
            tiles_cancel,
            telemetry_state,
            vehicle_arm,
            vehicle_operate,
            vehicle_set_mode,
            flight_modes,
            alert_config,
            speak,
        ])
        .run(tauri::generate_context!())
        .expect("error while running GCS");
}
