//! Simulated vehicle: a second `VehicleBackend` that speaks no protocol at all.
//!
//! It exists to prove (and keep proving, in the tests below) that the shell and every service
//! boundary really are protocol-neutral: nothing here touches MAVLink, a transport or a socket, yet
//! it fills the same `VehicleSession` the MAVLink backend does. It is also a demo mode: the whole UI
//! runs against it with no hardware (`GCS_BACKEND=sim` in the desktop shell).
//!
//! The vehicle is a point-mass multirotor: it climbs, flies to targets, returns home, lands and
//! drains a battery. Parameters, missions and the console behave like a tiny in-memory autopilot;
//! calibration, logs, geofence, tuning and traffic are inert.
use crate::core::mavlink::{Autopilot, LinkEvent, VehicleClass, VehicleInfo};
use crate::core::session::{OpenOptions, VehicleBackend, VehicleCommands, VehicleLink, VehicleSession};
use crate::core::telemetry::flight::Nav;
use crate::core::telemetry::readiness::Level;
use crate::core::telemetry::{
    Alert, AlertConfig, EnergyConfig, FlightAction, FlightTelemetry, HealthReport, Identity, MotorMap, Readiness, VehicleState,
};
use crate::core::telemetry::energy::EnergyState;
use crate::core::transport::TransportConfig;
use crate::core::vehicle::FlightService;
use crate::services::calibration::{CalCommand, CalibSnapshot, CalibrationClient, RcMap};
use crate::services::console::{ConsoleClient, ConsoleRead};
use crate::services::geo::{GeoClient, GeoKind};
use crate::services::inspector::{InspectorClient, InspectorRow};
use crate::services::logs::{LogClient, LogSnapshot};
use crate::services::mission::protocol::{TransferKind, TransferResult, VehiclePos};
use crate::services::mission::{GeoPoint, MissionClient, MissionItem, MissionSnapshot, Plan};
use crate::services::param::store::DownloadProgress;
use crate::services::param::{ParamClient, ParamError, ParamEvent, ParamMetaDb, ParamStore, ParamType, ParamValue};
use crate::services::traffic::{Aircraft, TrafficClient};
use crate::services::tuning::{AxisData, TuningClient};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

const RESERVE_PCT: f32 = 20.0;
const CAPACITY_MAH: f32 = 5200.0;
const BURN_PCT_PER_S: f32 = 0.04;
const CRUISE_MPS: f32 = 8.0;

/// Mode table of the simulated autopilot: (id, name).
const MODES: [(u32, &str); 7] = [(0, "STABILIZE"), (3, "AUTO"), (4, "GUIDED"), (5, "LOITER"), (6, "RTL"), (9, "LAND"), (16, "POSHOLD")];
fn mode_id(name: &str) -> u32 {
    MODES.iter().find(|m| m.1 == name).map_or(0, |m| m.0)
}

pub struct SimBackend {
    pub home: (f64, f64),
    /// Simulation speed-up (tests run faster than real time).
    pub speed: f32,
}

impl Default for SimBackend {
    fn default() -> Self {
        Self { home: (23.8103, 90.4125), speed: 1.0 }
    }
}

struct SimState {
    lat: f64,
    lon: f64,
    alt: f32,
    heading: f32,
    groundspeed: f32,
    climb: f32,
    armed: bool,
    mode: &'static str,
    battery_pct: f32,
    flight_time: f64,
    target_xy: Option<(f64, f64)>,
    target_alt: f32,
    /// AUTO: waypoints (lat, lon, metres above home) of the uploaded mission, and the one being flown.
    mission: Vec<(f64, f64, f32)>,
    mission_idx: usize,
    /// AUTO waits for this height before heading for the first waypoint.
    takeoff_alt: f32,
    home: (f64, f64),
    version: u64,
    packets: u64,
}

type Shared = Arc<Mutex<SimState>>;
fn lock(s: &Shared) -> MutexGuard<'_, SimState> {
    s.lock().unwrap_or_else(|e| e.into_inner())
}

/// Metres east/north of `from` to `to` (flat-earth: fine over a flying field).
fn offset_m(from: (f64, f64), to: (f64, f64)) -> (f64, f64) {
    let dy = (to.0 - from.0) * 111_320.0;
    let dx = (to.1 - from.1) * 111_320.0 * from.0.to_radians().cos();
    (dx, dy)
}

impl SimState {
    fn dist_bearing(&self, to: (f64, f64)) -> (f32, f32) {
        let (dx, dy) = offset_m((self.lat, self.lon), to);
        (dx.hypot(dy) as f32, (dx.atan2(dy).to_degrees() as f32).rem_euclid(360.0))
    }

    fn step(&mut self, dt: f32) {
        self.version += 1;
        if !self.armed {
            self.climb = 0.0;
            self.groundspeed = 0.0;
            return;
        }
        self.flight_time += dt as f64;
        self.battery_pct = (self.battery_pct - BURN_PCT_PER_S * dt).max(0.0);
        // vertical: proportional approach, capped like a real climb/descent rate
        self.climb = ((self.target_alt - self.alt) * 0.8).clamp(-3.0, 2.5);
        self.alt = (self.alt + self.climb * dt).max(0.0);
        // AUTO: fly the uploaded waypoints in order, then come home
        if self.mode == "AUTO" && !self.mission.is_empty() && self.alt >= self.takeoff_alt - 1.5 {
            if let Some(&(lat, lon, alt)) = self.mission.get(self.mission_idx) {
                self.target_xy = Some((lat, lon));
                self.target_alt = alt;
                if self.dist_bearing((lat, lon)).0 <= 2.0 {
                    self.mission_idx += 1;
                }
            } else {
                self.mode = "RTL";
                self.target_xy = Some(self.home);
            }
        }
        // horizontal
        self.groundspeed = 0.0;
        if let Some(t) = self.target_xy {
            let (d, brg) = self.dist_bearing(t);
            if d > 1.5 {
                let speed = (d * 0.6).clamp(1.0, CRUISE_MPS);
                let turn = (brg - self.heading + 540.0).rem_euclid(360.0) - 180.0;
                self.heading = (self.heading + turn.clamp(-90.0 * dt, 90.0 * dt)).rem_euclid(360.0);
                let step = (speed * dt) as f64;
                let rad = (self.heading as f64).to_radians();
                self.lat += step * rad.cos() / 111_320.0;
                self.lon += step * rad.sin() / (111_320.0 * self.lat.to_radians().cos());
                self.groundspeed = speed;
            } else if self.mode == "RTL" {
                // arrived home: come down
                self.mode = "LAND";
                self.target_xy = None;
                self.target_alt = 0.0;
            }
        }
        if self.mode == "LAND" && self.alt <= 0.15 {
            self.alt = 0.0;
            self.armed = false;
            self.mode = "STABILIZE";
            self.target_xy = None;
        }
    }

    fn telemetry(&self) -> FlightTelemetry {
        let home = self.home;
        let (dist_home, _) = self.dist_bearing(home);
        let (wp_dist, brg) = self.target_xy.map_or((0.0, 0.0), |t| self.dist_bearing(t));
        let pct = self.battery_pct;
        let cost = dist_home / CRUISE_MPS / 60.0 * (BURN_PCT_PER_S * 60.0);
        let margin = pct - RESERVE_PCT - cost;
        let mut t = FlightTelemetry {
            version: self.version,
            alive: true,
            roll: if self.armed { (self.flight_time as f32).sin() * 2.0 + self.groundspeed * 0.4 } else { 0.0 },
            pitch: -self.groundspeed * 0.8,
            heading: self.heading,
            groundspeed: self.groundspeed,
            climb: self.climb,
            alt_rel: self.alt,
            alt_amsl: self.alt + 8.0,
            throttle: if self.armed { (45.0 + self.climb * 6.0).clamp(0.0, 100.0) } else { 0.0 },
            lat: self.lat,
            lon: self.lon,
            rssi: Some(90),
            armed: self.armed,
            mode: self.mode.to_string(),
            custom_mode: mode_id(self.mode),
            system_status: if self.armed { "ACTIVE" } else { "STANDBY" }.into(),
            nav: Nav { valid: self.target_xy.is_some(), wp_dist, target_bearing: brg, nav_bearing: brg, alt_error: self.target_alt - self.alt },
            flight_time_s: self.flight_time,
            readiness: Readiness {
                level: if self.armed { Level::Flying } else { Level::Ready },
                headline: if self.armed { "In flight (simulator)".into() } else { "Ready to fly (simulator)".into() },
                checks: Vec::new(),
            },
            health: HealthReport { score: Some(95), grade: "Good".into(), items: Vec::new() },
            identity: Some(Identity { uid: 0, firmware: "sim 1.0".into(), board_version: 0 }),
            ..Default::default()
        };
        t.gps.fix = 3;
        t.gps.sats = Some(16);
        t.gps.hdop = Some(0.7);
        t.battery.remaining = Some(pct.round() as u8);
        t.battery.voltage = Some(13.2 + 3.0 * pct / 100.0);
        t.battery.current = Some(if self.armed { 8.0 + self.groundspeed } else { 0.4 });
        t.battery.consumed_mah = Some((100.0 - pct) / 100.0 * CAPACITY_MAH);
        t.energy.state = if !self.armed { EnergyState::Unknown } else if margin <= 0.0 { EnergyState::ReturnNow } else if margin < 10.0 { EnergyState::ReturnSoon } else { EnergyState::Ok };
        t.energy.home = Some(home);
        t.energy.dist_home_m = Some(dist_home);
        t.energy.capacity_mah = Some(CAPACITY_MAH);
        if self.armed {
            t.energy.burn_pct_min = Some(BURN_PCT_PER_S * 60.0);
            t.energy.time_left_s = Some(((pct - RESERVE_PCT) / BURN_PCT_PER_S).max(0.0));
            t.energy.return_time_s = Some(dist_home / CRUISE_MPS);
            t.energy.return_cost_pct = Some(cost);
            t.energy.margin_pct = Some(margin);
            t.energy.return_range_m = Some(((pct - RESERVE_PCT).max(0.0) / (BURN_PCT_PER_S * 60.0)) * 60.0 * CRUISE_MPS / 2.0);
        }
        t
    }
}

/// Stops the simulation thread when the session is dropped.
struct Ticker(Arc<AtomicBool>);
impl Drop for Ticker {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Release);
    }
}

impl VehicleBackend for SimBackend {
    fn open(&self, _transport: &TransportConfig, opts: OpenOptions) -> std::io::Result<VehicleSession> {
        let state: Shared = Arc::new(Mutex::new(SimState {
            lat: self.home.0,
            lon: self.home.1,
            alt: 0.0,
            heading: 0.0,
            groundspeed: 0.0,
            climb: 0.0,
            armed: false,
            mode: "STABILIZE",
            battery_pct: 100.0,
            flight_time: 0.0,
            target_xy: None,
            target_alt: 0.0,
            mission: Vec::new(),
            mission_idx: 0,
            takeoff_alt: 0.0,
            home: self.home,
            version: 1,
            packets: 0,
        }));
        let stop = Arc::new(AtomicBool::new(false));
        {
            let (state, stop, speed) = (state.clone(), stop.clone(), self.speed);
            thread::Builder::new().name("gcs-sim".into()).spawn(move || {
                let dt = 0.05;
                while !stop.load(Ordering::Acquire) {
                    thread::sleep(Duration::from_millis(50));
                    lock(&state).step(dt * speed);
                }
            })?;
        }
        let mut store = ParamStore::new(Autopilot::ArduPilot);
        store.set_meta(opts.meta);
        let info = VehicleInfo {
            system_id: 1,
            component_id: 1,
            autopilot: Autopilot::ArduPilot,
            vehicle_type: "Simulated quadrotor".into(),
            class: VehicleClass::Copter,
            armed: false,
            custom_mode: 0,
        };
        Ok(VehicleSession {
            telemetry: Box::new(SimFlight { state: state.clone(), _ticker: Ticker(stop) }),
            params: Box::new(SimParams { store: Mutex::new(store), events: Mutex::new(VecDeque::new()) }),
            calib: Box::new(Inert),
            mission: Box::new(SimMission { state: state.clone(), inner: Mutex::new(MissionMem::default()) }),
            tuning: Box::new(Inert),
            logs: Box::new(Inert),
            inspector: Box::new(Inert),
            ftp: None,
            dronecan: None,
            p2: None,
            geo: Arc::new(Inert),
            console: Box::new(SimConsole(Mutex::new(String::new()))),
            traffic: Box::new(Inert),
            link: Box::new(SimLink { state, events: Mutex::new(VecDeque::from([LinkEvent::Connected, LinkEvent::VehicleDetected(info.clone())])), info }),
            commands: Box::new(SimCommands),
            _keep_alive: Box::new(()),
        })
    }
}

// ---------- flight ----------

struct SimFlight {
    state: Shared,
    _ticker: Ticker,
}

impl FlightService for SimFlight {
    fn snapshot(&self) -> FlightTelemetry {
        lock(&self.state).telemetry()
    }
    fn version(&self) -> u64 {
        lock(&self.state).version
    }
    fn drain_alerts(&self) -> Vec<Alert> {
        Vec::new()
    }
    fn arm(&self, arm: bool) {
        let mut s = lock(&self.state);
        if arm {
            s.armed = true;
        } else if s.alt < 1.0 {
            s.armed = false; // like a real autopilot: no disarming in the air
        }
    }
    fn set_mode(&self, custom_mode: u32) {
        let mut s = lock(&self.state);
        if let Some((_, name)) = MODES.iter().find(|m| m.0 == custom_mode) {
            s.mode = name;
            if matches!(*name, "LOITER" | "POSHOLD") {
                s.target_xy = None;
                s.target_alt = s.alt;
            }
        }
    }
    fn action(&self, a: FlightAction) {
        let mut s = lock(&self.state);
        match a {
            FlightAction::Takeoff { alt } | FlightAction::StartMission { alt } => {
                s.armed = true;
                s.takeoff_alt = alt;
                s.mission_idx = 0;
                s.mode = if matches!(a, FlightAction::StartMission { .. }) { "AUTO" } else { "GUIDED" };
                s.target_alt = alt;
                s.target_xy = None;
            }
            FlightAction::ReturnHome => {
                s.mode = "RTL";
                s.target_alt = s.alt.max(10.0);
                s.target_xy = Some(s.home);
            }
            FlightAction::Land => {
                s.mode = "LAND";
                s.target_alt = 0.0;
                s.target_xy = None;
            }
            FlightAction::Pause => {
                s.mode = "LOITER";
                s.target_alt = s.alt;
                s.target_xy = None;
            }
            FlightAction::Resume => s.mode = "AUTO",
            FlightAction::GoTo { lat, lon, alt } => {
                s.mode = "GUIDED";
                s.target_xy = Some((lat, lon));
                if let Some(a) = alt {
                    s.target_alt = a;
                }
            }
        }
    }
    fn set_energy_config(&self, _cfg: EnergyConfig) {}
    fn set_motor_map(&self, _map: Option<MotorMap>) {}
    fn set_battery_capacity(&self, _mah: Option<f32>) {}
    fn set_alert_config(&self, _cfg: AlertConfig) {}
}

// ---------- link + commands ----------

struct SimLink {
    state: Shared,
    info: VehicleInfo,
    events: Mutex<VecDeque<LinkEvent>>,
}

impl VehicleLink for SimLink {
    fn state(&self) -> VehicleState {
        let mut s = lock(&self.state);
        s.packets += 25;
        let mut info = self.info.clone();
        info.armed = s.armed;
        info.custom_mode = mode_id(s.mode);
        VehicleState { link_up: true, vehicle: Some(info), last_heartbeat: Some(Instant::now()), packets_rx: s.packets, resolved: None, last_error: None, others: Vec::new(), others_live: Vec::new(), p2_link: false }
    }
    fn try_event(&self) -> Option<LinkEvent> {
        self.events.lock().unwrap_or_else(|e| e.into_inner()).pop_front()
    }
}

struct SimCommands;
impl VehicleCommands for SimCommands {
    fn gimbal(&self, _pitch: f32, _yaw: f32) -> Result<(), String> {
        Ok(())
    }
    fn photo(&self) -> Result<(), String> {
        Ok(())
    }
    fn photo_interval(&self, _seconds: f32, _count: u16) -> Result<(), String> {
        Ok(())
    }
    fn stop_photos(&self) -> Result<(), String> {
        Ok(())
    }
    fn video(&self, _start: bool) -> Result<(), String> {
        Ok(())
    }
    fn motor_test(&self, _motor: u8, _percent: f32, _seconds: f32, _count: u8) -> Result<(), String> {
        Ok(())
    }
    fn reboot_to_bootloader(&self) -> Result<(), String> {
        Err("the simulator has no bootloader".into())
    }
    fn operate(&self, op: crate::core::ops::VehicleOp) -> Result<String, String> {
        op.validate()?;
        Ok("accepted (simulator)".into())
    }
}

// ---------- parameters ----------

struct SimParams {
    store: Mutex<ParamStore>,
    events: Mutex<VecDeque<ParamEvent>>,
}

impl SimParams {
    fn push(&self, e: ParamEvent) {
        self.events.lock().unwrap_or_else(|e| e.into_inner()).push_back(e);
    }
}

impl ParamClient for SimParams {
    fn request_all(&self) {
        let list: [(&str, ParamValue, ParamType); 8] = [
            ("SYSID_THISMAV", ParamValue::Int(1), ParamType::U8),
            ("ARMING_CHECK", ParamValue::Int(1), ParamType::I32),
            ("BATT_CAPACITY", ParamValue::Int(5200), ParamType::I32),
            ("RTL_ALT", ParamValue::Int(1500), ParamType::I32),
            ("WPNAV_SPEED", ParamValue::Int(500), ParamType::I32),
            ("ANGLE_MAX", ParamValue::Int(3000), ParamType::I32),
            ("FENCE_ENABLE", ParamValue::Int(0), ParamType::I8),
            ("ATC_RAT_RLL_P", ParamValue::Float(0.135), ParamType::F32),
        ];
        let mut st = self.store.lock().unwrap_or_else(|e| e.into_inner());
        st.begin_download(Autopilot::ArduPilot);
        for (i, (name, v, ty)) in list.iter().enumerate() {
            st.upsert((*name).into(), *v, *ty, Some(i as u16));
        }
        st.set_progress(DownloadProgress { received: list.len(), total: Some(list.len()), active: false, complete: true });
        drop(st);
        self.push(ParamEvent::DownloadComplete { received: list.len() });
    }
    fn read(&self, name: &str) -> Result<(), ParamError> {
        let known = self.store().get(name).is_some();
        if known {
            self.push(ParamEvent::ReadOk { name: name.into() });
            Ok(())
        } else {
            Err(ParamError::Unknown(name.into()))
        }
    }
    fn write(&self, name: &str, value: ParamValue) -> Result<(), ParamError> {
        let mut st = self.store();
        let ptype = st.get(name).ok_or_else(|| ParamError::Unknown(name.into()))?.ptype;
        let v = ParamValue::from_f64(value.as_f64(), ptype)?;
        st.upsert(name.into(), v, ptype, None);
        st.write_ok(name, v);
        drop(st);
        self.push(ParamEvent::WriteOk { name: name.into() });
        Ok(())
    }
    fn commit(&self) {
        let mut st = self.store();
        let pending: Vec<(String, ParamValue)> = st.pending().map(|(k, v)| (k.clone(), *v)).collect();
        for (name, v) in &pending {
            if let Some(ptype) = st.get(name).map(|p| p.ptype) {
                st.mark_writing(name);
                st.upsert(name.clone(), *v, ptype, None);
                st.write_ok(name, *v);
            }
        }
        drop(st);
        for (name, _) in pending {
            self.push(ParamEvent::WriteOk { name });
        }
    }
    fn store(&self) -> MutexGuard<'_, ParamStore> {
        self.store.lock().unwrap_or_else(|e| e.into_inner())
    }
    fn set_meta(&self, meta: Arc<ParamMetaDb>) {
        self.store().set_meta(meta);
    }
    fn try_event(&self) -> Option<ParamEvent> {
        self.events.lock().unwrap_or_else(|e| e.into_inner()).pop_front()
    }
}

// ---------- mission ----------

#[derive(Default)]
struct MissionMem {
    snap: MissionSnapshot,
    plan: Plan,
    downloaded: Option<Plan>,
}

struct SimMission {
    state: Shared,
    inner: Mutex<MissionMem>,
}

impl SimMission {
    fn finish(&self, kind: TransferKind, message: String, n: usize, f: impl FnOnce(&mut MissionMem)) {
        let mut m = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        f(&mut m);
        m.snap.version += 1;
        m.snap.result_seq += 1;
        m.snap.done = n;
        m.snap.total = n;
        m.snap.last = Some(TransferResult { kind, ok: true, message });
    }
}

impl MissionClient for SimMission {
    fn upload(&self, plan: Plan) {
        let n = plan.items.len();
        // waypoints with a position (command 16 = waypoint, 22 = takeoff) become the AUTO route
        let route: Vec<(f64, f64, f32)> = plan.items.iter().filter(|i| matches!(i.command, 16 | 22) && (i.lat != 0.0 || i.lon != 0.0)).map(|i| (i.lat, i.lon, i.alt)).collect();
        {
            let mut s = lock(&self.state);
            s.mission = route;
            s.mission_idx = 0;
        }
        self.finish(TransferKind::Upload, format!("Uploaded {n} items (simulated)"), n, |m| m.plan = plan);
    }
    fn download(&self) {
        let n = self.inner.lock().unwrap_or_else(|e| e.into_inner()).plan.items.len();
        self.finish(TransferKind::Download, format!("Downloaded {n} items (simulated)"), n, |m| {
            m.downloaded = Some(m.plan.clone());
            m.snap.download_seq += 1;
        });
    }
    fn clear(&self) {
        self.finish(TransferKind::Clear, "Mission cleared (simulated)".into(), 0, |m| m.plan = Plan::default());
    }
    fn set_current(&self, index: u16) {
        self.finish(TransferKind::SetCurrent, format!("Current item {index} (simulated)"), 0, |m| m.snap.current = Some(index));
    }
    fn stream(&self, _on: bool) {}
    fn snapshot(&self) -> MissionSnapshot {
        let mut snap = self.inner.lock().unwrap_or_else(|e| e.into_inner()).snap.clone();
        let s = lock(&self.state);
        snap.version += s.version; // moves with the vehicle, so the shell keeps redrawing it
        if s.mode == "AUTO" && !s.mission.is_empty() {
            snap.current = Some(s.mission_idx.min(s.mission.len() - 1) as u16);
            snap.reached = s.mission_idx.checked_sub(1).map(|i| i as u16);
        }
        snap.vehicle = Some(VehiclePos { lat: s.lat, lon: s.lon, alt_rel: s.alt, alt_amsl: s.alt + 8.0, heading: s.heading });
        snap.home = Some(GeoPoint { lat: s.home.0, lon: s.home.1, alt: 8.0 });
        snap
    }
    fn version(&self) -> u64 {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).snap.version + lock(&self.state).version
    }
    fn downloaded(&self) -> Option<Plan> {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).downloaded.clone()
    }
}

// ---------- console ----------

struct SimConsole(Mutex<String>);
impl ConsoleClient for SimConsole {
    fn open(&self) {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).push_str("simulator console\n");
    }
    fn close(&self) {}
    fn send(&self, line: &str) -> Result<(), String> {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).push_str(&format!("> {line}\nunknown command (simulator)\n"));
        Ok(())
    }
    fn read(&self, from: usize) -> ConsoleRead {
        let s = self.0.lock().unwrap_or_else(|e| e.into_inner());
        ConsoleRead { next: s.len(), text: s.get(from..).unwrap_or("").to_string() }
    }
    fn clear(&self) {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).clear();
    }
}

// ---------- the services the simulator does not model ----------

struct Inert;

impl CalibrationClient for Inert {
    fn send(&self, _cmd: CalCommand) {}
    fn version(&self) -> u64 {
        0
    }
    fn snapshot(&self) -> CalibSnapshot {
        CalibSnapshot::default()
    }
    fn mag_points(&self, _from: usize) -> Vec<[f32; 3]> {
        Vec::new()
    }
    fn rc_param_writes(&self, _map: RcMap) -> Result<Vec<(String, u16)>, String> {
        Err("radio calibration is not available in the simulator".into())
    }
}
impl LogClient for Inert {
    fn snapshot(&self) -> LogSnapshot {
        LogSnapshot::default()
    }
    fn cancel(&self) {}
    fn list(&self) -> Result<(), String> {
        Ok(())
    }
    fn download(&self, _id: u16, _sink: Box<dyn FnOnce(Vec<u8>) -> Result<(), String> + Send>) -> Result<(), String> {
        Err("the simulator has no logs".into())
    }
    fn erase_all(&self) -> Result<(), String> {
        Ok(())
    }
}
impl InspectorClient for Inert {
    fn snapshot(&self) -> Vec<InspectorRow> {
        Vec::new()
    }
    fn message(&self, _sys: u8, _comp: u8, _id: u32) -> Option<serde_json::Value> {
        None
    }
    fn clear(&self) {}
}
impl GeoClient for Inert {
    fn download(&self, _kind: GeoKind) -> Result<Vec<MissionItem>, String> {
        Ok(Vec::new())
    }
    fn upload(&self, _kind: GeoKind, _items: &[MissionItem]) -> Result<(), String> {
        Ok(())
    }
    fn clear(&self, _kind: GeoKind) -> Result<(), String> {
        Ok(())
    }
}
impl TuningClient for Inert {
    fn set_stream(&self, _hz: f32) -> Result<(), String> {
        Ok(())
    }
    fn samples(&self, _axis: &str, _since: f32) -> AxisData {
        AxisData::default()
    }
    fn clear(&self) {}
}
impl TrafficClient for Inert {
    fn list(&self) -> Vec<Aircraft> {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::telemetry::StreamProfile;

    /// The whole point: only the *traits* are named below; no MAVLink type appears.
    fn open_sim(speed: f32) -> VehicleSession {
        let backend: Box<dyn VehicleBackend> = Box::new(SimBackend { speed, ..Default::default() });
        backend
            .open(&TransportConfig::Udp { bind: "0.0.0.0:14550".into() }, OpenOptions { meta: Arc::new(ParamMetaDb::default()), profile: StreamProfile::Normal, record_dir: None, vehicle_id: None })
            .expect("sim opens")
    }

    fn wait(what: &str, mut cond: impl FnMut() -> bool) {
        let end = Instant::now() + Duration::from_secs(8);
        while Instant::now() < end {
            if cond() {
                return;
            }
            thread::sleep(Duration::from_millis(20));
        }
        panic!("timed out waiting for: {what}");
    }

    #[test]
    fn link_reports_a_live_vehicle() {
        let v = open_sim(1.0);
        let st = v.link.state();
        assert!(st.link_up && st.vehicle_alive());
        let info = st.vehicle.expect("vehicle");
        assert_eq!((info.autopilot, info.class), (Autopilot::ArduPilot, VehicleClass::Copter));
        assert!(matches!(v.link.try_event(), Some(LinkEvent::Connected)));
        assert!(matches!(v.link.try_event(), Some(LinkEvent::VehicleDetected(_))));
        assert!(v.link.try_event().is_none());
    }

    #[test]
    fn flies_a_sortie_through_the_flight_trait() {
        let v = open_sim(12.0);
        let f = &v.telemetry;
        assert!(!f.snapshot().armed);
        f.action(FlightAction::Takeoff { alt: 20.0 });
        wait("climb to 19 m", || f.snapshot().alt_rel > 19.0);
        let t = f.snapshot();
        assert!(t.armed && t.mode == "GUIDED");
        // fly ~110 m north, then come home on its own and land
        f.action(FlightAction::GoTo { lat: t.lat + 0.001, lon: t.lon, alt: None });
        wait("reach the target", || f.snapshot().energy.dist_home_m.unwrap_or(0.0) > 100.0);
        f.action(FlightAction::ReturnHome);
        wait("be back and disarmed", || {
            let t = f.snapshot();
            !t.armed && t.alt_rel == 0.0
        });
        let t = f.snapshot();
        assert!(t.energy.dist_home_m.unwrap() < 3.0, "landed at home");
        assert!(t.battery.remaining.unwrap() < 100, "the flight cost battery");
        assert!(f.version() > 1);
    }

    #[test]
    fn arm_is_refused_in_the_air_like_a_real_autopilot() {
        let v = open_sim(12.0);
        v.telemetry.action(FlightAction::Takeoff { alt: 10.0 });
        wait("climb", || v.telemetry.snapshot().alt_rel > 5.0);
        v.telemetry.arm(false);
        assert!(v.telemetry.snapshot().armed);
    }

    #[test]
    fn parameters_download_edit_and_commit() {
        let v = open_sim(1.0);
        v.params.request_all();
        assert!(v.params.store().progress().complete && v.params.store().len() > 0);
        assert!(matches!(v.params.try_event(), Some(ParamEvent::DownloadComplete { .. })));
        v.params.store().stage_str("RTL_ALT", "2500").expect("stage");
        assert_eq!(v.params.store().dirty_count(), 1);
        v.params.commit();
        assert_eq!(v.params.store().dirty_count(), 0);
        assert_eq!(v.params.store().value_f64("RTL_ALT"), Some(2500.0));
        assert!(matches!(v.params.try_event(), Some(ParamEvent::WriteOk { name }) if name == "RTL_ALT"));
        assert!(v.params.write("NO_SUCH_PARAM", ParamValue::Int(1)).is_err());
    }

    #[test]
    fn mission_round_trips() {
        let v = open_sim(1.0);
        let plan = Plan { home: None, items: vec![MissionItem::new(16), MissionItem::new(21)] };
        v.mission.upload(plan.clone());
        let s = v.mission.snapshot();
        assert!(s.last.as_ref().is_some_and(|r| r.ok && r.kind == TransferKind::Upload) && s.result_seq == 1);
        v.mission.download();
        assert_eq!(v.mission.downloaded(), Some(plan));
        v.mission.set_current(1);
        assert_eq!(v.mission.snapshot().current, Some(1));
        v.mission.clear();
        v.mission.download();
        assert_eq!(v.mission.downloaded().map(|p| p.items.len()), Some(0));
        let v1 = v.mission.version();
        thread::sleep(Duration::from_millis(120));
        assert!(v.mission.version() >= v1);
    }

    #[test]
    fn auto_mission_flies_the_waypoints_then_returns() {
        let v = open_sim(12.0);
        let (lat, lon) = (v.telemetry.snapshot().lat, v.telemetry.snapshot().lon);
        let wp = |dlat: f64, dlon: f64| MissionItem { lat: lat + dlat, lon: lon + dlon, alt: 25.0, ..MissionItem::new(16) };
        v.mission.upload(Plan { home: None, items: vec![wp(0.0006, 0.0), wp(0.0006, 0.0006)] });
        v.telemetry.action(FlightAction::StartMission { alt: 25.0 });
        wait("reach waypoint 2", || v.mission.snapshot().current == Some(1));
        let far = v.telemetry.snapshot().energy.dist_home_m.unwrap();
        assert!(far > 40.0, "left home for the route ({far} m)");
        wait("finish the route and land at home", || {
            let t = v.telemetry.snapshot();
            !t.armed && t.alt_rel == 0.0
        });
        assert!(v.telemetry.snapshot().energy.dist_home_m.unwrap() < 3.0);
    }

    #[test]
    fn console_commands_and_unmodelled_services_are_safe() {
        let v = open_sim(1.0);
        v.console.send("status").unwrap();
        let r = v.console.read(0);
        assert!(r.text.contains("> status") && r.next == r.text.len());
        assert!(v.commands.gimbal(-45.0, 0.0).is_ok() && v.commands.reboot_to_bootloader().is_err());
        assert!(v.logs.download(1, Box::new(|_| Ok(()))).is_err());
        assert!(v.traffic.list().is_empty() && v.inspector.snapshot().is_empty());
        assert!(v.geo.download(GeoKind::Fence).unwrap().is_empty());
    }
}
