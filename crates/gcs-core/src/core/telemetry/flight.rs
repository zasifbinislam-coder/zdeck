//! Flight telemetry worker (`gcs-telemetry` thread): parses the messages the HUD and info bar
//! need into one `FlightTelemetry` snapshot, runs the alert engine, and sends vehicle control
//! commands (arm/disarm, set mode) with ACK tracking.
//!
//! The UI never sees raw MAVLink rates: the desktop shell polls the snapshot version and emits
//! at most 30 Hz; the HUD interpolates to 60 FPS on its own.
use super::alerts::{Alert, AlertConfig, AlertEngine, AlertKind, Severity};
use super::analysis::{FlightAnalysis, FlightAnalyzer, MotorMap, Sample};
use super::energy::{Energy, EnergyConfig, EnergyMonitor};
use super::health::{HealthMonitor, HealthReport};
use super::readiness::{self, Readiness, SensorHealth};
use crate::core::mavlink::command::{command_int, command_long, is_success, set_message_interval, CommandTracker};
use crate::core::mavlink::modes::mode_name;
use crate::core::mavlink::{Autopilot, MavHeader, MavMessage, MavSender, MessageRouter, Subscription, Target, TargetFn};
use crate::services::calibration::statustext::text_of;
use mavlink::ardupilotmega::{MavCmd, MavFrame, MavModeFlag, MavResult, MavState};
use crate::core::mavlink::VehicleClass;
use serde::Serialize;
use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Default, Serialize)]
pub struct Gps {
    /// GPS_FIX_TYPE: 0 none, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed.
    pub fix: u8,
    pub sats: Option<u8>,
    pub hdop: Option<f32>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Battery {
    pub voltage: Option<f32>,
    pub current: Option<f32>,
    pub remaining: Option<u8>,
    pub consumed_mah: Option<f32>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Nav {
    pub valid: bool,
    pub wp_dist: f32,
    pub target_bearing: f32,
    pub nav_bearing: f32,
    pub alt_error: f32,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct FlightTelemetry {
    pub version: u64,
    pub alive: bool,
    /// Degrees.
    pub roll: f32,
    pub pitch: f32,
    pub heading: f32,
    pub airspeed: f32,
    pub groundspeed: f32,
    pub climb: f32,
    pub alt_rel: f32,
    pub alt_amsl: f32,
    pub throttle: f32,
    pub lat: f64,
    pub lon: f64,
    pub gps: Gps,
    pub battery: Battery,
    /// 0–100 %, from RADIO_STATUS (SiK-style radios) when present.
    pub rssi: Option<u8>,
    pub armed: bool,
    pub mode: String,
    pub custom_mode: u32,
    pub system_status: String,
    pub nav: Nav,
    pub flight_time_s: f64,
    /// SYS_STATUS sensor bits, when the vehicle sends them.
    pub sensors: Option<SensorHealth>,
    /// Easy-mode verdict, re-evaluated at 10 Hz.
    pub readiness: Readiness,
    /// Reduced stream rates are in use (Bluetooth / slow serial).
    pub low_bandwidth: bool,
    /// Battery vs. distance home.
    pub energy: Energy,
    pub health: HealthReport,
    /// From AUTOPILOT_VERSION: board UID + firmware version (for the drone garage).
    pub identity: Option<Identity>,
    /// From SMART_BATTERY_INFO, when the pack reports itself.
    pub smart_battery: Option<SmartBattery>,
    /// Report for the last completed flight (set in the same snapshot that shows the disarm).
    pub analysis: Option<FlightAnalysis>,
    /// Increments with every new analysis.
    pub analysis_seq: u32,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Identity {
    /// Board unique ID (0 = not provided).
    pub uid: u64,
    /// "4.5.7" (+ " beta"/"rc" when not official).
    pub firmware: String,
    pub board_version: u32,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SmartBattery {
    pub serial: String,
    pub name: String,
    pub capacity_mah: Option<f32>,
    pub cycles: Option<u16>,
}

/// flight_sw_version: major << 24 | minor << 16 | patch << 8 | type (FIRMWARE_VERSION_TYPE).
pub fn firmware_string(v: u32) -> String {
    let (ma, mi, pa, ty) = (v >> 24, (v >> 16) & 0xff, (v >> 8) & 0xff, v & 0xff);
    let suffix = match ty {
        0 => " dev",
        64 => " alpha",
        128 => " beta",
        192 => " rc",
        _ => "",
    };
    format!("{ma}.{mi}.{pa}{suffix}")
}

fn c_str(b: &[u8]) -> String {
    let end = b.iter().position(|c| *c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).trim().to_string()
}

/// One-tap flight actions (Easy mode). Each is ACK-tracked; failures become alerts.
#[derive(Debug, Clone, Copy, PartialEq, serde::Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FlightAction {
    /// Multirotor: switch to an auto-capable mode, arm, climb to `alt` m above home.
    Takeoff { alt: f32 },
    ReturnHome,
    Land,
    /// Stop and hover in place.
    Pause,
    /// Continue the mission after a pause.
    Resume,
    /// Fly to a point (guided). `alt` m above home; current altitude when None.
    GoTo { lat: f64, lon: f64, alt: Option<f32> },
    /// Run the uploaded mission from the ground (multirotor): take off to `alt`, then Auto.
    StartMission { alt: f32 },
}

/// Telemetry stream rates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StreamProfile {
    #[default]
    Normal,
    /// ~0.8 KB/s total: fits a 9600-baud HC-05 or a BLE bridge.
    Low,
}

#[derive(Default)]
struct Shared {
    telem: FlightTelemetry,
    alerts: VecDeque<Alert>,
}

enum Input {
    Msg(MavHeader, MavMessage),
    Arm(bool),
    Mode(u32),
    Action(FlightAction),
    Config(AlertConfig),
    Energy(EnergyConfig),
    Capacity(Option<f32>),
    Motors(Option<MotorMap>),
    Shutdown,
}

pub struct TelemetryService {
    tx: Sender<Input>,
    shared: Arc<Mutex<Shared>>,
    _sub: Subscription,
}

impl TelemetryService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> std::io::Result<Self> {
        Self::start_with(sender, router, target, StreamProfile::Normal)
    }

    pub fn start_with(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn, profile: StreamProfile) -> std::io::Result<Self> {
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(Shared::default()));
        let fwd = Mutex::new(tx.clone());
        let sub = router.subscribe(Arc::new(move |hdr: &MavHeader, msg: &MavMessage| {
            let wanted = matches!(
                msg,
                MavMessage::HEARTBEAT(_)
                    | MavMessage::ATTITUDE(_)
                    | MavMessage::VFR_HUD(_)
                    | MavMessage::GLOBAL_POSITION_INT(_)
                    | MavMessage::GPS_RAW_INT(_)
                    | MavMessage::SYS_STATUS(_)
                    | MavMessage::BATTERY_STATUS(_)
                    | MavMessage::RADIO_STATUS(_)
                    | MavMessage::NAV_CONTROLLER_OUTPUT(_)
                    | MavMessage::STATUSTEXT(_)
                    | MavMessage::COMMAND_ACK(_)
                    | MavMessage::VIBRATION(_)
                    | MavMessage::EKF_STATUS_REPORT(_)
                    | MavMessage::ESTIMATOR_STATUS(_)
                    | MavMessage::RAW_IMU(_)
                    | MavMessage::HIGHRES_IMU(_)
                    | MavMessage::WIND(_)
                    | MavMessage::HOME_POSITION(_)
                    | MavMessage::AUTOPILOT_VERSION(_)
                    | MavMessage::SMART_BATTERY_INFO(_)
                    | MavMessage::SERVO_OUTPUT_RAW(_)
                    | MavMessage::ESC_TELEMETRY_1_TO_4(_)
                    | MavMessage::ESC_TELEMETRY_5_TO_8(_)
            );
            if wanted {
                let tx = fwd.lock().unwrap_or_else(|e| e.into_inner());
                let _ = tx.send(Input::Msg(hdr.clone(), msg.clone()));
            }
        }));
        let worker = Worker {
            sender,
            target_fn: target,
            shared: shared.clone(),
            target: None,
            engine: AlertEngine::default(),
            tracker: CommandTracker::new(Duration::from_millis(1500), 2),
            streams_for: None,
            profile,
            prearm: VecDeque::new(),
            takeoff: None,
            mission_after_takeoff: None,
            estimator_flags: None,
            energy: EnergyMonitor::default(),
            health: HealthMonitor::default(),
            analyzer: FlightAnalyzer::default(),
            t0: Instant::now(),
            armed_since: None,
            flight_accum: 0.0,
            last_tick: Instant::now(),
        };
        thread::Builder::new().name("gcs-telemetry".into()).spawn(move || worker.run(rx))?;
        Ok(Self { tx, shared, _sub: sub })
    }

    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }
    pub fn snapshot(&self) -> FlightTelemetry {
        self.lock().telem.clone()
    }
    pub fn version(&self) -> u64 {
        self.lock().telem.version
    }
    pub fn drain_alerts(&self) -> Vec<Alert> {
        self.lock().alerts.drain(..).collect()
    }
    pub fn arm(&self, arm: bool) {
        let _ = self.tx.send(Input::Arm(arm));
    }
    /// `custom_mode` as reported in HEARTBEAT (PX4: main << 16 | sub << 24).
    pub fn set_mode(&self, custom_mode: u32) {
        let _ = self.tx.send(Input::Mode(custom_mode));
    }
    pub fn action(&self, a: FlightAction) {
        let _ = self.tx.send(Input::Action(a));
    }
    pub fn set_energy_config(&self, cfg: EnergyConfig) {
        let _ = self.tx.send(Input::Energy(cfg));
    }
    /// Which servo outputs are motors, PWM range and frame geometry (from parameters).
    pub fn set_motor_map(&self, map: Option<MotorMap>) {
        let _ = self.tx.send(Input::Motors(map));
    }
    /// Pack capacity from parameters (BATT_CAPACITY / BAT1_CAPACITY), mAh.
    pub fn set_battery_capacity(&self, mah: Option<f32>) {
        let _ = self.tx.send(Input::Capacity(mah));
    }
    pub fn set_alert_config(&self, cfg: AlertConfig) {
        let _ = self.tx.send(Input::Config(cfg));
    }
}

impl crate::core::vehicle::FlightService for TelemetryService {
    fn snapshot(&self) -> FlightTelemetry {
        TelemetryService::snapshot(self)
    }
    fn version(&self) -> u64 {
        TelemetryService::version(self)
    }
    fn drain_alerts(&self) -> Vec<Alert> {
        TelemetryService::drain_alerts(self)
    }
    fn arm(&self, arm: bool) {
        TelemetryService::arm(self, arm)
    }
    fn set_mode(&self, custom_mode: u32) {
        TelemetryService::set_mode(self, custom_mode)
    }
    fn action(&self, a: FlightAction) {
        TelemetryService::action(self, a)
    }
    fn set_energy_config(&self, cfg: EnergyConfig) {
        TelemetryService::set_energy_config(self, cfg)
    }
    fn set_motor_map(&self, map: Option<MotorMap>) {
        TelemetryService::set_motor_map(self, map)
    }
    fn set_battery_capacity(&self, mah: Option<f32>) {
        TelemetryService::set_battery_capacity(self, mah)
    }
    fn set_alert_config(&self, cfg: AlertConfig) {
        TelemetryService::set_alert_config(self, cfg)
    }
}

impl Drop for TelemetryService {
    fn drop(&mut self) {
        let _ = self.tx.send(Input::Shutdown);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tag {
    Arm(bool),
    Mode,
    Stream,
    /// Steps of the one-tap takeoff sequence.
    TakeoffMode,
    TakeoffArm,
    Takeoff,
    /// PX4: arm before MISSION_START.
    MissionArm,
    Action(&'static str),
}

/// Message rates requested from the vehicle (msg id, Hz).
const STREAMS: &[(u32, f32)] = &[
    (30, 30.0),  // ATTITUDE
    (74, 10.0),  // VFR_HUD
    (33, 10.0),  // GLOBAL_POSITION_INT
    (24, 5.0),   // GPS_RAW_INT
    (62, 5.0),   // NAV_CONTROLLER_OUTPUT
    (1, 2.0),    // SYS_STATUS
    (147, 2.0),  // BATTERY_STATUS
];

/// Same messages at rates a ~1 KB/s link carries with room for commands and params.
const STREAMS_LOW: &[(u32, f32)] = &[(30, 8.0), (74, 3.0), (33, 3.0), (24, 1.0), (62, 2.0), (1, 1.0), (147, 0.5)];

/// Health / energy inputs: (msg id, Hz normal, Hz low, autopilot that has it; None = both).
const HEALTH_STREAMS: &[(u32, f32, f32, Option<Autopilot>)] = &[
    (241, 1.0, 0.5, None),                    // VIBRATION
    (168, 1.0, 0.5, Some(Autopilot::ArduPilot)), // WIND
    (193, 1.0, 0.5, Some(Autopilot::ArduPilot)), // EKF_STATUS_REPORT
    (230, 1.0, 0.5, Some(Autopilot::Px4)),       // ESTIMATOR_STATUS
    (27, 2.0, 1.0, Some(Autopilot::ArduPilot)),  // RAW_IMU (compass interference)
    (105, 2.0, 1.0, Some(Autopilot::Px4)),       // HIGHRES_IMU
    (36, 4.0, 1.0, None),                        // SERVO_OUTPUT_RAW (motor balance)
    (242, 0.5, 0.2, None),                       // HOME_POSITION (readiness: home set)
    (11030, 1.0, 0.5, Some(Autopilot::ArduPilot)), // ESC_TELEMETRY_1_TO_4
    (11031, 1.0, 0.5, Some(Autopilot::ArduPilot)), // ESC_TELEMETRY_5_TO_8
];

fn stream_table(profile: StreamProfile, ap: Autopilot) -> Vec<(u32, f32)> {
    let base = if profile == StreamProfile::Low { STREAMS_LOW } else { STREAMS };
    let low = profile == StreamProfile::Low;
    base.iter()
        .copied()
        .chain(HEALTH_STREAMS.iter().filter(|h| h.3.is_none_or(|a| a == ap)).map(|h| (h.0, if low { h.2 } else { h.1 })))
        .collect()
}

/// Pre-arm messages are repeated by the autopilot every ~30 s while failing.
const PREARM_TTL: Duration = Duration::from_secs(35);
const COPTER_GUIDED: u32 = 4;
const COPTER_LOITER: u32 = 5;
const COPTER_AUTO: u32 = 3;
/// Give up waiting for the takeoff altitude before switching to Auto.
const MISSION_CLIMB_TIMEOUT: Duration = Duration::from_secs(60);
/// PX4 AUTO.LOITER (hold) as HEARTBEAT custom_mode.
const PX4_HOLD: u32 = (4 << 16) | (3 << 24);

struct Worker {
    sender: Arc<dyn MavSender>,
    target_fn: TargetFn,
    shared: Arc<Mutex<Shared>>,
    target: Option<Target>,
    engine: AlertEngine,
    tracker: CommandTracker<Tag>,
    /// Vehicle (sysid, autopilot) we already configured stream rates for.
    streams_for: Option<(u8, Autopilot)>,
    profile: StreamProfile,
    prearm: VecDeque<(Instant, String)>,
    /// Takeoff in progress: target altitude above home.
    takeoff: Option<f32>,
    /// ArduPilot mission start: switch to Auto once this altitude is reached.
    mission_after_takeoff: Option<(f32, Instant)>,
    estimator_flags: Option<u16>,
    energy: EnergyMonitor,
    health: HealthMonitor,
    analyzer: FlightAnalyzer,
    t0: Instant,
    armed_since: Option<Instant>,
    flight_accum: f64,
    last_tick: Instant,
}

impl Worker {
    fn run(mut self, rx: Receiver<Input>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(Input::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
                Ok(Input::Msg(h, m)) => self.on_msg(&h, &m),
                Ok(Input::Arm(a)) => self.command(Tag::Arm(a)),
                Ok(Input::Mode(m)) => self.set_mode(m),
                Ok(Input::Action(a)) => self.action(a),
                Ok(Input::Config(c)) => self.engine.cfg = c,
                Ok(Input::Energy(c)) => self.energy.cfg = c,
                Ok(Input::Capacity(c)) => self.energy.set_capacity(c),
                Ok(Input::Motors(m)) => self.analyzer.map = m,
                Err(RecvTimeoutError::Timeout) => {}
            }
            if self.last_tick.elapsed() >= Duration::from_millis(100) {
                self.last_tick = Instant::now();
                self.tick();
            }
        }
    }

    fn update(&self, f: impl FnOnce(&mut FlightTelemetry)) {
        let mut g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        f(&mut g.telem);
        g.telem.version = g.telem.version.wrapping_add(1);
    }

    fn push(&self, alerts: Vec<Alert>) {
        if alerts.is_empty() {
            return;
        }
        let mut g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        g.alerts.extend(alerts);
        while g.alerts.len() > 50 {
            g.alerts.pop_front();
        }
    }

    fn flight_time(&self) -> f64 {
        self.flight_accum + self.armed_since.map_or(0.0, |t| t.elapsed().as_secs_f64())
    }

    fn tick(&mut self) {
        let now = Instant::now();
        let target = (self.target_fn)();
        let alive = target.is_some();
        if let Some(t) = target {
            self.target = Some(t);
            if self.streams_for != Some((t.system_id, t.autopilot)) {
                self.streams_for = Some((t.system_id, t.autopilot));
                // One-shot identity requests (MAV_CMD_REQUEST_MESSAGE): board UID / firmware, smart battery.
                for id in [148.0, 370.0] {
                    let msg = command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_REQUEST_MESSAGE, [id, 0., 0., 0., 0., 0., 0.]);
                    self.tracker.send(&*self.sender, Tag::Stream, msg);
                }
                for (id, hz) in stream_table(self.profile, t.autopilot) {
                    let msg = set_message_interval(t.system_id, t.component_id, id, hz);
                    self.tracker.send(&*self.sender, Tag::Stream, msg);
                }
            }
        }
        let mut alerts = self.engine.on_link(now, alive);
        alerts.extend(self.engine.tick(now));
        for tag in self.tracker.tick(&*self.sender) {
            let what = match tag {
                Tag::Arm(true) => "Arming",
                Tag::Arm(false) => "Disarming",
                Tag::Mode => "Mode change",
                Tag::TakeoffMode | Tag::TakeoffArm | Tag::Takeoff | Tag::MissionArm => {
                    self.takeoff = None;
                    self.mission_after_takeoff = None;
                    "Takeoff"
                }
                Tag::Action(name) => name,
                Tag::Stream => continue,
            };
            alerts.push(cmd_alert(format!("{what}: no response from vehicle"), format!("{what} failed")));
        }
        self.push(alerts);
        self.mission_tick(now);
        let ft = self.flight_time();
        self.prearm.retain(|(t, _)| now.duration_since(*t) < PREARM_TTL);
        let prearm: Vec<String> = self.prearm.iter().map(|(_, s)| s.clone()).collect();
        let class = self.target.map_or(VehicleClass::Other, |t| t.class);
        let low = self.profile == StreamProfile::Low;
        let (energy, energy_alerts) = self.energy.tick(now);
        self.push(energy_alerts);
        let health = self.health.report();
        let est_flags = self.estimator_flags;
        let energy_home = energy.home.is_some();
        self.update(|t| {
            t.energy = energy;
            t.health = health;
            t.alive = alive;
            t.flight_time_s = ft;
            t.low_bandwidth = low;
            t.readiness = readiness::evaluate(&readiness::Input {
                alive,
                armed: t.armed,
                class,
                gps: &t.gps,
                battery: &t.battery,
                sensors: t.sensors,
                prearm: &prearm,
                estimator_flags: est_flags,
                home_set: t.energy.home.is_some() || energy_home,
            });
        });
    }

    fn telem(&self) -> FlightTelemetry {
        self.shared.lock().unwrap_or_else(|e| e.into_inner()).telem.clone()
    }

    fn action(&mut self, a: FlightAction) {
        self.target = (self.target_fn)();
        let Some(t) = self.target else {
            return self.push(vec![cmd_alert("No vehicle connected".into(), String::new())]);
        };
        let telem = self.telem();
        let (sys, comp) = (t.system_id, t.component_id);
        let px4 = t.autopilot == Autopilot::Px4;
        let nan = f32::NAN;
        match a {
            FlightAction::Takeoff { alt } => {
                if t.class != VehicleClass::Copter {
                    return self.push(vec![cmd_alert(
                        "One-tap takeoff is for multirotors. Planes: use a mission with a takeoff item.".into(),
                        "Takeoff not available".into(),
                    )]);
                }
                if telem.armed && telem.alt_rel > 1.0 {
                    return self.push(vec![cmd_alert("Already flying".into(), String::new())]);
                }
                let alt = alt.clamp(1.0, 120.0);
                self.takeoff = Some(alt);
                if px4 {
                    // PX4: arm, then NAV_TAKEOFF (it switches to Takeoff mode itself).
                    self.send_arm_for_takeoff(sys, comp);
                } else {
                    // ArduCopter only accepts NAV_TAKEOFF in Guided.
                    let msg = command_long(sys, comp, MavCmd::MAV_CMD_DO_SET_MODE, [1.0, COPTER_GUIDED as f32, 0., 0., 0., 0., 0.]);
                    self.tracker.send(&*self.sender, Tag::TakeoffMode, msg);
                }
            }
            FlightAction::ReturnHome => {
                let msg = command_long(sys, comp, MavCmd::MAV_CMD_NAV_RETURN_TO_LAUNCH, [0.0; 7]);
                self.tracker.send(&*self.sender, Tag::Action("Return home"), msg);
            }
            FlightAction::Land => {
                let (la, lo) = if px4 { (nan, nan) } else { (0.0, 0.0) };
                let msg = command_long(sys, comp, MavCmd::MAV_CMD_NAV_LAND, [0., 0., 0., nan, la, lo, 0.]);
                self.tracker.send(&*self.sender, Tag::Action("Land"), msg);
            }
            FlightAction::Pause | FlightAction::Resume => {
                let go = (a == FlightAction::Resume) as u8 as f32;
                let name = if go > 0.0 { "Resume" } else { "Pause" };
                let msg = command_long(sys, comp, MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, [go, 0., 0., 0., 0., 0., 0.]);
                self.tracker.send(&*self.sender, Tag::Action(name), msg);
            }
            FlightAction::StartMission { alt } => {
                if t.class != VehicleClass::Copter {
                    return self.push(vec![cmd_alert("Easy missions are for multirotors. Use Advanced mode for planes.".into(), "Mission not available".into())]);
                }
                let alt = alt.clamp(2.0, 120.0);
                if telem.armed && telem.alt_rel > 2.0 {
                    return self.send_auto(sys, comp, px4); // already flying: just go
                }
                if px4 {
                    let msg = command_long(sys, comp, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, [1.0, 0., 0., 0., 0., 0., 0.]);
                    self.tracker.send(&*self.sender, Tag::MissionArm, msg);
                } else {
                    self.mission_after_takeoff = Some((alt, Instant::now()));
                    self.takeoff = Some(alt);
                    let msg = command_long(sys, comp, MavCmd::MAV_CMD_DO_SET_MODE, [1.0, COPTER_GUIDED as f32, 0., 0., 0., 0., 0.]);
                    self.tracker.send(&*self.sender, Tag::TakeoffMode, msg);
                }
            }
            FlightAction::GoTo { lat, lon, alt } => {
                if !telem.armed {
                    return self.push(vec![cmd_alert("Take off first, then tap the map to fly there".into(), String::new())]);
                }
                let alt = alt.unwrap_or(telem.alt_rel).max(2.0);
                // param2 bit 0 = MAV_DO_REPOSITION_FLAGS_CHANGE_MODE (switch to guided/hold as needed)
                // PX4 takes the altitude as AMSL whatever the frame says (SITL: a relative 15 m became
                // "15 m above sea level" and the vehicle descended to the ground), so convert for it.
                let (frame, alt) = if px4 {
                    (MavFrame::MAV_FRAME_GLOBAL_INT, telem.alt_amsl - telem.alt_rel + alt)
                } else {
                    (MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, alt)
                };
                let msg = command_int(sys, comp, MavCmd::MAV_CMD_DO_REPOSITION, frame, [-1.0, 1.0, 0.0, nan], lat, lon, alt);
                self.tracker.send(&*self.sender, Tag::Action("Fly here"), msg);
            }
        }
    }

    /// Start the mission: ArduPilot → Auto mode, PX4 → MISSION_START from the first item.
    fn send_auto(&mut self, sys: u8, comp: u8, px4: bool) {
        let msg = if px4 {
            command_long(sys, comp, MavCmd::MAV_CMD_MISSION_START, [0.0; 7])
        } else {
            let armed = if self.telem().armed { 128.0 } else { 0.0 };
            command_long(sys, comp, MavCmd::MAV_CMD_DO_SET_MODE, [1.0 + armed, COPTER_AUTO as f32, 0., 0., 0., 0., 0.])
        };
        self.tracker.send(&*self.sender, Tag::Action("Start mission"), msg);
    }

    /// ArduPilot mission start: once the takeoff altitude is reached, hand over to Auto.
    fn mission_tick(&mut self, now: Instant) {
        let Some((alt, since)) = self.mission_after_takeoff else { return };
        let Some(t) = self.target else { return };
        let f = self.telem();
        if f.armed && f.alt_rel >= alt * 0.85 {
            self.mission_after_takeoff = None;
            self.send_auto(t.system_id, t.component_id, false);
            self.push(vec![Alert { kind: AlertKind::Command, severity: Severity::Info, text: "Starting mission".into(), speech: "Starting mission".into() }]);
        } else if now.duration_since(since) > MISSION_CLIMB_TIMEOUT {
            self.mission_after_takeoff = None;
            self.push(vec![cmd_alert("Mission not started: takeoff height not reached. The drone is holding position.".into(), "Mission not started".into())]);
        }
    }

    fn send_arm_for_takeoff(&mut self, sys: u8, comp: u8) {
        let msg = command_long(sys, comp, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, [1.0, 0., 0., 0., 0., 0., 0.]);
        self.tracker.send(&*self.sender, Tag::TakeoffArm, msg);
    }

    /// Next step of the takeoff sequence after `done` was accepted.
    fn takeoff_step(&mut self, done: Tag) {
        if done == Tag::MissionArm {
            if let Some(t) = self.target {
                self.send_auto(t.system_id, t.component_id, true);
            }
            return;
        }
        let (Some(alt), Some(t)) = (self.takeoff, self.target) else { return };
        let (sys, comp) = (t.system_id, t.component_id);
        match done {
            Tag::TakeoffMode => self.send_arm_for_takeoff(sys, comp),
            Tag::TakeoffArm => {
                let nan = f32::NAN;
                let msg = if t.autopilot == Autopilot::Px4 {
                    // PX4 wants AMSL: home AMSL = current AMSL − height above home.
                    let f = self.telem();
                    let home_amsl = f.alt_amsl - f.alt_rel;
                    command_long(sys, comp, MavCmd::MAV_CMD_NAV_TAKEOFF, [-1.0, 0., 0., nan, nan, nan, home_amsl + alt])
                } else {
                    command_long(sys, comp, MavCmd::MAV_CMD_NAV_TAKEOFF, [0., 0., 0., 0., 0., 0., alt])
                };
                self.tracker.send(&*self.sender, Tag::Takeoff, msg);
            }
            Tag::Takeoff if self.mission_after_takeoff.is_some() => {
                self.takeoff = None; // mission_tick takes over once the height is reached
            }
            Tag::Takeoff => {
                self.takeoff = None;
                self.push(vec![Alert {
                    kind: AlertKind::Command,
                    severity: Severity::Info,
                    text: format!("Taking off to {alt:.0} m"),
                    speech: "Taking off".into(),
                }]);
            }
            _ => {}
        }
    }

    /// A rejected Pause on ArduPilot Copter (older firmware, or not in Auto/Guided): hold with Loiter.
    fn pause_fallback(&mut self) -> bool {
        let Some(t) = self.target else { return false };
        let mode = match (t.autopilot, t.class) {
            (Autopilot::ArduPilot, VehicleClass::Copter) => COPTER_LOITER,
            (Autopilot::Px4, _) => PX4_HOLD,
            _ => return false,
        };
        self.set_mode(mode);
        true
    }

    fn command(&mut self, tag: Tag) {
        self.target = (self.target_fn)();
        let Some(t) = self.target else {
            return self.push(vec![cmd_alert("No vehicle connected".into(), String::new())]);
        };
        if let Tag::Arm(arm) = tag {
            let msg = command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, [arm as u8 as f32, 0., 0., 0., 0., 0., 0.]);
            self.tracker.send(&*self.sender, tag, msg);
        }
    }

    fn set_mode(&mut self, custom_mode: u32) {
        self.target = (self.target_fn)();
        let Some(t) = self.target else {
            return self.push(vec![cmd_alert("No vehicle connected".into(), String::new())]);
        };
        let armed_bit = if self.shared.lock().unwrap_or_else(|e| e.into_inner()).telem.armed { 128.0 } else { 0.0 };
        // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1; keep the armed bit like QGC does.
        let base = 1.0 + armed_bit;
        let p = match t.autopilot {
            Autopilot::Px4 => [base, ((custom_mode >> 16) & 0xff) as f32, ((custom_mode >> 24) & 0xff) as f32, 0., 0., 0., 0.],
            _ => [base, custom_mode as f32, 0., 0., 0., 0., 0.],
        };
        let msg = command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_DO_SET_MODE, p);
        self.tracker.send(&*self.sender, Tag::Mode, msg);
    }

    fn on_msg(&mut self, hdr: &MavHeader, msg: &MavMessage) {
        let Some(t) = self.target.or_else(|| (self.target_fn)()) else { return };
        self.target = Some(t);
        if hdr.system_id != t.system_id {
            return;
        }
        let now = Instant::now();
        match msg {
            MavMessage::HEARTBEAT(d) => {
                if hdr.component_id != t.component_id {
                    return; // gimbal/companion heartbeats
                }
                let armed = d.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                let mode = mode_name(t.autopilot, t.class, d.custom_mode);
                let critical = matches!(d.system_status, MavState::MAV_STATE_CRITICAL | MavState::MAV_STATE_EMERGENCY);
                if armed {
                    self.prearm.clear(); // it armed, so whatever failed before is resolved
                }
                self.energy.on_armed(now, armed);
                self.health.on_armed(armed);
                let was_armed = self.telem().armed;
                let mut finished = None;
                if armed && !was_armed {
                    let v = self.telem().battery.voltage;
                    self.analyzer.reset(v);
                } else if !armed && was_armed {
                    let servo_hz = if self.profile == StreamProfile::Low { 1.0 } else { 4.0 };
                    finished = Some(self.analyzer.finish(servo_hz));
                }
                match (armed, self.armed_since) {
                    (true, None) => self.armed_since = Some(now),
                    (false, Some(s)) => {
                        self.flight_accum += s.elapsed().as_secs_f64();
                        self.armed_since = None;
                    }
                    _ => {}
                }
                let alerts = self.engine.on_heartbeat(now, armed, &mode, critical);
                self.push(alerts);
                let status = format!("{:?}", d.system_status).trim_start_matches("MAV_STATE_").to_lowercase();
                self.update(|f| {
                    if let Some(a) = finished {
                        f.analysis = Some(a);
                        f.analysis_seq = f.analysis_seq.wrapping_add(1);
                    }
                    f.armed = armed;
                    f.mode = mode;
                    f.custom_mode = d.custom_mode;
                    f.system_status = status;
                });
            }
            MavMessage::ATTITUDE(d) => {
                let ts = self.t0.elapsed().as_secs_f64();
                self.analyzer.on_attitude(d.roll, d.pitch, ts);
                self.update(|f| {
                f.roll = d.roll.to_degrees();
                f.pitch = d.pitch.to_degrees();
                })
            }
            MavMessage::VFR_HUD(d) => {
                let f0 = self.telem();
                self.health.on_load(d.throttle as f32, f0.battery.current);
                if f0.armed {
                    let s = Sample { alt_rel: f0.alt_rel, climb: d.climb, groundspeed: d.groundspeed, roll_deg: f0.roll, pitch_deg: f0.pitch };
                    self.analyzer.on_state(&s, d.throttle as f32);
                }
                self.update(|f| {
                f.airspeed = d.airspeed;
                f.groundspeed = d.groundspeed;
                f.climb = d.climb;
                f.heading = d.heading as f32;
                f.throttle = d.throttle as f32;
                })
            }
            MavMessage::GLOBAL_POSITION_INT(d) => {
                self.energy.on_position(d.lat as f64 / 1e7, d.lon as f64 / 1e7, d.relative_alt as f32 / 1000.0);
                self.update(|f| {
                f.lat = d.lat as f64 / 1e7;
                f.lon = d.lon as f64 / 1e7;
                f.alt_rel = d.relative_alt as f32 / 1000.0;
                f.alt_amsl = d.alt as f32 / 1000.0;
                if d.hdg != u16::MAX {
                    f.heading = d.hdg as f32 / 100.0;
                }
                })
            }
            MavMessage::GPS_RAW_INT(d) => {
                let fix = d.fix_type as u8;
                self.health.on_gps(
                    fix,
                    (d.satellites_visible != u8::MAX).then_some(d.satellites_visible),
                    (d.eph != u16::MAX).then_some(d.eph as f32 / 100.0),
                );
                let alerts = self.engine.on_gps(now, fix);
                self.push(alerts);
                self.update(|f| {
                    f.gps = Gps {
                        fix,
                        sats: (d.satellites_visible != u8::MAX).then_some(d.satellites_visible),
                        hdop: (d.eph != u16::MAX).then_some(d.eph as f32 / 100.0),
                    }
                });
            }
            MavMessage::SYS_STATUS(d) => {
                let remaining = (d.battery_remaining >= 0).then_some(d.battery_remaining as u8);
                let alerts = self.engine.on_battery(now, remaining);
                self.push(alerts);
                let voltage = (d.voltage_battery != u16::MAX).then_some(d.voltage_battery as f32 / 1000.0);
                let current = (d.current_battery >= 0).then_some(d.current_battery as f32 / 100.0);
                let consumed = self.telem().battery.consumed_mah;
                self.energy.on_battery(remaining, current, consumed);
                self.health.on_battery(voltage, current);
                if let (Some(v), true) = (voltage, self.telem().armed) {
                    self.analyzer.on_voltage(v);
                }
                let sensors = SensorHealth {
                    present: d.onboard_control_sensors_present.bits(),
                    enabled: d.onboard_control_sensors_enabled.bits(),
                    health: d.onboard_control_sensors_health.bits(),
                };
                self.update(|f| {
                    f.sensors = Some(sensors);
                    f.battery.voltage = (d.voltage_battery != u16::MAX).then_some(d.voltage_battery as f32 / 1000.0);
                    f.battery.current = (d.current_battery >= 0).then_some(d.current_battery as f32 / 100.0);
                    f.battery.remaining = remaining;
                });
            }
            MavMessage::BATTERY_STATUS(d) if d.id == 0 => {
                if d.current_consumed >= 0 {
                    let b = self.telem().battery;
                    self.energy.on_battery(b.remaining, b.current, Some(d.current_consumed as f32));
                }
                self.update(|f| {
                    if d.current_consumed >= 0 {
                        f.battery.consumed_mah = Some(d.current_consumed as f32);
                    }
                })
            }
            MavMessage::VIBRATION(d) => {
                self.health.on_vibration([d.vibration_x, d.vibration_y, d.vibration_z], d.clipping_0.saturating_add(d.clipping_1).saturating_add(d.clipping_2));
            }
            MavMessage::EKF_STATUS_REPORT(d) => {
                let w = d.velocity_variance.max(d.pos_horiz_variance).max(d.pos_vert_variance).max(d.compass_variance);
                self.health.on_ekf(w, false);
                self.estimator_flags = Some(d.flags.bits());
            }
            MavMessage::ESTIMATOR_STATUS(d) => {
                let w = d.vel_ratio.max(d.pos_horiz_ratio).max(d.pos_vert_ratio).max(d.mag_ratio);
                self.health.on_ekf(w, true);
                self.estimator_flags = Some(d.flags.bits());
            }
            // ArduPilot RAW_IMU magnetometer is in milligauss; PX4 HIGHRES_IMU in gauss.
            MavMessage::RAW_IMU(d) => self.health.on_mag([d.xmag as f32, d.ymag as f32, d.zmag as f32]),
            MavMessage::HIGHRES_IMU(d) => self.health.on_mag([d.xmag * 1000.0, d.ymag * 1000.0, d.zmag * 1000.0]),
            MavMessage::SERVO_OUTPUT_RAW(d) if d.port == 0 => {
                self.analyzer.on_servo(&[d.servo1_raw, d.servo2_raw, d.servo3_raw, d.servo4_raw, d.servo5_raw, d.servo6_raw, d.servo7_raw, d.servo8_raw]);
            }
            MavMessage::ESC_TELEMETRY_1_TO_4(d) => self.analyzer.on_esc_temps(1, &d.temperature.map(f32::from)),
            MavMessage::ESC_TELEMETRY_5_TO_8(d) => self.analyzer.on_esc_temps(5, &d.temperature.map(f32::from)),
            MavMessage::WIND(d) => self.energy.on_wind(d.direction, d.speed),
            MavMessage::HOME_POSITION(d) => self.energy.on_home(d.latitude as f64 / 1e7, d.longitude as f64 / 1e7),
            MavMessage::AUTOPILOT_VERSION(d) => {
                let id = Identity { uid: d.uid, firmware: firmware_string(d.flight_sw_version), board_version: d.board_version };
                self.update(|f| f.identity = Some(id));
            }
            MavMessage::SMART_BATTERY_INFO(d) if d.id == 0 => {
                let serial = c_str(&d.serial_number);
                if !serial.is_empty() {
                    let b = SmartBattery {
                        serial,
                        name: c_str(&d.device_name),
                        capacity_mah: (d.capacity_full > 0).then_some(d.capacity_full as f32).or((d.capacity_full_specification > 0).then_some(d.capacity_full_specification as f32)),
                        cycles: (d.cycle_count != u16::MAX).then_some(d.cycle_count),
                    };
                    self.update(|f| f.smart_battery = Some(b));
                }
            }
            MavMessage::RADIO_STATUS(d) => {
                // SiK reports 0–254; use the weaker of the two ends.
                let pct = (d.rssi.min(d.remrssi) as f32 / 254.0 * 100.0).round() as u8;
                self.health.on_rssi(pct);
                self.update(|f| f.rssi = Some(pct));
            }
            MavMessage::NAV_CONTROLLER_OUTPUT(d) => self.update(|f| {
                f.nav = Nav {
                    valid: true,
                    wp_dist: d.wp_dist as f32,
                    target_bearing: (d.target_bearing as f32).rem_euclid(360.0),
                    nav_bearing: (d.nav_bearing as f32).rem_euclid(360.0),
                    alt_error: d.alt_error,
                }
            }),
            MavMessage::STATUSTEXT(d) => {
                let sev = d.severity as u8;
                let text = text_of(d);
                if self.telem().armed {
                    self.analyzer.on_statustext(&text);
                }
                let alerts = self.engine.on_statustext(now, sev, &text);
                if alerts.iter().any(|a| a.kind == AlertKind::PreArm) {
                    self.prearm.retain(|(_, s)| *s != text);
                    self.prearm.push_back((now, text.clone()));
                    while self.prearm.len() > 8 {
                        self.prearm.pop_front();
                    }
                }
                self.push(alerts);
            }
            MavMessage::COMMAND_ACK(d) => {
                let Some((tag, res)) = self.tracker.on_ack(d) else { return };
                if tag == Tag::Stream {
                    return;
                }
                if is_success(res) {
                    if res == MavResult::MAV_RESULT_ACCEPTED {
                        self.takeoff_step(tag);
                    }
                    return;
                }
                if tag == Tag::Action("Pause") && self.pause_fallback() {
                    return;
                }
                if tag == Tag::TakeoffArm || tag == Tag::MissionArm {
                    self.takeoff = None;
                    self.mission_after_takeoff = None;
                    return self.push(vec![cmd_alert(
                        "Takeoff stopped: the drone refused to arm. Its reason is in the messages (pre-arm check).".into(),
                        "Arming refused".into(),
                    )]);
                }
                let what_owned;
                let (what, spoken) = match tag {
                    Tag::Arm(true) => ("Arming rejected", "Arming failed"),
                    Tag::Arm(false) => ("Disarm rejected", "Disarm failed"),
                    Tag::TakeoffMode | Tag::TakeoffArm | Tag::Takeoff | Tag::MissionArm => {
                        self.takeoff = None;
                        self.mission_after_takeoff = None;
                        ("Takeoff rejected", "Takeoff failed")
                    }
                    Tag::Action(name) => {
                        what_owned = format!("{name} rejected");
                        (what_owned.as_str(), "Command failed")
                    }
                    _ => ("Mode change rejected", "Mode change failed"),
                };
                let why = match res {
                    MavResult::MAV_RESULT_DENIED | MavResult::MAV_RESULT_TEMPORARILY_REJECTED => "vehicle refused (check pre-arm messages)",
                    MavResult::MAV_RESULT_UNSUPPORTED => "not supported",
                    _ => "failed",
                };
                self.push(vec![cmd_alert(format!("{what}: {why}"), spoken.into())]);
            }
            _ => {}
        }
    }
}

fn cmd_alert(text: String, speech: String) -> Alert {
    Alert { kind: AlertKind::Command, severity: Severity::Warning, text, speech }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::VehicleClass;
    use mavlink::ardupilotmega::{GpsFixType, ATTITUDE_DATA, COMMAND_ACK_DATA, GPS_RAW_INT_DATA, HEARTBEAT_DATA};

    #[derive(Default)]
    struct Rec(Mutex<Vec<MavMessage>>);
    impl MavSender for Rec {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            self.0.lock().unwrap().push(m.clone());
            Ok(())
        }
    }

    fn setup(ap: Autopilot) -> (TelemetryService, MessageRouter, Arc<Rec>) {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn = Arc::new(move || Some(Target { system_id: 1, component_id: 1, autopilot: ap, class: VehicleClass::Copter }));
        (TelemetryService::start(rec.clone(), &router, target).unwrap(), router, rec)
    }

    fn vehicle(r: &MessageRouter, m: MavMessage) {
        r.sink()(&MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &m);
    }

    fn wait(svc: &TelemetryService, p: impl Fn(&FlightTelemetry) -> bool) -> FlightTelemetry {
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let s = svc.snapshot();
            if p(&s) {
                return s;
            }
            assert!(Instant::now() < end, "timeout: {s:?}");
            thread::sleep(Duration::from_millis(10));
        }
    }

    fn hb(armed: bool, mode: u32) -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: mode,
            base_mode: if armed { MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED } else { MavModeFlag::empty() },
            ..Default::default()
        })
    }

    #[test]
    fn parses_attitude_and_mode_and_alerts() {
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        vehicle(&r, hb(false, 0));
        vehicle(&r, MavMessage::ATTITUDE(ATTITUDE_DATA { roll: 0.1, pitch: -0.2, ..Default::default() }));
        let s = wait(&svc, |s| s.mode == "Stabilize" && s.roll != 0.0);
        assert!((s.roll - 5.7296).abs() < 1e-3 && (s.pitch + 11.459).abs() < 1e-2);
        vehicle(&r, hb(true, 6));
        wait(&svc, |s| s.armed && s.mode == "RTL");
        let alerts = svc.drain_alerts();
        let speech: Vec<&str> = alerts.iter().map(|a| a.speech.as_str()).collect();
        assert!(speech.contains(&"Armed") && speech.contains(&"Mode: Return to launch"), "{speech:?}");
        // stream rates are requested on the first tick (≤100 ms) after the vehicle appears
        let end = Instant::now() + Duration::from_secs(2);
        let requested = |rec: &Rec| {
            let sent = rec.0.lock().unwrap();
            sent.iter().filter(|m| matches!(m, MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)).count()
        };
        while requested(&rec) < stream_table(StreamProfile::Normal, Autopilot::ArduPilot).len() {
            assert!(Instant::now() < end, "stream rates not requested");
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn px4_set_mode_splits_main_and_sub() {
        let (svc, _r, rec) = setup(Autopilot::Px4);
        svc.set_mode((4 << 16) | (5 << 24)); // AUTO.RTL
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let found = rec.0.lock().unwrap().iter().find_map(|m| match m {
                MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_DO_SET_MODE => Some((d.param1, d.param2, d.param3)),
                _ => None,
            });
            if let Some(p) = found {
                assert_eq!(p, (1.0, 4.0, 5.0));
                break;
            }
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn rejected_arm_becomes_alert() {
        let (svc, r, _rec) = setup(Autopilot::ArduPilot);
        svc.arm(true);
        thread::sleep(Duration::from_millis(100));
        vehicle(
            &r,
            MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                result: MavResult::MAV_RESULT_FAILED,
                ..Default::default()
            }),
        );
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            if svc.drain_alerts().iter().any(|a| a.text.starts_with("Arming rejected")) {
                break;
            }
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
    }

    /// Waits for a COMMAND_LONG with `cmd` (optionally the n-th one) and returns its params.
    fn sent_cmd(rec: &Rec, cmd: MavCmd) -> [f32; 7] {
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let found = rec.0.lock().unwrap().iter().rev().find_map(|m| match m {
                MavMessage::COMMAND_LONG(d) if d.command == cmd => Some([d.param1, d.param2, d.param3, d.param4, d.param5, d.param6, d.param7]),
                _ => None,
            });
            if let Some(p) = found {
                return p;
            }
            assert!(Instant::now() < end, "{cmd:?} not sent");
            thread::sleep(Duration::from_millis(10));
        }
    }

    fn ack(r: &MessageRouter, command: MavCmd, result: MavResult) {
        vehicle(r, MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command, result, ..Default::default() }));
    }

    #[test]
    fn ardupilot_takeoff_sequence() {
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        svc.action(FlightAction::Takeoff { alt: 10.0 });
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE)[1], 4.0); // GUIDED
        ack(&r, MavCmd::MAV_CMD_DO_SET_MODE, MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM)[0], 1.0);
        ack(&r, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_NAV_TAKEOFF)[6], 10.0);
        ack(&r, MavCmd::MAV_CMD_NAV_TAKEOFF, MavResult::MAV_RESULT_ACCEPTED);
        let end = Instant::now() + Duration::from_secs(2);
        while !svc.drain_alerts().iter().any(|a| a.text == "Taking off to 10 m") {
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn px4_takeoff_uses_amsl_and_arms_first() {
        let (svc, r, rec) = setup(Autopilot::Px4);
        vehicle(
            &r,
            MavMessage::GLOBAL_POSITION_INT(mavlink::ardupilotmega::GLOBAL_POSITION_INT_DATA { alt: 30_500, relative_alt: 500, hdg: u16::MAX, ..Default::default() }),
        );
        wait(&svc, |s| s.alt_amsl > 30.0);
        svc.action(FlightAction::Takeoff { alt: 15.0 });
        sent_cmd(&rec, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM);
        assert!(!rec.0.lock().unwrap().iter().any(|m| matches!(m, MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_DO_SET_MODE)));
        ack(&r, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, MavResult::MAV_RESULT_ACCEPTED);
        let p = sent_cmd(&rec, MavCmd::MAV_CMD_NAV_TAKEOFF);
        assert!((p[6] - 45.0).abs() < 1e-3, "{p:?}"); // home 30 m AMSL + 15
        assert!(p[4].is_nan() && p[5].is_nan());
    }

    #[test]
    fn rejected_takeoff_step_aborts_sequence() {
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        svc.action(FlightAction::Takeoff { alt: 10.0 });
        sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE);
        ack(&r, MavCmd::MAV_CMD_DO_SET_MODE, MavResult::MAV_RESULT_ACCEPTED);
        sent_cmd(&rec, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM);
        ack(&r, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, MavResult::MAV_RESULT_DENIED);
        let end = Instant::now() + Duration::from_secs(2);
        while !svc.drain_alerts().iter().any(|a| a.text.starts_with("Takeoff stopped: the drone refused to arm")) {
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
        thread::sleep(Duration::from_millis(150));
        assert!(!rec.0.lock().unwrap().iter().any(|m| matches!(m, MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_NAV_TAKEOFF)));
    }

    #[test]
    fn pause_falls_back_to_loiter_on_ardupilot() {
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        svc.action(FlightAction::Pause);
        sent_cmd(&rec, MavCmd::MAV_CMD_DO_PAUSE_CONTINUE);
        ack(&r, MavCmd::MAV_CMD_DO_PAUSE_CONTINUE, MavResult::MAV_RESULT_UNSUPPORTED);
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE)[1], 5.0);
    }

    #[test]
    fn goto_requires_armed_and_uses_command_int() {
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        svc.action(FlightAction::GoTo { lat: 23.81, lon: 90.41, alt: Some(25.0) });
        let end = Instant::now() + Duration::from_secs(2);
        while !svc.drain_alerts().iter().any(|a| a.text.starts_with("Take off first")) {
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
        vehicle(&r, hb(true, 4));
        wait(&svc, |s| s.armed);
        svc.action(FlightAction::GoTo { lat: 23.81, lon: 90.41, alt: Some(25.0) });
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let got = rec.0.lock().unwrap().iter().find_map(|m| match m {
                MavMessage::COMMAND_INT(d) if d.command == MavCmd::MAV_CMD_DO_REPOSITION => Some((d.x, d.y, d.z, d.frame)),
                _ => None,
            });
            if let Some(g) = got {
                assert_eq!(g, (238_100_000, 904_100_000, 25.0, MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT));
                break;
            }
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn px4_goto_sends_an_amsl_altitude() {
        let (svc, r, rec) = setup(Autopilot::Px4);
        vehicle(&r, hb(true, 0));
        // 500 m AMSL at 20 m above home: home is at 480 m
        vehicle(&r, MavMessage::GLOBAL_POSITION_INT(mavlink::ardupilotmega::GLOBAL_POSITION_INT_DATA { alt: 500_000, relative_alt: 20_000, hdg: u16::MAX, ..Default::default() }));
        wait(&svc, |s| s.armed && s.alt_amsl > 499.0);
        svc.action(FlightAction::GoTo { lat: 23.81, lon: 90.41, alt: Some(15.0) });
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let got = rec.0.lock().unwrap().iter().find_map(|m| match m {
                MavMessage::COMMAND_INT(d) if d.command == MavCmd::MAV_CMD_DO_REPOSITION => Some((d.z, d.frame)),
                _ => None,
            });
            if let Some(g) = got {
                assert_eq!(g, (495.0, MavFrame::MAV_FRAME_GLOBAL_INT));
                break;
            }
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
    }

    #[test]
    fn prearm_text_drives_readiness() {
        let (svc, r, _rec) = setup(Autopilot::ArduPilot);
        vehicle(&r, hb(false, 0));
        vehicle(
            &r,
            MavMessage::STATUSTEXT(mavlink::ardupilotmega::STATUSTEXT_DATA {
                severity: mavlink::ardupilotmega::MavSeverity::MAV_SEVERITY_CRITICAL,
                text: {
                    let mut t = [0u8; 50];
                    let s = b"PreArm: Compass not calibrated";
                    t[..s.len()].copy_from_slice(s);
                    t
                },
                ..Default::default()
            }),
        );
        let s = wait(&svc, |s| s.readiness.level == readiness::Level::NotReady);
        assert_eq!(s.readiness.headline, "Compass needs calibration");
        vehicle(&r, hb(true, 0)); // armed → pre-arm list cleared
        wait(&svc, |s| s.readiness.level == readiness::Level::Flying);
    }

    #[test]
    fn low_profile_requests_reduced_rates() {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        let svc = TelemetryService::start_with(rec.clone(), &router, target, StreamProfile::Low).unwrap();
        let p = sent_cmd(&rec, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL);
        let _ = p;
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let att = rec.0.lock().unwrap().iter().find_map(|m| match m {
                MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL && d.param1 == 30.0 => Some(d.param2),
                _ => None,
            });
            if let Some(us) = att {
                assert_eq!(us, 125_000.0); // 8 Hz
                break;
            }
            assert!(Instant::now() < end);
            thread::sleep(Duration::from_millis(10));
        }
        assert!(wait(&svc, |s| s.low_bandwidth).low_bandwidth);
    }

    #[test]
    fn energy_and_health_from_messages() {
        use mavlink::ardupilotmega::{GLOBAL_POSITION_INT_DATA, HOME_POSITION_DATA, SYS_STATUS_DATA, VIBRATION_DATA, WIND_DATA};
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        svc.set_battery_capacity(Some(5000.0));
        vehicle(&r, MavMessage::HOME_POSITION(HOME_POSITION_DATA { latitude: 238_103_000, longitude: 904_125_000, ..Default::default() }));
        vehicle(&r, MavMessage::SYS_STATUS(SYS_STATUS_DATA { voltage_battery: 16_000, current_battery: 2000, battery_remaining: 80, ..Default::default() }));
        vehicle(&r, hb(true, 4));
        // 800 m north, 30 m up, light wind from the south (headwind on the way home)
        vehicle(
            &r,
            MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { lat: 238_103_000 + 71_946, lon: 904_125_000, relative_alt: 30_000, hdg: u16::MAX, ..Default::default() }),
        );
        vehicle(&r, MavMessage::WIND(WIND_DATA { direction: 180.0, speed: 2.0, speed_z: 0.0 }));
        vehicle(&r, MavMessage::VIBRATION(VIBRATION_DATA { vibration_x: 35.0, vibration_y: 10.0, vibration_z: 12.0, ..Default::default() }));
        let s = wait(&svc, |s| s.energy.return_cost_pct.is_some() && s.health.items.iter().any(|i| i.id == "vibration" && i.state != super::super::health::HealthState::Unknown));
        let e = &s.energy;
        assert!((e.dist_home_m.unwrap() - 800.0).abs() < 2.0, "{e:?}");
        assert!((e.burn_pct_min.unwrap() - 6.667).abs() < 0.01);
        // 800 / (8 − 2) + landing 40 + 5 = 178.3 s × 0.1111 %/s
        assert!((e.return_cost_pct.unwrap() - 19.81).abs() < 0.2, "{e:?}");
        assert_eq!(e.state, super::super::energy::EnergyState::Ok);
        assert_eq!(s.health.items[0].id, "vibration"); // the bad item sorts first
        assert_eq!(s.health.grade, "Fix the red items before flying");
        // health streams requested for ArduPilot only (no PX4 HIGHRES_IMU)
        let ids: Vec<f32> = rec.0.lock().unwrap().iter().filter_map(|m| match m {
            MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => Some(d.param1),
            _ => None,
        }).collect();
        assert!(ids.contains(&241.0) && ids.contains(&27.0) && !ids.contains(&105.0), "{ids:?}");
    }

    #[test]
    fn firmware_version_and_identity() {
        assert_eq!(firmware_string((4 << 24) | (5 << 16) | (7 << 8) | 255), "4.5.7");
        assert_eq!(firmware_string((1 << 24) | (15 << 16) | (0 << 8) | 128), "1.15.0 beta");
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_REQUEST_MESSAGE)[0], 370.0);
        vehicle(
            &r,
            MavMessage::AUTOPILOT_VERSION(mavlink::ardupilotmega::AUTOPILOT_VERSION_DATA {
                uid: 0xDEAD_BEEF,
                flight_sw_version: (4 << 24) | (5 << 16) | (7 << 8) | 255,
                ..Default::default()
            }),
        );
        let s = wait(&svc, |s| s.identity.is_some());
        assert_eq!(s.identity.unwrap().firmware, "4.5.7");
    }

    #[test]
    fn flight_report_on_disarm() {
        use mavlink::ardupilotmega::{GLOBAL_POSITION_INT_DATA, SERVO_OUTPUT_RAW_DATA, VFR_HUD_DATA};
        let (svc, r, _rec) = setup(Autopilot::ArduPilot);
        svc.set_motor_map(Some(MotorMap { outputs: (0..4).map(|i| (i, i as u8 + 1)).collect(), pwm_min: 1000.0, pwm_max: 2000.0, geometry: super::super::analysis::quad_x() }));
        vehicle(&r, hb(false, 5));
        vehicle(&r, hb(true, 5));
        wait(&svc, |s| s.armed);
        vehicle(&r, MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { relative_alt: 12_000, hdg: u16::MAX, ..Default::default() }));
        wait(&svc, |s| s.alt_rel > 11.0);
        for _ in 0..40 {
            vehicle(&r, MavMessage::VFR_HUD(VFR_HUD_DATA { throttle: 42, groundspeed: 0.3, ..Default::default() }));
            vehicle(&r, MavMessage::SERVO_OUTPUT_RAW(SERVO_OUTPUT_RAW_DATA { servo1_raw: 1560, servo2_raw: 1440, servo3_raw: 1560, servo4_raw: 1440, ..Default::default() }));
        }
        thread::sleep(Duration::from_millis(100));
        vehicle(&r, hb(false, 5));
        let s = wait(&svc, |s| s.analysis.is_some());
        assert!(!s.armed && s.analysis_seq == 1);
        let a = s.analysis.unwrap();
        assert!(a.findings[0].title.starts_with("Nose-heavy"), "{:?}", a.findings);
        assert_eq!(a.hover_throttle, Some(42.0));
    }

    #[test]
    fn ardupilot_mission_start_takes_off_then_auto() {
        use mavlink::ardupilotmega::GLOBAL_POSITION_INT_DATA;
        let (svc, r, rec) = setup(Autopilot::ArduPilot);
        svc.action(FlightAction::StartMission { alt: 20.0 });
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE)[1], 4.0);
        ack(&r, MavCmd::MAV_CMD_DO_SET_MODE, MavResult::MAV_RESULT_ACCEPTED);
        sent_cmd(&rec, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM);
        ack(&r, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_NAV_TAKEOFF)[6], 20.0);
        ack(&r, MavCmd::MAV_CMD_NAV_TAKEOFF, MavResult::MAV_RESULT_ACCEPTED);
        vehicle(&r, hb(true, 4));
        // still climbing: no Auto yet
        vehicle(&r, MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { relative_alt: 8_000, hdg: u16::MAX, ..Default::default() }));
        thread::sleep(Duration::from_millis(250));
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE)[1], 4.0);
        vehicle(&r, MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { relative_alt: 18_000, hdg: u16::MAX, ..Default::default() }));
        let end = Instant::now() + Duration::from_secs(2);
        while sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE)[1] != 3.0 {
            assert!(Instant::now() < end, "Auto not requested");
            thread::sleep(Duration::from_millis(10));
        }
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_DO_SET_MODE)[0], 129.0); // custom mode + armed bit
    }

    #[test]
    fn px4_mission_start_arms_then_starts() {
        let (svc, r, rec) = setup(Autopilot::Px4);
        svc.action(FlightAction::StartMission { alt: 20.0 });
        sent_cmd(&rec, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM);
        ack(&r, MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, MavResult::MAV_RESULT_ACCEPTED);
        assert_eq!(sent_cmd(&rec, MavCmd::MAV_CMD_MISSION_START)[0], 0.0);
    }

    #[test]
    fn gps_fields() {
        let (svc, r, _rec) = setup(Autopilot::ArduPilot);
        vehicle(
            &r,
            MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA { fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX, satellites_visible: 14, eph: 87, ..Default::default() }),
        );
        let s = wait(&svc, |s| s.gps.fix == 3);
        assert_eq!((s.gps.sats, s.gps.hdop), (Some(14), Some(0.87)));
    }
}
