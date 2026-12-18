//! Vehicle backends: how a transport becomes a full set of service clients.
//!
//! The UI shell asks a `VehicleBackend` to open a vehicle and gets back a `VehicleSession`: every
//! protocol-neutral client trait, ready to use. `MavlinkBackend` is the only backend today; a
//! proprietary FC protocol adds its own next to it and the shell does not change.
use crate::core::mavlink::ack::{AckWaiter, Answer};
use crate::core::mavlink::command as cmd;
use crate::core::ops::VehicleOp;
use crate::core::mavlink::{target_from_state, LinkConfig, LinkEvent, LinkHandle, LinkManager, MessageRouter};
use crate::core::telemetry::{SharedState, StreamProfile, TelemetryService, VehicleState};
use crate::core::transport::TransportConfig;
use crate::core::vehicle::FlightService;
use crate::services::calibration::{CalibrationClient, CalibrationService};
use crate::services::console::{Console, ConsoleClient};
use crate::services::geo::{GeoClient, GeoService};
use crate::services::inspector::{Inspector, InspectorClient};
use crate::services::logs::{LogClient, LogService};
use crate::services::mission::{MissionClient, MissionService};
use crate::services::p2::P2Service;
use crate::services::param::{ParamClient, ParamMetaDb, ParamService, RetryPolicy};
use crate::services::traffic::{Traffic, TrafficClient};
use crate::services::tuning::{TuningClient, TuningService};
use std::sync::Arc;

/// Everything the shell needs from one connected vehicle.
///
/// Field order matters for drop: services unsubscribe before the link thread stops.
pub struct VehicleSession {
    pub telemetry: Box<dyn FlightService>,
    pub params: Box<dyn ParamClient>,
    pub calib: Box<dyn CalibrationClient>,
    pub mission: Box<dyn MissionClient>,
    pub tuning: Box<dyn TuningClient>,
    pub logs: Box<dyn LogClient>,
    pub inspector: Box<dyn InspectorClient>,
    pub geo: Arc<dyn GeoClient>,
    /// File access on the vehicle (MAVFTP); `None` on backends without a file system (the simulator).
    pub ftp: Option<Arc<crate::services::ftp::FtpService>>,
    /// CAN peripherals behind the autopilot (DroneCAN); `None` on backends without a CAN bus.
    pub dronecan: Option<Arc<crate::services::dronecan::DroneCanService>>,
    /// JIYI P2 helper (data streams, FC self test); `None` on backends that never see a P2 board.
    /// It sends nothing unless the link is actually in the P2 dialect.
    pub p2: Option<Arc<P2Service>>,
    pub console: Box<dyn ConsoleClient>,
    pub traffic: Box<dyn TrafficClient>,
    pub link: Box<dyn VehicleLink>,
    pub commands: Box<dyn VehicleCommands>,
    /// Whatever the backend must keep alive for the session's lifetime (e.g. MAVLink's message router).
    pub _keep_alive: Box<dyn std::any::Any + Send>,
}

/// Connection status as the shell sees it, whatever the protocol.
pub trait VehicleLink: Send {
    /// Link up/down, detected vehicle (id, autopilot, armed), last heartbeat, resolved transport.
    fn state(&self) -> VehicleState;
    /// Next link event (connecting, connected, disconnected, vehicle detected), non-blocking.
    fn try_event(&self) -> Option<LinkEvent>;
}

/// Fire-and-forget vehicle commands the shell issues directly. Each returns once the command is
/// sent (the vehicle's answer shows up as telemetry/alerts).
pub trait VehicleCommands: Send + Sync {
    /// Degrees: pitch -90 is straight down, 0 level; yaw relative to the nose.
    fn gimbal(&self, pitch: f32, yaw: f32) -> Result<(), String>;
    fn photo(&self) -> Result<(), String>;
    /// `count` photos `seconds` apart (count 0 = until stopped).
    fn photo_interval(&self, seconds: f32, count: u16) -> Result<(), String>;
    fn stop_photos(&self) -> Result<(), String>;
    fn video(&self, start: bool) -> Result<(), String>;
    /// `motor` is 1-based; `count` > 1 runs that many motors in sequence.
    fn motor_test(&self, motor: u8, percent: f32, seconds: f32, count: u8) -> Result<(), String>;
    /// Reboots the autopilot into its bootloader. Refuses without a live heartbeat or while armed.
    fn reboot_to_bootloader(&self) -> Result<(), String>;
    /// Runs a one-off operation and reports the vehicle's answer as a sentence (`Err` when it refused).
    fn operate(&self, op: VehicleOp) -> Result<String, String>;
}

pub struct OpenOptions {
    /// Parameter descriptions to start with (replaceable later via `ParamClient::set_meta`).
    pub meta: Arc<ParamMetaDb>,
    pub profile: StreamProfile,
    /// Folder to record this session's MAVLink traffic into (a `.tlog` per session). Ignored for
    /// replays and for backends that do not speak MAVLink.
    pub record_dir: Option<std::path::PathBuf>,
    /// Several vehicles on one link: control this MAVLink system id (None = the first one heard).
    pub vehicle_id: Option<u8>,
}

pub trait VehicleBackend: Send + Sync {
    fn open(&self, transport: &TransportConfig, opts: OpenOptions) -> std::io::Result<VehicleSession>;
}

pub struct MavlinkBackend;

impl VehicleBackend for MavlinkBackend {
    fn open(&self, transport: &TransportConfig, opts: OpenOptions) -> std::io::Result<VehicleSession> {
        let router = MessageRouter::new();
        let recorder = match (&opts.record_dir, transport) {
            (Some(dir), t) if !matches!(t, TransportConfig::Tlog { .. }) => {
                crate::core::tlog::prune(dir, 29);
                match crate::core::tlog::TlogRecorder::start(&router, dir.join(crate::core::tlog::new_name())) {
                    Ok(r) => Some(r),
                    Err(e) => {
                        log::warn!("can't record the session: {e}");
                        None
                    }
                }
            }
            _ => None,
        };
        let link = LinkManager::start(LinkConfig { vehicle_id: opts.vehicle_id, ..LinkConfig::new(transport.clone()) }, Some(router.sink()))?;
        let acks = AckWaiter::new(&router);
        let commands = MavlinkCommands { handle: link.handle(), state: link.state.clone(), acks };
        let sender = || Arc::new(link.handle());
        let target = || target_from_state(link.state.clone());
        let params = ParamService::start(sender(), &router, target(), opts.meta, RetryPolicy::default())?;
        let is_p2 = || -> Arc<dyn Fn() -> bool + Send + Sync> {
            let st = link.state.clone();
            Arc::new(move || st.p2_link())
        };
        let calib = CalibrationService::start_with_p2(sender(), &router, target(), Some(is_p2()))?;
        let p2 = Arc::new(P2Service::start(sender(), &router, target(), is_p2())?);
        let mission = MissionService::start(sender(), &router, target())?;
        let tuning = TuningService::start(sender(), &router, target());
        let logs = LogService::start(sender(), &router, target());
        let inspector = Inspector::start(&router);
        let traffic = Traffic::start(&router);
        let console = Console::start(sender(), &router, target());
        let geo = GeoService::start(sender(), &router, target());
        let ftp = Arc::new(crate::services::ftp::FtpService::start(sender(), &router, target()));
        let dronecan = Arc::new(crate::services::dronecan::DroneCanService::start(sender(), &router, target()));
        let telemetry = TelemetryService::start_with(sender(), &router, target(), opts.profile)?;
        Ok(VehicleSession {
            telemetry: Box::new(telemetry),
            params: Box::new(params),
            calib: Box::new(calib),
            mission: Box::new(mission),
            tuning: Box::new(tuning),
            logs: Box::new(logs),
            inspector: Box::new(inspector),
            geo: Arc::new(geo),
            ftp: Some(ftp),
            dronecan: Some(dronecan),
            p2: Some(p2),
            console: Box::new(console),
            traffic: Box::new(traffic),
            link: Box::new(MavlinkLink(link)),
            commands: Box::new(commands),
            _keep_alive: Box::new((router, recorder)),
        })
    }
}

struct MavlinkLink(LinkManager);

impl VehicleLink for MavlinkLink {
    fn state(&self) -> VehicleState {
        self.0.state.snapshot()
    }
    fn try_event(&self) -> Option<LinkEvent> {
        self.0.events.try_recv().ok()
    }
}

struct MavlinkCommands {
    handle: LinkHandle,
    state: Arc<SharedState>,
    acks: AckWaiter,
}

impl MavlinkCommands {
    fn send(&self, f: impl FnOnce(u8, u8) -> crate::core::mavlink::MavMessage) -> Result<(), String> {
        let t = target_from_state(self.state.clone())().ok_or("no vehicle")?;
        self.handle.send(&f(t.system_id, t.component_id))
    }
}

impl VehicleCommands for MavlinkCommands {
    fn gimbal(&self, pitch: f32, yaw: f32) -> Result<(), String> {
        self.send(|s, c| cmd::gimbal_angles(s, c, pitch, yaw))
    }
    fn photo(&self) -> Result<(), String> {
        self.send(|s, c| cmd::capture_photos(s, c, 0.0, 1))
    }
    fn photo_interval(&self, seconds: f32, count: u16) -> Result<(), String> {
        self.send(|s, c| cmd::capture_photos(s, c, seconds, count))
    }
    fn stop_photos(&self) -> Result<(), String> {
        self.send(cmd::stop_capture)
    }
    fn video(&self, start: bool) -> Result<(), String> {
        self.send(|s, c| cmd::video_capture(s, c, start))
    }
    fn motor_test(&self, motor: u8, percent: f32, seconds: f32, count: u8) -> Result<(), String> {
        self.send(|s, c| cmd::motor_test(s, c, motor, percent, seconds, count))
    }
    fn reboot_to_bootloader(&self) -> Result<(), String> {
        let snap = self.state.snapshot();
        let v = snap.vehicle.as_ref().filter(|_| snap.vehicle_alive()).ok_or("no heartbeat from the vehicle")?;
        if v.armed {
            return Err("vehicle is armed — disarm before flashing".into());
        }
        let msg = cmd::reboot_to_bootloader(v.system_id, v.component_id);
        self.handle.send(&msg)?;
        std::thread::sleep(std::time::Duration::from_millis(100));
        let _ = self.handle.send(&msg); // a lost first command shouldn't cost a 10 s timeout
        Ok(())
    }
    fn operate(&self, op: VehicleOp) -> Result<String, String> {
        op.validate()?;
        if op.ground_only() && self.state.snapshot().vehicle.as_ref().is_some_and(|v| v.armed) {
            return Err("the vehicle is armed: disarm first".into());
        }
        self.operate_inner(op)
    }
}

impl MavlinkCommands {
    /// Sends a command and waits briefly for the vehicle's answer.
    fn run(&self, name: &str, command: mavlink::ardupilotmega::MavCmd, build: impl FnOnce(u8, u8) -> crate::core::mavlink::MavMessage) -> Result<String, String> {
        self.acks.clear();
        self.send(build)?;
        // some commands are only answered after the work is done (calibration): give those longer
        match self.acks.wait(command as u32, std::time::Duration::from_millis(2500)) {
            Answer::Accepted => Ok(format!("{name}: accepted")),
            Answer::InProgress => Ok(format!("{name}: started")),
            Answer::Refused(why) => Err(format!("{name}: {why}")),
            Answer::NoAnswer => Ok(format!("{name}: sent (the vehicle did not answer; check its messages)")),
        }
    }

    fn operate_inner(&self, op: VehicleOp) -> Result<String, String> {
        use mavlink::ardupilotmega::{MavCmd as C, MavFrame, SET_GPS_GLOBAL_ORIGIN_DATA, SYSTEM_TIME_DATA};
        let long = |c: C, p: [f32; 7]| move |s: u8, k: u8| cmd::command_long(s, k, c, p);
        match op {
            VehicleOp::CalibrateBaro => self.run("Barometer calibration", C::MAV_CMD_PREFLIGHT_CALIBRATION, long(C::MAV_CMD_PREFLIGHT_CALIBRATION, [0., 0., 1., 0., 0., 0., 0.])),
            VehicleOp::MissionStart => self.run("Mission start", C::MAV_CMD_MISSION_START, long(C::MAV_CMD_MISSION_START, [0.; 7])),
            VehicleOp::RebootAutopilot => self.run("Reboot", C::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, long(C::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [1., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::RebootMassStorage => self.run("Reboot to mass storage", C::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, long(C::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [5., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::BatteryReset => self.run("Battery reset", C::MAV_CMD_BATTERY_RESET, long(C::MAV_CMD_BATTERY_RESET, [255., 100., 0., 0., 0., 0., 0.])),
            VehicleOp::TerminateFlight => self.run("Terminate flight", C::MAV_CMD_DO_FLIGHTTERMINATION, long(C::MAV_CMD_DO_FLIGHTTERMINATION, [1., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::ParachuteRelease => self.run("Parachute", C::MAV_CMD_DO_PARACHUTE, long(C::MAV_CMD_DO_PARACHUTE, [2., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::FormatSd => self.run("Format SD card", C::MAV_CMD_STORAGE_FORMAT, long(C::MAV_CMD_STORAGE_FORMAT, [1., 1., 0., 0., 0., 0., 0.])),
            VehicleOp::ScriptStop => self.run("Stop scripts", C::MAV_CMD_SCRIPTING, long(C::MAV_CMD_SCRIPTING, [2., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::ScriptRestart => self.run("Restart scripts", C::MAV_CMD_SCRIPTING, long(C::MAV_CMD_SCRIPTING, [3., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::SetHomeHere => self.run("Set home here", C::MAV_CMD_DO_SET_HOME, long(C::MAV_CMD_DO_SET_HOME, [1., 0., 0., 0., 0., 0., 0.])),
            VehicleOp::SetHome { lat, lon, alt } => {
                self.run("Set home", C::MAV_CMD_DO_SET_HOME, move |s, k| cmd::command_int(s, k, C::MAV_CMD_DO_SET_HOME, MavFrame::MAV_FRAME_GLOBAL, [0.; 4], lat, lon, alt))
            }
            VehicleOp::SetEkfOrigin { lat, lon, alt } => {
                self.send(|s, _| {
                    crate::core::mavlink::MavMessage::SET_GPS_GLOBAL_ORIGIN(SET_GPS_GLOBAL_ORIGIN_DATA {
                        latitude: (lat * 1e7).round() as i32,
                        longitude: (lon * 1e7).round() as i32,
                        altitude: (alt * 1000.0).round() as i32,
                        target_system: s,
                        time_usec: 0,
                    })
                })?;
                Ok("EKF origin sent (the vehicle only accepts it before the filter has an origin, i.e. before a GPS lock; it gives no answer)".into())
            }
            VehicleOp::SetServo { channel, pwm } => self.run(&format!("Servo {channel}"), C::MAV_CMD_DO_SET_SERVO, long(C::MAV_CMD_DO_SET_SERVO, [channel as f32, pwm as f32, 0., 0., 0., 0., 0.])),
            VehicleOp::SetRelay { index, on } => self.run(&format!("Relay {index}"), C::MAV_CMD_DO_SET_RELAY, long(C::MAV_CMD_DO_SET_RELAY, [index as f32, if on { 1. } else { 0. }, 0., 0., 0., 0., 0.])),
            VehicleOp::RepeatServo { channel, pwm, count, cycle_s } => {
                self.run(&format!("Servo {channel} repeat"), C::MAV_CMD_DO_REPEAT_SERVO, long(C::MAV_CMD_DO_REPEAT_SERVO, [channel as f32, pwm as f32, count as f32, cycle_s, 0., 0., 0.]))
            }
            VehicleOp::RepeatRelay { index, count, cycle_s } => self.run(&format!("Relay {index} repeat"), C::MAV_CMD_DO_REPEAT_RELAY, long(C::MAV_CMD_DO_REPEAT_RELAY, [index as f32, count as f32, cycle_s, 0., 0., 0., 0.])),
            VehicleOp::AuxFunction { function, position } => self.run(&format!("Switch function {function}"), C::MAV_CMD_DO_AUX_FUNCTION, long(C::MAV_CMD_DO_AUX_FUNCTION, [function as f32, position as f32, 0., 0., 0., 0., 0.])),
            VehicleOp::SystemTime => {
                let us = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_micros() as u64).map_err(|e| e.to_string())?;
                self.send(|_, _| crate::core::mavlink::MavMessage::SYSTEM_TIME(SYSTEM_TIME_DATA { time_unix_usec: us, time_boot_ms: 0 }))?;
                Ok("Clock sent".into())
            }
            VehicleOp::Custom { command, params } => {
                use num_traits::FromPrimitive;
                let c = C::from_u16(command).ok_or_else(|| format!("{command} is not a known command number"))?;
                self.run(&format!("Command {command}"), c, long(c, params))
            }
        }
    }
}
