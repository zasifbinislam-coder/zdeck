//! Calibration worker (`gcs-calib` thread). Same pattern as the param service: a router
//! subscription forwards relevant messages into a channel; the worker owns all state machines
//! and publishes a versioned snapshot the UI polls.
use super::accel::{AccelPose, AccelState, CalPhase, AP_POS_FAILED, AP_POS_SUCCESS};
use super::quick::{QuickKind, QuickState};
use super::mag::{MagSamples, MagState};
use super::rc::{RcMap, RcState};
use super::statustext::{parse_ap_accel, parse_px4_cal, text_of, ApAccelText, Px4Cal};
use crate::core::mavlink::command::{command_long, is_success, set_message_interval, CommandTracker};
use crate::core::mavlink::{Autopilot, MavHeader, MavMessage, MavSender, MessageRouter, Subscription, Target, TargetFn};
use mavlink::ardupilotmega::{MagCalStatus, MavCmd, MavResult};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

const MSG_RAW_IMU: u32 = 27;
const MSG_RC_CHANNELS: u32 = 65;
const MSG_MAG_CAL_PROGRESS: u32 = 191;
const MSG_MAG_CAL_REPORT: u32 = 192;
const MSG_HIGHRES_IMU: u32 = 105;
const LOG_LINES: usize = 60;

#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type")]
pub enum CalCommand {
    StartAccel,
    /// Level-horizon (AHRS trim) calibration: one command, one answer.
    Level,
    /// Gyroscope calibration: one command, one answer.
    Gyro,
    /// PX4 ESC calibration (battery unplugged, props off). ArduPilot does it with `ESC_CALIBRATION`.
    Esc,
    /// ArduPilot: "vehicle is in the requested pose".
    ConfirmAccel,
    CancelAccel,
    StartMag,
    AcceptMag,
    CancelMag,
    /// Ask the vehicle to stream RC_CHANNELS at 20 Hz (on) or back to default (off).
    RcStream { on: bool },
    RcStart,
    RcNext,
    RcFinish { map: RcMap },
    RcCancel,
    ClearLog,
}

#[derive(Debug, Clone, Serialize)]
pub struct LogLine {
    pub severity: String,
    pub text: String,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct CalibSnapshot {
    pub version: u64,
    pub accel: AccelState,
    pub mag: MagState,
    pub rc: RcState,
    /// Level / gyro calibration (single command each).
    pub quick: super::quick::QuickState,
    pub esc: super::esc::EscState,
    /// Vehicle STATUSTEXT received while a calibration was active.
    pub log: VecDeque<LogLine>,
}

#[derive(Default)]
struct Shared {
    snap: CalibSnapshot,
    samples: MagSamples,
}

enum Input {
    Cmd(CalCommand),
    Msg(MavHeader, MavMessage),
    Shutdown,
}

pub struct CalibrationService {
    tx: Sender<Input>,
    shared: Arc<Mutex<Shared>>,
    _sub: Subscription,
}

impl CalibrationService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> std::io::Result<Self> {
        Self::start_with_p2(sender, router, target, None)
    }

    /// `is_p2` says whether the link currently speaks the JIYI P2 dialect. Only then is the
    /// old-firmware accelerometer handshake used (see `P2_*` handling in the worker); every other
    /// vehicle takes the unchanged standard path.
    pub fn start_with_p2(
        sender: Arc<dyn MavSender>,
        router: &MessageRouter,
        target: TargetFn,
        is_p2: Option<IsP2>,
    ) -> std::io::Result<Self> {
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(Shared::default()));

        let fwd = Mutex::new(tx.clone());
        let sub = router.subscribe(Arc::new(move |hdr: &MavHeader, msg: &MavMessage| {
            let wanted = matches!(
                msg,
                MavMessage::STATUSTEXT(_)
                    | MavMessage::COMMAND_ACK(_)
                    | MavMessage::COMMAND_LONG(_)
                    | MavMessage::MAG_CAL_PROGRESS(_)
                    | MavMessage::MAG_CAL_REPORT(_)
                    | MavMessage::RAW_IMU(_)
                    | MavMessage::SCALED_IMU(_)
                    | MavMessage::HIGHRES_IMU(_)
                    | MavMessage::RC_CHANNELS(_)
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
            tracker: CommandTracker::new(Duration::from_millis(1500), 2),
            target: None,
            last_rc: None,
            mag_src: None,
            is_p2,
        };
        thread::Builder::new().name("gcs-calib".into()).spawn(move || worker.run(rx))?;
        Ok(Self { tx, shared, _sub: sub })
    }

    pub fn send(&self, cmd: CalCommand) {
        let _ = self.tx.send(Input::Cmd(cmd));
    }

    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn version(&self) -> u64 {
        self.lock().snap.version
    }

    pub fn snapshot(&self) -> CalibSnapshot {
        self.lock().snap.clone()
    }

    /// Magnetometer samples from index `from` (the UI appends incrementally).
    pub fn mag_points(&self, from: usize) -> Vec<[f32; 3]> {
        self.lock().samples.since(from).to_vec()
    }

    pub fn rc_param_writes(&self, map: RcMap) -> Result<Vec<(String, u16)>, String> {
        self.lock().snap.rc.param_writes(map)
    }
}

impl Drop for CalibrationService {
    fn drop(&mut self) {
        let _ = self.tx.send(Input::Shutdown);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tag {
    AccelStart,
    Quick,
    Esc,
    AccelPos,
    MagStart,
    MagAccept,
    Cancel,
    Interval,
}

struct Worker {
    sender: Arc<dyn MavSender>,
    target_fn: TargetFn,
    shared: Arc<Mutex<Shared>>,
    tracker: CommandTracker<Tag>,
    target: Option<Target>,
    last_rc: Option<Instant>,
    /// First magnetometer source seen during a mag cal; others are ignored (avoid mixing units/rates).
    mag_src: Option<u32>,
    is_p2: Option<IsP2>,
}

/// Predicate: is the current link a JIYI P2 link?
pub type IsP2 = Arc<dyn Fn() -> bool + Send + Sync>;

impl Worker {
    fn p2(&self) -> bool {
        self.is_p2.as_ref().map_or(false, |f| f())
    }

    fn run(mut self, rx: Receiver<Input>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(Input::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
                Ok(Input::Cmd(c)) => self.on_cmd(c),
                Ok(Input::Msg(h, m)) => self.on_msg(&h, &m),
                Err(RecvTimeoutError::Timeout) => {}
            }
            self.tick();
        }
    }

    /// Mutate shared state and bump the version.
    fn update<R>(&self, f: impl FnOnce(&mut Shared) -> R) -> R {
        let mut g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        let r = f(&mut g);
        g.snap.version = g.snap.version.wrapping_add(1);
        r
    }

    fn send_cmd(&mut self, tag: Tag, cmd: MavCmd, p: [f32; 7]) {
        let Some(t) = self.target else { return };
        let msg = command_long(t.system_id, t.component_id, cmd, p);
        self.tracker.send(&*self.sender, tag, msg);
    }

    fn request_stream(&mut self, msg_id: u32, hz: f32) {
        let Some(t) = self.target else { return };
        let msg = set_message_interval(t.system_id, t.component_id, msg_id, hz);
        self.tracker.send(&*self.sender, Tag::Interval, msg);
    }

    fn on_cmd(&mut self, cmd: CalCommand) {
        self.target = (self.target_fn)();
        let Some(t) = self.target else {
            return self.update(|s| {
                s.snap.accel.message = "No vehicle connected.".into();
                s.snap.mag.message = "No vehicle connected.".into();
            });
        };
        let ap = t.autopilot == Autopilot::ArduPilot;

        match cmd {
            CalCommand::StartAccel => {
                if self.update(|s| s.snap.mag.phase.active()) {
                    return self.update(|s| s.snap.accel.fail("compass calibration in progress"));
                }
                self.update(|s| s.snap.accel.start());
                if self.p2() {
                    // The old firmware answers this command only when the whole calibration ends, so a
                    // tracked send would time out as "no response". Fire it once and go straight to Running;
                    // the FC then walks us through the poses with STATUSTEXT.
                    let msg = command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0., 0., 0., 0., 1., 0., 0.]);
                    let _ = self.sender.send(&msg);
                    self.update(|s| s.snap.accel.accepted());
                } else {
                    self.send_cmd(Tag::AccelStart, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0., 0., 0., 0., 1., 0., 0.]);
                }
            }
            CalCommand::Level | CalCommand::Gyro => {
                let kind = if matches!(cmd, CalCommand::Level) { QuickKind::Level } else { QuickKind::Gyro };
                if self.update(|s| s.snap.accel.phase.active() || s.snap.mag.phase.active() || s.snap.quick.active() || s.snap.esc.phase.active()) {
                    return self.update(|s| {
                        s.snap.quick = QuickState { kind: Some(kind), phase: CalPhase::Failed, message: format!("{} calibration: another calibration is running.", kind.label()) }
                    });
                }
                self.update(|s| s.snap.quick.start(kind));
                self.send_cmd(Tag::Quick, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, kind.params());
            }
            CalCommand::Esc => {
                if !ap && self.update(|s| s.snap.accel.phase.active() || s.snap.mag.phase.active() || s.snap.quick.active() || s.snap.esc.phase.active()) {
                    return self.update(|s| {
                        s.snap.esc = super::esc::EscState { phase: CalPhase::Failed, message: "ESC calibration: another calibration is running.".into() }
                    });
                }
                if ap {
                    return self.update(|s| {
                        s.snap.esc = super::esc::EscState {
                            phase: CalPhase::Failed,
                            message: "ArduPilot calibrates the ESCs at the next power-up: set ESC_CALIBRATION to 3, then power-cycle.".into(),
                        }
                    });
                }
                self.update(|s| s.snap.esc.start());
                self.send_cmd(Tag::Esc, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0., 0., 0., 0., 0., 0., 1.]);
            }
            CalCommand::ConfirmAccel => {
                let pose = self.update(|s| {
                    let a = &mut s.snap.accel;
                    let p = a.pose.filter(|_| a.needs_confirm);
                    if p.is_some() {
                        a.confirmed();
                    }
                    p
                });
                if let (Some(_), true, true) = (pose, ap, self.p2()) {
                    // Old firmware waits for a COMMAND_ACK ("press any key") instead of ACCELCAL_VEHICLE_POS.
                    let ack = MavMessage::COMMAND_ACK(mavlink::ardupilotmega::COMMAND_ACK_DATA {
                        command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
                        result: MavResult::MAV_RESULT_ACCEPTED,
                        ..Default::default()
                    });
                    let _ = self.sender.send(&ack);
                } else if let (Some(p), true) = (pose, ap) {
                    self.send_cmd(Tag::AccelPos, MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS, [p.ap_code() as f32, 0., 0., 0., 0., 0., 0.]);
                }
            }
            CalCommand::CancelAccel if self.p2() => {
                // The old firmware has no cancel and would read stray ACKs as "next position".
                // Just drop our state; the FC's own timeout ends the calibration.
                self.update(|s| {
                    s.snap.accel = AccelState { message: "Cancelled.".into(), ..Default::default() };
                });
            }
            CalCommand::CancelAccel => {
                // All-zero PREFLIGHT_CALIBRATION = cancel (PX4). ArduPilot's accel cal times out on its own.
                self.send_cmd(Tag::Cancel, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0.; 7]);
                self.update(|s| {
                    s.snap.accel = AccelState { message: "Cancelled.".into(), ..Default::default() };
                });
            }
            CalCommand::StartMag => {
                if self.update(|s| s.snap.accel.phase.active()) {
                    return self.update(|s| s.snap.mag.fail("accelerometer calibration in progress"));
                }
                self.mag_src = None;
                self.update(|s| {
                    s.snap.mag.start();
                    s.samples.clear();
                });
                if ap {
                    // mask=0 (all), retry on failure, autosave, no delay, no auto-reboot
                    self.send_cmd(Tag::MagStart, MavCmd::MAV_CMD_DO_START_MAG_CAL, [0., 1., 1., 0., 0., 0., 0.]);
                    self.request_stream(MSG_RAW_IMU, 20.0);
                    // ArduPilot sends these only at the SRn_EXTRA3 stream rate, which is 0 on many setups
                    // (SITL, bare telemetry ports). Without them a calibration that succeeds looks stuck at 0 %.
                    self.request_stream(MSG_MAG_CAL_PROGRESS, 5.0);
                    self.request_stream(MSG_MAG_CAL_REPORT, 2.0);
                } else {
                    self.send_cmd(Tag::MagStart, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0., 1., 0., 0., 0., 0., 0.]);
                    self.request_stream(MSG_HIGHRES_IMU, 20.0);
                }
            }
            CalCommand::AcceptMag => {
                if ap {
                    self.send_cmd(Tag::MagAccept, MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL, [0.; 7]);
                }
            }
            CalCommand::CancelMag => {
                if ap {
                    self.send_cmd(Tag::Cancel, MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, [0.; 7]);
                } else {
                    self.send_cmd(Tag::Cancel, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0.; 7]);
                }
                self.update(|s| {
                    s.snap.mag = MagState { message: "Cancelled.".into(), ..Default::default() };
                });
            }
            CalCommand::RcStream { on } => self.request_stream(MSG_RC_CHANNELS, if on { 20.0 } else { 0.0 }),
            CalCommand::RcStart => self.update(|s| s.snap.rc.start()),
            CalCommand::RcNext => self.update(|s| s.snap.rc.next()),
            CalCommand::RcFinish { map } => self.update(|s| s.snap.rc.finish(map)),
            CalCommand::RcCancel => self.update(|s| s.snap.rc.cancel()),
            CalCommand::ClearLog => self.update(|s| s.snap.log.clear()),
        }
    }

    fn on_msg(&mut self, hdr: &MavHeader, msg: &MavMessage) {
        if self.target.is_none() {
            self.target = (self.target_fn)();
        }
        let Some(t) = self.target else { return };
        if hdr.system_id != t.system_id {
            return;
        }
        let ap = t.autopilot == Autopilot::ArduPilot;

        match msg {
            MavMessage::COMMAND_ACK(d) => {
                let Some((tag, res)) = self.tracker.on_ack(d) else { return };
                let ok = is_success(res);
                let why = || reject_reason(res);
                match tag {
                    Tag::Esc if ok => self.update(|s| s.snap.esc.accepted()),
                    Tag::Esc if res == MavResult::MAV_RESULT_DENIED => {
                        self.update(|s| s.snap.esc.fail("denied. Unplug the battery (power the board from USB only) and turn the safety switch off, then try again."))
                    }
                    Tag::Esc => self.update(|s| s.snap.esc.fail(&format!("the vehicle refused ({}).", why()))),
                    Tag::Quick if res == MavResult::MAV_RESULT_IN_PROGRESS => self.update(|s| s.snap.quick.progress()),
                    Tag::Quick if ok => self.update(|s| s.snap.quick.succeed()),
                    Tag::Quick => self.update(|s| s.snap.quick.fail(&format!("the vehicle refused ({}). It must be disarmed and standing still.", why()))),
                    Tag::AccelStart if ok => self.update(|s| s.snap.accel.accepted()),
                    Tag::AccelStart => self.update(|s| s.snap.accel.fail(&why())),
                    Tag::MagStart if ok => self.update(|s| s.snap.mag.accepted()),
                    Tag::MagStart => self.update(|s| s.snap.mag.fail(&why())),
                    Tag::MagAccept if ok => self.update(|s| s.snap.mag.accepted_by_user()),
                    Tag::MagAccept => self.update(|s| s.snap.mag.message = format!("Accept failed: {}", why())),
                    Tag::AccelPos if !ok => self.update(|s| s.snap.accel.message = format!("Vehicle did not accept the pose: {}", why())),
                    _ => {}
                }
            }
            // ArduPilot announces the requested pose (and the final result) with this command.
            MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS => {
                let code = d.param1 as u32;
                self.update(|s| match code {
                    AP_POS_SUCCESS => s.snap.accel.succeed(),
                    AP_POS_FAILED => s.snap.accel.fail("vehicle reported failure — keep it still in each pose"),
                    c => {
                        if let Some(p) = AccelPose::from_ap_code(c) {
                            s.snap.accel.on_ap_pose(p);
                        }
                    }
                });
            }
            MavMessage::STATUSTEXT(d) => {
                let text = text_of(d);
                let severity = format!("{:?}", d.severity).trim_start_matches("MAV_SEVERITY_").to_string();
                self.update(|s| {
                    let active = s.snap.accel.phase.active() || s.snap.mag.phase.active() || s.snap.esc.phase.active();
                    if active || text.starts_with("[cal]") {
                        s.snap.log.push_back(LogLine { severity, text: text.clone() });
                        while s.snap.log.len() > LOG_LINES {
                            s.snap.log.pop_front();
                        }
                    }
                    if ap {
                        if s.snap.accel.phase.active() {
                            match parse_ap_accel(&text) {
                                Some(ApAccelText::Pose(p)) => s.snap.accel.on_ap_pose(p),
                                Some(ApAccelText::Success) => s.snap.accel.succeed(),
                                Some(ApAccelText::Failed) => s.snap.accel.fail("vehicle reported failure"),
                                None => {}
                            }
                        }
                    } else if let Some(ev) = parse_px4_cal(&text) {
                        if s.snap.esc.phase.active() {
                            s.snap.esc.on_px4(&ev);
                            return;
                        }
                        let to_mag = match &ev {
                            Px4Cal::Started(kind) => kind == "mag",
                            _ => s.snap.mag.phase.active(),
                        };
                        if to_mag {
                            s.snap.mag.on_px4(&ev);
                        } else if s.snap.accel.phase.active() || matches!(ev, Px4Cal::Started(_)) {
                            s.snap.accel.on_px4(&ev);
                        }
                    }
                });
            }
            MavMessage::MAG_CAL_PROGRESS(d) => {
                let status = mag_status(d.cal_status);
                self.update(|s| s.snap.mag.on_ap_progress(d.compass_id, &status, d.attempt, d.completion_pct));
            }
            MavMessage::MAG_CAL_REPORT(d) => {
                let ok = d.cal_status == MagCalStatus::MAG_CAL_SUCCESS;
                let status = mag_status(d.cal_status);
                self.update(|s| {
                    s.snap.mag.on_ap_report(d.compass_id, ok, &status, d.fitness, [d.ofs_x, d.ofs_y, d.ofs_z], d.autosaved != 0)
                });
            }
            MavMessage::RAW_IMU(d) => self.mag_sample(MSG_RAW_IMU, [d.xmag as f32, d.ymag as f32, d.zmag as f32]),
            MavMessage::SCALED_IMU(d) => self.mag_sample(26, [d.xmag as f32, d.ymag as f32, d.zmag as f32]),
            // HIGHRES_IMU is in Gauss; everything else is mGauss.
            MavMessage::HIGHRES_IMU(d) => self.mag_sample(MSG_HIGHRES_IMU, [d.xmag * 1000.0, d.ymag * 1000.0, d.zmag * 1000.0]),
            MavMessage::RC_CHANNELS(d) => {
                let raw = [
                    d.chan1_raw, d.chan2_raw, d.chan3_raw, d.chan4_raw, d.chan5_raw, d.chan6_raw, d.chan7_raw, d.chan8_raw,
                    d.chan9_raw, d.chan10_raw, d.chan11_raw, d.chan12_raw, d.chan13_raw, d.chan14_raw, d.chan15_raw,
                    d.chan16_raw, d.chan17_raw, d.chan18_raw,
                ];
                self.last_rc = Some(Instant::now());
                self.update(|s| s.snap.rc.on_channels(&raw, d.chancount, d.rssi));
            }
            _ => {}
        }
    }

    fn mag_sample(&mut self, src: u32, p: [f32; 3]) {
        let running = {
            let g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
            g.snap.mag.phase.active()
        };
        if !running || *self.mag_src.get_or_insert(src) != src {
            return;
        }
        let mut g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        if g.samples.add(p) {
            let (n, fit, cov) = (g.samples.len(), g.samples.fit(), g.samples.coverage());
            let m = &mut g.snap.mag;
            m.samples = n;
            m.fit = fit;
            m.coverage = cov;
            g.snap.version = g.snap.version.wrapping_add(1);
        }
    }

    fn tick(&mut self) {
        for tag in self.tracker.tick(&*self.sender) {
            match tag {
                Tag::Quick => self.update(|s| s.snap.quick.fail("no response from vehicle")),
                Tag::Esc => self.update(|s| s.snap.esc.fail("no response from vehicle")),
                Tag::AccelStart => self.update(|s| s.snap.accel.fail("no response from vehicle")),
                Tag::MagStart => self.update(|s| s.snap.mag.fail("no response from vehicle")),
                Tag::MagAccept => self.update(|s| s.snap.mag.message = "Accept: no response from vehicle".into()),
                _ => {}
            }
        }
        let receiving = self.last_rc.is_some_and(|t| t.elapsed() < Duration::from_secs(1));
        let changed = {
            let g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
            g.snap.rc.receiving != receiving
        };
        if changed {
            self.update(|s| s.snap.rc.receiving = receiving);
        }
    }
}

fn mag_status(s: MagCalStatus) -> String {
    format!("{s:?}").trim_start_matches("MAG_CAL_").replace('_', " ").to_lowercase()
}

fn reject_reason(r: MavResult) -> String {
    match r {
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED => "temporarily rejected — is the vehicle armed?".into(),
        MavResult::MAV_RESULT_DENIED => "denied by vehicle (disarm first)".into(),
        MavResult::MAV_RESULT_UNSUPPORTED => "not supported by this firmware".into(),
        other => format!("{other:?}").trim_start_matches("MAV_RESULT_").to_lowercase(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::VehicleClass;
    use crate::services::calibration::accel::CalPhase;
    use mavlink::ardupilotmega::{COMMAND_ACK_DATA, COMMAND_LONG_DATA, STATUSTEXT_DATA};

    /// Records sent messages; the test plays the vehicle by pushing replies through the router.
    #[derive(Default)]
    struct Rec(Mutex<Vec<MavMessage>>);
    impl MavSender for Rec {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            self.0.lock().unwrap().push(m.clone());
            Ok(())
        }
    }

    fn setup(ap: Autopilot) -> (CalibrationService, MessageRouter, Arc<Rec>) {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn =
            Arc::new(move || Some(Target { system_id: 1, component_id: 1, autopilot: ap, class: VehicleClass::Copter }));
        let svc = CalibrationService::start(rec.clone(), &router, target).unwrap();
        (svc, router, rec)
    }

    fn vehicle(router: &MessageRouter, msg: MavMessage) {
        router.sink()(&MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &msg);
    }

    fn wait(svc: &CalibrationService, pred: impl Fn(&CalibSnapshot) -> bool) -> CalibSnapshot {
        let end = Instant::now() + Duration::from_secs(2);
        loop {
            let s = svc.snapshot();
            if pred(&s) {
                return s;
            }
            assert!(Instant::now() < end, "timeout; state: {s:?}");
            thread::sleep(Duration::from_millis(10));
        }
    }

    fn statustext(t: &str) -> MavMessage {
        let mut d = STATUSTEXT_DATA::default();
        for (dst, b) in d.text.iter_mut().zip(t.bytes()) {
            *dst = b;
        }
        MavMessage::STATUSTEXT(d)
    }

    fn pos(code: u32) -> MavMessage {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            param1: code as f32,
            ..Default::default()
        })
    }

    fn ack(res: MavResult) -> MavMessage {
        MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, result: res, ..Default::default() })
    }

    fn sent_preflight(rec: &Rec) -> Vec<[f32; 7]> {
        rec.0
            .lock()
            .unwrap()
            .iter()
            .filter_map(|m| match m {
                MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION => {
                    Some([d.param1, d.param2, d.param3, d.param4, d.param5, d.param6, d.param7])
                }
                _ => None,
            })
            .collect()
    }

    #[test]
    fn ardupilot_mag_cal_asks_for_progress_and_report_streams() {
        let (svc, _router, rec) = setup(Autopilot::ArduPilot);
        svc.send(CalCommand::StartMag);
        wait(&svc, |_| {
            let ids: Vec<u32> = rec
                .0
                .lock()
                .unwrap()
                .iter()
                .filter_map(|m| match m {
                    MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL => Some(d.param1 as u32),
                    _ => None,
                })
                .collect();
            ids.contains(&MSG_MAG_CAL_PROGRESS) && ids.contains(&MSG_MAG_CAL_REPORT)
        });
    }

    #[test]
    fn level_calibration_sends_param5_2_and_reports_the_ack() {
        for ap in [Autopilot::ArduPilot, Autopilot::Px4] {
            let (svc, router, rec) = setup(ap);
            svc.send(CalCommand::Level);
            wait(&svc, |s| s.quick.phase == CalPhase::Starting && s.quick.kind == Some(QuickKind::Level));
            wait(&svc, |_| !sent_preflight(&rec).is_empty());
            assert_eq!(sent_preflight(&rec)[0], [0., 0., 0., 0., 2., 0., 0.]);
            vehicle(&router, ack(MavResult::MAV_RESULT_ACCEPTED));
            let s = wait(&svc, |s| s.quick.phase == CalPhase::Success);
            assert!(s.quick.message.contains("Level horizon"), "{}", s.quick.message);
        }
    }

    #[test]
    fn px4_esc_calibration_follows_ack_and_statustext() {
        let (svc, router, rec) = setup(Autopilot::Px4);
        svc.send(CalCommand::Esc);
        wait(&svc, |_| !sent_preflight(&rec).is_empty());
        assert_eq!(sent_preflight(&rec)[0], [0., 0., 0., 0., 0., 0., 1.]);
        vehicle(&router, ack(MavResult::MAV_RESULT_ACCEPTED));
        let s = wait(&svc, |s| s.esc.phase == CalPhase::Running);
        assert!(s.esc.message.contains("battery"), "{}", s.esc.message);
        vehicle(&router, statustext("[cal] progress <50>"));
        vehicle(&router, statustext("[cal] calibration done: esc"));
        wait(&svc, |s| s.esc.phase == CalPhase::Success);
    }

    #[test]
    fn px4_esc_denied_explains_the_battery_rule() {
        let (svc, router, rec) = setup(Autopilot::Px4);
        svc.send(CalCommand::Esc);
        wait(&svc, |_| !sent_preflight(&rec).is_empty());
        vehicle(&router, ack(MavResult::MAV_RESULT_DENIED));
        let s = wait(&svc, |s| s.esc.phase == CalPhase::Failed);
        assert!(s.esc.message.contains("Unplug the battery"), "{}", s.esc.message);
    }

    #[test]
    fn ardupilot_esc_is_not_a_mavlink_calibration() {
        let (svc, _router, rec) = setup(Autopilot::ArduPilot);
        svc.send(CalCommand::Esc);
        let s = wait(&svc, |s| s.esc.phase == CalPhase::Failed);
        assert!(s.esc.message.contains("ESC_CALIBRATION"), "{}", s.esc.message);
        assert!(sent_preflight(&rec).is_empty());
    }

    #[test]
    fn px4_in_progress_ack_is_not_the_final_result() {
        for (fin, want) in [(MavResult::MAV_RESULT_ACCEPTED, CalPhase::Success), (MavResult::MAV_RESULT_FAILED, CalPhase::Failed)] {
            let (svc, router, rec) = setup(Autopilot::Px4);
            svc.send(CalCommand::Gyro);
            wait(&svc, |_| !sent_preflight(&rec).is_empty());
            vehicle(&router, ack(MavResult::MAV_RESULT_IN_PROGRESS));
            let s = wait(&svc, |s| s.quick.message.contains("in progress"));
            assert_eq!(s.quick.phase, CalPhase::Starting, "IN_PROGRESS must keep waiting");
            assert_eq!(sent_preflight(&rec).len(), 1, "no resend while in progress");
            vehicle(&router, ack(fin));
            wait(&svc, |s| s.quick.phase == want);
        }
    }

    #[test]
    fn gyro_calibration_sends_param1_1_and_a_denial_becomes_a_reason() {
        let (svc, router, rec) = setup(Autopilot::ArduPilot);
        svc.send(CalCommand::Gyro);
        wait(&svc, |_| !sent_preflight(&rec).is_empty());
        assert_eq!(sent_preflight(&rec)[0], [1., 0., 0., 0., 0., 0., 0.]);
        vehicle(&router, ack(MavResult::MAV_RESULT_FAILED));
        let s = wait(&svc, |s| s.quick.phase == CalPhase::Failed);
        assert!(s.quick.message.starts_with("Gyroscope calibration failed:"), "{}", s.quick.message);
    }

    #[test]
    fn quick_calibration_refuses_to_start_during_another_calibration() {
        let (svc, _router, rec) = setup(Autopilot::ArduPilot);
        svc.send(CalCommand::StartAccel);
        wait(&svc, |s| s.accel.phase == CalPhase::Starting);
        let before = sent_preflight(&rec).len();
        svc.send(CalCommand::Gyro);
        let s = wait(&svc, |s| s.quick.phase == CalPhase::Failed);
        assert!(s.quick.message.contains("another calibration"), "{}", s.quick.message);
        assert_eq!(sent_preflight(&rec).len(), before, "no command may be sent");
    }

    #[test]
    fn ardupilot_accel_flow() {
        let (svc, router, rec) = setup(Autopilot::ArduPilot);
        svc.send(CalCommand::StartAccel);
        wait(&svc, |s| s.accel.phase == CalPhase::Starting);
        vehicle(
            &router,
            MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
                result: MavResult::MAV_RESULT_ACCEPTED,
                ..Default::default()
            }),
        );
        vehicle(&router, pos(1));
        vehicle(&router, statustext("Place vehicle level and press any key."));
        wait(&svc, |s| s.accel.needs_confirm && s.accel.pose == Some(AccelPose::Level));
        svc.send(CalCommand::ConfirmAccel);
        wait(&svc, |s| s.accel.sampling);
        let confirmed = rec.0.lock().unwrap().iter().any(|m| {
            matches!(m, MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS && d.param1 == 1.0)
        });
        assert!(confirmed);
        vehicle(&router, pos(2));
        wait(&svc, |s| s.accel.completed == vec![AccelPose::Level]);
        vehicle(&router, pos(AP_POS_SUCCESS));
        wait(&svc, |s| s.accel.phase == CalPhase::Success);
    }

    fn setup_p2(p2: bool) -> (CalibrationService, MessageRouter, Arc<Rec>) {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn = Arc::new(move || {
            Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter })
        });
        let flag: IsP2 = Arc::new(move || p2);
        let svc = CalibrationService::start_with_p2(rec.clone(), &router, target, Some(flag)).unwrap();
        (svc, router, rec)
    }

    fn acks(rec: &Rec) -> usize {
        rec.0.lock().unwrap().iter().filter(|m| matches!(m, MavMessage::COMMAND_ACK(_))).count()
    }

    #[test]
    fn p2_accel_flow_uses_untracked_start_and_ack_confirmation() {
        let (svc, router, rec) = setup_p2(true);
        svc.send(CalCommand::StartAccel);
        // Goes straight to Running: the old firmware never acks the start command.
        wait(&svc, |s| s.accel.phase == CalPhase::Running);
        assert_eq!(sent_preflight(&rec), vec![[0., 0., 0., 0., 1., 0., 0.]]);

        vehicle(&router, statustext("Place vehicle level and press any key."));
        wait(&svc, |s| s.accel.needs_confirm && s.accel.pose == Some(AccelPose::Level));
        svc.send(CalCommand::ConfirmAccel);
        wait(&svc, |s| s.accel.sampling);
        let end = Instant::now() + Duration::from_secs(2);
        while acks(&rec) == 0 {
            assert!(Instant::now() < end, "no COMMAND_ACK sent");
            thread::sleep(Duration::from_millis(10));
        }
        // No COMMAND_LONG ACCELCAL_VEHICLE_POS in the P2 dialect.
        assert!(!rec.0.lock().unwrap().iter().any(|m| matches!(m, MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS)));

        vehicle(&router, statustext("Place vehicle on its LEFT side and press any key."));
        wait(&svc, |s| s.accel.completed == vec![AccelPose::Level]);
        vehicle(&router, statustext("Calibration successful"));
        wait(&svc, |s| s.accel.phase == CalPhase::Success);
    }

    #[test]
    fn p2_start_does_not_time_out_while_waiting_for_the_fc() {
        let (svc, _router, _rec) = setup_p2(true);
        svc.send(CalCommand::StartAccel);
        wait(&svc, |s| s.accel.phase == CalPhase::Running);
        thread::sleep(Duration::from_millis(1800)); // longer than the tracker timeout
        assert_eq!(svc.snapshot().accel.phase, CalPhase::Running);
    }

    #[test]
    fn p2_cancel_sends_nothing() {
        let (svc, _router, rec) = setup_p2(true);
        svc.send(CalCommand::StartAccel);
        wait(&svc, |s| s.accel.phase == CalPhase::Running);
        let before = rec.0.lock().unwrap().len();
        svc.send(CalCommand::CancelAccel);
        wait(&svc, |s| s.accel.phase != CalPhase::Running);
        assert_eq!(rec.0.lock().unwrap().len(), before, "P2 cancel must not send stray ACKs/commands");
    }

    #[test]
    fn non_p2_ardupilot_keeps_the_standard_accel_path() {
        let (svc, _router, rec) = setup_p2(false);
        svc.send(CalCommand::StartAccel);
        wait(&svc, |s| s.accel.phase == CalPhase::Starting); // waits for the ack, as before
        assert_eq!(acks(&rec), 0);
        svc.send(CalCommand::CancelAccel);
        wait(&svc, |s| s.accel.phase != CalPhase::Starting);
        // standard cancel still sends the all-zero PREFLIGHT_CALIBRATION
        assert!(sent_preflight(&rec).contains(&[0.; 7]));
    }

    #[test]
    fn rejected_start_reports_reason() {
        let (svc, router, _rec) = setup(Autopilot::ArduPilot);
        svc.send(CalCommand::StartMag);
        wait(&svc, |s| s.mag.phase == CalPhase::Starting);
        vehicle(
            &router,
            MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_DO_START_MAG_CAL,
                result: MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
                ..Default::default()
            }),
        );
        let s = wait(&svc, |s| s.mag.phase == CalPhase::Failed);
        assert!(s.mag.message.contains("armed"));
    }

    #[test]
    fn px4_accel_via_statustext() {
        let (svc, router, _rec) = setup(Autopilot::Px4);
        svc.send(CalCommand::StartAccel);
        wait(&svc, |s| s.accel.phase == CalPhase::Starting);
        vehicle(&router, statustext("[cal] calibration started: 2 accel"));
        vehicle(&router, statustext("[cal] down orientation detected"));
        wait(&svc, |s| s.accel.pose == Some(AccelPose::Level) && s.accel.sampling);
        vehicle(&router, statustext("[cal] calibration done: accel"));
        let s = wait(&svc, |s| s.accel.phase == CalPhase::Success);
        assert!(!s.log.is_empty());
    }
}

/// Protocol-neutral calibration boundary used by the UI shell. `CalibrationService` is the MAVLink implementation.
pub trait CalibrationClient: Send {
    fn send(&self, cmd: CalCommand);
    fn version(&self) -> u64;
    fn snapshot(&self) -> CalibSnapshot;
    fn mag_points(&self, from: usize) -> Vec<[f32; 3]>;
    fn rc_param_writes(&self, map: RcMap) -> Result<Vec<(String, u16)>, String>;
}

impl CalibrationClient for CalibrationService {
    fn send(&self, cmd: CalCommand) {
        CalibrationService::send(self, cmd)
    }
    fn version(&self) -> u64 {
        CalibrationService::version(self)
    }
    fn snapshot(&self) -> CalibSnapshot {
        CalibrationService::snapshot(self)
    }
    fn mag_points(&self, from: usize) -> Vec<[f32; 3]> {
        CalibrationService::mag_points(self, from)
    }
    fn rc_param_writes(&self, map: RcMap) -> Result<Vec<(String, u16)>, String> {
        CalibrationService::rc_param_writes(self, map)
    }
}
