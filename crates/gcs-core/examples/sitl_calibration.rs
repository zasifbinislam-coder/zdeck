//! Full accelerometer (6 poses) and compass calibration against ArduPilot SITL's `calibration`
//! model, where the simulated vehicle is rotated by servo outputs 5-8 (that is how ArduPilot's own
//! autotest does it). Start SITL with that model instead of `quad`, with `--speedup 1`:
//!
//!   arducopter --model calibration --speedup 1 -I0 --home 23.8103,90.4125,10,0 \
//!      --defaults Tools/autotest/default_params/copter.parm --serial0 udpclient:127.0.0.1:14550
//!   cargo run -p gcs-core --example sitl_calibration
//!
//! SERVO5 selects the mode (<1100 stop, 1100-1200 hold an attitude, 1200-1300 auto-cycle through
//! 18 poses); SERVO6/7/8 = roll/pitch/yaw, 1500 = 0 and 1000 PWM = 360 degrees.
use gcs_core::core::mavlink::command::command_long;
use gcs_core::core::mavlink::{target_from_state, LinkConfig, LinkManager, MessageRouter};
use gcs_core::core::telemetry::{StreamProfile, TelemetryService};
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::calibration::accel::{AccelPose, CalPhase};
use gcs_core::services::calibration::{CalCommand, CalibrationService};
use gcs_core::services::param::{ParamMetaDb, ParamService, ParamValue, RetryPolicy};
use mavlink::ardupilotmega::MavCmd;
use std::sync::Arc;
use std::thread::sleep;
use std::time::{Duration, Instant};

struct Report(Vec<(String, bool, String)>);
impl Report {
    fn check(&mut self, name: &str, ok: bool, detail: impl Into<String>) {
        let d = detail.into();
        println!("[{}] {name} — {d}", if ok { "PASS" } else { "FAIL" });
        self.0.push((name.into(), ok, d));
    }
}

/// PWM that makes the calibration model hold `deg` on an axis.
fn pwm(deg: f32) -> f32 {
    (1500.0 + deg / 360.0 * 1000.0).clamp(1000.0, 2000.0)
}

/// (roll, pitch) in degrees for each pose, as ArduPilot names them (left side down = roll -90, ...).
fn attitude(p: AccelPose) -> (f32, f32) {
    match p {
        AccelPose::Level => (0.0, 0.0),
        AccelPose::Left => (-90.0, 0.0),
        AccelPose::Right => (90.0, 0.0),
        AccelPose::NoseDown => (0.0, -90.0),
        AccelPose::NoseUp => (0.0, 90.0),
        AccelPose::Back => (180.0, 0.0),
    }
}

fn main() {
    let mut r = Report(Vec::new());
    let router = MessageRouter::new();
    let link = LinkManager::start(LinkConfig::new(TransportConfig::udp_default()), Some(router.sink())).unwrap();
    let sender = Arc::new(link.handle());
    let target = || target_from_state(link.state.clone());
    let params = ParamService::start(sender.clone(), &router, target(), Arc::new(ParamMetaDb::default()), RetryPolicy::default()).unwrap();
    let telem = TelemetryService::start_with(sender.clone(), &router, target(), StreamProfile::Normal).unwrap();
    let cal = CalibrationService::start(sender.clone(), &router, target()).unwrap();
    let mag_msgs = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let mm = mag_msgs.clone();
    let _sub = router.subscribe(Arc::new(move |_: &gcs_core::core::mavlink::MavHeader, m: &gcs_core::core::mavlink::MavMessage| {
        use gcs_core::core::mavlink::MavMessage as M;
        match m {
            M::MAG_CAL_PROGRESS(d) => mm.lock().unwrap().push(format!("PROGRESS id={} pct={} status={:?}", d.compass_id, d.completion_pct, d.cal_status)),
            M::MAG_CAL_REPORT(d) => mm.lock().unwrap().push(format!("REPORT id={} status={:?} fitness={}", d.compass_id, d.cal_status, d.fitness)),
            M::COMMAND_ACK(d) if format!("{:?}", d.command).contains("MAG") => mm.lock().unwrap().push(format!("ACK {:?} {:?}", d.command, d.result)),
            M::STATUSTEXT(d) => mm.lock().unwrap().push(format!("TEXT {}", String::from_utf8_lossy(&d.text).trim_end_matches('\0'))),
            _ => {}
        }
    }));

    let wait = |what: &str, secs: u64, f: &dyn Fn() -> bool| -> bool {
        let end = Instant::now() + Duration::from_secs(secs);
        while Instant::now() < end {
            if f() {
                return true;
            }
            sleep(Duration::from_millis(100));
        }
        println!("  (timeout waiting for {what})");
        false
    };
    let set_servo = |ch: u8, v: f32| {
        let t = target()().expect("vehicle");
        let _ = sender.send(&command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_DO_SET_SERVO, [ch as f32, v, 0., 0., 0., 0., 0.]));
    };
    let drive = |roll: f32, pitch: f32| {
        set_servo(6, pwm(roll));
        set_servo(7, pwm(pitch));
        set_servo(8, pwm(0.0));
    };

    wait("heartbeat", 30, &|| link.state.snapshot().vehicle_alive());
    params.request_all();
    wait("params", 90, &|| params.store().progress().complete);
    // The model reads the raw servo outputs: make sure no function owns channels 5-8.
    for ch in 5..=8 {
        let _ = params.write(&format!("SERVO{ch}_FUNCTION"), ParamValue::Int(0));
    }
    sleep(Duration::from_millis(500));
    set_servo(5, 1150.0); // hold an attitude
    drive(0.0, 0.0);
    sleep(Duration::from_secs(4));
    let t = telem.snapshot();
    println!("  start attitude roll {:.1} pitch {:.1}", t.roll, t.pitch);

    let only_mag = std::env::var("ONLY_MAG").is_ok();
    // ---- accelerometer, six poses ----
    if !only_mag {
    cal.send(CalCommand::StartAccel);
    let end = Instant::now() + Duration::from_secs(180);
    let mut done_poses: Vec<AccelPose> = Vec::new();
    let mut last: Option<AccelPose> = None;
    while Instant::now() < end {
        let s = cal.snapshot().accel;
        if matches!(s.phase, CalPhase::Success | CalPhase::Failed) {
            break;
        }
        if s.needs_confirm && s.pose.is_some() && s.pose != last {
            let p = s.pose.unwrap();
            let (roll, pitch) = attitude(p);
            drive(roll, pitch);
            // wait until the model has actually rotated there (ATTITUDE is in degrees; roll wraps at 180)
            let near = |a: f32, b: f32| {
                let d = (a - b).rem_euclid(360.0);
                d.min(360.0 - d) < 6.0
            };
            let reached = wait(&format!("pose {p:?}"), 40, &|| {
                let t = telem.snapshot();
                near(t.roll, roll) && near(t.pitch, pitch)
            });
            let t = telem.snapshot();
            println!("  pose {p:?}: asked roll {roll} pitch {pitch}, reached={reached} (roll {:.0} pitch {:.0})", t.roll, t.pitch);
            sleep(Duration::from_secs(2)); // let the gyros settle: ArduPilot wants the vehicle still
            cal.send(CalCommand::ConfirmAccel);
            done_poses.push(p);
            last = Some(p);
        }
        sleep(Duration::from_millis(150));
    }
    let s = cal.snapshot();
    for l in s.log.iter().take(12) {
        println!("    vehicle: {}", l.text);
    }
    r.check("accel calibration: all 6 poses succeed", s.accel.phase == CalPhase::Success && done_poses.len() == 6, format!("phase {:?}, poses {done_poses:?}, \"{}\"", s.accel.phase, s.accel.message));
    drive(0.0, 0.0);
    sleep(Duration::from_secs(3));
    params.request_all();
    wait("params", 60, &|| params.store().progress().complete);
    let scal = params.store().value_f64("INS_ACCSCAL_X");
    r.check("accel calibration: vehicle stored a calibration", scal.is_some_and(|v| (v - 1.0).abs() < 0.2), format!("INS_ACCSCAL_X = {scal:?}"));
    }

    // ---- compass: the model cycles through 18 poses by itself (~108 s) ----
    set_servo(5, 1250.0);
    sleep(Duration::from_secs(1));
    cal.send(CalCommand::StartMag);
    let end = Instant::now() + Duration::from_secs(240);
    let mut max_pct = 0u8;
    let mut accepted = false;
    while Instant::now() < end {
        let m = cal.snapshot().mag;
        max_pct = max_pct.max(m.compasses.iter().map(|c| c.pct).max().unwrap_or(0));
        if m.needs_accept && !accepted {
            accepted = true;
            cal.send(CalCommand::AcceptMag);
        }
        if matches!(m.phase, CalPhase::Success | CalPhase::Failed) {
            break;
        }
        sleep(Duration::from_millis(250));
    }
    set_servo(5, 1000.0);
    {
        let g = mag_msgs.lock().unwrap();
        println!("  {} mag/status messages; first 25 and last 10:", g.len());
        for l in g.iter().take(25).chain(g.iter().rev().take(10)) {
            println!("    {l}");
        }
    }
    let m = cal.snapshot().mag;
    for c in &m.compasses {
        println!("    compass {}: {}% ok={} fitness={:?} offsets={:?}", c.id, c.pct, c.ok, c.fitness, c.offsets);
    }
    println!("  samples {}, coverage {:.2}, fit {:?}", m.samples, m.coverage, m.fit.as_ref().map(|f| (f.rms, f.radius)));
    r.check("compass calibration succeeds", m.phase == CalPhase::Success, format!("phase {:?}, max progress {max_pct}%, \"{}\"", m.phase, m.message));
    r.check("compass calibration: live sample sphere", m.samples > 200 && m.coverage > 0.5, format!("{} samples, coverage {:.2}", m.samples, m.coverage));

    let fails = r.0.iter().filter(|x| !x.1).count();
    println!("\n==== {} checks, {} failed ====", r.0.len(), fails);
    std::process::exit(if fails == 0 { 0 } else { 1 });
}
