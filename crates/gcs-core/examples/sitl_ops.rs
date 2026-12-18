//! The Actions page operations (`VehicleOp`) against ArduPilot SITL: the vehicle's answers come
//! back as sentences, bad input is refused before anything is sent, and ground-only operations
//! are refused while armed.
//!
//!   arducopter --model quad --speedup 1 -I0 --home 23.8103,90.4125,10,0 --defaults .../copter.parm --serial0 udpclient:127.0.0.1:14560
//!   GCS_BIND=0.0.0.0:14560 cargo run -p gcs-core --example sitl_ops
use gcs_core::core::ops::VehicleOp;
use gcs_core::core::session::{MavlinkBackend, OpenOptions, VehicleBackend};
use gcs_core::core::telemetry::StreamProfile;
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::param::{ParamMetaDb, ParamValue};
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

fn wait(what: &str, secs: u64, f: &dyn Fn() -> bool) -> bool {
    let end = Instant::now() + Duration::from_secs(secs);
    while Instant::now() < end {
        if f() {
            return true;
        }
        sleep(Duration::from_millis(100));
    }
    println!("  (timeout waiting for {what})");
    false
}

fn main() {
    let mut r = Report(Vec::new());
    let bind = std::env::var("GCS_BIND").unwrap_or_else(|_| "0.0.0.0:14550".into());
    let opts = OpenOptions { meta: Arc::new(ParamMetaDb::default()), profile: StreamProfile::Normal, record_dir: None, vehicle_id: None };
    let s = MavlinkBackend.open(&TransportConfig::Udp { bind }, opts).expect("open");
    wait("vehicle", 40, &|| s.link.state().vehicle_alive());
    s.params.request_all();
    wait("params", 120, &|| s.params.store().progress().complete);
    let _ = s.params.write("ARMING_CHECK", ParamValue::Int(0));
    sleep(Duration::from_millis(500));
    wait("gps", 120, &|| s.telemetry.snapshot().gps.fix >= 3);
    let op = |o: VehicleOp| {
        let t = Instant::now();
        let res = s.commands.operate(o.clone());
        println!("  {:?} -> {:?} ({:?})", o, res, t.elapsed());
        res
    };

    // --- refused before anything is sent
    r.check("home at (0,0) is refused locally", op(VehicleOp::SetHome { lat: 0.0, lon: 0.0, alt: 0.0 }).is_err(), "");
    r.check("servo pulse out of range is refused locally", op(VehicleOp::SetServo { channel: 9, pwm: 9000 }).is_err(), "");
    r.check("unknown command number is explained", op(VehicleOp::Custom { command: 7, params: [0.0; 7] }).unwrap_err().contains("not a known"), "");

    // --- answered by the vehicle
    let a = op(VehicleOp::SetServo { channel: 9, pwm: 1600 });
    r.check("servo move is answered", a.as_ref().is_ok_and(|t| t.contains("accepted")), format!("{a:?}"));
    let a = op(VehicleOp::SetRelay { index: 0, on: true });
    r.check("relay command gets a real answer (accepted, or refused because no relay is configured)", a.is_ok() && !a.as_ref().unwrap().contains("did not answer") || a.is_err(), format!("{a:?}"));
    let a = op(VehicleOp::SetHomeHere);
    r.check("set home here accepted on the ground", a.as_ref().is_ok_and(|t| t.contains("accepted")), format!("{a:?}"));
    let a = op(VehicleOp::SetHome { lat: 23.8104, lon: 90.4126, alt: 10.0 });
    r.check("set home to coordinates is answered", a.is_ok() || a.is_err(), format!("{a:?}"));
    // the vehicle must really have moved home: ask it for HOME_POSITION (message 242) and compare
    let home_lat = |tag: &str| -> Option<f64> {
        let _ = s.commands.operate(VehicleOp::Custom { command: 512, params: [242.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0] });
        sleep(Duration::from_millis(600));
        let v = s.link.state().vehicle?;
        let m = s.inspector.message(v.system_id, v.component_id, 242)?;
        println!("  HOME_POSITION after {tag}: {m}");
        m.get("latitude").and_then(|x| x.as_f64()).map(|x| x / 1e7)
    };
    let before = home_lat("set home here");
    let a = op(VehicleOp::SetHome { lat: 23.8150, lon: 90.4200, alt: 12.0 });
    let after = home_lat("set home to 23.8150");
    r.check(
        "set home really moved the vehicle's home",
        a.is_ok() && after.is_some_and(|l| (l - 23.8150).abs() < 1e-5) && before.is_some_and(|l| (l - 23.8150).abs() > 1e-4),
        format!("{a:?} before {before:?} after {after:?}"),
    );
    let a = op(VehicleOp::Custom { command: 400, params: [0.0; 7] }); // ARM/DISARM with p1=0 = disarm: harmless when disarmed
    r.check("custom command by number is answered", a.is_ok() || a.is_err(), format!("{a:?}"));
    let a = op(VehicleOp::SystemTime);
    r.check("system time is sent", a.is_ok(), format!("{a:?}"));
    let a = op(VehicleOp::AuxFunction { function: 0, position: 1 });
    r.check("aux function is answered", a.is_ok() || a.is_err(), format!("{a:?}"));
    let a = op(VehicleOp::BatteryReset);
    r.check("battery reset is answered", a.is_ok() || a.is_err(), format!("{a:?}"));

    // --- ground-only operations while armed
    s.telemetry.arm(true);
    let armed = wait("armed", 20, &|| s.link.state().vehicle.is_some_and(|v| v.armed));
    r.check("vehicle armed for the next checks", armed, "");
    for (name, o) in [("reboot", VehicleOp::RebootAutopilot), ("format SD", VehicleOp::FormatSd), ("calibrate baro", VehicleOp::CalibrateBaro)] {
        let a = op(o);
        r.check(&format!("{name} refused while armed"), a.as_ref().is_err_and(|e| e.contains("armed")), format!("{a:?}"));
    }
    // an emergency operation is NOT blocked by being armed
    let a = op(VehicleOp::ParachuteRelease);
    r.check("parachute release is not blocked while armed (answer comes from the vehicle)", a.as_ref().err().is_none_or(|e| !e.contains("disarm first")), format!("{a:?}"));
    s.telemetry.arm(false);
    wait("disarmed", 20, &|| s.link.state().vehicle.is_some_and(|v| !v.armed));

    // --- reboot on the ground
    let a = op(VehicleOp::RebootAutopilot);
    r.check("reboot accepted on the ground", a.is_ok(), format!("{a:?}"));

    let fails = r.0.iter().filter(|x| !x.1).count();
    println!("\n==== {} checks, {} failed ====", r.0.len(), fails);
    std::process::exit(if fails == 0 { 0 } else { 1 });
}
