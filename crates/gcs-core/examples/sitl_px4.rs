//! End-to-end check against PX4 SITL (SIH quadrotor, no external simulator).
//!
//! Build once (see docs/ARCHITECTURE.md "Testing against SITL"): `make px4_sitl_default` in a PX4
//! checkout (needs `cmake`, `ninja`, the PX4 python requirements, and a `ccache` that just execs its
//! arguments when you have no real ccache). Start it with the SIH model and GCS traffic to UDP 14550:
//!
//!   cd build/px4_sitl_default/rootfs && PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx \
//!      ../bin/px4 -d ../etc   # (-d: no interactive shell)
//!   caffeinate -i cargo run -p gcs-core --example sitl_px4
//!
//! Checks the PX4 specific paths: bytewise param encoding, readiness from PX4's health bits,
//! PX4 main/sub flight modes (takeoff, go to, return), mission transfer, level/gyro calibration
//! and tlog record/replay.
use gcs_core::core::mavlink::{target_from_state, Autopilot, LinkConfig, LinkManager, MessageRouter, VehicleClass};
use gcs_core::core::telemetry::readiness::Level;
use gcs_core::core::telemetry::{FlightAction, StreamProfile, TelemetryService};
use gcs_core::core::tlog::TlogRecorder;
use gcs_core::core::transport::{discovery, TransportConfig};
use gcs_core::services::calibration::accel::CalPhase;
use gcs_core::services::calibration::{CalCommand, CalibrationService};
use gcs_core::services::mission::{cmd, frame, MissionItem, MissionService, Plan};
use gcs_core::services::param::{ParamMetaDb, ParamService, ParamValue, RetryPolicy};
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

fn item(c: u16, f: u8, p: [f32; 4], ll: (f64, f64), alt: f32) -> MissionItem {
    MissionItem { command: c, frame: f, params: p, lat: ll.0, lon: ll.1, alt, autocontinue: true }
}

fn main() {
    let mut r = Report(Vec::new());
    let router = MessageRouter::new();
    let tlog_path = std::env::temp_dir().join(format!("gcs-px4-{}.tlog", std::process::id()));
    let recorder = TlogRecorder::start(&router, &tlog_path).unwrap();

    let found = discovery::find_vehicle(discovery::Options { udp: true, serial: false, ble: false, unknown_ports: false }, &|m| println!("  discovery: {m}"), &|| false);
    r.check("auto-connect finds PX4 on UDP", found.is_some(), format!("{found:?}"));
    let transport = found.unwrap_or(TransportConfig::udp_default());
    let link = LinkManager::start(LinkConfig::new(transport), Some(router.sink())).unwrap();
    let sender = Arc::new(link.handle());
    let target = || target_from_state(link.state.clone());
    let params = ParamService::start(sender.clone(), &router, target(), Arc::new(ParamMetaDb::default()), RetryPolicy::default()).unwrap();
    let mission = MissionService::start(sender.clone(), &router, target()).unwrap();
    let telem = TelemetryService::start_with(sender.clone(), &router, target(), StreamProfile::Normal).unwrap();
    let cal = CalibrationService::start(sender.clone(), &router, target()).unwrap();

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

    let ok = wait("heartbeat", 40, &|| link.state.snapshot().vehicle_alive());
    let v = link.state.snapshot().vehicle;
    r.check("vehicle detected as PX4 copter", ok && v.as_ref().is_some_and(|v| v.autopilot == Autopilot::Px4 && v.class == VehicleClass::Copter), format!("{v:?}"));

    // ---- parameters: PX4 packs INT32 bit patterns into the float field ----
    let t = Instant::now();
    params.request_all();
    let ok = wait("params", 120, &|| params.store().progress().complete);
    let n = params.store().len();
    r.check("parameter download", ok && n > 500, format!("{n} params in {:.1}s", t.elapsed().as_secs_f32()));
    let f0 = params.store().value_f64("MPC_XY_VEL_MAX");
    let i0 = params.store().value_f64("COM_LOW_BAT_ACT");
    println!("  MPC_XY_VEL_MAX={f0:?} (float)  COM_LOW_BAT_ACT={i0:?} (int)");
    let wf = params.write("MPC_XY_VEL_MAX", ParamValue::Float(9.5));
    let wi = params.write("COM_LOW_BAT_ACT", ParamValue::Int(2));
    sleep(Duration::from_millis(800));
    let f1 = params.store().value_f64("MPC_XY_VEL_MAX");
    let i1 = params.store().value_f64("COM_LOW_BAT_ACT");
    r.check("param write: float", wf.is_ok() && f1.is_some_and(|v| (v - 9.5).abs() < 1e-3), format!("{f0:?} -> {f1:?} ({wf:?})"));
    r.check("param write: int (bytewise encoding)", wi.is_ok() && i1 == Some(2.0), format!("{i0:?} -> {i1:?} ({wi:?})"));
    if let (Some(a), Some(b)) = (f0, i0) {
        let _ = params.write("MPC_XY_VEL_MAX", ParamValue::Float(a as f32));
        let _ = params.write("COM_LOW_BAT_ACT", ParamValue::Int(b as i64));
    }

    // ---- readiness ----
    let t = Instant::now();
    let ok = wait("ready", 180, &|| matches!(telem.snapshot().readiness.level, Level::Ready | Level::Caution));
    let rd = telem.snapshot().readiness;
    r.check("Ready to Fly", ok, format!("{:?} \"{}\" after {:.0}s; {:?}", rd.level, rd.headline, t.elapsed().as_secs_f32(), rd.checks.iter().map(|c| format!("{:?}:{}", c.state, c.label)).collect::<Vec<_>>()));

    // ---- level + gyro calibration while disarmed ----
    for (c, name) in [(CalCommand::Level, "level horizon"), (CalCommand::Gyro, "gyro")] {
        // PX4 keeps `calibration_enabled` set for a moment after the final ACK: one retry is what a user would do.
        for attempt in 0..2 {
            let v0 = cal.version();
            cal.send(c.clone());
            wait(name, 40, &|| cal.version() != v0 && matches!(cal.snapshot().quick.phase, CalPhase::Success | CalPhase::Failed));
            if cal.snapshot().quick.phase == CalPhase::Success || attempt == 1 {
                break;
            }
            println!("  {name}: {} — retrying", cal.snapshot().quick.message);
            sleep(Duration::from_secs(3));
        }
        let q = cal.snapshot().quick;
        r.check(&format!("{name} calibration"), q.phase == CalPhase::Success, format!("{:?}: {}", q.phase, q.message));
        sleep(Duration::from_secs(2));
    }

    // ---- ESC calibration: SIH reports a connected battery, so PX4 must refuse and we must say why ----
    let v0 = cal.version();
    cal.send(CalCommand::Esc);
    wait("esc", 20, &|| cal.version() != v0 && matches!(cal.snapshot().esc.phase, CalPhase::Failed | CalPhase::Success | CalPhase::Running));
    let e = cal.snapshot().esc;
    r.check("ESC calibration is refused with the battery connected", e.phase == CalPhase::Failed && e.message.to_lowercase().contains("battery"), format!("{:?}: {}", e.phase, e.message));

    // ---- mission transfer ----
    let home = (telem.snapshot().lat, telem.snapshot().lon);
    let off = |n: f64, e: f64| (home.0 + n / 111_320.0, home.1 + e / (111_320.0 * home.0.to_radians().cos()));
    let items = vec![
        item(cmd::TAKEOFF, frame::RELATIVE, [0.0; 4], off(0.0, 0.0), 15.0),
        item(cmd::WAYPOINT, frame::RELATIVE, [0.0; 4], off(40.0, 0.0), 15.0),
        item(cmd::WAYPOINT, frame::RELATIVE, [0.0; 4], off(40.0, 40.0), 15.0),
        item(cmd::RTL, frame::MISSION, [0.0; 4], (0.0, 0.0), 0.0),
    ];
    let seq0 = mission.snapshot().result_seq;
    mission.upload(Plan { home: None, items: items.clone() });
    let ok = wait("upload", 30, &|| mission.snapshot().result_seq != seq0);
    let last = mission.snapshot().last;
    r.check("mission upload", ok && last.as_ref().is_some_and(|l| l.ok), format!("{last:?}"));
    let seq1 = mission.snapshot().download_seq;
    mission.download();
    wait("download", 30, &|| mission.snapshot().download_seq != seq1);
    let got = mission.downloaded().map(|p| p.items.len());
    r.check("mission download round-trip", got == Some(items.len()), format!("{got:?} items back, {} sent", items.len()));

    // ---- flight: takeoff, fly to, return (PX4 main/sub modes) ----
    let modes_cell: std::cell::RefCell<Vec<String>> = Default::default();
    let log_modes = |t: &gcs_core::core::telemetry::FlightTelemetry| {
        let mut m = modes_cell.borrow_mut();
        if m.last() != Some(&t.mode) && !t.mode.is_empty() {
            println!("  mode {} armed={} alt={:.1}", t.mode, t.armed, t.alt_rel);
            m.push(t.mode.clone());
        }
    };
    let _trace = router.subscribe(Arc::new(|_: &gcs_core::core::mavlink::MavHeader, m: &gcs_core::core::mavlink::MavMessage| {
        use gcs_core::core::mavlink::MavMessage as M;
        match m {
            M::COMMAND_ACK(d) => println!("  ack {:?} {:?}", d.command, d.result),
            M::STATUSTEXT(d) => println!("  vehicle: {}", String::from_utf8_lossy(&d.text).trim_end_matches('\0')),
            _ => {}
        }
    }));
    telem.action(FlightAction::Takeoff { alt: 10.0 });
    let climbed = wait("takeoff", 90, &|| {
        let t = telem.snapshot();
        t.armed && t.alt_rel > 8.0
    });
    log_modes(&telem.snapshot());
    r.check("takeoff to 10 m", climbed, format!("alt {:.1}, mode {}", telem.snapshot().alt_rel, telem.snapshot().mode));
    let tgt = off(30.0, -20.0);
    telem.action(FlightAction::GoTo { lat: tgt.0, lon: tgt.1, alt: Some(15.0) });
    let last_print = std::cell::Cell::new(Instant::now());
    let reached = wait("fly to", 90, &|| {
        let t = telem.snapshot();
        log_modes(&t);
        if last_print.get().elapsed() > Duration::from_secs(3) {
            last_print.set(Instant::now());
            println!("  t: armed={} alt={:.1} vz={:.1} dist={:.0} m", t.armed, t.alt_rel, t.climb, gcs_core::core::telemetry::energy::haversine_m((t.lat, t.lon), tgt));
        }
        gcs_core::core::telemetry::energy::haversine_m((t.lat, t.lon), tgt) < 4.0
    });
    r.check("fly-to target reached", reached, format!("mode {}", telem.snapshot().mode));
    telem.action(FlightAction::ReturnHome);
    let landed = wait("return + land", 240, &|| {
        let t = telem.snapshot();
        log_modes(&t);
        !t.armed && t.alt_rel < 1.5
    });
    let modes = modes_cell.borrow().clone();
    r.check("return home, land and disarm", landed, format!("modes {modes:?}"));
    r.check("PX4 modes were reported by name", modes.iter().any(|m| m.to_lowercase().contains("hold") || m.to_lowercase().contains("takeoff") || m.to_lowercase().contains("offboard") || m.to_lowercase().contains("return") || m.to_lowercase().contains("land")), format!("{modes:?}"));

    // ---- tlog ----
    let frames = recorder.frames();
    drop(recorder);
    let router2 = MessageRouter::new();
    let link2 = LinkManager::start(LinkConfig::new(TransportConfig::Tlog { path: tlog_path.to_string_lossy().into_owned(), speed: 16.0 }), Some(router2.sink())).unwrap();
    let telem2 = TelemetryService::start_with(Arc::new(link2.handle()), &router2, target_from_state(link2.state.clone()), StreamProfile::Normal).unwrap();
    let (mut max_alt, mut armed) = (0.0f32, false);
    let end = Instant::now() + Duration::from_secs(90);
    let mut quiet = 0;
    while Instant::now() < end && quiet < 30 {
        let t = telem2.snapshot();
        let before = (max_alt, armed);
        max_alt = max_alt.max(t.alt_rel);
        armed |= t.armed;
        quiet = if (max_alt, armed) == before && armed { quiet + 1 } else { 0 };
        sleep(Duration::from_millis(100));
    }
    r.check("tlog record + replay of the PX4 flight", frames > 1000 && armed && max_alt > 8.0, format!("{frames} frames; replay saw armed={armed}, max alt {max_alt:.1} m"));
    let _ = std::fs::remove_file(&tlog_path);

    let fails = r.0.iter().filter(|x| !x.1).count();
    println!("\n==== {} checks, {} failed ====", r.0.len(), fails);
    for (n, ok, d) in &r.0 {
        if !ok {
            println!("FAILED: {n}: {d}");
        }
    }
    std::process::exit(if fails == 0 { 0 } else { 1 });
}
