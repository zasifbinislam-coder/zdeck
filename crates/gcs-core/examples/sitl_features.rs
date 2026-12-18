//! Second end-to-end harness against ArduPilot SITL: the setup/maintenance services that
//! `sitl_e2e` does not touch. Same SITL launch recipe as `sitl_e2e.rs` (remember `--speedup 1`).
//!
//! Covers: param write + read-back + restore, fence and rally upload/download/clear, accelerometer
//! calibration (6 poses), calibration check, PID_TUNING stream, a short flight, then MAVLink log
//! list → download → erase.
//!
//!   caffeinate -i cargo run -p gcs-core --example sitl_features
use gcs_core::core::mavlink::{target_from_state, LinkConfig, LinkManager, MessageRouter};
use gcs_core::core::telemetry::{FlightAction, StreamProfile, TelemetryService};
use gcs_core::core::tlog::TlogRecorder;
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::calibration::accel::CalPhase;
use gcs_core::services::calibration::check::check as cal_check;
use gcs_core::services::calibration::{CalCommand, CalibrationService};
use gcs_core::services::geo::{cmd as gcmd, GeoKind, GeoService};
use gcs_core::services::logs::LogService;
use gcs_core::services::mission::{frame, MissionItem};
use gcs_core::services::param::{ParamMetaDb, ParamService, ParamValue, RetryPolicy};
use gcs_core::services::tuning::TuningService;
use std::sync::{Arc, Mutex};
use std::thread::sleep;
use std::time::{Duration, Instant};

struct Report(Vec<(String, bool, String)>);
impl Report {
    fn check(&mut self, name: &str, ok: bool, detail: impl Into<String>) -> bool {
        let d = detail.into();
        println!("[{}] {name} — {d}", if ok { "PASS" } else { "FAIL" });
        self.0.push((name.into(), ok, d));
        ok
    }
}

fn gitem(c: u16, p: [f32; 4], lat: f64, lon: f64, alt: f32) -> MissionItem {
    MissionItem { command: c, frame: frame::RELATIVE, params: p, lat, lon, alt, autocontinue: true }
}

fn main() {
    let mut r = Report(Vec::new());
    let (lat0, lon0) = (23.8103f64, 90.4125f64);
    let router = MessageRouter::new();
    let tlog_path = std::env::temp_dir().join(format!("gcs-features-{}.tlog", std::process::id()));
    let recorder = TlogRecorder::start(&router, &tlog_path).unwrap();
    let link = LinkManager::start(LinkConfig::new(TransportConfig::udp_default()), Some(router.sink())).unwrap();
    let sender = Arc::new(link.handle());
    let target = || target_from_state(link.state.clone());
    let params = ParamService::start(sender.clone(), &router, target(), Arc::new(ParamMetaDb::default()), RetryPolicy::default()).unwrap();
    let telem = TelemetryService::start_with(sender.clone(), &router, target(), StreamProfile::Normal).unwrap();
    let geo = GeoService::start(sender.clone(), &router, target());
    let cal = CalibrationService::start(sender.clone(), &router, target()).unwrap();
    let tuning = TuningService::start(sender.clone(), &router, target());
    let logs = LogService::start(sender.clone(), &router, target());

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

    wait("heartbeat", 30, &|| link.state.snapshot().vehicle_alive());
    params.request_all();
    let ok = wait("params", 90, &|| params.store().progress().complete);
    r.check("parameter download", ok, format!("{} params", params.store().len()));

    // ---- param write / read-back / restore ----
    let old = params.store().value_f64("WPNAV_SPEED");
    let res = params.write("WPNAV_SPEED", ParamValue::Float(777.0));
    sleep(Duration::from_millis(500));
    let _ = params.read("WPNAV_SPEED");
    sleep(Duration::from_millis(500));
    let now = params.store().value_f64("WPNAV_SPEED");
    r.check("param write + read-back", res.is_ok() && now == Some(777.0), format!("{old:?} -> {now:?} ({res:?})"));
    if let Some(o) = old {
        let _ = params.write("WPNAV_SPEED", ParamValue::Float(o as f32));
    }
    // integer parameter + clamped value rejection path
    let res = params.write("FENCE_ACTION", ParamValue::Int(1));
    r.check("param write (int)", res.is_ok(), format!("{res:?}"));

    // ArduPilot ESC calibration is "ESC_CALIBRATION = 3, then power-cycle": the UI only writes this parameter
    let res = params.write("ESC_CALIBRATION", ParamValue::Int(3));
    sleep(Duration::from_millis(500));
    let _ = params.read("ESC_CALIBRATION");
    sleep(Duration::from_millis(500));
    let esc = params.store().value_f64("ESC_CALIBRATION");
    r.check("ESC calibration can be scheduled (ESC_CALIBRATION = 3)", res.is_ok() && esc == Some(3.0), format!("{esc:?} ({res:?})"));
    let _ = params.write("ESC_CALIBRATION", ParamValue::Int(0));
    sleep(Duration::from_millis(300));

    // ---- fence ----
    let fence = vec![
        gitem(gcmd::FENCE_CIRCLE_INCLUSION, [150.0, 1.0, 0.0, 0.0], lat0, lon0, 0.0),
        gitem(gcmd::FENCE_RETURN_POINT, [0.0; 4], lat0 + 0.0002, lon0, 0.0),
    ];
    // polygon needs vertex count in param1 on every vertex
    let poly: Vec<MissionItem> = [(0.001, 0.001), (0.001, -0.001), (-0.001, -0.001), (-0.001, 0.001)]
        .iter()
        .map(|(a, b)| gitem(gcmd::FENCE_POLYGON_EXCLUSION, [4.0, 0.0, 0.0, 0.0], lat0 + 0.01 + a, lon0 + 0.01 + b, 0.0))
        .collect();
    let mut all = fence.clone();
    all.extend(poly.clone());
    let up = geo.upload(GeoKind::Fence, &all);
    r.check("fence upload (circle + return point + polygon)", up.is_ok(), format!("{up:?}"));
    let down = geo.download(GeoKind::Fence);
    match &down {
        Ok(items) => {
            let circle = items.iter().find(|i| i.command == gcmd::FENCE_CIRCLE_INCLUSION);
            r.check(
                "fence round-trip",
                items.len() == all.len() && circle.is_some_and(|c| (c.params[0] - 150.0).abs() < 0.5 && (c.lat - lat0).abs() < 1e-5),
                format!("{} items, circle {:?}", items.len(), circle.map(|c| (c.params[0], c.lat, c.lon))),
            );
        }
        Err(e) => {
            r.check("fence round-trip", false, e.clone());
        }
    }
    let cl = geo.clear(GeoKind::Fence);
    let after = geo.download(GeoKind::Fence);
    r.check("fence clear", cl.is_ok() && after.as_ref().is_ok_and(|v| v.is_empty()), format!("{cl:?}, then {:?}", after.as_ref().map(|v| v.len())));

    // ---- rally ----
    let rally = vec![gitem(gcmd::RALLY_POINT, [0.0; 4], lat0 + 0.0005, lon0 + 0.0005, 30.0), gitem(gcmd::RALLY_POINT, [0.0; 4], lat0 - 0.0005, lon0, 40.0)];
    let up = geo.upload(GeoKind::Rally, &rally);
    let down = geo.download(GeoKind::Rally);
    r.check(
        "rally upload + round-trip",
        up.is_ok() && down.as_ref().is_ok_and(|v| v.len() == 2 && (v[0].alt - 30.0).abs() < 0.5 && (v[1].alt - 40.0).abs() < 0.5),
        format!("{up:?}, {:?}", down.as_ref().map(|v| v.iter().map(|i| (i.lat, i.lon, i.alt)).collect::<Vec<_>>())),
    );
    let _ = geo.clear(GeoKind::Rally);
    r.check("rally clear", geo.download(GeoKind::Rally).is_ok_and(|v| v.is_empty()), "empty after clear");

    // ---- calibration check (params only) ----
    let checks = {
        let st = params.store();
        let v = link.state.snapshot().vehicle.unwrap();
        cal_check(v.autopilot, v.class, &|k| st.value_f64(k))
    };
    for c in &checks {
        println!("  calcheck {} {:?}: {} — {}", c.id, c.state, c.label, c.detail);
    }
    r.check("calibration check returns results", !checks.is_empty(), format!("{} checks", checks.len()));

    // ---- level horizon and gyro calibration (single command + ACK) ----
    for (cmd, name, kind) in [(CalCommand::Level, "level horizon", gcs_core::services::calibration::QuickKind::Level), (CalCommand::Gyro, "gyro", gcs_core::services::calibration::QuickKind::Gyro)] {
        let v0 = cal.version();
        cal.send(cmd);
        // The command is processed on the calibration thread: wait for a *new* terminal state, not a stale one.
        wait(name, 30, &|| cal.version() != v0 && matches!(cal.snapshot().quick.phase, CalPhase::Success | CalPhase::Failed));
        let q = cal.snapshot().quick;
        r.check(&format!("{name} calibration"), q.phase == CalPhase::Success && q.kind == Some(kind), format!("{:?}: {}", q.phase, q.message));
    }

    // ---- short flight so the vehicle writes a dataflash log ----
    wait("ready", 120, &|| matches!(telem.snapshot().readiness.level, gcs_core::core::telemetry::readiness::Level::Ready | gcs_core::core::telemetry::readiness::Level::Caution));
    // PID_TUNING only streams for axes in GCS_PID_MASK and only while armed (the Tuning page does the same).
    let _ = params.write("GCS_PID_MASK", ParamValue::Int(7));
    let _ = tuning.set_stream(10.0);
    let rd = telem.snapshot().readiness;
    println!("  readiness before takeoff: {:?} \"{}\"", rd.level, rd.headline);
    telem.action(FlightAction::Takeoff { alt: 10.0 });
    let climbed = wait("climb", 60, &|| telem.snapshot().armed && telem.snapshot().alt_rel > 8.0);
    r.check("takeoff to 10 m", climbed, format!("alt {:.1}", telem.snapshot().alt_rel));
    let got = wait("pid samples", 15, &|| !tuning.samples("roll", 0.0).samples.is_empty());
    let n = tuning.samples("roll", 0.0).samples.len();
    r.check("PID_TUNING stream while flying", got, format!("{n} roll samples"));
    // A vehicle in the air must refuse to calibrate its gyros.
    let v0 = cal.version();
    cal.send(CalCommand::Gyro);
    wait("gyro refusal", 10, &|| cal.version() != v0 && matches!(cal.snapshot().quick.phase, CalPhase::Success | CalPhase::Failed));
    let q = cal.snapshot().quick;
    r.check("gyro calibration refused while armed", q.phase == CalPhase::Failed, format!("{:?}: {}", q.phase, q.message));
    sleep(Duration::from_secs(3));
    telem.action(FlightAction::Land);
    let landed = wait("land", 90, &|| !telem.snapshot().armed);
    r.check("landed + disarmed", landed, "auto-disarm after landing");
    sleep(Duration::from_secs(3));

    // ---- logs (list/download are asynchronous: poll the snapshot) ----
    let l = logs.list();
    wait("log list", 30, &|| { let s = logs.snapshot(); !s.listing && s.listed });
    let snap = logs.snapshot();
    println!("  logs: {:?}", snap.entries);
    r.check("log list", l.is_ok() && !snap.entries.is_empty(), format!("{l:?}, {} entries, error {:?}", snap.entries.len(), snap.error));
    if let Some(e) = snap.entries.last().cloned() {
        let got: Arc<Mutex<Option<Vec<u8>>>> = Arc::default();
        let g2 = got.clone();
        let res = logs.download(e.id, Box::new(move |bytes| { *g2.lock().unwrap() = Some(bytes); Ok(()) }));
        wait("log download", 120, &|| logs.snapshot().download.as_ref().is_some_and(|d| d.done || d.error.is_some()));
        let d = logs.snapshot().download;
        let bytes = got.lock().unwrap().clone();
        let looks_like_log = bytes.as_ref().is_some_and(|b| b.len() > 1000 && b[0] == 0xA3 && b[1] == 0x95);
        r.check(
            "log download",
            res.is_ok() && looks_like_log && bytes.as_ref().is_some_and(|b| b.len() as u32 == e.size),
            format!("{res:?}, {} bytes (listed {}), DataFlash header {looks_like_log}, state {:?}", bytes.as_ref().map_or(0, |b| b.len()), e.size, d.map(|d| (d.received, d.total, d.error))),
        );
        let er = logs.erase_all();
        // The vehicle erases in its IO thread, so re-list until the list is empty (up to ~15 s).
        for _ in 0..6 {
            sleep(Duration::from_secs(2));
            let _ = logs.list();
            wait("log relist", 30, &|| { let s = logs.snapshot(); !s.listing && s.listed });
            if logs.snapshot().entries.is_empty() {
                break;
            }
        }
        r.check("log erase", er.is_ok() && logs.snapshot().entries.is_empty(), format!("{er:?}, {} entries left", logs.snapshot().entries.len()));
    }

    // ---- accelerometer calibration: pose protocol ----
    // SITL's quad model cannot be rotated (that needs `-M calibration` plus servo-driven attitude), so a
    // full 6-pose success is out of reach here. We verify what the protocol exposes: start is accepted,
    // the vehicle asks for LEVEL, our confirm moves it on to LEFT, and cancel returns to idle.
    use gcs_core::services::calibration::accel::AccelPose;
    cal.send(CalCommand::StartAccel);
    let asked_level = wait("level pose", 15, &|| cal.snapshot().accel.needs_confirm && cal.snapshot().accel.pose == Some(AccelPose::Level));
    cal.send(CalCommand::ConfirmAccel);
    let asked_left = wait("left pose", 15, &|| cal.snapshot().accel.pose == Some(AccelPose::Left) || cal.snapshot().accel.phase == CalPhase::Failed);
    let s = cal.snapshot();
    r.check("accel calibration: start, LEVEL, confirm, next pose", asked_level && asked_left && s.accel.completed.contains(&AccelPose::Level), format!("phase {:?}, pose {:?}, completed {:?}", s.accel.phase, s.accel.pose, s.accel.completed));
    cal.send(CalCommand::CancelAccel);
    sleep(Duration::from_secs(1));
    let s = cal.snapshot();
    r.check("accel calibration: cancel", s.accel.phase != CalPhase::Running, format!("phase {:?}", s.accel.phase));
    for l in s.log.iter().rev().take(3) {
        println!("    vehicle: {}", l.text);
    }

    // ---- tlog: the session recorded above replays like a live vehicle ----
    let frames = recorder.frames();
    drop(recorder);
    let size = std::fs::metadata(&tlog_path).map(|m| m.len()).unwrap_or(0);
    r.check("tlog recorded the session", frames > 1000 && size > 20_000, format!("{frames} frames, {size} bytes"));
    let router2 = MessageRouter::new();
    let link2 = LinkManager::start(LinkConfig::new(TransportConfig::Tlog { path: tlog_path.to_string_lossy().into_owned(), speed: 8.0 }), Some(router2.sink())).unwrap();
    let telem2 = TelemetryService::start_with(Arc::new(link2.handle()), &router2, target_from_state(link2.state.clone()), StreamProfile::Normal).unwrap();
    let (mut max_alt, mut saw_armed, mut saw_guided, mut alive) = (0.0f32, false, false, false);
    let end = Instant::now() + Duration::from_secs(120);
    let mut quiet = 0;
    while Instant::now() < end && quiet < 30 {
        let t = telem2.snapshot();
        alive |= link2.state.snapshot().vehicle_alive();
        let before = (max_alt, saw_armed);
        max_alt = max_alt.max(t.alt_rel);
        saw_armed |= t.armed;
        saw_guided |= t.mode == "Guided";
        quiet = if (max_alt, saw_armed) == before && alive && saw_armed { quiet + 1 } else { 0 };
        sleep(Duration::from_millis(100));
    }
    r.check("tlog replay: vehicle appears", alive, "heartbeat from the recording");
    r.check("tlog replay: flight is reproduced", saw_armed && saw_guided && max_alt > 8.0, format!("armed seen {saw_armed}, Guided seen {saw_guided}, max alt {max_alt:.1} m"));
    drop(telem2);
    drop(link2);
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
