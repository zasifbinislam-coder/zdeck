//! End-to-end test of gcs-core against ArduPilot SITL, wired like the desktop shell.
//!
//! 1. Build SITL once (ArduPilot ≥ 4.5): `./waf configure --board sitl && ./waf copter`
//!    (macOS with a new Xcode: in Tools/ardupilotwaf/boards.py replace `-ld_classic` with
//!    `-no_fixup_chains`, or the link fails with "pointer not aligned").
//! 2. Start it streaming to UDP 14550, quad-X, home in Dhaka:
//!    `arducopter --model quad -I0 --home 23.8103,90.4125,10,0 \
//!       --defaults Tools/autotest/default_params/copter.parm,<file with FRAME_TYPE 1> \
//!       --serial0 udpclient:127.0.0.1:14550`
//! 3. `caffeinate -i cargo run -p gcs-core --example sitl_e2e -- /tmp/gcs-e2e`
//!    (keep the machine awake: a sleeping Mac pauses SITL and skews wall-clock durations).
//!
//! Flies an Easy-style mission (StartMission) and a one-tap flight (takeoff → fly here →
//! pause → return home), checking discovery, params, readiness, terrain, mission upload,
//! energy model, flight analysis, spectator stream, garage logbook and the post-flight
//! estimate. Needs internet once for the elevation tiles.
use gcs_core::core::mavlink::{target_from_state, Autopilot, LinkConfig, LinkManager, MessageRouter, VehicleClass};
use gcs_core::core::telemetry::analysis::motor_map;
use gcs_core::core::telemetry::energy::{estimate_mission, haversine_m, EnergyConfig};
use gcs_core::core::telemetry::readiness::Level;
use gcs_core::core::telemetry::{FlightAction, FlightTelemetry, StreamProfile, TelemetryService};
use gcs_core::core::transport::discovery;
use gcs_core::services::garage::{self, now_unix, Garage, Recorder};
use gcs_core::services::mission::{cmd, frame, MissionItem, MissionService, Plan};
use gcs_core::services::param::{ParamMetaDb, ParamService, RetryPolicy};
use gcs_core::services::spectator::SpectatorServer;
use gcs_core::services::terrain::{check_mission, Terrain};
use gcs_core::services::tiles::TileCache;
use std::io::{BufRead, BufReader, Write};
use std::sync::Arc;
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

fn item(c: u16, f: u8, p: [f32; 4], ll: (f64, f64), alt: f32) -> MissionItem {
    MissionItem { command: c, frame: f, params: p, lat: ll.0, lon: ll.1, alt, autocontinue: true }
}
fn offset(home: (f64, f64), north_m: f64, east_m: f64) -> (f64, f64) {
    (home.0 + north_m / 111_320.0, home.1 + east_m / (111_320.0 * home.0.to_radians().cos()))
}

fn main() {
    let work = std::env::args().nth(1).expect("work dir");
    let mut r = Report(Vec::new());
    let home = (23.8103, 90.4125);

    // ---- 1. one-tap discovery (SITL streams to UDP 14550) ----
    let t0 = Instant::now();
    let found = discovery::find_vehicle(discovery::Options { udp: true, serial: false, ble: false, unknown_ports: false }, &|m| println!("  discovery: {m}"), &|| false);
    r.check("auto-connect finds SITL on UDP", matches!(found, Some(gcs_core::core::transport::TransportConfig::Udp { .. })), format!("{found:?} in {:?}", t0.elapsed()));
    let transport = found.unwrap_or(gcs_core::core::transport::TransportConfig::udp_default());

    // ---- 2. session, wired like start_session() ----
    let router = MessageRouter::new();
    let link = LinkManager::start(LinkConfig::new(transport.clone()), Some(router.sink())).unwrap();
    let params = ParamService::start(Arc::new(link.handle()), &router, target_from_state(link.state.clone()), Arc::new(ParamMetaDb::default()), RetryPolicy::default()).unwrap();
    let mission = MissionService::start(Arc::new(link.handle()), &router, target_from_state(link.state.clone())).unwrap();
    let telem = TelemetryService::start_with(Arc::new(link.handle()), &router, target_from_state(link.state.clone()), StreamProfile::Normal).unwrap();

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

    let ok = wait("heartbeat", 20, &|| link.state.snapshot().vehicle_alive());
    let v = link.state.snapshot().vehicle;
    r.check("vehicle detected", ok && v.as_ref().is_some_and(|v| v.autopilot == Autopilot::ArduPilot && v.class == VehicleClass::Copter), format!("{v:?}"));

    // ---- 3. parameters ----
    let t1 = Instant::now();
    params.request_all();
    let ok = wait("params", 90, &|| params.store().progress().complete);
    let n = params.store().len();
    r.check("parameter download", ok && n > 500, format!("{n} params in {:.1}s", t1.elapsed().as_secs_f32()));
    let map = { let st = params.store(); motor_map(false, &|k| st.value_f64(k)) };
    r.check("motor map from params", map.as_ref().is_some_and(|m| m.outputs.len() == 4 && m.geometry.len() == 4), format!("{map:?}"));
    telem.set_motor_map(map);
    let cap = params.store().value_f64("BATT_CAPACITY").map(|v| v as f32);
    telem.set_battery_capacity(cap);
    let cruise = params.store().value_f64("WPNAV_SPEED").map(|v| v as f32 / 100.0);
    println!("  BATT_CAPACITY={cap:?} WPNAV_SPEED={cruise:?} m/s");

    // ---- 4. identity + garage ----
    wait("identity", 10, &|| telem.snapshot().identity.is_some());
    let id = telem.snapshot().identity;
    r.check("AUTOPILOT_VERSION identity", id.is_some(), format!("{id:?}"));
    let mut g = Garage::open(format!("{work}/garage"));
    let vid = garage::vehicle_key(id.as_ref().map(|i| i.uid), Autopilot::ArduPilot, VehicleClass::Copter, 1);
    g.touch_vehicle(&vid, Autopilot::ArduPilot, VehicleClass::Copter, id.map(|i| i.firmware), now_unix()).unwrap();
    let bat = g.add_battery("SITL pack", cap, Some(4), None, now_unix()).unwrap();
    g.select_battery(&vid, Some(bat.clone())).unwrap();
    let snap = g.snapshot_params(&vid, &params.store().to_file(), now_unix()).unwrap();
    r.check("garage profile + param snapshot", snap.is_some(), format!("vehicle {vid}, snapshot {snap:?}"));

    // ---- 5. readiness ----
    let t2 = Instant::now();
    let ok = wait("ready", 120, &|| matches!(telem.snapshot().readiness.level, Level::Ready | Level::Caution));
    let rd = telem.snapshot().readiness;
    r.check("Ready to Fly", ok, format!("{:?} \"{}\" after {:.0}s; checks: {:?}", rd.level, rd.headline, t2.elapsed().as_secs_f32(), rd.checks.iter().map(|c| format!("{:?}:{}", c.state, c.label)).collect::<Vec<_>>()));

    // ---- spectator ----
    let spec = SpectatorServer::start("127.0.0.1:0", "e2e".into(), None).unwrap();

    // ---- 6. Easy-style route mission ----
    let a = offset(home, 80.0, 0.0);
    let b = offset(home, 80.0, 80.0);
    let c = offset(home, 0.0, 80.0);
    let items = vec![
        item(cmd::TAKEOFF, frame::RELATIVE, [0.0; 4], (0.0, 0.0), 20.0),
        item(cmd::DO_CHANGE_SPEED, frame::MISSION, [1.0, 6.0, -1.0, 0.0], (0.0, 0.0), 0.0),
        item(cmd::WAYPOINT, frame::RELATIVE, [0.0; 4], a, 20.0),
        item(cmd::LOITER_TIME, frame::RELATIVE, [20.0, 0.0, 0.0, 0.0], a, 20.0),
        item(cmd::WAYPOINT, frame::RELATIVE, [0.0; 4], b, 20.0),
        item(cmd::WAYPOINT, frame::RELATIVE, [0.0; 4], c, 20.0),
        item(cmd::RTL, frame::MISSION, [0.0; 4], (0.0, 0.0), 0.0),
    ];
    let plan = Plan { home: None, items: items.clone() };
    let est = estimate_mission(None, &items, &EnergyConfig { cruise_mps: cruise.unwrap_or(8.0), ..Default::default() }, 100.0, None);
    println!("  estimate: {est:?}");
    let cache = Arc::new(TileCache::new(format!("{work}/tiles").into()));
    let terr = Terrain::new(cache);
    let tr = check_mission(&|la, lo| terr.elevation_max(la, lo), None, &items);
    r.check("terrain check (Dhaka, flat)", matches!(tr.status, gcs_core::services::terrain::TerrainStatus::Ok), format!("{:?}: {}", tr.status, tr.message));

    let seq0 = mission.snapshot().result_seq;
    mission.upload(plan);
    let ok = wait("upload", 30, &|| mission.snapshot().result_seq != seq0);
    let last = mission.snapshot().last;
    r.check("mission upload", ok && last.as_ref().is_some_and(|l| l.ok), format!("{last:?}"));
    mission.set_current(0);
    sleep(Duration::from_millis(500));

    let mut rec = Recorder::default();
    let mut flight = |r: &mut Report, label: &str, actions: &mut dyn FnMut(&FlightTelemetry, f64) -> Option<FlightAction>, limit: u64| -> Option<garage::FlightRecord> {
        let start = Instant::now();
        let mut modes: Vec<String> = Vec::new();
        let mut max_alt = 0.0f32;
        let mut energy_seen = false;
        let mut spectator_ok = false;
        let mut saved = None;
        while start.elapsed() < Duration::from_secs(limit) {
            let t = telem.snapshot();
            if modes.last() != Some(&t.mode) && !t.mode.is_empty() {
                println!("  {:>5.1}s mode {} armed={} alt={:.1}", start.elapsed().as_secs_f32(), t.mode, t.armed, t.alt_rel);
                modes.push(t.mode.clone());
            }
            for a in telem.drain_alerts() {
                println!("  {:>5.1}s alert[{:?}] {}", start.elapsed().as_secs_f32(), a.severity, a.text);
            }
            max_alt = max_alt.max(t.alt_rel);
            if t.armed && t.energy.burn_pct_min.is_some() && t.energy.return_range_m.is_some() {
                energy_seen = true;
            }
            spec.publish(serde_json::json!({"alive": t.alive, "alt_rel": t.alt_rel, "mode": t.mode}).to_string());
            if !spectator_ok && t.armed && t.alt_rel > 5.0 {
                if let Ok(mut s) = std::net::TcpStream::connect(("127.0.0.1", spec.port())) {
                    let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
                    let _ = write!(s, "GET /events?k=e2e HTTP/1.1\r\n\r\n");
                    spectator_ok = BufReader::new(s).lines().map_while(Result::ok).take(20).any(|l| l.starts_with("data: ") && l.contains("\"alive\":true"));
                }
            }
            if let Some(a) = actions(&t, start.elapsed().as_secs_f64()) {
                println!("  {:>5.1}s action {a:?}", start.elapsed().as_secs_f32());
                telem.action(a);
            }
            if let Some(s) = rec.on_telemetry(&t, now_unix()) {
                let battery = g.vehicle(&vid).and_then(|v| v.battery_id.clone());
                saved = g.record_flight(&vid, battery, s, None).ok();
                break;
            }
            sleep(Duration::from_millis(100));
        }
        r.check(&format!("{label}: flew and landed"), saved.is_some(), format!("modes {modes:?}, max alt {max_alt:.1} m, {:.0}s", start.elapsed().as_secs_f32()));
        r.check(&format!("{label}: energy model live"), energy_seen, "burn rate + return range while armed");
        r.check(&format!("{label}: spectator stream"), spectator_ok, "SSE frame with alive=true mid-flight");
        saved
    };

    // Flight 1: StartMission
    let mut started = false;
    let f1 = flight(&mut r, "mission", &mut |_, _| (!started).then(|| { started = true; FlightAction::StartMission { alt: 20.0 } }), 420);
    if let Some(f) = &f1 {
        let s = &f.summary;
        println!("  flight 1: {:.0}s, max alt {:.1}, farthest {:.0} m, distance {:.0} m, battery {:?}→{:?}, used {:?} mAh, health {:?}", s.duration_s, s.max_alt_m, s.max_dist_m, s.distance_m, s.start_pct, s.end_pct, s.used_mah, s.health_score);
        r.check("mission: path plausible", s.max_alt_m > 17.0 && s.max_alt_m < 25.0 && s.max_dist_m > 90.0 && s.distance_m > 250.0, format!("alt {:.1}, farthest {:.0}, distance {:.0}", s.max_alt_m, s.max_dist_m, s.distance_m));
        match &s.analysis {
            Some(a) => {
                for x in &a.findings {
                    println!("    finding {:?}: {} — {} {}", x.level, x.title, x.detail, x.advice);
                }
                println!("    motors {:?} dev {:?} hover {:?} hover_s {:.0}", a.motors, a.motor_dev_pct, a.hover_throttle, a.hover_s);
                r.check("mission: flight analysis", a.findings.iter().any(|x| x.id == "motors") && a.hover_throttle.is_some(), format!("{} findings", a.findings.len()));
                let wob = a.findings.iter().find(|x| x.id == "wobble");
                r.check("mission: no false wobble in smooth SITL hover", wob.is_none_or(|w| w.level != gcs_core::core::telemetry::analysis::Level::Warn), format!("{:?}", wob.map(|w| &w.title)));
            }
            None => {
                r.check("mission: flight analysis", false, "no analysis in record");
            }
        }
        // A second estimate of the same mission should now use the burn measured in flight.
        let used = s.start_pct.zip(s.end_pct).map(|(a, b)| a - b).unwrap_or(0.0);
        wait("last-flight burn", 3, &|| telem.snapshot().energy.last_flight_burn_pct_min.is_some());
        let burn = telem.snapshot().energy.last_flight_burn_pct_min;
        let est2 = estimate_mission(None, &items, &EnergyConfig { cruise_mps: cruise.unwrap_or(8.0), ..Default::default() }, 100.0, burn.map(|b| b / 60.0));
        let pred = est2.as_ref().map(|e| e.battery_use_pct).unwrap_or(0.0);
        r.check("estimate after a flight uses measured burn", est2.as_ref().is_some_and(|e| e.measured_burn) && pred >= used * 0.9 && pred <= used * 1.4, format!("predicted {pred:.1}% vs used {used:.1}% (burn {burn:?} %/min)"));
        for h in &s.health {
            println!("    health {} {} {} {:?}", h.id, h.state, h.value, h.metric);
        }
    }

    // Flight 2: one-tap takeoff → fly here → pause → return home
    sleep(Duration::from_secs(3));
    let target = offset(home, 40.0, -30.0);
    let mut step = 0;
    let mut paused_at = 0.0;
    let f2 = flight(&mut r, "one-tap", &mut |t, el| {
        let here = (t.lat, t.lon);
        match step {
            0 => { step = 1; Some(FlightAction::Takeoff { alt: 10.0 }) }
            1 if t.armed && t.alt_rel > 9.0 => { step = 2; Some(FlightAction::GoTo { lat: target.0, lon: target.1, alt: Some(15.0) }) }
            2 if haversine_m(here, target) < 3.0 && (t.alt_rel - 15.0).abs() < 1.5 => { step = 3; println!("  reached fly-here target"); Some(FlightAction::Pause) }
            3 => { step = 4; paused_at = el; None }
            4 if el - paused_at > 5.0 => { step = 5; Some(FlightAction::ReturnHome) }
            _ => None,
        }
    }, 240);
    r.check("one-tap: reached fly-here target", step >= 3, format!("step {step}"));
    if let Some(f) = &f2 {
        println!("  flight 2: {:.0}s, farthest {:.0} m", f.summary.duration_s, f.summary.max_dist_m);
    }

    let v = g.vehicle(&vid).cloned().unwrap();
    let b = g.battery(&bat).cloned().unwrap();
    r.check("garage totals", v.flights == 2 && b.flights == 2 && g.flights(&vid, 10).len() == 2, format!("vehicle flights {} ({:.0}s), battery flights {}, cycles {:.2}", v.flights, v.flight_time_s, b.flights, b.cycles));

    let fails = r.0.iter().filter(|x| !x.1).count();
    println!("\n==== {} checks, {} failed ====", r.0.len(), fails);
    for (n, ok, d) in &r.0 {
        if !ok {
            println!("FAILED: {n}: {d}");
        }
    }
}
