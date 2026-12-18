//! Two vehicles on one link: the GCS must control exactly one of them and never mix them up.
//!
//! Needs two ArduPilot SITL instances behind a UDP hub (`examples/tools/udp_hub.py`). Always
//! `--speedup 1`; the instances need distinct `-I` numbers, system ids and working directories:
//!
//!   python3 crates/gcs-core/examples/tools/udp_hub.py &
//!   (mkdir -p /tmp/v1 && cd /tmp/v1 && arducopter --model quad --speedup 1 -I0 --sysid 1 --home 23.8103,90.4125,10,0 \
//!      --defaults .../copter.parm,frame.parm --serial0 udpclient:127.0.0.1:14560) &
//!   (mkdir -p /tmp/v2 && cd /tmp/v2 && arducopter --model quad --speedup 1 -I1 --sysid 2 --home 23.8203,90.4225,10,0 \
//!      --defaults .../copter.parm,frame.parm --serial0 udpclient:127.0.0.1:14560) &
//!   cargo run -p gcs-core --example sitl_multi
use gcs_core::core::mavlink::{target_from_state, LinkConfig, LinkManager, MavHeader, MavMessage, MessageRouter};
use gcs_core::core::telemetry::{FlightAction, StreamProfile, TelemetryService};
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::param::{ParamMetaDb, ParamService, RetryPolicy};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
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

/// One GCS connection that controls `vehicle_id` (None = first heard). Returns what it needs to check.
struct Conn {
    link: LinkManager,
    params: ParamService,
    telem: TelemetryService,
    seen_sys: Arc<Mutex<BTreeMap<u8, u64>>>,
    _router: MessageRouter,
}

fn connect(vehicle_id: Option<u8>) -> Conn {
    let router = MessageRouter::new();
    let seen_sys: Arc<Mutex<BTreeMap<u8, u64>>> = Default::default();
    let s2 = seen_sys.clone();
    std::mem::forget(router.subscribe(Arc::new(move |h: &MavHeader, _: &MavMessage| {
        *s2.lock().unwrap().entry(h.system_id).or_default() += 1;
    })));
    let cfg = LinkConfig { vehicle_id, ..LinkConfig::new(TransportConfig::udp_default()) };
    let link = LinkManager::start(cfg, Some(router.sink())).unwrap();
    let sender = Arc::new(link.handle());
    let target = || target_from_state(link.state.clone());
    let params = ParamService::start(sender.clone(), &router, target(), Arc::new(ParamMetaDb::default()), RetryPolicy::default()).unwrap();
    let telem = TelemetryService::start_with(sender.clone(), &router, target(), StreamProfile::Normal).unwrap();
    Conn { link, params, telem, seen_sys, _router: router }
}

fn main() {
    let mut r = Report(Vec::new());

    // ---- 1. default: first vehicle heard wins, the other is listed but never used ----
    let c = connect(None);
    wait("both vehicles", 40, &|| c.link.state.snapshot().vehicle_alive() && !c.link.state.snapshot().others.is_empty());
    let s = c.link.state.snapshot();
    let me = s.vehicle.as_ref().map(|v| v.system_id);
    let others: Vec<u8> = s.others.iter().map(|v| v.system_id).collect();
    r.check("two vehicles detected, one controlled", me.is_some() && others.len() == 1 && Some(others[0]) != me, format!("controlling {me:?}, others {others:?}"));
    let other_sys = others.first().copied().unwrap_or(0);
    sleep(Duration::from_secs(4));
    let seen = c.seen_sys.lock().unwrap().clone();
    r.check("no traffic from the other vehicle reaches the services", !seen.contains_key(&other_sys) && seen.get(&me.unwrap_or(0)).is_some_and(|n| *n > 50), format!("messages per system id: {seen:?}"));
    // Fleet view: the other vehicle's position and battery are tracked (we ask it to stream them) without
    // letting any of its messages reach the services.
    wait("other vehicle position + battery", 30, &|| c.link.state.snapshot().others_live.iter().any(|o| o.lat_deg.is_some() && o.battery_pct.is_some()));
    let live = c.link.state.snapshot().others_live;
    let o = live.first();
    r.check(
        "fleet: the other vehicle's position and battery are known",
        live.len() == 1 && o.is_some_and(|o| o.lat_deg.is_some_and(|l| (23.7..23.9).contains(&l)) && o.lon_deg.is_some_and(|l| (90.3..90.5).contains(&l)) && o.battery_pct.is_some()),
        format!("{:?}", o.map(|o| (o.info.as_ref().map(|i| i.system_id), o.lat_deg, o.lon_deg, o.alt_rel_m, o.heading_deg, o.battery_pct, o.voltage_v))),
    );
    let seen = c.seen_sys.lock().unwrap().clone();
    r.check("fleet tracking leaks nothing into the services", !seen.contains_key(&other_sys), format!("{seen:?}"));
    c.params.request_all();
    wait("params", 90, &|| c.params.store().progress().complete);
    let n = c.params.store().len();
    let sysid = c.params.store().value_f64("SYSID_THISMAV");
    r.check("parameters belong to the controlled vehicle only", (1300..1500).contains(&n) && sysid == me.map(f64::from), format!("{n} params, SYSID_THISMAV = {sysid:?}"));
    drop(c);
    sleep(Duration::from_secs(1));

    // ---- 2. choose the other one explicitly ----
    let want = other_sys;
    let c = connect(Some(want));
    let ok = wait("preferred vehicle", 40, &|| c.link.state.snapshot().vehicle_alive());
    let s = c.link.state.snapshot();
    r.check("preferred vehicle is the one controlled", ok && s.vehicle.as_ref().map(|v| v.system_id) == Some(want), format!("{:?}, others {:?}", s.vehicle.as_ref().map(|v| v.system_id), s.others.iter().map(|v| v.system_id).collect::<Vec<_>>()));
    c.params.request_all();
    wait("params", 90, &|| c.params.store().progress().complete);
    let sysid = c.params.store().value_f64("SYSID_THISMAV");
    r.check("its parameters came back, not the other's", sysid == Some(f64::from(want)), format!("SYSID_THISMAV = {sysid:?}"));

    // ---- 3. a command reaches only the controlled vehicle ----
    wait("ready", 120, &|| matches!(c.telem.snapshot().readiness.level, gcs_core::core::telemetry::readiness::Level::Ready | gcs_core::core::telemetry::readiness::Level::Caution));
    c.telem.action(FlightAction::Takeoff { alt: 8.0 });
    let up = wait("climb", 60, &|| c.telem.snapshot().armed && c.telem.snapshot().alt_rel > 6.0);
    wait("other vehicle visible", 20, &|| !c.link.state.snapshot().others.is_empty());
    let o = c.link.state.snapshot().others;
    let untouched = o.len() == 1 && o[0].system_id != want && !o[0].armed;
    r.check("takeoff flew the chosen vehicle and left the other disarmed", up && untouched, format!("alt {:.1}, other vehicles {:?}", c.telem.snapshot().alt_rel, o.iter().map(|v| (v.system_id, v.armed)).collect::<Vec<_>>()));
    c.telem.action(FlightAction::ReturnHome);
    wait("landed", 90, &|| !c.telem.snapshot().armed);

    let fails = r.0.iter().filter(|x| !x.1).count();
    println!("\n==== {} checks, {} failed ====", r.0.len(), fails);
    std::process::exit(if fails == 0 { 0 } else { 1 });
}
