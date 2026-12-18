//! End to end: record a real batch-sampler log in SITL, fetch it over MAVFTP and run the FFT on it.
//!
//! Needs a fresh SITL (so the log of this run is the newest):
//!   arducopter --model quad --speedup 1 -I1 ... --serial0 udpclient:127.0.0.1:14560   (run from a scratch dir)
//!   GCS_BIND=0.0.0.0:14560 cargo run -p gcs-core --example sitl_fft
use gcs_core::core::ops::VehicleOp;
use gcs_core::core::session::{MavlinkBackend, OpenOptions, VehicleBackend};
use gcs_core::core::telemetry::{FlightAction, StreamProfile};
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::dflog::DfLog;
use gcs_core::services::dflog_fft as fft;
use gcs_core::services::param::{ParamMetaDb, ParamValue};
use std::sync::Arc;
use std::thread::sleep;
use std::time::{Duration, Instant};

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
    let bind = std::env::var("GCS_BIND").unwrap_or_else(|_| "0.0.0.0:14550".into());
    let opts = OpenOptions { meta: Arc::new(ParamMetaDb::default()), profile: StreamProfile::Normal, record_dir: None, vehicle_id: None };
    let s = MavlinkBackend.open(&TransportConfig::Udp { bind }, opts).expect("open");
    wait("vehicle", 40, &|| s.link.state().vehicle_alive());
    s.params.request_all();
    wait("params", 120, &|| s.params.store().progress().complete);
    let int = |v: i64| ParamValue::Int(v);
    let skip = std::env::var("SKIP_REBOOT").is_ok();
    if !skip {
    for (n, v) in [("ARMING_CHECK", int(0)), ("INS_LOG_BAT_MASK", int(1)), ("INS_LOG_BAT_OPT", int(0)), ("SIM_VIB_MOT_MAX", ParamValue::Float(220.0)), ("SIM_VIB_MOT_MULT", ParamValue::Float(1.0))] {
        println!("  set {n} -> {:?}", s.params.write(n, v));
    }
    sleep(Duration::from_millis(800));
    println!("  reboot: {:?}", s.commands.operate(VehicleOp::RebootAutopilot));
    }
    // The autopilot restarts in about a second, faster than the heartbeat timeout notices, and the
    // telemetry snapshot still holds pre-reboot values: give it time to boot and find GPS.
    sleep(Duration::from_secs(30));
    wait("vehicle back", 60, &|| s.link.state().vehicle_alive());
    s.params.request_all();
    sleep(Duration::from_secs(2));
    wait("params again", 120, &|| s.params.store().progress().complete);
    wait("gps", 120, &|| s.telemetry.snapshot().gps.fix >= 3);
    wait("ready", 120, &|| matches!(s.telemetry.snapshot().readiness.level, gcs_core::core::telemetry::readiness::Level::Ready | gcs_core::core::telemetry::readiness::Level::Caution));
    let _ = s.params.write("ARMING_CHECK", int(0));
    sleep(Duration::from_secs(1));
    s.telemetry.action(FlightAction::Takeoff { alt: 12.0 });
    sleep(Duration::from_secs(6));
    for a in s.telemetry.drain_alerts() {
        println!("  alert: {:?}", a);
    }
    println!("  mode {} armed {}", s.telemetry.snapshot().mode, s.telemetry.snapshot().armed);
    let up = wait("climb", 60, &|| s.telemetry.snapshot().armed && s.telemetry.snapshot().alt_rel > 10.0);
    println!("  climbed: {up}, alt {:.1}", s.telemetry.snapshot().alt_rel);
    sleep(Duration::from_secs(20)); // hover while the batch sampler records
    s.telemetry.action(FlightAction::Land);
    wait("landed", 90, &|| !s.telemetry.snapshot().armed);
    sleep(Duration::from_secs(3));

    let ftp = s.ftp.clone().expect("ftp");
    let list = ftp.list("/logs").expect("list /logs");
    println!("  logs: {:?}", list.iter().map(|e| (&e.name, e.size)).collect::<Vec<_>>());
    let newest = list.iter().filter(|e| e.name.ends_with(".BIN")).max_by_key(|e| e.name.clone()).expect("a log");
    let t = Instant::now();
    let bytes = ftp.read(&format!("/logs/{}", newest.name)).expect("download");
    println!("  downloaded {} ({} bytes of {}) in {:?}", newest.name, bytes.len(), newest.size, t.elapsed());
    let log = DfLog::parse(bytes).expect("parse");
    let o = log.overview();
    println!("  log: {:.0} s, {} messages, skipped {} bytes, {:?}", o.duration_s, o.messages, o.skipped_bytes, o.firmware);
    let srcs = fft::sources(&log);
    println!("  sources: {:?}", srcs.iter().map(|x| (&x.id, x.sample_rate as u32, x.samples, x.limited)).collect::<Vec<_>>());
    let mut ok = false;
    for src in srcs.iter().filter(|x| x.id.starts_with("BGY") || x.id.starts_with("BAC")) {
        match fft::spectrum(&log, &src.id, 1024) {
            Ok(sp) => {
                println!("  {}: {} segments, peaks {:?}", src.id, sp.segments, sp.peaks.iter().take(4).map(|p| (p.freq.round(), p.db.round())).collect::<Vec<_>>());
                if let Some(a) = fft::notch_advice(&sp, Some(0.3)) {
                    println!("    advice: {:?}", a.params);
                }
                ok |= !sp.peaks.is_empty();
            }
            Err(e) => println!("  {}: {e}", src.id),
        }
    }
    println!("{}", if ok && srcs.iter().any(|x| x.id.starts_with("BGY")) { "PASS: batch-sampler FFT works on a real log" } else { "FAIL" });
}
