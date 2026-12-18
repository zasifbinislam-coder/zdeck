//! Opens real DataFlash logs and prints what the parser sees: `cargo run --release -p gcs-core --example dflog_check -- file.BIN`
use gcs_core::services::dflog::DfLog;
use gcs_core::services::dflog_analyze::analyze;
use std::time::Instant;

fn main() {
    for path in std::env::args().skip(1) {
        let t = Instant::now();
        let log = DfLog::parse(std::fs::read(&path).expect("read")).expect("parse");
        let o = log.overview();
        println!("{path}: {} MB, {} msgs, {} types, {:.1}s long, skipped {} B, {} {} — parsed in {:?}", o.size / 1_000_000, o.messages, o.types.len(), o.duration_s, o.skipped_bytes, o.vehicle, o.firmware, t.elapsed());
        for n in ["ATT", "IMU", "GPS", "BAT", "VIBE", "POS", "MODE", "RCOU", "CTUN", "XKF4", "POWR", "MAG", "ERR"] {
            if let Some(m) = o.types.iter().find(|t| t.name == n) {
                println!("  {n}: {} msgs, instances {:?}, fields {}", m.count, m.instances, m.fields.iter().filter(|f| f.plot).map(|f| format!("{}[{}]", f.name, f.unit)).collect::<Vec<_>>().join(" "));
            }
        }
        let t = Instant::now();
        let s = log.series("ATT", "Roll", None, None, 2000);
        println!("  ATT.Roll: {} pts of {} (min {:.1} max {:.1}) in {:?}", s.points.len(), s.count, s.min, s.max, t.elapsed());
        let ev = log.events();
        println!("  {} events; first 8:", ev.len());
        for e in ev.iter().take(8) {
            println!("    {:8.2}s {:6} {}", e.t, e.kind, e.text);
        }
        for c in analyze(&log) {
            println!("  [{:?}] {}{}: {}", c.status, c.name, if c.heuristic { " (heuristic)" } else { "" }, c.detail);
        }
        println!("  params {} ; path {} pts relative={}", log.params().len(), log.path().len(), log.path_is_relative());
    }
}
