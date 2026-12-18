//! Flies one sortie on the simulated vehicle, through the protocol-neutral traits only, and prints
//! a live telemetry table. `cargo run -p gcs-core --example sim_demo`
use gcs_core::core::session::{OpenOptions, VehicleBackend};
use gcs_core::core::sim::SimBackend;
use gcs_core::core::telemetry::{FlightAction, StreamProfile};
use gcs_core::core::transport::TransportConfig;
use gcs_core::services::param::ParamMetaDb;
use std::sync::Arc;
use std::time::{Duration, Instant};

fn main() {
    // `--json`: one FlightTelemetry JSON object per line (every 0.5 s) instead of the table, for replaying in the UI.
    let json = std::env::args().any(|a| a == "--json");
    let backend: Box<dyn VehicleBackend> = Box::new(SimBackend { speed: 3.0, ..Default::default() });
    let v = backend
        .open(&TransportConfig::Udp { bind: "0.0.0.0:14550".into() }, OpenOptions { meta: Arc::new(ParamMetaDb::default()), profile: StreamProfile::Normal, record_dir: None, vehicle_id: None })
        .expect("open");
    let info = v.link.state().vehicle.expect("vehicle");
    if !json {
        println!("connected: {} ({:?} {:?})\n", info.vehicle_type, info.autopilot, info.class);
        println!("{:>5}  {:<9} {:<6} {:>6} {:>6} {:>6} {:>7} {:>5}", "t(s)", "phase", "mode", "alt m", "gs m/s", "home m", "heading", "batt%");
    }

    let t0 = Instant::now();
    let mut phase = "idle";
    let mut stage = 0;
    let mut last_print = Instant::now() - Duration::from_secs(1);
    loop {
        let t = v.telemetry.snapshot();
        let home = t.energy.dist_home_m.unwrap_or(0.0);
        match stage {
            0 => {
                v.telemetry.action(FlightAction::Takeoff { alt: 30.0 });
                phase = "takeoff";
                stage = 1;
            }
            1 if t.alt_rel > 29.0 => {
                v.telemetry.action(FlightAction::GoTo { lat: t.lat + 0.0012, lon: t.lon + 0.0008, alt: None });
                phase = "goto";
                stage = 2;
            }
            2 if home > 140.0 => {
                v.telemetry.action(FlightAction::ReturnHome);
                phase = "return";
                stage = 3;
            }
            3 if !t.armed && t.alt_rel == 0.0 => {
                if json {
                    return;
                }
                println!("\nlanded {:.1} m from home, battery {}%, flight time {:.0} s", home, t.battery.remaining.unwrap_or(0), t.flight_time_s);
                return;
            }
            _ => {}
        }
        if json && last_print.elapsed() >= Duration::from_millis(500) {
            last_print = Instant::now();
            println!("{}", serde_json::to_string(&t).unwrap());
        } else if !json && last_print.elapsed() >= Duration::from_millis(600) {
            last_print = Instant::now();
            println!("{:>5.1}  {:<9} {:<6} {:>6.1} {:>6.1} {:>6.0} {:>6.0}° {:>5}", t0.elapsed().as_secs_f32(), phase, t.mode, t.alt_rel, t.groundspeed, home, t.heading, t.battery.remaining.unwrap_or(0));
        }
        if t0.elapsed() > Duration::from_secs(90) {
            println!("timeout");
            return;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}
