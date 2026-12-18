//! cargo run -p gcs-core --example monitor -- udp            (SITL / 14550)
//! cargo run -p gcs-core --example monitor -- serial /dev/ttyACM0 115200
use gcs_core::core::mavlink::{LinkConfig, LinkManager};
use gcs_core::core::transport::TransportConfig;
use std::{env, thread, time::Duration};

fn main() {
    env_logger::init();
    let a: Vec<String> = env::args().skip(1).collect();
    let transport = match a.first().map(String::as_str) {
        Some("serial") => TransportConfig::Serial {
            port: a.get(1).cloned().expect("port"),
            baud: a.get(2).and_then(|b| b.parse().ok()),
        },
        _ => TransportConfig::udp_default(),
    };
    let mgr = LinkManager::start(LinkConfig::new(transport), None).unwrap();

    // Simulates the UI's 60 Hz poll: only emits when state actually changed.
    let mut seen = 0;
    loop {
        while let Ok(ev) = mgr.events.try_recv() {
            println!("event: {ev:?}");
        }
        if let Some(s) = mgr.state.snapshot_if_changed(&mut seen) {
            println!("state: link_up={} alive={} vehicle={:?} rx={}", s.link_up, s.vehicle_alive(), s.vehicle, s.packets_rx);
        }
        thread::sleep(Duration::from_millis(16));
    }
}
