//! One-tap connect: find a vehicle without the user knowing ports, bauds or protocols.
//!
//! Order (cheapest and most specific first):
//! 1. UDP 14550: SITL, WiFi telemetry bridges, mavlink-router. Listens ~1.5 s.
//! 2. Serial ports: autopilot USB → telemetry radios → Bluetooth Classic (SPP) → others,
//!    each with auto-baud.
//! 3. Bluetooth LE devices that look like telemetry bridges (we never connect to random
//!    BLE gadgets such as headphones).
//!
//! The first transport that delivers a CRC-valid MAVLink frame wins. The probe connection is
//! closed again; the caller then starts the normal link with the resolved config.
use super::serial::{self, PortInfo, PortKind};
use super::TransportConfig;
use mavlink::peek_reader::PeekReader;
use std::net::UdpSocket;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy)]
pub struct Options {
    pub udp: bool,
    pub serial: bool,
    pub ble: bool,
    /// Also try ports we can't identify (may be slow: every baud is tried).
    pub unknown_ports: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self { udp: true, serial: true, ble: cfg!(feature = "ble"), unknown_ports: true }
    }
}

/// True if the datagram contains at least one CRC-valid MAVLink frame.
pub fn is_mavlink(bytes: &[u8]) -> bool {
    use mavlink::ardupilotmega::MavMessage;
    let mut r = PeekReader::new(bytes);
    let v2 = mavlink::read_v2_raw_message::<MavMessage, _>(&mut r).is_ok();
    v2 || mavlink::read_v1_raw_message::<MavMessage, _>(&mut PeekReader::new(bytes)).is_ok()
}

fn probe_udp(bind: &str, within: Duration, cancelled: &dyn Fn() -> bool) -> bool {
    let Ok(sock) = UdpSocket::bind(bind) else {
        return false; // port busy (another GCS) — skip
    };
    let _ = sock.set_read_timeout(Some(Duration::from_millis(200)));
    let end = Instant::now() + within;
    let mut buf = [0u8; 2048];
    while Instant::now() < end && !cancelled() {
        if let Ok((n, _)) = sock.recv_from(&mut buf) {
            if is_mavlink(&buf[..n]) {
                return true;
            }
        }
    }
    false
}

/// Serial candidates in probing order.
pub fn serial_candidates(ports: Vec<PortInfo>, unknown: bool) -> Vec<PortInfo> {
    ports.into_iter().filter(|p| unknown || p.kind != PortKind::Other).collect()
}

/// Runs discovery. `progress` gets short human messages ("Checking Bluetooth HC-05…").
pub fn find_vehicle(opts: Options, progress: &dyn Fn(&str), cancelled: &dyn Fn() -> bool) -> Option<TransportConfig> {
    if opts.udp && !cancelled() {
        progress("Listening for WiFi / network telemetry (UDP 14550)…");
        let bind = "0.0.0.0:14550";
        if probe_udp(bind, Duration::from_millis(1500), cancelled) {
            return Some(TransportConfig::Udp { bind: bind.into() });
        }
    }

    if opts.serial {
        for p in serial_candidates(serial::list_ports(), opts.unknown_ports) {
            if cancelled() {
                return None;
            }
            progress(&format!("Checking {}…", p.label));
            let per_baud = if p.kind == PortKind::Bluetooth { Duration::from_millis(2500) } else { Duration::from_millis(1200) };
            if let Ok((baud, _conn)) = serial::auto_baud(serial::bauds_for(p.kind), per_baud, |b| serial::open(&p.name, b), cancelled) {
                return Some(TransportConfig::Serial { port: p.name, baud: Some(baud) });
            }
        }
    }

    #[cfg(feature = "ble")]
    if opts.ble && !cancelled() {
        use mavlink::ardupilotmega::MavMessage;
        progress("Scanning for Bluetooth LE telemetry…");
        match super::ble::scan(Duration::from_secs(4)) {
            Ok(devices) => {
                for d in devices.into_iter().filter(|d| d.likely) {
                    if cancelled() {
                        return None;
                    }
                    progress(&format!("Checking Bluetooth {}…", d.name));
                    if let Ok(c) = super::ble::open(&d.id) {
                        if serial::wait_for_frame(&c as &dyn mavlink::MavConnection<MavMessage>, Duration::from_secs(3)).is_some() {
                            return Some(TransportConfig::Ble { id: d.id, name: Some(d.name) });
                        }
                    }
                }
            }
            Err(e) => progress(&format!("Bluetooth unavailable: {e}")),
        }
    }
    let _ = opts.ble;
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::transport::stream::encode;
    use mavlink::ardupilotmega::{MavMessage, HEARTBEAT_DATA};
    use mavlink::{MavHeader, MavlinkVersion};

    #[test]
    fn mavlink_datagram_detection() {
        let h = MavHeader { system_id: 1, component_id: 1, sequence: 0 };
        let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA::default());
        assert!(is_mavlink(&encode(MavlinkVersion::V2, h, &hb)));
        assert!(is_mavlink(&encode(MavlinkVersion::V1, h, &hb)));
        assert!(!is_mavlink(&[0xFD, 0x09, 0x00, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0xAA, 0xBB]));
        assert!(!is_mavlink(&[]));
    }

    #[test]
    fn udp_probe_sees_a_vehicle() {
        // pick a free port, then play "vehicle" sending heartbeats to it
        let port = UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let bind = format!("127.0.0.1:{port}");
        let tx = std::thread::spawn(move || {
            let s = UdpSocket::bind("127.0.0.1:0").unwrap();
            let bytes = encode(MavlinkVersion::V2, MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
            for _ in 0..20 {
                let _ = s.send_to(&bytes, ("127.0.0.1", port));
                std::thread::sleep(Duration::from_millis(50));
            }
        });
        assert!(probe_udp(&bind, Duration::from_secs(2), &|| false));
        tx.join().unwrap();
    }

    #[test]
    fn unknown_ports_can_be_skipped() {
        let ports = vec![
            PortInfo { name: "a".into(), kind: PortKind::Autopilot, label: "a".into() },
            PortInfo { name: "b".into(), kind: PortKind::Other, label: "b".into() },
        ];
        assert_eq!(serial_candidates(ports.clone(), false).len(), 1);
        assert_eq!(serial_candidates(ports, true).len(), 2);
    }
}
