//! ADS-B traffic: other aircraft the vehicle's ADS-B receiver (e.g. uAvionix PingRX) reports as
//! ADSB_VEHICLE. Kept per ICAO address, dropped when not heard for 30 s.
use crate::core::mavlink::{MavHeader, MavMessage, MessageRouter, Subscription};
use serde::Serialize;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const EXPIRE: Duration = Duration::from_secs(30);

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct Aircraft {
    /// 24-bit ICAO address, shown in hex.
    pub icao: String,
    pub callsign: String,
    pub lat: f64,
    pub lon: f64,
    /// Metres AMSL (pressure or GNSS, as the transponder says).
    pub alt: f32,
    /// Degrees, 0 = north.
    pub heading: f32,
    /// Ground speed m/s.
    pub speed: f32,
    /// Climb rate m/s.
    pub climb: f32,
    pub age_s: f32,
}

struct Entry {
    a: Aircraft,
    at: Instant,
}

pub struct Traffic {
    map: Arc<Mutex<HashMap<u32, Entry>>>,
    _sub: Subscription,
}

impl Traffic {
    pub fn start(router: &MessageRouter) -> Self {
        let map: Arc<Mutex<HashMap<u32, Entry>>> = Arc::default();
        let m = map.clone();
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, msg: &MavMessage| {
            let MavMessage::ADSB_VEHICLE(d) = msg else { return };
            // Flags say which fields are valid; a vehicle without a position fix is useless on a map.
            let (lat, lon) = (d.lat as f64 / 1e7, d.lon as f64 / 1e7);
            if lat == 0.0 && lon == 0.0 {
                return;
            }
            let callsign = String::from_utf8_lossy(&d.callsign).trim_matches(|c: char| c == '\0' || c.is_whitespace()).to_string();
            let a = Aircraft {
                icao: format!("{:06X}", d.ICAO_address & 0xFF_FFFF),
                callsign,
                lat,
                lon,
                alt: d.altitude as f32 / 1000.0,
                heading: d.heading as f32 / 100.0,
                speed: d.hor_velocity as f32 / 100.0,
                climb: d.ver_velocity as f32 / 100.0,
                age_s: 0.0,
            };
            m.lock().unwrap_or_else(|e| e.into_inner()).insert(d.ICAO_address, Entry { a, at: Instant::now() });
        }));
        Self { map, _sub: sub }
    }

    /// Aircraft heard in the last 30 s, nearest-ICAO order (stable), with their age.
    pub fn list(&self) -> Vec<Aircraft> {
        let mut g = self.map.lock().unwrap_or_else(|e| e.into_inner());
        g.retain(|_, e| e.at.elapsed() < EXPIRE);
        let mut v: Vec<Aircraft> = g.values().map(|e| Aircraft { age_s: e.at.elapsed().as_secs_f32(), ..e.a.clone() }).collect();
        v.sort_by(|a, b| a.icao.cmp(&b.icao));
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::ardupilotmega::ADSB_VEHICLE_DATA;

    fn cs(s: &str) -> [u8; 9] {
        let mut c = [0u8; 9];
        c[..s.len()].copy_from_slice(s.as_bytes());
        c
    }

    #[test]
    fn tracks_aircraft_by_icao_and_updates() {
        let router = MessageRouter::new();
        let t = Traffic::start(&router);
        let sink = router.sink();
        let h = MavHeader::default();
        let ac = |icao, lat: f64, hd| MavMessage::ADSB_VEHICLE(ADSB_VEHICLE_DATA { ICAO_address: icao, lat: (lat * 1e7) as i32, lon: 904_000_000, altitude: 1_500_000, heading: hd, hor_velocity: 12_000, callsign: cs("BG123  "), ..Default::default() });
        sink(&h, &ac(0xABCDEF, 23.8, 9000));
        sink(&h, &ac(0x000042, 23.9, 0));
        sink(&h, &ac(0xABCDEF, 23.81, 18000)); // update, not a new entry
        // no position → ignored
        sink(&h, &MavMessage::ADSB_VEHICLE(ADSB_VEHICLE_DATA { ICAO_address: 7, ..Default::default() }));
        let l = t.list();
        assert_eq!(l.len(), 2);
        assert_eq!(l[0].icao, "000042");
        let a = &l[1];
        assert_eq!(a.icao, "ABCDEF");
        assert_eq!(a.callsign, "BG123");
        assert!((a.lat - 23.81).abs() < 1e-6 && a.heading == 180.0 && a.alt == 1500.0 && a.speed == 120.0, "{a:?}");
    }
}

/// Protocol-neutral nearby-traffic boundary used by the UI shell. `Traffic` is the MAVLink (ADSB_VEHICLE) implementation.
pub trait TrafficClient: Send {
    fn list(&self) -> Vec<Aircraft>;
}

impl TrafficClient for Traffic {
    fn list(&self) -> Vec<Aircraft> {
        Traffic::list(self)
    }
}
