//! Which flight controller on the link is "the vehicle".
//!
//! One MAVLink link (a radio network, a UDP hub such as mavlink-router) can carry several vehicles.
//! Every service in this crate treats the link as one vehicle, so mixing their telemetry or sending a
//! command to the wrong one would be dangerous. The link therefore locks onto one system id: the
//! preferred one if the user picked it, else the first flight controller heard. Messages from the
//! other vehicles are dropped, and they are listed so the user can switch (which reconnects). Only
//! their position and battery are kept for the fleet view; nothing but message rates is ever sent to them.
use super::autopilot::VehicleInfo;
use mavlink::ardupilotmega::MavMessage;
use serde::Serialize;
use std::collections::{HashMap, HashSet};
use std::time::{Duration, Instant};

/// Locked vehicle silent this long and no preference: adopt the next one heard (the user swapped drones).
const RELOCK_AFTER: Duration = Duration::from_secs(10);
/// Another vehicle counts as "on the link" while it keeps sending heartbeats.
const OTHER_ALIVE: Duration = Duration::from_secs(5);

/// How often another vehicle is asked (again) to stream what it is not streaming.
const RATE_REQUEST_EVERY: Duration = Duration::from_secs(20);
/// A vehicle is given this long after its first heartbeat to start streaming on its own before it is asked.
const RATE_GRACE: Duration = Duration::from_secs(3);
/// A message heard this recently means the vehicle already streams it: it is left alone.
const STREAM_FRESH: Duration = Duration::from_secs(5);
/// Position / battery older than this are no longer shown (a rebooted or silent vehicle).
const LIVE_STALE: Duration = Duration::from_secs(10);
const MSG_SYS_STATUS: u32 = 1;
const MSG_GLOBAL_POSITION_INT: u32 = 33;

/// What the fleet view shows about a vehicle the link is not locked to: its identity plus the last
/// position and battery it reported. Nothing here is ever used to command it.
#[derive(Debug, Clone, PartialEq, Default, Serialize)]
pub struct OtherLive {
    pub info: Option<VehicleInfo>,
    pub lat_deg: Option<f64>,
    pub lon_deg: Option<f64>,
    /// Height above home, metres.
    pub alt_rel_m: Option<f32>,
    pub heading_deg: Option<f32>,
    pub battery_pct: Option<i8>,
    pub voltage_v: Option<f32>,
}

pub struct VehicleLock {
    preferred: Option<u8>,
    locked: Option<u8>,
    locked_at: Instant,
    seen: HashMap<u8, (VehicleInfo, Instant)>,
    /// Systems that announced themselves as something other than a flight controller (gimbal,
    /// companion computer): their messages stay useful even with their own system id.
    helpers: HashSet<u8>,
    live: HashMap<u8, OtherLive>,
    /// When each field group of `live` was last updated: (position, battery).
    live_at: HashMap<u8, (Option<Instant>, Option<Instant>)>,
    rate_asked: HashMap<u8, Instant>,
    /// First heartbeat of each system. A vehicle that was already around while the locked one was
    /// alive shares the link with it, so it is never adopted automatically when the locked one is silent.
    first_seen: HashMap<u8, Instant>,
}

impl VehicleLock {
    pub fn new(preferred: Option<u8>) -> Self {
        Self { preferred, locked: None, locked_at: Instant::now(), seen: HashMap::new(), helpers: HashSet::new(), live: HashMap::new(), live_at: HashMap::new(), rate_asked: HashMap::new(), first_seen: HashMap::new() }
    }

    /// Remembers position / battery from a message of a vehicle we are not controlling. Messages of the
    /// controlled vehicle and of unknown systems are ignored here.
    pub fn note_other(&mut self, sys: u8, msg: &MavMessage, now: Instant) {
        if self.locked == Some(sys) || !self.seen.contains_key(&sys) {
            return;
        }
        let e = self.live.entry(sys).or_default();
        let at = self.live_at.entry(sys).or_default();
        match msg {
            MavMessage::GLOBAL_POSITION_INT(p) if p.lat != 0 || p.lon != 0 => {
                e.lat_deg = Some(p.lat as f64 / 1e7);
                e.lon_deg = Some(p.lon as f64 / 1e7);
                e.alt_rel_m = Some(p.relative_alt as f32 / 1000.0);
                e.heading_deg = (p.hdg != u16::MAX).then(|| p.hdg as f32 / 100.0);
                at.0 = Some(now);
            }
            MavMessage::SYS_STATUS(s) => {
                e.battery_pct = (s.battery_remaining >= 0).then_some(s.battery_remaining);
                e.voltage_v = (s.voltage_battery != u16::MAX).then(|| s.voltage_battery as f32 / 1000.0);
                at.1 = Some(now);
            }
            _ => {}
        }
    }

    /// Which messages another vehicle should be asked to stream (at 1 Hz): only those it is not already
    /// sending, so a vehicle someone else is flying at a faster rate is never slowed down, and only after
    /// it has had a moment to start on its own. Asked again every 20 s while still missing (a rebooted
    /// vehicle forgets). Never the controlled vehicle, never system id 0 (that would reach everyone).
    pub fn rates_wanted(&mut self, sys: u8, now: Instant) -> Vec<u32> {
        if sys == 0 || self.locked == Some(sys) {
            return Vec::new();
        }
        let Some(first) = self.first_seen.get(&sys) else { return Vec::new() };
        if now.duration_since(*first) < RATE_GRACE || self.rate_asked.get(&sys).is_some_and(|t| now.duration_since(*t) < RATE_REQUEST_EVERY) {
            return Vec::new();
        }
        let (pos, batt) = self.live_at.get(&sys).copied().unwrap_or_default();
        let fresh = |t: Option<Instant>| t.is_some_and(|t| now.duration_since(t) < STREAM_FRESH);
        let mut want = Vec::new();
        if !fresh(batt) {
            want.push(MSG_SYS_STATUS);
        }
        if !fresh(pos) {
            want.push(MSG_GLOBAL_POSITION_INT);
        }
        if !want.is_empty() {
            self.rate_asked.insert(sys, now);
        }
        want
    }

    /// The other vehicles with what they last reported, lowest system id first. Position and battery
    /// that have not been refreshed for a while are left out rather than shown as current.
    pub fn others_live(&self, now: Instant) -> Vec<OtherLive> {
        self.others(now)
            .into_iter()
            .map(|info| {
                let mut l = self.live.get(&info.system_id).cloned().unwrap_or_default();
                let (pos, batt) = self.live_at.get(&info.system_id).copied().unwrap_or_default();
                if !pos.is_some_and(|t| now.duration_since(t) < LIVE_STALE) {
                    (l.lat_deg, l.lon_deg, l.alt_rel_m, l.heading_deg) = (None, None, None, None);
                }
                if !batt.is_some_and(|t| now.duration_since(t) < LIVE_STALE) {
                    (l.battery_pct, l.voltage_v) = (None, None);
                }
                l.info = Some(info);
                l
            })
            .collect()
    }

    /// A flight-controller heartbeat arrived. Returns true when it is from the vehicle we control.
    pub fn on_heartbeat(&mut self, info: &VehicleInfo, now: Instant) -> bool {
        let sys = info.system_id;
        self.seen.insert(sys, (info.clone(), now));
        let first = *self.first_seen.entry(sys).or_insert(now);
        match self.locked {
            Some(l) if l == sys => {
                self.locked_at = now;
                true
            }
            // Only a vehicle that showed up AFTER the locked one went quiet counts as "the drone was swapped".
            // One that was already on the link beside it (a shared radio network) is never adopted behind
            // the operator's back: after a radio dropout that would silently send RTL / disarm / parameter
            // writes to the wrong aircraft. Switching to it is an explicit choice (the Fleet page).
            Some(_) if self.preferred.is_none() && now.duration_since(self.locked_at) > RELOCK_AFTER && first > self.locked_at => {
                self.locked = Some(sys);
                self.locked_at = now;
                true
            }
            Some(_) => false,
            None if self.preferred.map_or(true, |p| p == sys) => {
                self.locked = Some(sys);
                self.locked_at = now;
                true
            }
            None => false,
        }
    }

    /// A heartbeat from a system that is not a flight controller (and not a GCS).
    pub fn on_helper_heartbeat(&mut self, sys: u8) {
        self.helpers.insert(sys);
    }

    /// Whether a message from `sys` may be used: the controlled vehicle and its declared helpers.
    /// Everything else is dropped, including a vehicle's first packets before its heartbeat has
    /// identified it, because nothing says it is not another vehicle.
    pub fn allows(&self, sys: u8) -> bool {
        self.locked == Some(sys) || self.helpers.contains(&sys)
    }

    /// Other vehicles heard recently, lowest system id first.
    pub fn others(&self, now: Instant) -> Vec<VehicleInfo> {
        let mut v: Vec<VehicleInfo> = self
            .seen
            .iter()
            .filter(|(sys, (_, at))| Some(**sys) != self.locked && now.duration_since(*at) < OTHER_ALIVE)
            .map(|(_, (i, _))| i.clone())
            .collect();
        v.sort_by_key(|i| i.system_id);
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, VehicleClass};

    fn veh(sys: u8) -> VehicleInfo {
        VehicleInfo { system_id: sys, component_id: 1, autopilot: Autopilot::ArduPilot, vehicle_type: "QUADROTOR".into(), class: VehicleClass::Copter, armed: false, custom_mode: 0 }
    }

    #[test]
    fn first_vehicle_wins_and_the_other_is_listed_not_used() {
        let t0 = Instant::now();
        let mut l = VehicleLock::new(None);
        assert!(l.on_heartbeat(&veh(1), t0));
        assert!(!l.on_heartbeat(&veh(2), t0));
        assert!(l.on_heartbeat(&veh(1), t0));
        assert!(l.allows(1) && !l.allows(2));
        assert!(!l.allows(77), "an unidentified system could be another vehicle");
        l.on_helper_heartbeat(77);
        assert!(l.allows(77), "a declared gimbal / companion computer is fine");
        assert_eq!(l.others(t0).iter().map(|i| i.system_id).collect::<Vec<_>>(), vec![2]);
    }

    #[test]
    fn preferred_vehicle_is_chosen_even_if_heard_second() {
        let t0 = Instant::now();
        let mut l = VehicleLock::new(Some(2));
        assert!(!l.on_heartbeat(&veh(1), t0));
        assert!(!l.allows(1) && !l.allows(2), "nothing passes before the chosen vehicle has identified itself");
        assert!(l.on_heartbeat(&veh(2), t0));
        assert!(l.allows(2) && !l.allows(1));
        assert_eq!(l.others(t0).len(), 1);
    }

    #[test]
    fn silent_vehicle_is_replaced_only_without_a_preference() {
        let t0 = Instant::now();
        let later = t0 + Duration::from_secs(11);
        let mut auto = VehicleLock::new(None);
        auto.on_heartbeat(&veh(1), t0);
        assert!(auto.on_heartbeat(&veh(2), later), "swapped drone is adopted");
        assert!(auto.allows(2) && !auto.allows(1));
        let mut chosen = VehicleLock::new(Some(1));
        chosen.on_heartbeat(&veh(1), t0);
        assert!(!chosen.on_heartbeat(&veh(2), later), "a chosen vehicle is never dropped silently");
    }

    #[test]
    fn stale_others_disappear_from_the_list() {
        let t0 = Instant::now();
        let mut l = VehicleLock::new(None);
        l.on_heartbeat(&veh(1), t0);
        l.on_heartbeat(&veh(2), t0);
        assert!(l.others(t0 + Duration::from_secs(6)).is_empty());
    }

    #[test]
    fn other_vehicles_report_position_and_battery_but_the_locked_one_does_not_pollute_the_list() {
        use mavlink::ardupilotmega::{GLOBAL_POSITION_INT_DATA, SYS_STATUS_DATA};
        let t0 = Instant::now();
        let mut l = VehicleLock::new(None);
        l.on_heartbeat(&veh(1), t0);
        l.on_heartbeat(&veh(2), t0);
        let pos = |lat: i32| MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { lat, lon: 904_125_000, relative_alt: 12_500, hdg: 9_000, ..Default::default() });
        l.note_other(2, &pos(238_103_000), t0);
        l.note_other(1, &pos(111_000_000), t0); // the controlled vehicle is not tracked here
        l.note_other(9, &pos(1), t0); // never heard a heartbeat from it
        l.note_other(2, &MavMessage::SYS_STATUS(SYS_STATUS_DATA { voltage_battery: 15_800, battery_remaining: 76, ..Default::default() }), t0);
        let live = l.others_live(t0);
        assert_eq!(live.len(), 1);
        let o = &live[0];
        assert_eq!(o.info.as_ref().map(|i| i.system_id), Some(2));
        assert!((o.lat_deg.unwrap() - 23.8103).abs() < 1e-6 && (o.lon_deg.unwrap() - 90.4125).abs() < 1e-6);
        assert_eq!((o.alt_rel_m, o.heading_deg, o.battery_pct, o.voltage_v), (Some(12.5), Some(90.0), Some(76), Some(15.8)));
        // unknown battery stays unknown
        l.note_other(2, &MavMessage::SYS_STATUS(SYS_STATUS_DATA { voltage_battery: u16::MAX, battery_remaining: -1, ..Default::default() }), t0);
        let o = &l.others_live(t0)[0];
        assert_eq!((o.battery_pct, o.voltage_v), (None, None));
    }

    #[test]
    fn rates_are_only_asked_for_what_a_vehicle_is_not_already_streaming() {
        use mavlink::ardupilotmega::{GLOBAL_POSITION_INT_DATA, SYS_STATUS_DATA};
        let t0 = Instant::now();
        let mut l = VehicleLock::new(None);
        l.on_heartbeat(&veh(1), t0);
        l.on_heartbeat(&veh(2), t0);
        let s = |n: u64| t0 + Duration::from_secs(n);
        assert!(l.rates_wanted(1, s(10)).is_empty(), "never the controlled vehicle");
        assert!(l.rates_wanted(0, s(10)).is_empty(), "system id 0 would reach every vehicle");
        assert!(l.rates_wanted(2, s(1)).is_empty(), "give it a moment to start streaming on its own");
        assert_eq!(l.rates_wanted(2, s(4)), vec![1, 33]);
        assert!(l.rates_wanted(2, s(10)).is_empty(), "not again within 20 s");
        assert_eq!(l.rates_wanted(2, s(25)), vec![1, 33], "asked again when it is still silent");
        // Streaming by itself (someone else's GCS set a faster rate): left completely alone.
        l.note_other(2, &MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { lat: 1, lon: 1, ..Default::default() }), s(48));
        l.note_other(2, &MavMessage::SYS_STATUS(SYS_STATUS_DATA { battery_remaining: 50, ..Default::default() }), s(48));
        assert!(l.rates_wanted(2, s(50)).is_empty());
        // Only the missing stream is requested, so the other one's rate is never overridden.
        l.note_other(2, &MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { lat: 1, lon: 1, ..Default::default() }), s(70));
        assert_eq!(l.rates_wanted(2, s(72)), vec![1]);
    }

    #[test]
    fn stale_position_and_battery_are_not_shown_as_current() {
        use mavlink::ardupilotmega::{GLOBAL_POSITION_INT_DATA, SYS_STATUS_DATA};
        let t0 = Instant::now();
        let mut l = VehicleLock::new(None);
        l.on_heartbeat(&veh(1), t0);
        l.on_heartbeat(&veh(2), t0);
        l.note_other(2, &MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA { lat: 238_103_000, lon: 904_125_000, ..Default::default() }), t0);
        l.note_other(2, &MavMessage::SYS_STATUS(SYS_STATUS_DATA { battery_remaining: 76, voltage_battery: 15_000, ..Default::default() }), t0);
        let at = |n: u64| t0 + Duration::from_secs(n);
        l.on_heartbeat(&veh(2), at(4)); // heartbeats continue, the other messages stop (reboot, GPS loss)
        let o = &l.others_live(at(5))[0];
        assert!(o.lat_deg.is_some() && o.battery_pct == Some(76));
        l.on_heartbeat(&veh(2), at(11));
        let o = &l.others_live(at(11))[0];
        assert_eq!((o.lat_deg, o.lon_deg, o.alt_rel_m, o.heading_deg, o.battery_pct, o.voltage_v), (None, None, None, None, None, None));
    }

    #[test]
    fn a_vehicle_already_on_the_link_is_never_adopted_when_the_locked_one_goes_quiet() {
        let t0 = Instant::now();
        let at = |n: u64| t0 + Duration::from_secs(n);
        // Shared radio network: both heard from the start. Vehicle 1 drops out for 11 s and 2 is still talking.
        let mut shared = VehicleLock::new(None);
        shared.on_heartbeat(&veh(1), t0);
        shared.on_heartbeat(&veh(2), t0);
        assert!(!shared.on_heartbeat(&veh(2), at(12)), "RTL / disarm / writes must not silently go to vehicle 2");
        assert!(shared.allows(1) && !shared.allows(2));
        // A drone that only appears after the locked one went quiet is the swapped drone.
        let mut swapped = VehicleLock::new(None);
        swapped.on_heartbeat(&veh(1), t0);
        assert!(swapped.on_heartbeat(&veh(2), at(12)));
        assert!(swapped.allows(2) && !swapped.allows(1));
    }
}
