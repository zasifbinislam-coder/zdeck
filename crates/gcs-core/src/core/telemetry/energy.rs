//! Battery energy model: live "can I still get home?" and pre-flight mission estimates.
//!
//! Live (`EnergyMonitor`, fed by the telemetry worker):
//! * burn rate in %/s — from current draw when the pack capacity is known (BATT_CAPACITY /
//!   BAT1_CAPACITY, or learned in flight from consumed mAh vs. % drop), otherwise from the
//!   slope of the reported percentage;
//! * return time = distance home ÷ (cruise speed − headwind on the way back) + descent time;
//! * margin = remaining − reserve − what the return costs. Below 10 % → "return soon",
//!   at 0 → "return now";
//! * return range: how far from home the vehicle may be and still make it back with the
//!   reserve, with the full wind speed as headwind (conservative), drawn as a ring on the map.
//!
//! The model is deliberately simple and conservative. It assumes the multirotor burns about
//! the same power cruising home as it does now; the autopilot's own battery failsafe stays
//! the last line of defence.
use super::alerts::{Alert, AlertKind, Severity};
use crate::services::mission::{GeoPoint, MissionItem};
use serde::{Deserialize, Serialize};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EnergyConfig {
    /// Ground speed used for the return leg (ArduPilot RTL_SPEED / WPNAV_SPEED, PX4 MPC_XY_CRUISE).
    pub cruise_mps: f32,
    /// Average descent speed for the final landing.
    pub descent_mps: f32,
    /// Battery % to still have on landing.
    pub reserve_pct: f32,
    /// Used before any in-flight measurement (pre-flight estimates): full-pack hover time.
    pub typical_flight_min: f32,
}

impl Default for EnergyConfig {
    fn default() -> Self {
        Self { cruise_mps: 8.0, descent_mps: 1.0, reserve_pct: 20.0, typical_flight_min: 15.0 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum EnergyState {
    /// Not flying, or not enough data yet.
    #[default]
    Unknown,
    Ok,
    ReturnSoon,
    ReturnNow,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Energy {
    pub state: EnergyState,
    /// %/min, smoothed.
    pub burn_pct_min: Option<f32>,
    /// Flight time until the reserve is reached (s).
    pub time_left_s: Option<f32>,
    pub dist_home_m: Option<f32>,
    pub return_time_s: Option<f32>,
    /// Battery % the trip home costs.
    pub return_cost_pct: Option<f32>,
    /// remaining − reserve − return cost.
    pub margin_pct: Option<f32>,
    /// Radius around home that is still safely returnable (m).
    pub return_range_m: Option<f32>,
    pub home: Option<(f64, f64)>,
    /// Wind (from-direction deg, m/s) when the autopilot estimates it.
    pub wind: Option<(f32, f32)>,
    pub capacity_mah: Option<f32>,
    /// Average burn of the last flight this session (%/min), kept after landing for estimates.
    pub last_flight_burn_pct_min: Option<f32>,
}

/// ArduCopter-style landing: down to 10 m at `descent_mps`, the last 10 m at 0.5 m/s
/// (LAND_SPEED). Calibrated against SITL, where a flat 1 m/s model undercounted.
pub fn landing_time_s(alt: f32, cfg: &EnergyConfig) -> f32 {
    let alt = alt.max(0.0);
    let low = alt.min(10.0);
    (alt - low) / cfg.descent_mps.max(0.2) + low / 0.5
}

/// Slowing down and turning at each waypoint (s).
const WAYPOINT_PENALTY_S: f32 = 3.0;
/// RTL hovers over home before landing (RTL_LOIT_TIME default 5 s).
const RTL_LOITER_S: f32 = 5.0;
/// Estimates err on the safe side.
const ESTIMATE_MARGIN: f32 = 1.10;

pub fn haversine_m(a: (f64, f64), b: (f64, f64)) -> f64 {
    let r = 6_371_000.0;
    let (la1, la2) = (a.0.to_radians(), b.0.to_radians());
    let dla = la2 - la1;
    let dlo = (b.1 - a.1).to_radians();
    let h = (dla / 2.0).sin().powi(2) + la1.cos() * la2.cos() * (dlo / 2.0).sin().powi(2);
    2.0 * r * h.sqrt().asin()
}

/// Initial bearing from a to b, degrees 0–360.
pub fn bearing_deg(a: (f64, f64), b: (f64, f64)) -> f64 {
    let (la1, la2) = (a.0.to_radians(), b.0.to_radians());
    let dlo = (b.1 - a.1).to_radians();
    let y = dlo.sin() * la2.cos();
    let x = la1.cos() * la2.sin() - la1.sin() * la2.cos() * dlo.cos();
    y.atan2(x).to_degrees().rem_euclid(360.0)
}

/// Headwind (m/s, negative = tailwind) when flying `course` with wind coming *from* `wind_from`.
pub fn headwind(course: f32, wind_from: f32, speed: f32) -> f32 {
    speed * (wind_from - course).to_radians().cos()
}

#[derive(Default)]
pub struct EnergyMonitor {
    pub cfg: EnergyConfig,
    capacity_param: Option<f32>,
    capacity_learned: Option<f32>,
    home: Option<(f64, f64)>,
    pos: Option<(f64, f64)>,
    alt_rel: f32,
    wind: Option<(f32, f32)>,
    remaining: Option<f32>,
    current_a: Option<f32>,
    consumed_mah: Option<f32>,
    /// (time, %, mAh) when this flight started — for learning capacity and the %-slope fallback.
    start: Option<(Instant, f32, Option<f32>)>,
    burn_ema: Option<f32>,
    last_burn_t: Option<Instant>,
    armed: bool,
    last_flight_burn: Option<f32>,
    alerted: EnergyState,
    last_alert: Option<Instant>,
}

impl EnergyMonitor {
    pub fn set_capacity(&mut self, mah: Option<f32>) {
        self.capacity_param = mah.filter(|m| *m > 50.0);
    }
    pub fn capacity(&self) -> Option<f32> {
        self.capacity_param.or(self.capacity_learned)
    }
    pub fn on_home(&mut self, lat: f64, lon: f64) {
        if lat != 0.0 || lon != 0.0 {
            self.home = Some((lat, lon));
        }
    }
    pub fn on_position(&mut self, lat: f64, lon: f64, alt_rel: f32) {
        if lat != 0.0 || lon != 0.0 {
            self.pos = Some((lat, lon));
        }
        self.alt_rel = alt_rel;
    }
    pub fn on_wind(&mut self, from_deg: f32, speed: f32) {
        if speed.is_finite() && from_deg.is_finite() {
            self.wind = Some((from_deg.rem_euclid(360.0), speed.max(0.0)));
        }
    }
    pub fn on_battery(&mut self, remaining: Option<u8>, current_a: Option<f32>, consumed_mah: Option<f32>) {
        self.remaining = remaining.map(f32::from);
        self.current_a = current_a.filter(|c| *c >= 0.0);
        if consumed_mah.is_some() {
            self.consumed_mah = consumed_mah;
        }
    }

    pub fn on_armed(&mut self, now: Instant, armed: bool) {
        if !armed && self.armed {
            // Landed: remember what this flight burned (overall average, not the last EMA value).
            if let (Some((t0, p0, _)), Some(p)) = (self.start, self.remaining) {
                let dt = now.duration_since(t0).as_secs_f32();
                if dt > 30.0 && p0 > p {
                    self.last_flight_burn = Some((p0 - p) / dt * 60.0);
                }
            }
        }
        if armed && !self.armed {
            if let Some(p) = self.remaining {
                self.start = Some((now, p, self.consumed_mah));
            }
            if self.home.is_none() {
                self.home = self.pos; // HOME_POSITION not received: arming spot is home
            }
            self.burn_ema = None;
            self.alerted = EnergyState::Unknown;
        }
        self.armed = armed;
    }

    /// Instantaneous burn (%/s) from current, or the average slope of the percentage.
    fn raw_burn(&mut self, now: Instant) -> Option<f32> {
        let (t0, p0, mah0) = self.start?;
        let remaining = self.remaining?;
        let dropped = p0 - remaining;
        // Learn capacity once the pack has dropped enough for the ratio to be meaningful.
        if self.capacity_param.is_none() && dropped >= 5.0 {
            if let (Some(m0), Some(m)) = (mah0, self.consumed_mah) {
                let cap = (m - m0) / (dropped / 100.0);
                if (300.0..100_000.0).contains(&cap) {
                    self.capacity_learned = Some(cap);
                }
            }
        }
        if let (Some(cap), Some(a)) = (self.capacity(), self.current_a) {
            return Some(a * 1000.0 / 3600.0 / cap * 100.0);
        }
        let dt = now.duration_since(t0).as_secs_f32();
        (dt > 60.0 && dropped > 0.0).then(|| dropped / dt)
    }

    pub fn tick(&mut self, now: Instant) -> (Energy, Vec<Alert>) {
        let cfg = self.cfg;
        let mut e = Energy { home: self.home, wind: self.wind, capacity_mah: self.capacity(), last_flight_burn_pct_min: self.last_flight_burn, ..Default::default() };
        let dist = match (self.pos, self.home) {
            (Some(p), Some(h)) => Some(haversine_m(p, h) as f32),
            _ => None,
        };
        e.dist_home_m = dist;
        if !self.armed {
            return (e, Vec::new());
        }
        if let Some(raw) = self.raw_burn(now) {
            // EMA, τ = 20 s, so a gust or a climb doesn't swing the estimate.
            let dt = self.last_burn_t.map_or(1.0, |t| now.duration_since(t).as_secs_f32()).clamp(0.0, 5.0);
            let k = 1.0 - (-dt / 20.0).exp();
            self.burn_ema = Some(self.burn_ema.map_or(raw, |b| b + k * (raw - b)));
            self.last_burn_t = Some(now);
        }
        e.capacity_mah = self.capacity(); // may have been learned just now
        let (Some(burn), Some(remaining)) = (self.burn_ema.filter(|b| *b > 1e-4), self.remaining) else {
            return (e, Vec::new());
        };
        e.burn_pct_min = Some(burn * 60.0);
        let usable = remaining - cfg.reserve_pct;
        e.time_left_s = Some((usable / burn).max(0.0));
        let t_land = landing_time_s(self.alt_rel, &cfg) + 5.0;
        let wind_speed = self.wind.map_or(0.0, |w| w.1);
        let ring_gs = (cfg.cruise_mps - wind_speed).max(2.0);
        e.return_range_m = Some(((usable / burn - t_land) * ring_gs).max(0.0));

        if let (Some(d), Some(p), Some(h)) = (dist, self.pos, self.home) {
            let course = bearing_deg(p, h) as f32;
            let hw = self.wind.map_or(0.0, |(from, s)| headwind(course, from, s));
            let gs = (cfg.cruise_mps - hw).max(2.0);
            let t = d / gs + t_land;
            let cost = burn * t;
            let margin = usable - cost;
            e.return_time_s = Some(t);
            e.return_cost_pct = Some(cost);
            e.margin_pct = Some(margin);
            e.state = if margin <= 0.0 {
                EnergyState::ReturnNow
            } else if margin < 10.0 {
                EnergyState::ReturnSoon
            } else {
                EnergyState::Ok
            };
        }
        let alerts = self.alerts(now, &e);
        (e, alerts)
    }

    /// Escalating alerts only (Ok → soon → now), repeated every 30 s while "now".
    fn alerts(&mut self, now: Instant, e: &Energy) -> Vec<Alert> {
        // Ignore the ground right after arming: no meaningful distance yet.
        if self.alt_rel < 2.0 && e.dist_home_m.unwrap_or(0.0) < 15.0 {
            return Vec::new();
        }
        let rank = |s: EnergyState| match s {
            EnergyState::ReturnNow => 2,
            EnergyState::ReturnSoon => 1,
            _ => 0,
        };
        let escalated = rank(e.state) > rank(self.alerted);
        let repeat = e.state == EnergyState::ReturnNow && self.last_alert.is_some_and(|t| now.duration_since(t) >= Duration::from_secs(30));
        if !(escalated || repeat) {
            if rank(e.state) < rank(self.alerted) && e.state == EnergyState::Ok {
                self.alerted = EnergyState::Ok; // recovered (e.g. flew closer): allow a new warning later
            }
            return Vec::new();
        }
        self.alerted = e.state;
        self.last_alert = Some(now);
        let secs = e.return_time_s.unwrap_or(0.0);
        match e.state {
            EnergyState::ReturnNow => vec![Alert {
                kind: AlertKind::Energy,
                severity: Severity::Critical,
                text: format!("Battery: return home now — the trip back takes about {:.0} s", secs),
                speech: "Return home now".into(),
            }],
            EnergyState::ReturnSoon => vec![Alert {
                kind: AlertKind::Energy,
                severity: Severity::Warning,
                text: format!("Battery: start heading home soon ({:.0}% margin left)", e.margin_pct.unwrap_or(0.0)),
                speech: "Battery, return home soon".into(),
            }],
            _ => Vec::new(),
        }
    }
}

// ---------- pre-flight mission estimate ----------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Verdict {
    Ok,
    Tight,
    TooLong,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MissionEstimate {
    pub distance_m: f32,
    pub time_s: f32,
    pub battery_use_pct: f32,
    /// Starting from `start_pct`.
    pub end_pct: f32,
    pub verdict: Verdict,
    /// Whether the burn rate came from this flight session (vs. the typical-flight-time setting).
    pub measured_burn: bool,
}

/// Estimates a mission: home → each positional item → home (unless it ends with LAND/RTL).
/// Speeds follow DO_CHANGE_SPEED; LOITER_TIME and waypoint hold times add time.
/// `burn_pct_s` is a measured burn rate when available.
pub fn estimate_mission(
    home: Option<GeoPoint>,
    items: &[MissionItem],
    cfg: &EnergyConfig,
    start_pct: f32,
    burn_pct_s: Option<f32>,
) -> Option<MissionEstimate> {
    use crate::services::mission::item::cmd;
    let positional = |i: &MissionItem| matches!(i.command, cmd::WAYPOINT | cmd::LOITER_TIME | cmd::LOITER_TURNS | cmd::TAKEOFF | cmd::LAND) && (i.lat != 0.0 || i.lon != 0.0);
    let first = items.iter().find(|i| positional(i))?;
    let home_ll = home.filter(|h| h.lat != 0.0 || h.lon != 0.0).map(|h| (h.lat, h.lon)).unwrap_or((first.lat, first.lon));
    let mut speed = cfg.cruise_mps.max(1.0);
    let (mut pos, mut alt) = (home_ll, 0.0f32);
    let (mut dist, mut time) = (0.0f32, 0.0f32);
    let mut ends_home = false;
    for it in items {
        match it.command {
            cmd::DO_CHANGE_SPEED if it.params[1] > 0.0 => speed = it.params[1],
            cmd::RTL => {
                let d = haversine_m(pos, home_ll) as f32;
                dist += d;
                time += d / speed + RTL_LOITER_S + landing_time_s(alt, cfg);
                ends_home = true;
                break;
            }
            _ if positional(it) => {
                let d = haversine_m(pos, (it.lat, it.lon)) as f32;
                let climb = (it.alt - alt).abs();
                dist += d;
                // Climbs and descents at ~2.5 m/s (WPNAV_SPEED_UP/DN defaults), overlapping horizontal travel.
                time += (d / speed).max(climb / 2.5);
                if it.command == cmd::LOITER_TIME {
                    time += it.params[0].max(0.0) + WAYPOINT_PENALTY_S;
                } else if it.command == cmd::WAYPOINT {
                    time += it.params[0].max(0.0) + WAYPOINT_PENALTY_S; // hold time + slow/turn
                }
                pos = (it.lat, it.lon);
                alt = if it.command == cmd::LAND { 0.0 } else { it.alt };
                if it.command == cmd::LAND {
                    ends_home = true; // lands at the item; its descent is part of the leg above
                    break;
                }
            }
            _ => {}
        }
    }
    if !ends_home {
        // Assume it returns home afterwards (RTL failsafe or the pilot).
        let d = haversine_m(pos, home_ll) as f32;
        dist += d;
        time += d / cfg.cruise_mps.max(1.0) + RTL_LOITER_S + landing_time_s(alt, cfg);
    }
    time += 10.0; // takeoff spool-up and landing touchdown
    let measured = burn_pct_s.filter(|b| *b > 1e-4);
    let burn = measured.unwrap_or(100.0 / (cfg.typical_flight_min.max(1.0) * 60.0));
    let use_pct = burn * time * ESTIMATE_MARGIN;
    let end = start_pct - use_pct;
    let verdict = if end < cfg.reserve_pct * 0.5 {
        Verdict::TooLong
    } else if end < cfg.reserve_pct {
        Verdict::Tight
    } else {
        Verdict::Ok
    };
    Some(MissionEstimate { distance_m: dist, time_s: time, battery_use_pct: use_pct, end_pct: end, verdict, measured_burn: measured.is_some() })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::services::mission::item::cmd;

    const HOME: (f64, f64) = (23.8103, 90.4125);
    /// A point `m` metres north of home.
    fn north(m: f64) -> (f64, f64) {
        (HOME.0 + m / 111_195.0, HOME.1)
    }

    fn flying(burn_amps: f32, cap: f32, remaining: u8) -> (EnergyMonitor, Instant) {
        let mut m = EnergyMonitor::default();
        m.set_capacity(Some(cap));
        m.on_home(HOME.0, HOME.1);
        m.on_position(HOME.0, HOME.1, 0.0);
        m.on_battery(Some(remaining), Some(burn_amps), Some(0.0));
        let t = Instant::now();
        m.on_armed(t, true);
        (m, t)
    }

    #[test]
    fn geometry() {
        assert!((haversine_m(HOME, north(1000.0)) - 1000.0).abs() < 1.0);
        assert!((bearing_deg(north(1000.0), HOME) - 180.0).abs() < 0.1);
        assert!((headwind(180.0, 180.0, 5.0) - 5.0).abs() < 1e-4); // flying south into a southerly
        assert!((headwind(180.0, 0.0, 5.0) + 5.0).abs() < 1e-4); // tailwind
    }

    #[test]
    fn burn_from_current_and_margin() {
        // 5000 mAh, 20 A → 0.111 %/s = 6.67 %/min
        let (mut m, t) = flying(20.0, 5000.0, 80);
        let n = north(800.0);
        m.on_position(n.0, n.1, 30.0);
        let (e, _) = m.tick(t + Duration::from_secs(1));
        assert!((e.burn_pct_min.unwrap() - 6.667).abs() < 0.01, "{e:?}");
        // return: 800 m / 8 m/s = 100 s + landing (20 m @ 1 + 10 m @ 0.5 = 40 s) + 5 s = 145 s → 16.1 %
        assert!((e.return_time_s.unwrap() - 145.0).abs() < 0.5);
        assert!((e.return_cost_pct.unwrap() - 16.11).abs() < 0.1);
        // 80 − 20 reserve − 16.1 = 43.9
        assert!((e.margin_pct.unwrap() - 43.89).abs() < 0.2);
        assert_eq!(e.state, EnergyState::Ok);
        // usable 60 % → 540 s; minus 45 s landing → 495 s × 8 m/s
        assert!((e.return_range_m.unwrap() - 3960.0).abs() < 5.0);
    }

    #[test]
    fn headwind_on_the_way_home_costs_more() {
        let (mut m, t) = flying(20.0, 5000.0, 80);
        let n = north(800.0);
        m.on_position(n.0, n.1, 30.0);
        let calm = m.tick(t + Duration::from_secs(1)).0.return_cost_pct.unwrap();
        m.on_wind(180.0, 4.0); // from the south = against us flying home (south)
        let windy = m.tick(t + Duration::from_secs(2)).0;
        assert!(windy.return_cost_pct.unwrap() > calm * 1.3, "{calm} vs {windy:?}");
        // ring uses full wind as headwind: (usable/burn − landing) × 4 m/s
        assert!((windy.return_range_m.unwrap() - 1980.0).abs() < 5.0);
    }

    #[test]
    fn escalating_alerts() {
        let (mut m, t) = flying(40.0, 2000.0, 45); // 0.555 %/s, burns fast
        let n = north(1500.0);
        m.on_position(n.0, n.1, 40.0);
        let (e, a) = m.tick(t + Duration::from_secs(1));
        assert_eq!(e.state, EnergyState::ReturnNow, "{e:?}");
        assert_eq!(a.len(), 1);
        assert_eq!(a[0].severity, Severity::Critical);
        // not repeated within 30 s
        assert!(m.tick(t + Duration::from_secs(5)).1.is_empty());
        assert_eq!(m.tick(t + Duration::from_secs(32)).1.len(), 1);
    }

    #[test]
    fn learns_capacity_and_falls_back_to_slope() {
        let mut m = EnergyMonitor::default();
        m.on_home(HOME.0, HOME.1);
        m.on_position(HOME.0, HOME.1, 10.0);
        m.on_battery(Some(100), Some(15.0), Some(0.0));
        let t = Instant::now();
        m.on_armed(t, true);
        assert_eq!(m.tick(t + Duration::from_secs(1)).0.burn_pct_min, None);
        // 300 mAh used for 6 % → 5000 mAh
        m.on_battery(Some(94), Some(15.0), Some(300.0));
        let (e, _) = m.tick(t + Duration::from_secs(70));
        assert!((e.capacity_mah.unwrap() - 5000.0).abs() < 1.0);
        assert!(e.burn_pct_min.is_some());
        // no current sensor at all: slope of % after 60 s
        let mut s = EnergyMonitor::default();
        s.on_battery(Some(100), None, None);
        s.on_armed(t, true);
        s.on_battery(Some(90), None, None);
        let e = s.tick(t + Duration::from_secs(120)).0;
        assert!((e.burn_pct_min.unwrap() - 5.0).abs() < 0.01);
    }

    /// Found in SITL: the measured burn vanished at disarm, so the next mission estimate fell
    /// back to the "typical flight time" guess (11 % predicted, 32 % used).
    #[test]
    fn burn_is_kept_after_landing() {
        let (mut m, t) = flying(20.0, 5000.0, 90);
        m.on_battery(Some(60), Some(0.0), Some(1500.0));
        m.on_armed(t + Duration::from_secs(300), false); // 30 % in 5 min
        let e = m.tick(t + Duration::from_secs(301)).0;
        assert_eq!(e.burn_pct_min, None);
        assert!((e.last_flight_burn_pct_min.unwrap() - 6.0).abs() < 1e-3);
    }

    #[test]
    fn landing_model() {
        let c = EnergyConfig::default();
        assert_eq!(landing_time_s(30.0, &c), 40.0);
        assert_eq!(landing_time_s(6.0, &c), 12.0);
        assert_eq!(landing_time_s(-1.0, &c), 0.0);
    }

    #[test]
    fn not_armed_is_unknown() {
        let mut m = EnergyMonitor::default();
        m.on_home(HOME.0, HOME.1);
        m.on_position(north(50.0).0, north(50.0).1, 0.0);
        let e = m.tick(Instant::now()).0;
        assert_eq!(e.state, EnergyState::Unknown);
        assert!((e.dist_home_m.unwrap() - 50.0).abs() < 0.5);
    }

    fn wp(c: u16, p: (f64, f64), alt: f32) -> MissionItem {
        MissionItem { command: c, frame: 3, params: [0.0; 4], lat: p.0, lon: p.1, alt, autocontinue: true }
    }

    #[test]
    fn mission_estimate() {
        let home = Some(GeoPoint { lat: HOME.0, lon: HOME.1, alt: 10.0 });
        let items = vec![wp(cmd::TAKEOFF, HOME, 20.0), wp(cmd::WAYPOINT, north(1600.0), 20.0), MissionItem::new(cmd::RTL)];
        let cfg = EnergyConfig::default(); // 8 m/s, 15 min pack
        let e = estimate_mission(home, &items, &cfg, 100.0, None).unwrap();
        assert!((e.distance_m - 3200.0).abs() < 2.0);
        // climb 8 + out 200 + waypoint 3 + back 200 + RTL loiter 5 + landing 30 (10 m @ 1, 10 m @ 0.5) + 10 = 456 s
        assert!((e.time_s - 456.0).abs() < 1.0, "{e:?}");
        assert!((e.battery_use_pct - 456.0 / 9.0 * 1.1).abs() < 0.1);
        assert_eq!(e.verdict, Verdict::Ok);
        let tight = estimate_mission(home, &items, &cfg, 70.0, None).unwrap();
        assert_eq!(tight.verdict, Verdict::Tight);
        let long = estimate_mission(home, &items, &cfg, 50.0, Some(0.2)).unwrap();
        assert_eq!((long.verdict, long.measured_burn), (Verdict::TooLong, true));
        assert!(estimate_mission(home, &[MissionItem::new(cmd::RTL)], &cfg, 100.0, None).is_none());
    }

    #[test]
    fn mission_speed_changes_and_implicit_return() {
        let home = Some(GeoPoint { lat: HOME.0, lon: HOME.1, alt: 0.0 });
        let mut speed = MissionItem::new(cmd::DO_CHANGE_SPEED);
        speed.params[1] = 4.0;
        let items = vec![speed, wp(cmd::WAYPOINT, north(400.0), 0.0)];
        let e = estimate_mission(home, &items, &EnergyConfig::default(), 100.0, None).unwrap();
        // out at 4 m/s (100 s) + waypoint 3, back at cruise 8 m/s (50 s) + loiter 5, + 10 s
        assert!((e.time_s - 168.0).abs() < 1.0, "{e:?}");
    }
}
