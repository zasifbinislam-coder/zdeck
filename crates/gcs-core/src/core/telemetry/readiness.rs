//! "Ready to fly" evaluation for Easy mode: one verdict plus plain-language checks, each with
//! an optional one-tap fix (open the matching calibration wizard).
//!
//! Inputs are what the vehicle already tells us: GPS_RAW_INT, SYS_STATUS (sensor present/
//! enabled/health bits, battery), and recent pre-arm STATUSTEXTs. The autopilot remains the
//! authority: we never claim "ready" while it reports a failing pre-arm check.
use super::flight::{Battery, Gps};
use crate::core::mavlink::VehicleClass;
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Level {
    NoVehicle,
    NotReady,
    Caution,
    Ready,
    /// Armed: readiness no longer applies.
    Flying,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum CheckState {
    Ok,
    Warn,
    Fail,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Fix {
    Accel,
    Compass,
    Radio,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Check {
    pub id: &'static str,
    pub state: CheckState,
    pub label: String,
    pub fix: Option<Fix>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Readiness {
    pub level: Level,
    pub headline: String,
    pub checks: Vec<Check>,
}

impl Default for Readiness {
    fn default() -> Self {
        Self { level: Level::NoVehicle, headline: "No vehicle connected".into(), checks: Vec::new() }
    }
}

/// SYS_STATUS onboard_control_sensors_* bitmasks.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct SensorHealth {
    pub present: u32,
    pub enabled: u32,
    pub health: u32,
}

impl SensorHealth {
    /// Some(true) healthy, Some(false) unhealthy, None not present/enabled.
    fn bit(&self, b: u32) -> Option<bool> {
        (self.present & b != 0 && self.enabled & b != 0).then_some(self.health & b != 0)
    }
}

// MAV_SYS_STATUS_SENSOR bits
const GYRO: u32 = 1;
const ACCEL: u32 = 2;
const MAG: u32 = 4;
const BARO: u32 = 8;
const RC: u32 = 0x1_0000;
const AHRS: u32 = 0x20_0000;
const PREARM: u32 = 0x1000_0000;

pub struct Input<'a> {
    pub alive: bool,
    pub armed: bool,
    pub class: VehicleClass,
    pub gps: &'a Gps,
    pub battery: &'a Battery,
    pub sensors: Option<SensorHealth>,
    /// Recent pre-arm failure texts (already de-duplicated, newest last).
    pub prearm: &'a [String],
    /// EKF_STATUS_REPORT / ESTIMATOR_STATUS flags, when the vehicle sends them.
    pub estimator_flags: Option<u16>,
    /// The autopilot has reported a home position.
    pub home_set: bool,
}

/// ESTIMATOR_ATTITUDE | VELOCITY_HORIZ | POS_HORIZ_ABS: what Guided/Auto/RTL need to arm.
pub const POSITION_FLAGS: u16 = 1 | 2 | 16;

/// Turns an autopilot pre-arm message into plain language + a fix, where we know one.
pub fn explain_prearm(text: &str) -> (String, Option<Fix>) {
    let raw = text
        .trim()
        .trim_start_matches("PreArm:")
        .trim_start_matches("Arm:")
        .trim_start_matches("Preflight Fail:")
        .trim();
    let l = raw.to_ascii_lowercase();
    let has = |k: &str| l.contains(k);
    if (has("compass") || has("mag")) && (has("calibrat") || has("inconsistent") || has("offsets")) {
        return ("Compass needs calibration".into(), Some(Fix::Compass));
    }
    if has("accel") && (has("calibrat") || has("inconsistent")) {
        return ("Accelerometer needs calibration".into(), Some(Fix::Accel));
    }
    if has("rc not calibrated") || has("radio not calibrated") || has("rc calibration") {
        return ("Remote controller needs calibration".into(), Some(Fix::Radio));
    }
    if has("rc not found") || has("no rc") || has("radio failsafe") || has("manual control lost") || has("throttle below failsafe") {
        return ("No signal from your remote — turn it on and check it's bound".into(), None);
    }
    if has("battery") || has("voltage") {
        return (format!("Battery: {raw}"), None);
    }
    if has("gps") || has("3d fix") || has("hdop") || has("position estimate") {
        return ("Waiting for a good GPS position — stay outdoors with a clear sky view".into(), None);
    }
    if has("safety switch") || has("hardware safety") {
        return ("Press and hold the safety switch until it stops blinking".into(), None);
    }
    if has("ekf") || has("ahrs") || has("gyros") || has("attitude") {
        return ("Sensors still settling — keep the drone still for a moment".into(), None);
    }
    if has("throttle") && has("high") {
        return ("Lower the throttle stick fully".into(), None);
    }
    (raw.to_string(), None)
}

pub fn evaluate(i: &Input) -> Readiness {
    if !i.alive {
        return Readiness::default();
    }
    let mut checks: Vec<Check> = Vec::new();
    fn push(v: &mut Vec<Check>, id: &'static str, state: CheckState, label: String, fix: Option<Fix>) {
        v.push(Check { id, state, label, fix });
    }

    // GPS (subs fly without it)
    if i.class != VehicleClass::Sub {
        let sats = i.gps.sats.unwrap_or(0);
        let hdop = i.gps.hdop.unwrap_or(99.0);
        if i.gps.fix >= 3 && sats >= 8 && hdop <= 1.5 {
            push(&mut checks, "gps", CheckState::Ok, format!("GPS good ({sats} satellites)"), None);
        } else if i.gps.fix >= 3 && sats >= 6 && hdop <= 2.5 {
            push(&mut checks, "gps", CheckState::Warn, format!("GPS weak ({sats} satellites) — position hold may drift"), None);
        } else if i.gps.fix == 0 && i.gps.sats.is_none() {
            push(&mut checks, "gps", CheckState::Unknown, "Waiting for GPS data".into(), None);
        } else if i.gps.fix == 0 {
            push(&mut checks, "gps", CheckState::Fail, "No GPS detected — check the GPS cable".into(), None);
        } else {
            push(&mut checks, "gps", CheckState::Fail, format!("Searching for GPS ({sats} satellites) — wait outdoors with a clear sky view"), None);
        }
    }

    // Position estimate + home (found in SITL: GPS can look fine while the EKF hasn't converged;
    // arming in Guided/Auto is then refused with "Need Position Estimate").
    if i.class != VehicleClass::Sub {
        if let Some(f) = i.estimator_flags {
            if f & POSITION_FLAGS != POSITION_FLAGS {
                push(&mut checks, "position", CheckState::Fail, "Waiting for the position estimate — keep the drone still".into(), None);
            } else if !i.home_set {
                push(&mut checks, "position", CheckState::Fail, "Waiting for the home position to be set".into(), None);
            } else {
                push(&mut checks, "position", CheckState::Ok, "Position locked, home set".into(), None);
            }
        }
    }

    // Battery
    match (i.battery.remaining, i.battery.voltage) {
        (Some(p), _) if p < 25 => push(&mut checks, "battery", CheckState::Fail, format!("Battery {p}% — too low, charge or swap it"), None),
        (Some(p), _) if p < 50 => push(&mut checks, "battery", CheckState::Warn, format!("Battery {p}% — expect a short flight"), None),
        (Some(p), _) => push(&mut checks, "battery", CheckState::Ok, format!("Battery {p}%"), None),
        (None, Some(v)) if v > 0.5 => push(&mut checks, "battery", CheckState::Unknown, format!("Battery {v:.1} V (level unknown)"), None),
        _ => push(&mut checks, "battery", CheckState::Unknown, "Battery level unknown".into(), None),
    }

    // Sensors
    if let Some(s) = i.sensors {
        for (bit, id, name, fix) in [
            (GYRO, "gyro", "Gyroscope", Some(Fix::Accel)),
            (ACCEL, "accel", "Accelerometer", Some(Fix::Accel)),
            (MAG, "compass", "Compass", Some(Fix::Compass)),
            (BARO, "baro", "Barometer", None),
            (AHRS, "ahrs", "Attitude estimate", None),
        ] {
            if s.bit(bit) == Some(false) {
                push(&mut checks, id, CheckState::Fail, format!("{name} not healthy"), fix);
            }
        }
        match s.bit(RC) {
            Some(false) => push(&mut checks, "rc", CheckState::Fail, "No signal from your remote — turn it on".into(), None),
            Some(true) => push(&mut checks, "rc", CheckState::Ok, "Remote connected".into(), None),
            None => {}
        }
    }

    // Pre-arm messages (most specific), de-duplicated by meaning.
    let mut seen: Vec<String> = Vec::new();
    for t in i.prearm.iter().rev() {
        let (label, fix) = explain_prearm(t);
        if seen.contains(&label) {
            continue;
        }
        // Already covered by the GPS / RC checks.
        let failing = |id: &str| checks.iter().any(|c: &Check| c.id == id && c.state != CheckState::Ok);
        if (label.starts_with("Waiting for a good GPS") && failing("gps")) || (label.starts_with("No signal from your remote") && failing("rc")) {
            continue;
        }
        seen.push(label.clone());
        push(&mut checks, "prearm", CheckState::Fail, label, fix);
    }
    // ArduPilot reports the overall pre-arm result as a sensor bit.
    if let Some(false) = i.sensors.and_then(|s| s.bit(PREARM)) {
        if !checks.iter().any(|c| c.id == "prearm") {
            push(&mut checks, "prearm", CheckState::Fail, "Pre-flight checks not passed yet".into(), None);
        }
    }

    checks.sort_by_key(|c| match c.state {
        CheckState::Fail => 0,
        CheckState::Warn => 1,
        CheckState::Unknown => 2,
        CheckState::Ok => 3,
    });
    if i.armed {
        return Readiness { level: Level::Flying, headline: "Motors armed".into(), checks };
    }
    let first = |st| checks.iter().find(|c| c.state == st).map(|c| c.label.clone());
    // "Ready" needs positive evidence, not just the absence of complaints: GPS data (except
    // subs) and the sensor report. A vehicle that has just booted sends neither yet.
    let gps_unknown = i.class != VehicleClass::Sub && checks.iter().any(|c| c.id == "gps" && c.state == CheckState::Unknown);
    let (level, headline) = if let Some(l) = first(CheckState::Fail) {
        (Level::NotReady, l)
    } else if gps_unknown {
        (Level::NotReady, "Waiting for GPS data".to_string())
    } else if i.sensors.is_none() {
        (Level::NotReady, "Checking the drone's sensors…".to_string())
    } else if let Some(l) = first(CheckState::Warn) {
        (Level::Caution, l)
    } else if i.class == VehicleClass::Sub || i.gps.fix >= 3 {
        (Level::Ready, "Ready to fly (GPS)".into())
    } else {
        (Level::Ready, "Ready to fly".into())
    };
    Readiness { level, headline, checks }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gps(fix: u8, sats: u8, hdop: f32) -> Gps {
        Gps { fix, sats: Some(sats), hdop: Some(hdop) }
    }
    fn batt(p: u8) -> Battery {
        Battery { remaining: Some(p), voltage: Some(16.4), ..Default::default() }
    }
    fn input<'a>(g: &'a Gps, b: &'a Battery, prearm: &'a [String], sensors: Option<SensorHealth>) -> Input<'a> {
        Input { alive: true, armed: false, class: VehicleClass::Copter, gps: g, battery: b, sensors, prearm, estimator_flags: None, home_set: false }
    }
    const ALL: u32 = GYRO | ACCEL | MAG | BARO | RC | AHRS | PREARM;

    #[test]
    fn all_good_is_ready() {
        let (g, b) = (gps(3, 14, 0.8), batt(95));
        let s = SensorHealth { present: ALL, enabled: ALL, health: ALL };
        let r = evaluate(&input(&g, &b, &[], Some(s)));
        assert_eq!((r.level, r.headline.as_str()), (Level::Ready, "Ready to fly (GPS)"));
        assert!(r.checks.iter().all(|c| c.state == CheckState::Ok));
    }

    #[test]
    fn compass_prearm_offers_fix_and_blocks() {
        let (g, b) = (gps(3, 14, 0.8), batt(95));
        let pre = vec!["PreArm: Compass not calibrated".to_string()];
        let r = evaluate(&input(&g, &b, &pre, None));
        assert_eq!(r.level, Level::NotReady);
        assert_eq!(r.headline, "Compass needs calibration");
        assert_eq!(r.checks[0].fix, Some(Fix::Compass));
    }

    #[test]
    fn weak_gps_and_half_battery_is_caution() {
        let (g, b) = (gps(3, 7, 1.9), batt(45));
        let s = SensorHealth { present: ALL, enabled: ALL, health: ALL };
        let r = evaluate(&input(&g, &b, &[], Some(s)));
        assert_eq!(r.level, Level::Caution);
        assert_eq!(r.checks.iter().filter(|c| c.state == CheckState::Warn).count(), 2);
    }

    #[test]
    fn prearm_bit_without_text_still_blocks() {
        let (g, b) = (gps(3, 14, 0.8), batt(95));
        let s = SensorHealth { present: ALL, enabled: ALL, health: ALL & !PREARM };
        assert_eq!(evaluate(&input(&g, &b, &[], Some(s))).level, Level::NotReady);
    }

    #[test]
    fn rc_missing_and_gps_prearm_deduplicated() {
        let (g, b) = (gps(1, 3, 9.0), batt(95));
        let s = SensorHealth { present: ALL, enabled: ALL, health: ALL & !RC };
        let pre = vec!["PreArm: Need 3D Fix".to_string(), "PreArm: RC not found".to_string(), "PreArm: RC not found".to_string()];
        let r = evaluate(&input(&g, &b, &pre, Some(s)));
        let fails: Vec<_> = r.checks.iter().filter(|c| c.state == CheckState::Fail).map(|c| c.id).collect();
        // each problem once, from the structured check rather than the text
        assert_eq!(fails, vec!["gps", "rc"]);
    }

    #[test]
    fn px4_messages_translate() {
        assert_eq!(explain_prearm("Preflight Fail: Accel Sensor 0 not calibrated").1, Some(Fix::Accel));
        assert_eq!(explain_prearm("Preflight Fail: Compass Sensor 0 not calibrated").1, Some(Fix::Compass));
        assert_eq!(explain_prearm("PreArm: Hardware safety switch").0, "Press and hold the safety switch until it stops blinking");
        assert_eq!(explain_prearm("PreArm: Fence requires position").0, "Fence requires position");
    }

    /// Found in SITL: right after boot there is no GPS data and no SYS_STATUS yet; that must
    /// not read as "ready".
    #[test]
    fn fresh_boot_is_not_ready() {
        let g = Gps::default();
        let b = Battery::default();
        let r = evaluate(&input(&g, &b, &[], None));
        assert_eq!((r.level, r.headline.as_str()), (Level::NotReady, "Waiting for GPS data"));
        let g = gps(3, 14, 0.8);
        let r = evaluate(&input(&g, &b, &[], None));
        assert_eq!((r.level, r.headline.as_str()), (Level::NotReady, "Checking the drone's sensors…"));
    }

    #[test]
    fn estimator_and_home_gate_readiness() {
        let (g, b) = (gps(3, 14, 0.8), batt(95));
        let s = SensorHealth { present: ALL, enabled: ALL, health: ALL };
        let mut i = input(&g, &b, &[], Some(s));
        i.estimator_flags = Some(1 | 2); // attitude + velocity, no absolute position yet
        assert_eq!(evaluate(&i).headline, "Waiting for the position estimate — keep the drone still");
        i.estimator_flags = Some(POSITION_FLAGS | 8);
        assert_eq!(evaluate(&i).headline, "Waiting for the home position to be set");
        i.home_set = true;
        assert_eq!(evaluate(&i).level, Level::Ready);
    }

    #[test]
    fn no_vehicle_and_armed() {
        let (g, b) = (gps(3, 14, 0.8), batt(95));
        let mut i = input(&g, &b, &[], None);
        i.alive = false;
        assert_eq!(evaluate(&i).level, Level::NoVehicle);
        i.alive = true;
        i.armed = true;
        assert_eq!(evaluate(&i).level, Level::Flying);
    }
}
