//! "Is this vehicle calibrated?" from its parameters alone (no motion needed): accelerometer,
//! compass(es), radio and a few setup items that stop a vehicle from arming. Each result
//! says what is wrong in plain words and which calibration wizard fixes it.
//!
//! ArduPilot stores calibrations as offsets/scales that stay at their defaults until a
//! calibration runs. PX4 stores a device id (`CAL_*_ID`) that is 0 while uncalibrated.
use crate::core::mavlink::{Autopilot, VehicleClass};
use crate::core::telemetry::readiness::{CheckState, Fix};
use serde::Serialize;

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CalCheck {
    pub id: &'static str,
    pub state: CheckState,
    pub label: String,
    pub detail: String,
    pub fix: Option<Fix>,
}

fn c(id: &'static str, state: CheckState, label: &str, detail: impl Into<String>, fix: Option<Fix>) -> CalCheck {
    CalCheck { id, state, label: label.into(), detail: detail.into(), fix }
}

/// Offsets this large make the autopilot refuse to arm (COMPASS_OFFS_MAX is 850 by default);
/// above ~600 they usually mean metal or a current-carrying wire next to the compass.
const COMPASS_OFFSET_WARN: f64 = 600.0;
const COMPASS_OFFSET_FAIL: f64 = 850.0;

pub fn check(autopilot: Autopilot, class: VehicleClass, get: &dyn Fn(&str) -> Option<f64>) -> Vec<CalCheck> {
    let mut out = match autopilot {
        Autopilot::ArduPilot => ardupilot(class, get),
        Autopilot::Px4 => px4(get),
        Autopilot::Other => vec![c("unsupported", CheckState::Unknown, "Calibration check", "Not available for this autopilot.", None)],
    };
    // Failures first, then warnings.
    out.sort_by_key(|x| match x.state {
        CheckState::Fail => 0,
        CheckState::Warn => 1,
        CheckState::Unknown => 2,
        CheckState::Ok => 3,
    });
    out
}

fn ardupilot(class: VehicleClass, get: &dyn Fn(&str) -> Option<f64>) -> Vec<CalCheck> {
    use CheckState::*;
    let mut v = Vec::new();

    // ---- accelerometers: offsets and scale factors both sit at 0 / 1 until calibrated
    let axes = ["X", "Y", "Z"];
    let offs: Vec<Option<f64>> = axes.iter().map(|a| get(&format!("INS_ACCOFFS_{a}"))).collect();
    let scales: Vec<Option<f64>> = axes.iter().map(|a| get(&format!("INS_ACCSCAL_{a}"))).collect();
    if offs.iter().all(|x| x.is_none()) {
        v.push(c("accel", Unknown, "Accelerometer", "The vehicle doesn't report accelerometer calibration values.", None));
    } else {
        let any_off = offs.iter().flatten().any(|x| x.abs() > 1e-6);
        let any_scale = scales.iter().flatten().any(|x| (x - 1.0).abs() > 1e-4);
        if any_off || any_scale {
            v.push(c("accel", Ok, "Accelerometer", "Calibrated.", None));
        } else {
            v.push(c("accel", Fail, "Accelerometer", "Not calibrated. Without it the drone can't tell what is level and may drift or refuse to arm.", Some(Fix::Accel)));
        }
    }
    // Level trim: how far "level" was moved by the level-horizon step.
    if let (Some(x), Some(y)) = (get("AHRS_TRIM_X"), get("AHRS_TRIM_Y")) {
        let deg = x.hypot(y).to_degrees();
        if deg > 5.0 {
            v.push(c("trim", Warn, "Level trim", format!("The level offset is {deg:.1}°. That is large: re-level the drone and repeat the accelerometer step."), Some(Fix::Accel)));
        }
    }

    // ---- compasses (up to three)
    let mut compasses = 0;
    for (n, sfx) in ["", "2", "3"].iter().enumerate() {
        let Some(dev) = get(&format!("COMPASS_DEV_ID{sfx}")) else { continue };
        if dev == 0.0 {
            continue; // no such compass
        }
        compasses += 1;
        let name = if n == 0 { "Compass".to_string() } else { format!("Compass {}", n + 1) };
        if get(&format!("COMPASS_USE{sfx}")) == Some(0.0) {
            v.push(c("compass", Ok, &name, "Present but switched off (COMPASS_USE = 0).", None));
            continue;
        }
        let o: Vec<f64> = axes.iter().filter_map(|a| get(&format!("COMPASS_OFS{sfx}_{a}"))).collect();
        let mag = o.iter().map(|x| x * x).sum::<f64>().sqrt();
        if o.is_empty() || o.iter().all(|x| x.abs() < 1e-6) {
            v.push(c("compass", Fail, &name, "Not calibrated. A bad compass makes the drone circle or fly away (“toilet bowl”).", Some(Fix::Compass)));
        } else if mag > COMPASS_OFFSET_FAIL {
            v.push(c("compass", Fail, &name, format!("Offsets are very large ({mag:.0}). Metal or a power wire is too close to the compass: move it, then recalibrate."), Some(Fix::Compass)));
        } else if mag > COMPASS_OFFSET_WARN {
            v.push(c("compass", Warn, &name, format!("Offsets are large ({mag:.0}). Check for metal or wires near the compass, then recalibrate."), Some(Fix::Compass)));
        } else {
            v.push(c("compass", Ok, &name, format!("Calibrated (offsets {mag:.0})."), None));
        }
    }
    if compasses == 0 && get("COMPASS_DEV_ID").is_some() {
        v.push(c("compass", Warn, "Compass", "No compass was detected. Fine if you fly on GPS heading only; otherwise check the wiring.", None));
    }

    // ---- radio
    radio(&mut v, get, (1100.0, 1900.0, 1500.0));

    // ---- things that block arming but aren't calibrations
    if get("BATT_MONITOR") == Some(0.0) {
        v.push(c("battery", Warn, "Battery monitor", "Off: no voltage or percentage warnings, and the return-home estimate can't work. Set it in Config → Battery.", None));
    }
    if class == VehicleClass::Copter && get("FRAME_CLASS") == Some(0.0) {
        v.push(c("frame", Fail, "Frame type", "Not set. The drone won't arm until FRAME_CLASS matches your airframe (Config → Frame / motors).", None));
    }
    v
}

/// Checks RC1–RC4 against the firmware defaults `(min, max, trim)`.
fn radio(v: &mut Vec<CalCheck>, get: &dyn Fn(&str) -> Option<f64>, def: (f64, f64, f64)) {
    use CheckState::*;
    let mut seen = 0;
    let mut all_default = true;
    let mut problems: Vec<String> = Vec::new();
    for ch in 1..=4 {
        let (Some(min), Some(max), Some(trim)) = (get(&format!("RC{ch}_MIN")), get(&format!("RC{ch}_MAX")), get(&format!("RC{ch}_TRIM"))) else { continue };
        seen += 1;
        if (min, max, trim) != def {
            all_default = false;
        }
        if trim < min || trim > max {
            problems.push(format!("channel {ch}: centre {trim:.0} is outside {min:.0}–{max:.0}"));
        } else if max - min < 600.0 {
            problems.push(format!("channel {ch}: only {:.0} µs of travel", max - min));
        }
    }
    if seen == 0 {
        return;
    }
    if all_default {
        v.push(c("radio", Fail, "Remote controller", "Not calibrated: the drone doesn't know your stick range.", Some(Fix::Radio)));
    } else if !problems.is_empty() {
        v.push(c("radio", Warn, "Remote controller", format!("Calibration looks wrong ({}). Redo it, moving each stick to every corner.", problems.join("; ")), Some(Fix::Radio)));
    } else {
        v.push(c("radio", Ok, "Remote controller", "Calibrated.", None));
    }
}

fn px4(get: &dyn Fn(&str) -> Option<f64>) -> Vec<CalCheck> {
    use CheckState::*;
    let mut v = Vec::new();
    // device id 0 = never calibrated
    for (id, name, key, fix) in [
        ("accel", "Accelerometer", "CAL_ACC0_ID", Some(Fix::Accel)),
        ("gyro", "Gyroscope", "CAL_GYRO0_ID", Some(Fix::Accel)),
        ("compass", "Compass", "CAL_MAG0_ID", Some(Fix::Compass)),
    ] {
        match get(key) {
            None => v.push(c(id, Unknown, name, "The vehicle doesn't report this calibration.", None)),
            Some(x) if x == 0.0 => v.push(c(id, Fail, name, "Not calibrated.", fix)),
            Some(_) => v.push(c(id, Ok, name, "Calibrated.", None)),
        }
    }
    radio(&mut v, get, (1000.0, 2000.0, 1500.0));
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    fn run(ap: Autopilot, class: VehicleClass, p: &[(&str, f64)]) -> Vec<CalCheck> {
        let m: HashMap<String, f64> = p.iter().map(|(k, v)| (k.to_string(), *v)).collect();
        check(ap, class, &|n| m.get(n).copied())
    }
    fn find<'a>(v: &'a [CalCheck], id: &str) -> Vec<&'a CalCheck> {
        v.iter().filter(|x| x.id == id).collect()
    }

    const FRESH: &[(&str, f64)] = &[
        ("INS_ACCOFFS_X", 0.0), ("INS_ACCOFFS_Y", 0.0), ("INS_ACCOFFS_Z", 0.0),
        ("INS_ACCSCAL_X", 1.0), ("INS_ACCSCAL_Y", 1.0), ("INS_ACCSCAL_Z", 1.0),
        ("COMPASS_DEV_ID", 97539.0), ("COMPASS_OFS_X", 0.0), ("COMPASS_OFS_Y", 0.0), ("COMPASS_OFS_Z", 0.0),
        ("RC1_MIN", 1100.0), ("RC1_MAX", 1900.0), ("RC1_TRIM", 1500.0),
        ("RC2_MIN", 1100.0), ("RC2_MAX", 1900.0), ("RC2_TRIM", 1500.0),
        ("RC3_MIN", 1100.0), ("RC3_MAX", 1900.0), ("RC3_TRIM", 1500.0),
        ("RC4_MIN", 1100.0), ("RC4_MAX", 1900.0), ("RC4_TRIM", 1500.0),
        ("BATT_MONITOR", 0.0), ("FRAME_CLASS", 0.0),
    ];

    #[test]
    fn fresh_ardupilot_board_fails_everything_it_can() {
        let v = run(Autopilot::ArduPilot, VehicleClass::Copter, FRESH);
        assert_eq!(find(&v, "accel")[0].state, CheckState::Fail);
        assert_eq!(find(&v, "accel")[0].fix, Some(Fix::Accel));
        assert_eq!(find(&v, "compass")[0].state, CheckState::Fail);
        assert_eq!(find(&v, "radio")[0].state, CheckState::Fail);
        assert_eq!(find(&v, "radio")[0].fix, Some(Fix::Radio));
        assert_eq!(find(&v, "frame")[0].state, CheckState::Fail);
        assert_eq!(find(&v, "battery")[0].state, CheckState::Warn);
        // failures are listed before warnings
        assert_eq!(v.last().unwrap().state, CheckState::Warn);
    }

    #[test]
    fn calibrated_board_is_ok() {
        let mut p: Vec<(&str, f64)> = FRESH.to_vec();
        let set = |p: &mut Vec<(&str, f64)>, k: &'static str, val: f64| {
            p.retain(|(n, _)| *n != k);
            p.push((k, val));
        };
        set(&mut p, "INS_ACCOFFS_X", 0.12);
        set(&mut p, "INS_ACCSCAL_Z", 1.003);
        set(&mut p, "COMPASS_OFS_X", 120.0);
        set(&mut p, "COMPASS_OFS_Y", -80.0);
        set(&mut p, "RC1_MIN", 1008.0);
        set(&mut p, "RC1_MAX", 1992.0);
        set(&mut p, "BATT_MONITOR", 4.0);
        set(&mut p, "FRAME_CLASS", 1.0);
        let v = run(Autopilot::ArduPilot, VehicleClass::Copter, &p);
        assert!(v.iter().all(|x| x.state == CheckState::Ok), "{v:#?}");
    }

    #[test]
    fn compass_offsets_and_radio_ranges_are_judged() {
        let mut p: Vec<(&str, f64)> = FRESH.iter().filter(|(k, _)| !k.starts_with("COMPASS_OFS") && !k.starts_with("RC2_")).cloned().collect();
        p.extend([("COMPASS_OFS_X", 700.0), ("COMPASS_OFS_Y", 100.0), ("COMPASS_OFS_Z", 0.0), ("RC1_MIN", 1000.0), ("RC2_MIN", 1400.0), ("RC2_MAX", 1600.0), ("RC2_TRIM", 1500.0)]);
        let v = run(Autopilot::ArduPilot, VehicleClass::Copter, &p);
        assert_eq!(find(&v, "compass")[0].state, CheckState::Warn);
        let r = find(&v, "radio")[0];
        assert_eq!(r.state, CheckState::Warn);
        assert!(r.detail.contains("channel 2"), "{}", r.detail);
        // beyond the arming limit it's a failure
        p.retain(|(k, _)| *k != "COMPASS_OFS_X");
        p.push(("COMPASS_OFS_X", 900.0));
        assert_eq!(find(&run(Autopilot::ArduPilot, VehicleClass::Copter, &p), "compass")[0].state, CheckState::Fail);
    }

    #[test]
    fn extra_compasses_and_disabled_ones() {
        let p = [("COMPASS_DEV_ID", 1.0), ("COMPASS_OFS_X", 50.0), ("COMPASS_DEV_ID2", 2.0), ("COMPASS_USE2", 0.0), ("COMPASS_DEV_ID3", 0.0)];
        let v = run(Autopilot::ArduPilot, VehicleClass::Copter, &p);
        let comps = find(&v, "compass");
        assert_eq!(comps.len(), 2); // third has DEV_ID 0 = absent
        assert!(comps.iter().any(|x| x.label == "Compass 2" && x.state == CheckState::Ok));
    }

    #[test]
    fn px4_uses_device_ids() {
        let v = run(Autopilot::Px4, VehicleClass::Copter, &[("CAL_ACC0_ID", 1.0), ("CAL_GYRO0_ID", 0.0), ("CAL_MAG0_ID", 5.0), ("RC1_MIN", 1000.0), ("RC1_MAX", 2000.0), ("RC1_TRIM", 1500.0)]);
        assert_eq!(find(&v, "accel")[0].state, CheckState::Ok);
        assert_eq!(find(&v, "gyro")[0].state, CheckState::Fail);
        assert_eq!(find(&v, "compass")[0].state, CheckState::Ok);
        assert_eq!(find(&v, "radio")[0].state, CheckState::Fail);
    }

    #[test]
    fn large_level_trim_is_flagged() {
        let v = run(Autopilot::ArduPilot, VehicleClass::Plane, &[("AHRS_TRIM_X", 0.15), ("AHRS_TRIM_Y", 0.0)]);
        assert_eq!(find(&v, "trim")[0].state, CheckState::Warn);
    }
}
