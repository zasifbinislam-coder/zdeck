//! Flight mode switch setup: which RC channel selects the mode, the 6 PWM slots, and which mode
//! each slot maps to. Built from the current parameter values; edits are plain param writes.
//!
//! * ArduPilot Copter/Plane: `FLTMODE_CH` + `FLTMODE1..6`; Rover: `MODE_CH` + `MODE1..6`.
//!   Fixed PWM bands, matching the firmware's mode-switch thresholds.
//! * PX4: `RC_MAP_FLTMODE` (0 = unassigned) + `COM_FLTMODE1..6`; the channel's calibrated
//!   range is split into 6 equal bands.
use crate::core::mavlink::modes::{ardupilot_modes, PX4_FLTMODE_OPTIONS};
use crate::core::mavlink::{Autopilot, VehicleClass};
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct FlightModeSlot {
    pub slot: u8,
    pub pwm_min: u16,
    pub pwm_max: u16,
    pub param: String,
    pub mode: Option<i64>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FlightModeConfig {
    /// 1-based, None if unassigned.
    pub channel: Option<u8>,
    pub channel_param: String,
    /// Valid choices for the channel param (PX4 allows 0 = unassigned).
    pub channel_choices: Vec<u8>,
    pub slots: Vec<FlightModeSlot>,
    pub options: Vec<(i64, String)>,
    /// Shown to the user, e.g. "parameters not loaded".
    pub note: Option<String>,
}

/// ArduPilot mode switch PWM thresholds.
const AP_BANDS: [(u16, u16); 6] = [(800, 1230), (1231, 1360), (1361, 1490), (1491, 1620), (1621, 1749), (1750, 2200)];

pub fn flight_mode_config(ap: Autopilot, class: VehicleClass, get: &dyn Fn(&str) -> Option<f64>) -> FlightModeConfig {
    match ap {
        Autopilot::Px4 => px4(get),
        _ => ardupilot(class, get),
    }
}

fn ardupilot(class: VehicleClass, get: &dyn Fn(&str) -> Option<f64>) -> FlightModeConfig {
    let (ch_param, prefix) = match class {
        VehicleClass::Rover => ("MODE_CH", "MODE"),
        _ => ("FLTMODE_CH", "FLTMODE"),
    };
    let channel = get(ch_param).map(|v| v as u8).filter(|c| (1..=16).contains(c));
    let slots = AP_BANDS
        .iter()
        .enumerate()
        .map(|(i, &(lo, hi))| {
            let param = format!("{prefix}{}", i + 1);
            FlightModeSlot { slot: i as u8 + 1, pwm_min: lo, pwm_max: hi, mode: get(&param).map(|v| v as i64), param }
        })
        .collect();
    let note = get(ch_param).is_none().then(|| "Parameters not loaded yet.".to_string());
    FlightModeConfig {
        channel,
        channel_param: ch_param.into(),
        channel_choices: (5..=16).collect(),
        slots,
        options: ardupilot_modes(class).iter().map(|(n, s)| (*n, s.to_string())).collect(),
        note,
    }
}

fn px4(get: &dyn Fn(&str) -> Option<f64>) -> FlightModeConfig {
    let channel = get("RC_MAP_FLTMODE").map(|v| v as u8).filter(|c| (1..=18).contains(c));
    let (lo, hi) = channel
        .and_then(|c| Some((get(&format!("RC{c}_MIN"))?, get(&format!("RC{c}_MAX"))?)))
        .filter(|(lo, hi)| hi > lo)
        .unwrap_or((1000.0, 2000.0));
    let step = (hi - lo) / 6.0;
    let slots = (0..6)
        .map(|i| {
            let param = format!("COM_FLTMODE{}", i + 1);
            FlightModeSlot {
                slot: i as u8 + 1,
                pwm_min: (lo + step * i as f64).round() as u16,
                pwm_max: (lo + step * (i + 1) as f64).round() as u16 - if i < 5 { 1 } else { 0 },
                mode: get(&param).map(|v| v as i64),
                param,
            }
        })
        .collect();
    let note = if get("RC_MAP_FLTMODE").is_none() {
        Some("Parameters not loaded yet.".into())
    } else if channel.is_none() {
        Some("No mode channel assigned. Pick one to enable the flight mode switch.".into())
    } else {
        None
    };
    FlightModeConfig {
        channel,
        channel_param: "RC_MAP_FLTMODE".into(),
        channel_choices: (0..=18).collect(),
        slots,
        options: PX4_FLTMODE_OPTIONS.iter().map(|(n, s)| (*n, s.to_string())).collect(),
        note,
    }
}

/// Which slot (1..6) a PWM value selects.
pub fn active_slot(cfg: &FlightModeConfig, pwm: u16) -> Option<u8> {
    if pwm == 0 {
        return None;
    }
    let first = cfg.slots.first()?;
    let last = cfg.slots.last()?;
    if pwm < first.pwm_min {
        return Some(first.slot);
    }
    if pwm > last.pwm_max {
        return Some(last.slot);
    }
    cfg.slots.iter().find(|s| pwm >= s.pwm_min && pwm <= s.pwm_max).map(|s| s.slot)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    #[test]
    fn copter() {
        let p: HashMap<&str, f64> = [("FLTMODE_CH", 5.0), ("FLTMODE1", 0.0), ("FLTMODE6", 6.0)].into();
        let c = flight_mode_config(Autopilot::ArduPilot, VehicleClass::Copter, &|n| p.get(n).copied());
        assert_eq!(c.channel, Some(5));
        assert_eq!(c.slots[5].mode, Some(6));
        assert_eq!(active_slot(&c, 1100), Some(1));
        assert_eq!(active_slot(&c, 1500), Some(4));
        assert_eq!(active_slot(&c, 1900), Some(6));
        assert!(c.options.iter().any(|(_, n)| n == "Loiter"));
    }

    #[test]
    fn rover_uses_mode_params() {
        let c = flight_mode_config(Autopilot::ArduPilot, VehicleClass::Rover, &|_| Some(8.0));
        assert_eq!(c.channel_param, "MODE_CH");
        assert_eq!(c.slots[0].param, "MODE1");
    }

    #[test]
    fn px4_splits_channel_range() {
        let p: HashMap<&str, f64> = [("RC_MAP_FLTMODE", 6.0), ("RC6_MIN", 1000.0), ("RC6_MAX", 2000.0), ("COM_FLTMODE1", 2.0)].into();
        let c = flight_mode_config(Autopilot::Px4, VehicleClass::Copter, &|n| p.get(n).copied());
        assert_eq!(c.channel, Some(6));
        assert_eq!((c.slots[0].pwm_min, c.slots[0].pwm_max), (1000, 1166));
        assert_eq!(c.slots[5].pwm_max, 2000);
        assert_eq!(active_slot(&c, 1950), Some(6));
        let unassigned = flight_mode_config(Autopilot::Px4, VehicleClass::Copter, &|n| (n == "RC_MAP_FLTMODE").then_some(0.0));
        assert!(unassigned.channel.is_none() && unassigned.note.is_some());
    }
}
