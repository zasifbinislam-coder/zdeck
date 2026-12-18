//! Flight mode tables. ArduPilot: `custom_mode` is the mode number, which differs per vehicle.
//! PX4: `custom_mode` packs main mode in bits 16..24 and sub mode in bits 24..32.
use super::autopilot::{Autopilot, VehicleClass};

pub const COPTER_MODES: &[(i64, &str)] = &[
    (0, "Stabilize"),
    (1, "Acro"),
    (2, "AltHold"),
    (3, "Auto"),
    (4, "Guided"),
    (5, "Loiter"),
    (6, "RTL"),
    (7, "Circle"),
    (9, "Land"),
    (11, "Drift"),
    (13, "Sport"),
    (14, "Flip"),
    (15, "AutoTune"),
    (16, "PosHold"),
    (17, "Brake"),
    (18, "Throw"),
    (19, "Avoid_ADSB"),
    (20, "Guided_NoGPS"),
    (21, "Smart_RTL"),
    (22, "FlowHold"),
    (23, "Follow"),
    (24, "ZigZag"),
    (25, "SystemID"),
    (26, "Heli_Autorotate"),
    (27, "Auto RTL"),
    (28, "Turtle"),
];

pub const PLANE_MODES: &[(i64, &str)] = &[
    (0, "Manual"),
    (1, "Circle"),
    (2, "Stabilize"),
    (3, "Training"),
    (4, "Acro"),
    (5, "FBWA"),
    (6, "FBWB"),
    (7, "Cruise"),
    (8, "Autotune"),
    (10, "Auto"),
    (11, "RTL"),
    (12, "Loiter"),
    (13, "Takeoff"),
    (14, "Avoid_ADSB"),
    (15, "Guided"),
    (17, "QStabilize"),
    (18, "QHover"),
    (19, "QLoiter"),
    (20, "QLand"),
    (21, "QRTL"),
    (22, "QAutotune"),
    (23, "QAcro"),
    (24, "Thermal"),
    (25, "Loiter to QLand"),
];

pub const ROVER_MODES: &[(i64, &str)] = &[
    (0, "Manual"),
    (1, "Acro"),
    (3, "Steering"),
    (4, "Hold"),
    (5, "Loiter"),
    (6, "Follow"),
    (7, "Simple"),
    (8, "Dock"),
    (9, "Circle"),
    (10, "Auto"),
    (11, "RTL"),
    (12, "SmartRTL"),
    (15, "Guided"),
];

pub const SUB_MODES: &[(i64, &str)] = &[
    (0, "Stabilize"),
    (1, "Acro"),
    (2, "Depth Hold"),
    (3, "Auto"),
    (4, "Guided"),
    (7, "Circle"),
    (9, "Surface"),
    (16, "Position Hold"),
    (19, "Manual"),
];

/// Values of PX4 `COM_FLTMODE1..6`.
pub const PX4_FLTMODE_OPTIONS: &[(i64, &str)] = &[
    (-1, "Unassigned"),
    (0, "Manual"),
    (8, "Stabilized"),
    (6, "Acro"),
    (1, "Altitude"),
    (2, "Position"),
    (3, "Mission"),
    (4, "Hold"),
    (5, "Return"),
    (10, "Takeoff"),
    (11, "Land"),
    (12, "Follow Me"),
    (13, "Precision Land"),
    (7, "Offboard"),
];

pub fn ardupilot_modes(class: VehicleClass) -> &'static [(i64, &'static str)] {
    match class {
        VehicleClass::Plane => PLANE_MODES,
        VehicleClass::Rover => ROVER_MODES,
        VehicleClass::Sub => SUB_MODES,
        VehicleClass::Copter | VehicleClass::Other => COPTER_MODES,
    }
}

/// PX4 modes a pilot can select: (custom_mode as in HEARTBEAT, name).
pub const PX4_MODES: &[(u32, &str)] = &[
    (1 << 16, "Manual"),
    (7 << 16, "Stabilized"),
    (5 << 16, "Acro"),
    (2 << 16, "Altitude"),
    (3 << 16, "Position"),
    (6 << 16, "Offboard"),
    ((4 << 16) | (2 << 24), "Takeoff"),
    ((4 << 16) | (3 << 24), "Hold"),
    ((4 << 16) | (4 << 24), "Mission"),
    ((4 << 16) | (5 << 24), "Return"),
    ((4 << 16) | (6 << 24), "Land"),
    ((4 << 16) | (8 << 24), "Follow Me"),
    ((4 << 16) | (9 << 24), "Precision Land"),
];

/// Modes for the flight-mode switcher: (custom_mode, name).
pub fn mode_options(autopilot: Autopilot, class: VehicleClass) -> Vec<(u32, String)> {
    match autopilot {
        Autopilot::Px4 => PX4_MODES.iter().map(|(m, n)| (*m, n.to_string())).collect(),
        _ => ardupilot_modes(class).iter().map(|(m, n)| (*m as u32, n.to_string())).collect(),
    }
}

pub fn px4_mode_name(custom_mode: u32) -> String {
    let main = (custom_mode >> 16) & 0xff;
    let sub = (custom_mode >> 24) & 0xff;
    let s = match (main, sub) {
        (1, _) => "Manual",
        (2, _) => "Altitude",
        (3, _) => "Position",
        (4, 1) => "Ready",
        (4, 2) => "Takeoff",
        (4, 3) => "Hold",
        (4, 4) => "Mission",
        (4, 5) => "Return",
        (4, 6) => "Land",
        (4, 8) => "Follow Me",
        (4, 9) => "Precision Land",
        (4, 10) => "VTOL Takeoff",
        (4, _) => "Auto",
        (5, _) => "Acro",
        (6, _) => "Offboard",
        (7, _) => "Stabilized",
        (8, _) => "Rattitude",
        _ => return format!("Unknown ({main}/{sub})"),
    };
    s.to_string()
}

pub fn mode_name(autopilot: Autopilot, class: VehicleClass, custom_mode: u32) -> String {
    match autopilot {
        Autopilot::Px4 => px4_mode_name(custom_mode),
        _ => ardupilot_modes(class)
            .iter()
            .find(|(n, _)| *n == custom_mode as i64)
            .map(|(_, s)| s.to_string())
            .unwrap_or_else(|| format!("Mode {custom_mode}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn names() {
        assert_eq!(mode_name(Autopilot::ArduPilot, VehicleClass::Copter, 5), "Loiter");
        assert_eq!(mode_name(Autopilot::ArduPilot, VehicleClass::Plane, 5), "FBWA");
        assert_eq!(mode_name(Autopilot::Px4, VehicleClass::Copter, (4 << 16) | (4 << 24)), "Mission");
        assert_eq!(mode_name(Autopilot::Px4, VehicleClass::Copter, 3 << 16), "Position");
    }
}
