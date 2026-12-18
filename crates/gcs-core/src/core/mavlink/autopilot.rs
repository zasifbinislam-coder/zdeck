use serde::{Deserialize, Serialize};
use mavlink::ardupilotmega::{MavAutopilot, MavModeFlag, MavType, HEARTBEAT_DATA};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Autopilot {
    ArduPilot,
    Px4,
    Other,
}

impl Autopilot {
    pub fn from_heartbeat(hb: &HEARTBEAT_DATA) -> Self {
        match hb.autopilot {
            MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA => Self::ArduPilot,
            MavAutopilot::MAV_AUTOPILOT_PX4 => Self::Px4,
            _ => Self::Other,
        }
    }
}

/// Airframe family; selects the ArduPilot mode table and setup defaults.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleClass {
    Copter,
    Plane,
    Rover,
    Sub,
    Other,
}

impl VehicleClass {
    /// Classifies by MAV_TYPE name rather than enum variants, because the VTOL variants differ
    /// between mavlink crate versions.
    pub fn from_mav_type_name(name: &str) -> Self {
        let n = name.trim_start_matches("MAV_TYPE_");
        if n.contains("VTOL") || n == "FIXED_WING" {
            Self::Plane
        } else if n.ends_with("ROTOR") || matches!(n, "TRICOPTER" | "COAXIAL" | "HELICOPTER") {
            Self::Copter
        } else if matches!(n, "GROUND_ROVER" | "SURFACE_BOAT") {
            Self::Rover
        } else if n == "SUBMARINE" {
            Self::Sub
        } else {
            Self::Other
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct VehicleInfo {
    pub system_id: u8,
    pub component_id: u8,
    pub autopilot: Autopilot,
    pub vehicle_type: String,
    pub class: VehicleClass,
    pub armed: bool,
    /// Raw custom_mode. Decode via ArduPilot (per-vehicle table) or PX4 (main<<16 | sub<<24) — Phase 2.
    pub custom_mode: u32,
}

/// Heartbeats from GCS, gimbals, companion computers, ADS-B etc. must not be mistaken for the vehicle.
pub fn is_flight_controller(hb: &HEARTBEAT_DATA, system_id: u8) -> bool {
    if system_id == 255 || hb.autopilot == MavAutopilot::MAV_AUTOPILOT_INVALID {
        return false;
    }
    !matches!(
        hb.mavtype,
        MavType::MAV_TYPE_GCS
            | MavType::MAV_TYPE_GIMBAL
            | MavType::MAV_TYPE_ONBOARD_CONTROLLER
            | MavType::MAV_TYPE_ADSB
            | MavType::MAV_TYPE_CAMERA
    )
}

pub fn vehicle_info(hb: &HEARTBEAT_DATA, system_id: u8, component_id: u8) -> VehicleInfo {
    VehicleInfo {
        system_id,
        component_id,
        autopilot: Autopilot::from_heartbeat(hb),
        vehicle_type: format!("{:?}", hb.mavtype).trim_start_matches("MAV_TYPE_").to_string(),
        class: VehicleClass::from_mav_type_name(&format!("{:?}", hb.mavtype)),
        armed: hb.base_mode.contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED),
        custom_mode: hb.custom_mode,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn classes() {
        assert_eq!(VehicleClass::from_mav_type_name("MAV_TYPE_QUADROTOR"), VehicleClass::Copter);
        assert_eq!(VehicleClass::from_mav_type_name("MAV_TYPE_VTOL_TAILSITTER_QUADROTOR"), VehicleClass::Plane);
        assert_eq!(VehicleClass::from_mav_type_name("MAV_TYPE_FIXED_WING"), VehicleClass::Plane);
        assert_eq!(VehicleClass::from_mav_type_name("MAV_TYPE_GROUND_ROVER"), VehicleClass::Rover);
    }
}
