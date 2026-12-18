//! One-off vehicle operations the Flight Data "Actions" page offers (set home, relays, reboot...).
//!
//! The enum is protocol-neutral so the UI never sees a MAVLink command number; each backend
//! maps an operation onto its own protocol and answers with a sentence for the operator.
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum VehicleOp {
    /// Barometer (and airspeed sensor) zero. Keep the vehicle still and out of wind.
    CalibrateBaro,
    /// Start the uploaded mission (on a vehicle that is already flying in a suitable mode).
    MissionStart,
    RebootAutopilot,
    /// Reboot so the SD card shows up as a USB drive.
    RebootMassStorage,
    /// Tell the vehicle its battery is full again.
    BatteryReset,
    /// Kill the motors in flight. The vehicle will fall.
    TerminateFlight,
    ParachuteRelease,
    FormatSd,
    ScriptStop,
    ScriptRestart,
    /// Home = where the vehicle is now.
    SetHomeHere,
    SetHome { lat: f64, lon: f64, alt: f32 },
    /// EKF origin: only accepted before the filter has one (no GPS lock yet).
    SetEkfOrigin { lat: f64, lon: f64, alt: f32 },
    SetServo { channel: u8, pwm: u16 },
    SetRelay { index: u8, on: bool },
    RepeatServo { channel: u8, pwm: u16, count: u16, cycle_s: f32 },
    RepeatRelay { index: u8, count: u16, cycle_s: f32 },
    /// An RC aux-function switch as if the pilot flipped it: `position` 0 low, 1 middle, 2 high.
    AuxFunction { function: u16, position: u8 },
    /// Sets the vehicle's clock from this computer.
    SystemTime,
    /// Any protocol command by number (experts).
    Custom { command: u16, params: [f32; 7] },
}

impl VehicleOp {
    /// Operations that must not run on a flying vehicle.
    pub fn ground_only(&self) -> bool {
        matches!(self, Self::RebootAutopilot | Self::RebootMassStorage | Self::FormatSd | Self::CalibrateBaro | Self::ScriptStop | Self::ScriptRestart)
    }
    /// Checked input: the first thing wrong with the numbers, if any.
    pub fn validate(&self) -> Result<(), String> {
        let pos = |lat: f64, lon: f64| {
            if lat.is_finite() && lon.is_finite() && (-90.0..=90.0).contains(&lat) && (-180.0..=180.0).contains(&lon) && !(lat == 0.0 && lon == 0.0) {
                Ok(())
            } else {
                Err("latitude must be -90..90 and longitude -180..180 (0,0 is not a real position)".to_string())
            }
        };
        match self {
            Self::SetHome { lat, lon, .. } | Self::SetEkfOrigin { lat, lon, .. } => pos(*lat, *lon),
            Self::SetServo { channel, pwm } | Self::RepeatServo { channel, pwm, .. } => {
                if !(1..=16).contains(channel) {
                    Err("servo channel must be 1-16".into())
                } else if !(500..=2500).contains(pwm) {
                    Err("servo pulse must be 500-2500 µs".into())
                } else {
                    Ok(())
                }
            }
            Self::SetRelay { index, .. } | Self::RepeatRelay { index, .. } => {
                if *index > 15 { Err("relay number must be 0-15".into()) } else { Ok(()) }
            }
            Self::AuxFunction { position, .. } if *position > 2 => Err("switch position must be 0, 1 or 2".into()),
            Self::Custom { command, .. } if *command == 0 => Err("command number must not be 0".into()),
            _ => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_from_the_ui_json() {
        let op: VehicleOp = serde_json::from_str(r#"{"op":"set_home","lat":23.8,"lon":90.4,"alt":10}"#).unwrap();
        assert_eq!(op, VehicleOp::SetHome { lat: 23.8, lon: 90.4, alt: 10.0 });
        let op: VehicleOp = serde_json::from_str(r#"{"op":"set_relay","index":2,"on":true}"#).unwrap();
        assert_eq!(op, VehicleOp::SetRelay { index: 2, on: true });
        assert!(serde_json::from_str::<VehicleOp>(r#"{"op":"nope"}"#).is_err());
    }

    #[test]
    fn rejects_nonsense_numbers() {
        assert!(VehicleOp::SetHome { lat: 0.0, lon: 0.0, alt: 0.0 }.validate().is_err());
        assert!(VehicleOp::SetHome { lat: 91.0, lon: 10.0, alt: 0.0 }.validate().is_err());
        assert!(VehicleOp::SetHome { lat: 23.8, lon: 90.4, alt: 0.0 }.validate().is_ok());
        assert!(VehicleOp::SetServo { channel: 0, pwm: 1500 }.validate().is_err());
        assert!(VehicleOp::SetServo { channel: 9, pwm: 3000 }.validate().is_err());
        assert!(VehicleOp::SetRelay { index: 16, on: true }.validate().is_err());
        assert!(VehicleOp::AuxFunction { function: 7, position: 3 }.validate().is_err());
        assert!(VehicleOp::TerminateFlight.ground_only() == false && VehicleOp::FormatSd.ground_only());
    }
}
