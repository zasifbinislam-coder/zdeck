//! Mandatory setup: sensor calibration and radio/flight-mode configuration.
//!
//! * `accel`       — 6-point accelerometer state machine (ArduPilot confirm-per-pose, PX4 auto-detect)
//! * `mag`         — compass progress/report handling + live sample sphere fit & coverage
//! * `rc`          — RC_CHANNELS monitor and min/max/trim recorder → RCn_* params
//! * `flightmodes` — mode channel + 6 PWM slots → FLTMODEn / COM_FLTMODEn
//! * `statustext`  — ArduPilot prompt and PX4 `[cal]` protocol parsers
//! * `service`     — the `gcs-calib` worker thread tying it together
pub mod accel;
pub mod check;
pub mod flightmodes;
pub mod mag;
pub mod esc;
pub mod quick;
pub mod rc;
pub mod service;
pub mod statustext;

pub use check::{check as calibration_check, CalCheck};
pub use accel::{AccelPose, AccelState, CalPhase};
pub use flightmodes::{flight_mode_config, FlightModeConfig};
pub use mag::{MagState, SphereFit};
pub use esc::EscState;
pub use quick::{QuickKind, QuickState};
pub use rc::{RcMap, RcState};
pub use service::{CalCommand, CalibSnapshot, CalibrationClient, CalibrationService, IsP2};
