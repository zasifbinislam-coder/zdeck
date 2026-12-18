//! Protocol-neutral flight-service boundary.
//!
//! Everything the UI shell needs from a connected vehicle for flying — a telemetry snapshot,
//! alerts, arm/mode/one-tap actions and the few tuning inputs — behind one trait. The shell
//! depends on this trait, not on MAVLink, so another protocol (e.g. a proprietary FC) only has
//! to provide a `FlightService` next to `TelemetryService` (the MAVLink implementation).
//! Only the types used here (`FlightTelemetry`, `FlightAction`, ...) cross the boundary and
//! none of them carries MAVLink types.
use crate::core::telemetry::{Alert, AlertConfig, EnergyConfig, FlightAction, FlightTelemetry, MotorMap};

pub trait FlightService: Send + Sync {
    fn snapshot(&self) -> FlightTelemetry;
    /// Changes whenever `snapshot()` changes; lets the shell skip unchanged frames.
    fn version(&self) -> u64;
    fn drain_alerts(&self) -> Vec<Alert>;
    fn arm(&self, arm: bool);
    /// Protocol-specific mode id as reported in `FlightTelemetry::custom_mode`.
    fn set_mode(&self, custom_mode: u32);
    fn action(&self, a: FlightAction);
    fn set_energy_config(&self, cfg: EnergyConfig);
    fn set_motor_map(&self, map: Option<MotorMap>);
    fn set_battery_capacity(&self, mah: Option<f32>);
    fn set_alert_config(&self, cfg: AlertConfig);
}
