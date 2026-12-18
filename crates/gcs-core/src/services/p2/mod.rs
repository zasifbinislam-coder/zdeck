//! JIYI P2 support.
//!
//! The P2 is ArduCopter 3.x (MAVLink 1) with a different start byte (handled by the transport,
//! see `core/transport/stream.rs`), a few custom parameters, and an older, simpler calibration
//! protocol. Everything P2-specific lives here; other autopilots never reach this code: the
//! transport only flags a link as P2 after a valid 0xEB frame, and the setup screens appear only
//! when the vehicle owns the `JIYIVERSION` parameter.
pub mod model;
pub mod service;
pub mod setup;

pub use model::*;
pub use service::{Check, FcTest, P2Command, P2Service, P2Snapshot, TestPhase};
pub use setup::{
    calibrate_battery, firmware_label, refresh, settings, write_battery, write_fly_feeling, write_frame, write_gains, write_rc_type,
    write_return_height, P2Settings,
};
