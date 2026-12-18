//! Mission planning: item model, MAVLink mission protocol, survey generator, plan files.
//!
//! * `item`      — editor/wire mission item model (lossless), ArduPilot home handling
//! * `protocol`  — upload / download / clear / set-current with timeout & retry (`gcs-mission` thread)
//! * `survey`    — polygon + camera → optimised serpentine grid
//! * `plan_file` — `.waypoints` (QGC WPL 110) read/write
pub mod client;
pub mod item;
pub mod plan_file;
pub mod protocol;
pub mod survey;

pub use client::MissionClient;
pub use item::{cmd, frame, GeoPoint, MissionItem, Plan};
pub use protocol::{MissionService, MissionSnapshot, TransferKind};
pub use survey::{generate as generate_survey, SurveyParams, SurveyResult};

#[derive(Debug, thiserror::Error)]
pub enum MissionError {
    #[error("unsupported command {0}")]
    UnknownCommand(u16),
    #[error("unsupported frame {0}")]
    UnknownFrame(u8),
    #[error("survey: {0}")]
    Survey(String),
    #[error("line {line}: {msg}")]
    File { line: usize, msg: String },
    #[error(transparent)]
    Io(#[from] std::io::Error),
}
