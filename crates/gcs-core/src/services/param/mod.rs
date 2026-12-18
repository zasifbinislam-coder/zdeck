//! Parameter management microservice.
//!
//! * `protocol` — threaded MAVLink param client (download, read, write, retries)
//! * `store`    — values, unsaved edits, row status, grouping
//! * `value`    — types and ArduPilot (C-cast) / PX4 (bytewise) encodings
//! * `meta`     — descriptions/ranges/defaults from PX4 `parameters.xml` / ArduPilot `apm.pdef.xml`
//! * `files`    — `.param` / `.params` read & write
//! * `diff`     — compare parameter sets
pub mod client;
pub mod diff;
pub mod files;
pub mod meta;
pub mod metafetch;
pub mod protocol;
pub mod store;
pub mod value;
mod wire;

pub use diff::{diff, DiffEntry, DiffKind};
pub use files::{ParamFile, ParamFileFormat};
pub use meta::{ParamMeta, ParamMetaDb};
pub use protocol::{target_from_state, MavSender, ParamEvent, ParamService, RetryPolicy, Target};
pub use client::ParamClient;
pub use store::{DownloadProgress, ParamRow, ParamStore, RowStatus, StageReport};
pub use value::{ParamEncoding, ParamType, ParamValue};

#[derive(Debug, thiserror::Error)]
pub enum ParamError {
    #[error("invalid parameter name '{0}' (max 16 chars, A-Z 0-9 _)")]
    InvalidName(String),
    #[error("{0}")]
    InvalidValue(String),
    #[error("unknown parameter '{0}'")]
    Unknown(String),
    #[error("'{0}' is read-only")]
    ReadOnly(String),
    #[error("line {line}: {msg}")]
    Parse { line: usize, msg: String },
    #[error("metadata XML: {0}")]
    Xml(String),
    #[error(transparent)]
    Io(#[from] std::io::Error),
    #[error("no vehicle connected")]
    NoVehicle,
    #[error("parameter service stopped")]
    Stopped,
}
