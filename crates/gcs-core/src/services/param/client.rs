//! Protocol-neutral parameter-client boundary.
//!
//! The UI shell talks to the vehicle's parameters only through this trait. `ParamService`
//! (MAVLink PARAM_* protocol) is the current implementation; a proprietary protocol provides
//! its own client that fills the same `ParamStore` and emits the same `ParamEvent`s.
use super::{ParamError, ParamEvent, ParamMetaDb, ParamStore, ParamValue};
use std::sync::{Arc, MutexGuard};

pub trait ParamClient: Send {
    /// Starts a full parameter download.
    fn request_all(&self);
    /// Re-reads one parameter from the vehicle.
    fn read(&self, name: &str) -> Result<(), ParamError>;
    /// Writes one parameter immediately, independent of other staged edits.
    fn write(&self, name: &str, value: ParamValue) -> Result<(), ParamError>;
    /// Writes all staged edits to the vehicle.
    fn commit(&self);
    /// Values, staged edits and row status.
    fn store(&self) -> MutexGuard<'_, ParamStore>;
    fn set_meta(&self, meta: Arc<ParamMetaDb>);
    /// Next pending event, if any (non-blocking).
    fn try_event(&self) -> Option<ParamEvent>;
}
