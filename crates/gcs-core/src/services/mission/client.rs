//! Protocol-neutral mission-transfer boundary.
//!
//! The UI shell uploads/downloads missions only through this trait. `MissionService` (MAVLink
//! mission protocol) is the current implementation; another protocol supplies its own client that
//! exchanges the same `Plan` and reports progress through the same `MissionSnapshot`.
use super::{MissionSnapshot, Plan};

pub trait MissionClient: Send + Sync {
    fn upload(&self, plan: Plan);
    fn download(&self);
    fn clear(&self);
    /// `index` in editor numbering (home excluded).
    fn set_current(&self, index: u16);
    /// Map page opened (`true`) or closed: request/stop home-position updates.
    fn stream(&self, on: bool);
    fn snapshot(&self) -> MissionSnapshot;
    /// Changes whenever `snapshot()` changes.
    fn version(&self) -> u64;
    /// The plan from the last finished download, if any.
    fn downloaded(&self) -> Option<Plan>;
}
