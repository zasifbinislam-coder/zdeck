//! "Who are we talking to": the target vehicle for commands, plus the sender abstraction
//! every service uses (LinkHandle in production, fakes in tests).
use super::autopilot::{Autopilot, VehicleClass};
use super::link::LinkHandle;
use crate::core::telemetry::SharedState;
use mavlink::ardupilotmega::MavMessage;
use std::sync::Arc;

/// Anything that can put a message on the link.
pub trait MavSender: Send + Sync {
    fn send(&self, msg: &MavMessage) -> Result<(), String>;
}

impl MavSender for LinkHandle {
    fn send(&self, msg: &MavMessage) -> Result<(), String> {
        LinkHandle::send(self, msg)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Target {
    pub system_id: u8,
    pub component_id: u8,
    pub autopilot: Autopilot,
    pub class: VehicleClass,
}

pub type TargetFn = Arc<dyn Fn() -> Option<Target> + Send + Sync>;

/// The live vehicle from link state, if its heartbeat is current.
pub fn target_from_state(state: Arc<SharedState>) -> TargetFn {
    Arc::new(move || {
        let s = state.snapshot();
        let v = s.vehicle.as_ref().filter(|_| s.vehicle_alive())?;
        Some(Target { system_id: v.system_id, component_id: v.component_id, autopilot: v.autopilot, class: v.class })
    })
}
