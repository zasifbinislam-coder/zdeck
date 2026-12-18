//! ESC calibration.
//!
//! * PX4: `PREFLIGHT_CALIBRATION` param7 = 1 while the battery is disconnected (USB power only) and
//!   safety is off. The vehicle ACKs, then guides with `[cal]` STATUSTEXT ("Connect battery now").
//! * ArduPilot calibrates at the next power-up when `ESC_CALIBRATION` = 3; that is a parameter write
//!   plus a power cycle, so the UI does it through the parameter service and this state stays idle.
//!
//! Props must be off. The vehicle cannot know that, so the UI makes the user confirm it.
use super::accel::CalPhase;
use super::statustext::Px4Cal;
use serde::Serialize;

#[derive(Debug, Clone, Default, Serialize)]
pub struct EscState {
    pub phase: CalPhase,
    pub message: String,
}

impl EscState {
    pub fn start(&mut self) {
        *self = Self { phase: CalPhase::Starting, message: "Asking the vehicle to start ESC calibration…".into() };
    }

    /// COMMAND_ACK accepted: the vehicle is now waiting for the battery.
    pub fn accepted(&mut self) {
        if self.phase == CalPhase::Starting {
            self.phase = CalPhase::Running;
            self.message = "Plug the battery in now and wait for the ESC beeps.".into();
        }
    }

    pub fn fail(&mut self, why: &str) {
        if self.phase.active() {
            self.phase = CalPhase::Failed;
            self.message = format!("ESC calibration failed: {why}");
        }
    }

    pub fn on_px4(&mut self, ev: &Px4Cal) {
        if !self.phase.active() {
            return;
        }
        match ev {
            Px4Cal::Done => {
                self.phase = CalPhase::Success;
                self.message = "ESC calibration finished. Unplug the battery, then power the vehicle normally.".into();
            }
            Px4Cal::Failed(m) => self.fail(m),
            Px4Cal::Cancelled => self.fail("cancelled"),
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn px4_flow() {
        let mut e = EscState::default();
        e.on_px4(&Px4Cal::Done); // nothing running: ignored
        assert_eq!(e.phase, CalPhase::Idle);
        e.start();
        e.accepted();
        assert_eq!(e.phase, CalPhase::Running);
        e.on_px4(&Px4Cal::Progress(50));
        assert_eq!(e.phase, CalPhase::Running);
        e.on_px4(&Px4Cal::Done);
        assert_eq!(e.phase, CalPhase::Success);
    }

    #[test]
    fn failure_keeps_the_reason() {
        let mut e = EscState::default();
        e.start();
        e.fail("denied");
        assert_eq!(e.phase, CalPhase::Failed);
        assert!(e.message.contains("denied"));
        e.accepted(); // late ACK must not resurrect it
        assert_eq!(e.phase, CalPhase::Failed);
    }
}
