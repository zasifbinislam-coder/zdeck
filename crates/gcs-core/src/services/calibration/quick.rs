//! One-shot calibrations that the vehicle runs by itself and answers with a single COMMAND_ACK:
//! level horizon (AHRS trim) and gyroscope.
//!
//! * Level: `PREFLIGHT_CALIBRATION` param5 = 2 (ArduPilot "trim", PX4 "board level"). The vehicle
//!   must stand on a level surface, disarmed.
//! * Gyro: `PREFLIGHT_CALIBRATION` param1 = 1. The vehicle must not move for a few seconds.
use super::accel::CalPhase;
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum QuickKind {
    Level,
    Gyro,
}

impl QuickKind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Level => "Level horizon",
            Self::Gyro => "Gyroscope",
        }
    }

    /// PREFLIGHT_CALIBRATION params (param1..param7).
    pub fn params(self) -> [f32; 7] {
        match self {
            Self::Level => [0., 0., 0., 0., 2., 0., 0.],
            Self::Gyro => [1., 0., 0., 0., 0., 0., 0.],
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Self::Level => "Keep the vehicle level and still.",
            Self::Gyro => "Keep the vehicle completely still.",
        }
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct QuickState {
    pub kind: Option<QuickKind>,
    pub phase: CalPhase,
    pub message: String,
}

impl QuickState {
    pub fn start(&mut self, kind: QuickKind) {
        *self = Self { kind: Some(kind), phase: CalPhase::Starting, message: format!("{}… {}", kind.label(), kind.hint()) };
    }

    /// PX4 answers IN_PROGRESS first and the real result seconds later: still working.
    pub fn progress(&mut self) {
        if let (CalPhase::Starting, Some(k)) = (self.phase, self.kind) {
            self.message = format!("{} in progress… {}", k.label(), k.hint());
        }
    }

    pub fn succeed(&mut self) {
        if let (CalPhase::Starting, Some(k)) = (self.phase, self.kind) {
            self.phase = CalPhase::Success;
            self.message = format!("{} calibrated.", k.label());
        }
    }

    pub fn fail(&mut self, why: &str) {
        if let (CalPhase::Starting, Some(k)) = (self.phase, self.kind) {
            self.phase = CalPhase::Failed;
            self.message = format!("{} calibration failed: {why}", k.label());
        }
    }

    pub fn active(&self) -> bool {
        self.phase == CalPhase::Starting
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_and_gyro_use_the_documented_params() {
        assert_eq!(QuickKind::Level.params()[4], 2.0);
        assert_eq!(QuickKind::Gyro.params()[0], 1.0);
        assert!(QuickKind::Level.params().iter().enumerate().all(|(i, v)| i == 4 || *v == 0.0));
    }

    #[test]
    fn in_progress_keeps_waiting_for_the_real_result() {
        let mut q = QuickState::default();
        q.start(QuickKind::Level);
        q.progress();
        assert_eq!(q.phase, CalPhase::Starting);
        assert!(q.message.contains("in progress"), "{}", q.message);
        q.succeed();
        assert_eq!(q.phase, CalPhase::Success);
    }

    #[test]
    fn result_only_counts_while_waiting() {
        let mut q = QuickState::default();
        q.succeed(); // nothing running: ignored
        assert_eq!(q.phase, CalPhase::Idle);
        q.start(QuickKind::Gyro);
        assert!(q.active());
        q.succeed();
        assert_eq!(q.phase, CalPhase::Success);
        q.fail("late"); // a second answer must not flip the result
        assert_eq!(q.phase, CalPhase::Success);
    }
}
