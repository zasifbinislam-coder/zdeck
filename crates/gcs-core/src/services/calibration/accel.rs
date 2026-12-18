//! 6-point accelerometer calibration state machine.
//!
//! ArduPilot (vehicle-driven, user confirms each pose):
//!   GCS → PREFLIGHT_CALIBRATION(param5=1)
//!   FC  → COMMAND_LONG ACCELCAL_VEHICLE_POS(pose) + STATUSTEXT "Place vehicle …"
//!   GCS → COMMAND_LONG ACCELCAL_VEHICLE_POS(pose)   (user pressed "Done")
//!   … ×6 …, then FC → ACCELCAL_VEHICLE_POS(SUCCESS | FAILED)
//! PX4 (auto-detects orientation, no confirmation):
//!   GCS → PREFLIGHT_CALIBRATION(param5=1); FC → "[cal] pending: …", "[cal] down orientation
//!   detected", "[cal] down side done, rotate…", …, "[cal] calibration done: accel"
use super::statustext::Px4Cal;
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum AccelPose {
    Level,
    Left,
    Right,
    NoseDown,
    NoseUp,
    Back,
}

/// ACCELCAL_VEHICLE_POS special values.
pub const AP_POS_SUCCESS: u32 = 16_777_215;
pub const AP_POS_FAILED: u32 = 16_777_216;

impl AccelPose {
    pub const ALL: [AccelPose; 6] = [Self::Level, Self::Left, Self::Right, Self::NoseDown, Self::NoseUp, Self::Back];

    pub fn ap_code(self) -> u32 {
        match self {
            Self::Level => 1,
            Self::Left => 2,
            Self::Right => 3,
            Self::NoseDown => 4,
            Self::NoseUp => 5,
            Self::Back => 6,
        }
    }

    pub fn from_ap_code(c: u32) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.ap_code() == c)
    }

    /// PX4 names the side facing *down*: "down" = upright, "up" = inverted, "front" = nose down.
    pub fn from_px4_side(s: &str) -> Option<Self> {
        Some(match s.trim_matches(|c: char| !c.is_ascii_alphabetic()) {
            "down" => Self::Level,
            "up" => Self::Back,
            "left" => Self::Left,
            "right" => Self::Right,
            "front" => Self::NoseDown,
            "back" => Self::NoseUp,
            _ => return None,
        })
    }

    pub fn instruction(self) -> &'static str {
        match self {
            Self::Level => "Place the vehicle level on a flat surface",
            Self::Left => "Place the vehicle on its LEFT side",
            Self::Right => "Place the vehicle on its RIGHT side",
            Self::NoseDown => "Place the vehicle nose DOWN",
            Self::NoseUp => "Place the vehicle nose UP",
            Self::Back => "Place the vehicle on its BACK (upside down)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub enum CalPhase {
    #[default]
    Idle,
    /// Command sent, waiting for COMMAND_ACK.
    Starting,
    Running,
    Success,
    Failed,
}

impl CalPhase {
    pub fn active(self) -> bool {
        matches!(self, Self::Starting | Self::Running)
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct AccelState {
    pub phase: CalPhase,
    /// Pose the vehicle is asking for (AP) or currently measuring (PX4).
    pub pose: Option<AccelPose>,
    pub completed: Vec<AccelPose>,
    /// AP: waiting for the user to press "Done". PX4 never needs it.
    pub needs_confirm: bool,
    /// Vehicle is sampling: keep still.
    pub sampling: bool,
    pub message: String,
}

impl AccelState {
    pub fn start(&mut self) {
        *self = Self { phase: CalPhase::Starting, message: "Starting accelerometer calibration…".into(), ..Default::default() };
    }

    pub fn accepted(&mut self) {
        if self.phase == CalPhase::Starting {
            self.phase = CalPhase::Running;
            self.message = "Waiting for the vehicle…".into();
        }
    }

    /// ArduPilot asks for a new pose. The previous one is then complete.
    pub fn on_ap_pose(&mut self, pose: AccelPose) {
        if !self.phase.active() || self.pose == Some(pose) {
            return; // duplicate (COMMAND_LONG + STATUSTEXT both announce it)
        }
        if let Some(prev) = self.pose {
            if !self.completed.contains(&prev) {
                self.completed.push(prev);
            }
        }
        self.phase = CalPhase::Running;
        self.pose = Some(pose);
        self.needs_confirm = true;
        self.sampling = false;
        self.message = format!("{}, then press Done.", pose.instruction());
    }

    pub fn confirmed(&mut self) {
        self.needs_confirm = false;
        self.sampling = true;
        self.message = "Sampling — keep the vehicle still…".into();
    }

    pub fn on_px4(&mut self, ev: &Px4Cal) {
        match ev {
            Px4Cal::Started(_) => self.accepted(),
            Px4Cal::Pending(remaining) => {
                self.completed = AccelPose::ALL.into_iter().filter(|p| !remaining.contains(p)).collect();
                if self.pose.is_none() {
                    self.message = "Place the vehicle in any of the remaining orientations and hold still.".into();
                }
            }
            Px4Cal::Measuring(p) => {
                self.pose = Some(*p);
                self.sampling = true;
                self.message = format!("Measuring — hold still ({})", p.instruction().to_lowercase());
            }
            Px4Cal::SideDone(p) => {
                if !self.completed.contains(p) {
                    self.completed.push(*p);
                }
                self.pose = None;
                self.sampling = false;
                self.message = "Side done. Rotate to a remaining orientation.".into();
            }
            Px4Cal::Done => self.succeed(),
            Px4Cal::Failed(why) => self.fail(why),
            Px4Cal::Cancelled => self.fail("cancelled"),
            Px4Cal::Progress(_) => {}
        }
    }

    pub fn succeed(&mut self) {
        if let Some(p) = self.pose.take() {
            if !self.completed.contains(&p) {
                self.completed.push(p);
            }
        }
        self.phase = CalPhase::Success;
        self.needs_confirm = false;
        self.sampling = false;
        self.message = "Accelerometer calibration successful.".into();
    }

    pub fn fail(&mut self, why: &str) {
        self.phase = CalPhase::Failed;
        self.needs_confirm = false;
        self.sampling = false;
        self.message = format!("Accelerometer calibration failed: {why}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ardupilot_sequence() {
        let mut s = AccelState::default();
        s.start();
        s.accepted();
        s.on_ap_pose(AccelPose::Level);
        s.on_ap_pose(AccelPose::Level); // duplicate via STATUSTEXT
        assert!(s.needs_confirm);
        s.confirmed();
        s.on_ap_pose(AccelPose::Left);
        assert_eq!(s.completed, vec![AccelPose::Level]);
        for p in [AccelPose::Right, AccelPose::NoseDown, AccelPose::NoseUp, AccelPose::Back] {
            s.confirmed();
            s.on_ap_pose(p);
        }
        s.confirmed();
        s.succeed();
        assert_eq!(s.completed.len(), 6);
        assert_eq!(s.phase, CalPhase::Success);
    }

    #[test]
    fn px4_sequence() {
        let mut s = AccelState::default();
        s.start();
        s.on_px4(&Px4Cal::Started("accel".into()));
        s.on_px4(&Px4Cal::Pending(vec![AccelPose::Left, AccelPose::Level]));
        assert_eq!(s.completed.len(), 4);
        s.on_px4(&Px4Cal::Measuring(AccelPose::Level));
        assert!(s.sampling && !s.needs_confirm);
        s.on_px4(&Px4Cal::SideDone(AccelPose::Level));
        assert_eq!(s.completed.len(), 5);
        s.on_px4(&Px4Cal::Done);
        assert_eq!(s.phase, CalPhase::Success);
    }
}
