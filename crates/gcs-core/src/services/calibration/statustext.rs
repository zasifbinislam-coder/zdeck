//! STATUSTEXT parsing for calibration.
//!
//! * ArduPilot accel: "Place vehicle level and press any key.", "Place vehicle on its LEFT side…",
//!   "…nose DOWN…", "…nose UP…", "…on its BACK…", "Calibration successful", "Calibration FAILED".
//!   (Modern ArduPilot also sends COMMAND_LONG ACCELCAL_VEHICLE_POS; text is the fallback.)
//! * PX4 `[cal]` protocol (src/modules/commander/calibration_messages.h), also used by QGC.
use super::accel::AccelPose;
use mavlink::ardupilotmega::STATUSTEXT_DATA;

/// Pinned to mavlink 0.13 (`text: [u8; 50]`); see services/param/wire.rs.
pub fn text_of(d: &STATUSTEXT_DATA) -> String {
    let end = d.text.iter().position(|&b| b == 0).unwrap_or(d.text.len());
    String::from_utf8_lossy(&d.text[..end]).trim().to_string()
}

#[derive(Debug, Clone, PartialEq)]
pub enum ApAccelText {
    Pose(AccelPose),
    Success,
    Failed,
}

pub fn parse_ap_accel(text: &str) -> Option<ApAccelText> {
    let t = text.to_ascii_lowercase();
    if t.contains("calibration successful") {
        return Some(ApAccelText::Success);
    }
    if t.contains("calibration failed") {
        return Some(ApAccelText::Failed);
    }
    if !t.starts_with("place vehicle") {
        return None;
    }
    let pose = if t.contains("level") {
        AccelPose::Level
    } else if t.contains("left") {
        AccelPose::Left
    } else if t.contains("right") {
        AccelPose::Right
    } else if t.contains("nose down") {
        AccelPose::NoseDown
    } else if t.contains("nose up") {
        AccelPose::NoseUp
    } else if t.contains("back") {
        AccelPose::Back
    } else {
        return None;
    };
    Some(ApAccelText::Pose(pose))
}

#[derive(Debug, Clone, PartialEq)]
pub enum Px4Cal {
    /// e.g. "accel", "mag", "gyro", "level"
    Started(String),
    Pending(Vec<AccelPose>),
    /// Orientation detected / measuring this side.
    Measuring(AccelPose),
    SideDone(AccelPose),
    Progress(u8),
    Done,
    Failed(String),
    Cancelled,
}

pub fn parse_px4_cal(text: &str) -> Option<Px4Cal> {
    let body = text.strip_prefix("[cal]")?.trim();
    if let Some(rest) = body.strip_prefix("calibration started:") {
        // "2 accel" → version then type
        let kind = rest.split_whitespace().last().unwrap_or("").to_string();
        return Some(Px4Cal::Started(kind));
    }
    if let Some(rest) = body.strip_prefix("pending:") {
        return Some(Px4Cal::Pending(rest.split_whitespace().filter_map(AccelPose::from_px4_side).collect()));
    }
    if let Some(rest) = body.strip_prefix("progress <") {
        return rest.trim_end_matches('>').trim().parse().ok().map(Px4Cal::Progress);
    }
    if body.starts_with("calibration done") {
        return Some(Px4Cal::Done);
    }
    if let Some(rest) = body.strip_prefix("calibration failed:") {
        return Some(Px4Cal::Failed(rest.trim().to_string()));
    }
    if body.starts_with("calibration cancelled") {
        return Some(Px4Cal::Cancelled);
    }
    let first = body.split_whitespace().next().and_then(AccelPose::from_px4_side);
    if let Some(side) = first {
        if body.contains("side done") {
            return Some(Px4Cal::SideDone(side));
        }
        if body.contains("orientation detected") {
            return Some(Px4Cal::Measuring(side));
        }
    }
    // "Hold still, measuring up side"
    if let Some(rest) = body.strip_prefix("Hold still, measuring") {
        return rest.split_whitespace().next().and_then(AccelPose::from_px4_side).map(Px4Cal::Measuring);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ardupilot() {
        assert_eq!(parse_ap_accel("Place vehicle level and press any key."), Some(ApAccelText::Pose(AccelPose::Level)));
        assert_eq!(parse_ap_accel("Place vehicle on its LEFT side and press any key."), Some(ApAccelText::Pose(AccelPose::Left)));
        assert_eq!(parse_ap_accel("Place vehicle nose DOWN and press any key."), Some(ApAccelText::Pose(AccelPose::NoseDown)));
        assert_eq!(parse_ap_accel("Place vehicle on its BACK and press any key."), Some(ApAccelText::Pose(AccelPose::Back)));
        assert_eq!(parse_ap_accel("Calibration successful"), Some(ApAccelText::Success));
        assert_eq!(parse_ap_accel("PreArm: Compass not calibrated"), None);
    }

    #[test]
    fn px4() {
        assert_eq!(parse_px4_cal("[cal] calibration started: 2 accel"), Some(Px4Cal::Started("accel".into())));
        assert_eq!(
            parse_px4_cal("[cal] pending: back front left right up down"),
            Some(Px4Cal::Pending(vec![
                AccelPose::NoseUp,
                AccelPose::NoseDown,
                AccelPose::Left,
                AccelPose::Right,
                AccelPose::Back,
                AccelPose::Level
            ]))
        );
        assert_eq!(parse_px4_cal("[cal] down orientation detected"), Some(Px4Cal::Measuring(AccelPose::Level)));
        assert_eq!(parse_px4_cal("[cal] down side done, rotate to a different side"), Some(Px4Cal::SideDone(AccelPose::Level)));
        assert_eq!(parse_px4_cal("[cal] progress <42>"), Some(Px4Cal::Progress(42)));
        assert_eq!(parse_px4_cal("[cal] calibration done: mag"), Some(Px4Cal::Done));
        assert_eq!(parse_px4_cal("[cal] calibration failed: timeout"), Some(Px4Cal::Failed("timeout".into())));
        assert_eq!(parse_px4_cal("not cal"), None);
    }
}
