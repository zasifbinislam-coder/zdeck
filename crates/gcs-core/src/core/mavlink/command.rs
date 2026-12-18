//! COMMAND_LONG helpers + an ACK tracker implementing the command protocol
//! (https://mavlink.io/en/services/command.html): resend on ACK timeout with an
//! incrementing `confirmation` field, give up after `max_retries`.
use super::target::MavSender;
use mavlink::ardupilotmega::{MavCmd, MavFrame, MavMessage, MavResult, COMMAND_ACK_DATA, COMMAND_INT_DATA, COMMAND_LONG_DATA};
use std::time::{Duration, Instant};

pub fn command_long(sys: u8, comp: u8, command: MavCmd, p: [f32; 7]) -> MavMessage {
    MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        param1: p[0],
        param2: p[1],
        param3: p[2],
        param4: p[3],
        param5: p[4],
        param6: p[5],
        param7: p[6],
        command,
        target_system: sys,
        target_component: comp,
        confirmation: 0,
    })
}

/// COMMAND_INT: positions as degE7 integers (no float32 rounding). `p` = param1..4.
pub fn command_int(sys: u8, comp: u8, command: MavCmd, frame: MavFrame, p: [f32; 4], lat: f64, lon: f64, z: f32) -> MavMessage {
    MavMessage::COMMAND_INT(COMMAND_INT_DATA {
        param1: p[0],
        param2: p[1],
        param3: p[2],
        param4: p[3],
        x: (lat * 1e7).round() as i32,
        y: (lon * 1e7).round() as i32,
        z,
        command,
        target_system: sys,
        target_component: comp,
        frame,
        current: 0,
        autocontinue: 0,
    })
}

/// MAV_CMD_SET_MESSAGE_INTERVAL. `hz <= 0` restores the default rate.
pub fn set_message_interval(sys: u8, comp: u8, message_id: u32, hz: f32) -> MavMessage {
    let interval_us = if hz > 0.0 { 1_000_000.0 / hz } else { 0.0 };
    command_long(sys, comp, MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL, [message_id as f32, interval_us, 0.0, 0.0, 0.0, 0.0, 0.0])
}

/// MAV_CMD_DO_MOTOR_TEST: `motor` is 1-based; `count` > 1 runs that many motors in sequence.
pub fn motor_test(sys: u8, comp: u8, motor: u8, percent: f32, seconds: f32, count: u8) -> MavMessage {
    // instance, throttle type (0 = percent), throttle, timeout, motor count, test order (0 = default)
    command_long(sys, comp, MavCmd::MAV_CMD_DO_MOTOR_TEST, [motor.max(1) as f32, 0.0, percent, seconds, count.max(1) as f32, 0.0, 0.0])
}

/// Points the gimbal (MAV_CMD_DO_MOUNT_CONTROL, MAVLink-targeting mode). Degrees: pitch −90 is straight
/// down, 0 is level; yaw is relative to the vehicle's nose.
pub fn gimbal_angles(sys: u8, comp: u8, pitch: f32, yaw: f32) -> MavMessage {
    command_long(sys, comp, MavCmd::MAV_CMD_DO_MOUNT_CONTROL, [pitch, 0.0, yaw, 0.0, 0.0, 0.0, 2.0])
}

/// One photo (MAV_CMD_IMAGE_START_CAPTURE, camera 0), or `count` photos `seconds` apart (count 0 = until stopped).
pub fn capture_photos(sys: u8, comp: u8, seconds: f32, count: u16) -> MavMessage {
    command_long(sys, comp, MavCmd::MAV_CMD_IMAGE_START_CAPTURE, [0.0, seconds, count as f32, 0.0, 0.0, 0.0, 0.0])
}

pub fn stop_capture(sys: u8, comp: u8) -> MavMessage {
    command_long(sys, comp, MavCmd::MAV_CMD_IMAGE_STOP_CAPTURE, [0.0; 7])
}

pub fn video_capture(sys: u8, comp: u8, start: bool) -> MavMessage {
    if start {
        command_long(sys, comp, MavCmd::MAV_CMD_VIDEO_START_CAPTURE, [0.0; 7])
    } else {
        command_long(sys, comp, MavCmd::MAV_CMD_VIDEO_STOP_CAPTURE, [0.0; 7])
    }
}

/// MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN with param1 = 3: reboot the autopilot and stay in the bootloader.
pub fn reboot_to_bootloader(sys: u8, comp: u8) -> MavMessage {
    command_long(sys, comp, MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
}

pub fn is_success(r: MavResult) -> bool {
    matches!(r, MavResult::MAV_RESULT_ACCEPTED | MavResult::MAV_RESULT_IN_PROGRESS)
}

struct Pending<T> {
    tag: T,
    command: MavCmd,
    msg: MavMessage,
    attempts: u32,
    sent_at: Instant,
}

pub struct CommandTracker<T> {
    pending: Vec<Pending<T>>,
    timeout: Duration,
    max_retries: u32,
}

impl<T: Clone> CommandTracker<T> {
    pub fn new(timeout: Duration, max_retries: u32) -> Self {
        Self { pending: Vec::new(), timeout, max_retries }
    }

    /// Sends a COMMAND_LONG / COMMAND_INT and tracks its ACK. Any other message is sent untracked.
    pub fn send(&mut self, sender: &dyn MavSender, tag: T, msg: MavMessage) {
        if let Err(e) = sender.send(&msg) {
            log::debug!("command send failed: {e}");
        }
        let command = match &msg {
            MavMessage::COMMAND_LONG(d) => Some(d.command),
            MavMessage::COMMAND_INT(d) => Some(d.command),
            _ => None,
        };
        if let Some(command) = command {
            // A newer send of the same command supersedes the old one (one ACK can't match both).
            self.pending.retain(|p| p.command != command);
            self.pending.push(Pending { tag, command, msg, attempts: 1, sent_at: Instant::now() });
        }
    }

    pub fn on_ack(&mut self, ack: &COMMAND_ACK_DATA) -> Option<(T, MavResult)> {
        // IN_PROGRESS is an intermediate ACK: the final one follows, keep waiting but stop resending.
        let i = self.pending.iter().position(|p| p.command == ack.command)?;
        if ack.result == MavResult::MAV_RESULT_IN_PROGRESS {
            let p = &mut self.pending[i];
            p.attempts = u32::MAX; // never resend
            p.sent_at = Instant::now() + Duration::from_secs(3600);
            return Some((p.tag.clone(), ack.result));
        }
        let p = self.pending.remove(i);
        Some((p.tag, ack.result))
    }

    /// Resends overdue commands; returns tags that exhausted their retries.
    pub fn tick(&mut self, sender: &dyn MavSender) -> Vec<T> {
        let now = Instant::now();
        let mut failed = Vec::new();
        let (max, timeout) = (self.max_retries, self.timeout);
        self.pending.retain_mut(|p| {
            if now < p.sent_at || now.duration_since(p.sent_at) < timeout {
                return true;
            }
            if p.attempts > max {
                failed.push(p.tag.clone());
                return false;
            }
            if let MavMessage::COMMAND_LONG(d) = &mut p.msg {
                d.confirmation = d.confirmation.saturating_add(1);
            }
            let _ = sender.send(&p.msg);
            p.attempts += 1;
            p.sent_at = now;
            true
        });
        failed
    }

    pub fn clear(&mut self) {
        self.pending.clear();
    }

    pub fn is_pending(&self, pred: impl Fn(&T) -> bool) -> bool {
        self.pending.iter().any(|p| pred(&p.tag))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    #[derive(Default)]
    struct Rec(Mutex<Vec<MavMessage>>);
    impl MavSender for Rec {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            self.0.lock().unwrap().push(m.clone());
            Ok(())
        }
    }

    #[test]
    fn retries_then_fails() {
        let rec = Rec::default();
        let mut t = CommandTracker::new(Duration::ZERO, 2);
        t.send(&rec, "cal", command_long(1, 1, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0.0; 7]));
        assert!(t.tick(&rec).is_empty()); // retry 1
        assert!(t.tick(&rec).is_empty()); // retry 2
        assert_eq!(t.tick(&rec), vec!["cal"]);
        let sent = rec.0.lock().unwrap();
        assert_eq!(sent.len(), 3);
        match &sent[2] {
            MavMessage::COMMAND_LONG(d) => assert_eq!(d.confirmation, 2),
            _ => panic!(),
        }
    }

    #[test]
    fn ack_resolves() {
        let rec = Rec::default();
        let mut t = CommandTracker::new(Duration::from_secs(1), 2);
        t.send(&rec, 7, command_long(1, 1, MavCmd::MAV_CMD_DO_START_MAG_CAL, [0.0; 7]));
        let ack = COMMAND_ACK_DATA { command: MavCmd::MAV_CMD_DO_START_MAG_CAL, result: MavResult::MAV_RESULT_ACCEPTED, ..Default::default() };
        assert_eq!(t.on_ack(&ack), Some((7, MavResult::MAV_RESULT_ACCEPTED)));
        assert_eq!(t.on_ack(&ack), None);
    }

    #[test]
    fn command_int_is_tracked_and_resent() {
        let rec = Rec::default();
        let mut t = CommandTracker::new(Duration::ZERO, 1);
        t.send(&rec, "go", command_int(1, 1, MavCmd::MAV_CMD_DO_REPOSITION, MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, [-1.0, 1.0, 0.0, f32::NAN], 23.8103312, 90.4125181, 20.0));
        assert!(t.tick(&rec).is_empty());
        assert_eq!(rec.0.lock().unwrap().len(), 2);
        match &rec.0.lock().unwrap()[0] {
            MavMessage::COMMAND_INT(d) => assert_eq!((d.x, d.y), (238103312, 904125181)),
            _ => panic!(),
        }
        let ack = COMMAND_ACK_DATA { command: MavCmd::MAV_CMD_DO_REPOSITION, result: MavResult::MAV_RESULT_ACCEPTED, ..Default::default() };
        assert_eq!(t.on_ack(&ack).map(|x| x.0), Some("go"));
    }
}
