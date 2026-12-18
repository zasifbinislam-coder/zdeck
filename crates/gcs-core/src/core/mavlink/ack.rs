//! Waits for the vehicle's `COMMAND_ACK` to a command we sent, so the UI can say "accepted" or
//! "denied" instead of firing blind.
use super::router::{MessageRouter, Subscription};
use super::{MavHeader, MavMessage};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Answer {
    Accepted,
    /// A long-running command that has started (calibrations, reboots).
    InProgress,
    Refused(String),
    /// Nothing came back in time (many commands simply have no answer, or the link dropped it).
    NoAnswer,
}

type Queue = (Mutex<Vec<(u32, u8, Instant)>>, Condvar);

pub struct AckWaiter {
    q: Arc<Queue>,
    _sub: Subscription,
}

impl AckWaiter {
    pub fn new(router: &MessageRouter) -> Self {
        let q: Arc<Queue> = Arc::new((Mutex::new(Vec::new()), Condvar::new()));
        let q2 = q.clone();
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, m: &MavMessage| {
            if let MavMessage::COMMAND_ACK(d) = m {
                let mut g = q2.0.lock().unwrap_or_else(|e| e.into_inner());
                g.push((d.command as u32, d.result as u8, Instant::now()));
                if g.len() > 32 {
                    g.remove(0);
                }
                q2.1.notify_all();
            }
        }));
        Self { q, _sub: sub }
    }

    /// Forget answers to earlier commands, just before sending a new one.
    pub fn clear(&self) {
        self.q.0.lock().unwrap_or_else(|e| e.into_inner()).clear();
    }

    pub fn wait(&self, command: u32, timeout: Duration) -> Answer {
        let deadline = Instant::now() + timeout;
        let mut g = self.q.0.lock().unwrap_or_else(|e| e.into_inner());
        let mut progress = false;
        loop {
            for &(c, r, _) in g.iter() {
                if c != command {
                    continue;
                }
                match r {
                    0 => return Answer::Accepted,
                    5 => progress = true,
                    n => return Answer::Refused(refusal(n).to_string()),
                }
            }
            g.retain(|&(c, r, _)| !(c == command && r == 5));
            let now = Instant::now();
            if now >= deadline {
                return if progress { Answer::InProgress } else { Answer::NoAnswer };
            }
            g = self.q.1.wait_timeout(g, deadline - now).unwrap_or_else(|e| e.into_inner()).0;
        }
    }
}

fn refusal(result: u8) -> &'static str {
    match result {
        1 => "the vehicle refused for now (a pre-arm check, the wrong mode or state)",
        2 => "denied by the vehicle",
        3 => "this vehicle does not support that command",
        4 => "the command failed on the vehicle",
        6 => "cancelled",
        _ => "refused",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::ardupilotmega::{MavCmd, MavResult, COMMAND_ACK_DATA};

    fn ack(c: MavCmd, r: MavResult) -> MavMessage {
        MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command: c, result: r, progress: 0, result_param2: 0, target_system: 0, target_component: 0 })
    }

    #[test]
    fn answers_are_matched_by_command() {
        let router = MessageRouter::new();
        let w = AckWaiter::new(&router);
        let sink = router.sink();
        let h = MavHeader::default();
        sink(&h, &ack(MavCmd::MAV_CMD_DO_SET_HOME, MavResult::MAV_RESULT_DENIED));
        sink(&h, &ack(MavCmd::MAV_CMD_DO_SET_SERVO, MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(w.wait(MavCmd::MAV_CMD_DO_SET_SERVO as u32, Duration::from_millis(50)), Answer::Accepted);
        assert!(matches!(w.wait(MavCmd::MAV_CMD_DO_SET_HOME as u32, Duration::from_millis(50)), Answer::Refused(_)));
        w.clear();
        assert_eq!(w.wait(MavCmd::MAV_CMD_DO_SET_SERVO as u32, Duration::from_millis(30)), Answer::NoAnswer);
    }

    #[test]
    fn in_progress_then_final_answer_wins() {
        let router = MessageRouter::new();
        let w = Arc::new(AckWaiter::new(&router));
        let sink = router.sink();
        let h = MavHeader::default();
        sink(&h, &ack(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, MavResult::MAV_RESULT_IN_PROGRESS));
        // only "in progress" so far: reported as such once the wait runs out
        assert_eq!(w.wait(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION as u32, Duration::from_millis(30)), Answer::InProgress);
        let w2 = w.clone();
        let t = std::thread::spawn(move || w2.wait(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION as u32, Duration::from_secs(2)));
        std::thread::sleep(Duration::from_millis(100));
        sink(&h, &ack(MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, MavResult::MAV_RESULT_ACCEPTED));
        assert_eq!(t.join().unwrap(), Answer::Accepted);
    }
}
