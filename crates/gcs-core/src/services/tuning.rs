//! Live PID tuning data: ArduPilot's PID_TUNING stream (desired vs achieved rate per axis, plus
//! the P/I/D/FF terms) kept in short ring buffers for the tuning graphs.
//!
//! The vehicle only sends PID_TUNING for axes enabled in `GCS_PID_MASK` and only when the
//! message interval is set; `start` requests the interval, the caller sets the mask parameter.
//! Subscribers on the link thread only append to a buffer behind a mutex.
use crate::core::mavlink::command::set_message_interval;
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use mavlink::ardupilotmega::PidTuningAxis;
use serde::Serialize;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Instant;

pub const PID_TUNING_MSG_ID: u32 = 194;
/// ~30 s at 20 Hz per axis.
const CAPACITY: usize = 600;

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub struct PidSample {
    /// Seconds since the service started.
    pub t: f32,
    pub desired: f32,
    pub achieved: f32,
    pub p: f32,
    pub i: f32,
    pub d: f32,
    pub ff: f32,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct AxisData {
    /// "roll" | "pitch" | "yaw" | "accz"
    pub axis: &'static str,
    pub samples: Vec<PidSample>,
}

#[derive(Default)]
struct Buffers {
    roll: VecDeque<PidSample>,
    pitch: VecDeque<PidSample>,
    yaw: VecDeque<PidSample>,
    accz: VecDeque<PidSample>,
}

impl Buffers {
    fn get(&mut self, a: &str) -> Option<&mut VecDeque<PidSample>> {
        Some(match a {
            "roll" => &mut self.roll,
            "pitch" => &mut self.pitch,
            "yaw" => &mut self.yaw,
            "accz" => &mut self.accz,
            _ => return None,
        })
    }
}

pub struct TuningService {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    buf: Arc<Mutex<Buffers>>,
    _sub: Subscription,
}

impl TuningService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> Self {
        let buf = Arc::new(Mutex::new(Buffers::default()));
        let b = buf.clone();
        let t0 = Instant::now();
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, msg: &MavMessage| {
            let MavMessage::PID_TUNING(d) = msg else { return };
            let axis = match d.axis {
                PidTuningAxis::PID_TUNING_ROLL => "roll",
                PidTuningAxis::PID_TUNING_PITCH => "pitch",
                PidTuningAxis::PID_TUNING_YAW => "yaw",
                PidTuningAxis::PID_TUNING_ACCZ => "accz",
                _ => return,
            };
            let s = PidSample { t: t0.elapsed().as_secs_f32(), desired: d.desired, achieved: d.achieved, p: d.P, i: d.I, d: d.D, ff: d.FF };
            let mut g = b.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(q) = g.get(axis) {
                if q.len() >= CAPACITY {
                    q.pop_front();
                }
                q.push_back(s);
            }
        }));
        Self { sender, target, buf, _sub: sub }
    }

    /// Asks the vehicle to stream PID_TUNING at `hz` (0 = stop).
    pub fn set_stream(&self, hz: f32) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        self.sender.send(&set_message_interval(t.system_id, t.component_id, PID_TUNING_MSG_ID, hz))
    }

    /// Samples newer than `since` (seconds, exclusive) for one axis.
    pub fn samples(&self, axis: &str, since: f32) -> AxisData {
        let mut g = self.buf.lock().unwrap_or_else(|e| e.into_inner());
        let name = match axis {
            "roll" => "roll",
            "pitch" => "pitch",
            "yaw" => "yaw",
            _ => "accz",
        };
        let samples = g.get(name).map(|q| q.iter().filter(|s| s.t > since).copied().collect()).unwrap_or_default();
        AxisData { axis: name, samples }
    }

    pub fn clear(&self) {
        *self.buf.lock().unwrap_or_else(|e| e.into_inner()) = Buffers::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, Target, VehicleClass};
    use mavlink::ardupilotmega::PID_TUNING_DATA;

    #[derive(Default)]
    struct Rec(Mutex<Vec<MavMessage>>);
    impl MavSender for Rec {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            self.0.lock().unwrap().push(m.clone());
            Ok(())
        }
    }

    #[test]
    fn collects_per_axis_and_requests_stream() {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        let svc = TuningService::start(rec.clone(), &router, target);
        let sink = router.sink();
        let h = MavHeader::default();
        for i in 0..3 {
            sink(&h, &MavMessage::PID_TUNING(PID_TUNING_DATA { desired: i as f32, achieved: 0.5, axis: PidTuningAxis::PID_TUNING_ROLL, ..Default::default() }));
        }
        sink(&h, &MavMessage::PID_TUNING(PID_TUNING_DATA { axis: PidTuningAxis::PID_TUNING_PITCH, ..Default::default() }));
        assert_eq!(svc.samples("roll", -1.0).samples.len(), 3);
        assert_eq!(svc.samples("pitch", -1.0).samples.len(), 1);
        assert_eq!(svc.samples("yaw", -1.0).samples.len(), 0);
        let last_t = svc.samples("roll", -1.0).samples[1].t;
        assert_eq!(svc.samples("roll", last_t).samples.len(), 1);
        svc.set_stream(20.0).unwrap();
        let sent = rec.0.lock().unwrap();
        assert!(matches!(&sent[0], MavMessage::COMMAND_LONG(d) if d.param1 == 194.0 && d.param2 == 50_000.0));
    }

    #[test]
    fn buffer_is_bounded() {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn = Arc::new(|| None);
        let svc = TuningService::start(rec, &router, target);
        let sink = router.sink();
        for _ in 0..(CAPACITY + 50) {
            sink(&MavHeader::default(), &MavMessage::PID_TUNING(PID_TUNING_DATA { axis: PidTuningAxis::PID_TUNING_YAW, ..Default::default() }));
        }
        assert_eq!(svc.samples("yaw", -1.0).samples.len(), CAPACITY);
    }
}

/// Protocol-neutral PID-tuning boundary used by the UI shell. `TuningService` is the MAVLink implementation.
pub trait TuningClient: Send {
    fn set_stream(&self, hz: f32) -> Result<(), String>;
    fn samples(&self, axis: &str, since: f32) -> AxisData;
    fn clear(&self);
}

impl TuningClient for TuningService {
    fn set_stream(&self, hz: f32) -> Result<(), String> {
        TuningService::set_stream(self, hz)
    }
    fn samples(&self, axis: &str, since: f32) -> AxisData {
        TuningService::samples(self, axis, since)
    }
    fn clear(&self) {
        TuningService::clear(self)
    }
}
