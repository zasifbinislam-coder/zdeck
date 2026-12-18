//! P2 runtime service (`gcs-p2` thread): keeps telemetry flowing and runs the flight-controller
//! self test.
//!
//! * **Streams.** The P2's ArduCopter 3.x predates `SET_MESSAGE_INTERVAL`; it only streams what
//!   `REQUEST_DATA_STREAM` asks for. Normal vehicles are never sent these requests.
//! * **Self test.** Like the vendor tool: ask the board to run its pre-arm checks
//!   (`PREFLIGHT_CALIBRATION` with param6 = 2) and sort the `PreArm:` messages it answers with
//!   by sensor.
use super::model::{classify_prearm, CheckKind};
use crate::core::mavlink::command::command_long;
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use crate::services::calibration::statustext::text_of;
use mavlink::ardupilotmega::{MavCmd, REQUEST_DATA_STREAM_DATA};
use serde::{Deserialize, Serialize};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

/// (MAV_DATA_STREAM id, Hz): attitude, HUD, position, status/GPS, RC inputs.
/// Attitude at 8 Hz made the HUD lag behind a moving board; 25 Hz is smooth and cheap on USB.
pub const STREAMS: [(u8, u16); 5] = [(10, 25), (11, 8), (6, 5), (2, 2), (3, 4)];
/// Requests are repeated: a rebooted board forgets them, and a lost request costs nothing.
const STREAM_REFRESH: Duration = Duration::from_secs(20);
/// How long the board gets to report problems after a self test starts.
const TEST_WINDOW: Duration = Duration::from_secs(4);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Check {
    Pending,
    Ok,
    /// The board named a problem with this sensor.
    Problem,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub enum TestPhase {
    #[default]
    Idle,
    Running,
    Done,
}

#[derive(Debug, Clone, Serialize)]
pub struct FcTest {
    pub phase: TestPhase,
    pub rc: Check,
    pub accel: Check,
    pub baro: Check,
    pub compass: Check,
    pub gps: Check,
    /// The board's own words about each problem.
    pub problems: Vec<String>,
    /// Passed: nothing was reported in the window.
    pub passed: bool,
}

impl Default for FcTest {
    fn default() -> Self {
        Self { phase: TestPhase::Idle, rc: Check::Pending, accel: Check::Pending, baro: Check::Pending, compass: Check::Pending, gps: Check::Pending, problems: Vec::new(), passed: false }
    }
}

impl FcTest {
    fn slot(&mut self, k: CheckKind) -> &mut Check {
        match k {
            CheckKind::Rc => &mut self.rc,
            CheckKind::Accel => &mut self.accel,
            CheckKind::Baro => &mut self.baro,
            CheckKind::Compass => &mut self.compass,
            CheckKind::Gps => &mut self.gps,
        }
    }

    fn report(&mut self, text: &str) {
        let t = text.trim();
        let body = t.strip_prefix("PreArm:").map(str::trim).unwrap_or(t);
        if let Some(k) = classify_prearm(t) {
            *self.slot(k) = Check::Problem;
            if !self.problems.iter().any(|p| p == body) {
                self.problems.push(body.to_string());
            }
        }
    }

    fn finish(&mut self) {
        for k in [CheckKind::Rc, CheckKind::Accel, CheckKind::Baro, CheckKind::Compass, CheckKind::Gps] {
            let s = self.slot(k);
            if *s == Check::Pending {
                *s = Check::Ok;
            }
        }
        self.passed = self.problems.is_empty();
        self.phase = TestPhase::Done;
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct P2Snapshot {
    pub version: u64,
    /// The link is a P2 (its frames use the P2 start byte).
    pub link_is_p2: bool,
    /// Stream requests have been sent to this board.
    pub streaming: bool,
    pub test: FcTest,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type")]
pub enum P2Command {
    StartFcTest,
}

enum Input {
    Cmd(P2Command),
    Text(String),
    Shutdown,
}

pub struct P2Service {
    tx: Sender<Input>,
    shared: Arc<Mutex<P2Snapshot>>,
    _sub: Subscription,
}

impl P2Service {
    /// `is_p2` reports whether the link currently carries P2 frames.
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn, is_p2: Arc<dyn Fn() -> bool + Send + Sync>) -> std::io::Result<Self> {
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(P2Snapshot::default()));
        let fwd = Mutex::new(tx.clone());
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, msg: &MavMessage| {
            if let MavMessage::STATUSTEXT(d) = msg {
                let _ = fwd.lock().unwrap_or_else(|e| e.into_inner()).send(Input::Text(text_of(d)));
            }
        }));
        let worker = Worker { sender, target, is_p2, shared: shared.clone(), last_streams: None, test_until: None };
        thread::Builder::new().name("gcs-p2".into()).spawn(move || worker.run(rx))?;
        Ok(Self { tx, shared, _sub: sub })
    }

    pub fn send(&self, cmd: P2Command) {
        let _ = self.tx.send(Input::Cmd(cmd));
    }

    fn lock(&self) -> MutexGuard<'_, P2Snapshot> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn version(&self) -> u64 {
        self.lock().version
    }

    pub fn snapshot(&self) -> P2Snapshot {
        self.lock().clone()
    }
}

impl Drop for P2Service {
    fn drop(&mut self) {
        let _ = self.tx.send(Input::Shutdown);
    }
}

struct Worker {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    is_p2: Arc<dyn Fn() -> bool + Send + Sync>,
    shared: Arc<Mutex<P2Snapshot>>,
    last_streams: Option<Instant>,
    test_until: Option<Instant>,
}

impl Worker {
    fn run(mut self, rx: Receiver<Input>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(100)) {
                Ok(Input::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
                Ok(Input::Cmd(c)) => self.on_cmd(c),
                Ok(Input::Text(t)) => self.on_text(&t),
                Err(RecvTimeoutError::Timeout) => {}
            }
            self.tick();
        }
    }

    fn update<R>(&self, f: impl FnOnce(&mut P2Snapshot) -> R) -> R {
        let mut g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        let r = f(&mut g);
        g.version = g.version.wrapping_add(1);
        r
    }

    fn request_streams(&mut self) {
        let Some(t) = (self.target)() else { return };
        for (id, hz) in STREAMS {
            let _ = self.sender.send(&MavMessage::REQUEST_DATA_STREAM(REQUEST_DATA_STREAM_DATA {
                req_message_rate: hz,
                target_system: t.system_id,
                target_component: t.component_id,
                req_stream_id: id,
                start_stop: 1,
            }));
            thread::sleep(Duration::from_millis(20)); // the board's UART parser is slow
        }
        self.last_streams = Some(Instant::now());
        self.update(|s| s.streaming = true);
    }

    fn on_cmd(&mut self, cmd: P2Command) {
        match cmd {
            P2Command::StartFcTest => {
                let Some(t) = (self.target)().filter(|_| (self.is_p2)()) else {
                    return self.update(|s| s.test = FcTest::default());
                };
                // The window opens first: nothing the board says from now on may be missed.
                self.update(|s| s.test = FcTest { phase: TestPhase::Running, ..Default::default() });
                self.test_until = Some(Instant::now() + TEST_WINDOW);
                self.request_streams();
                let _ = self.sender.send(&command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION, [0., 0., 0., 0., 0., 2., 0.]));
            }
        }
    }

    fn on_text(&mut self, text: &str) {
        if self.test_until.is_some() {
            self.update(|s| s.test.report(text));
        }
    }

    fn tick(&mut self) {
        let p2 = (self.is_p2)() && (self.target)().is_some();
        if self.shared.lock().unwrap_or_else(|e| e.into_inner()).link_is_p2 != p2 {
            self.update(|s| {
                s.link_is_p2 = p2;
                if !p2 {
                    s.streaming = false;
                }
            });
            if !p2 {
                self.last_streams = None;
                self.test_until = None;
            }
        }
        if p2 && self.last_streams.map_or(true, |t| t.elapsed() >= STREAM_REFRESH) {
            self.request_streams();
        }
        if self.test_until.is_some_and(|t| Instant::now() >= t) {
            self.test_until = None;
            self.update(|s| s.test.finish());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, Target, VehicleClass};
    use mavlink::ardupilotmega::STATUSTEXT_DATA;
    use std::sync::atomic::{AtomicBool, Ordering};

    #[derive(Default)]
    struct Sink(Mutex<Vec<MavMessage>>);
    impl MavSender for Sink {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            self.0.lock().unwrap().push(m.clone());
            Ok(())
        }
    }

    fn text(s: &str) -> MavMessage {
        let mut t = [0u8; 50];
        t[..s.len()].copy_from_slice(s.as_bytes());
        MavMessage::STATUSTEXT(STATUSTEXT_DATA { severity: mavlink::ardupilotmega::MavSeverity::MAV_SEVERITY_WARNING, text: t, ..Default::default() })
    }

    fn setup(p2: bool) -> (P2Service, Arc<Sink>, MessageRouter, Arc<AtomicBool>) {
        let sink = Arc::new(Sink::default());
        let router = MessageRouter::new();
        let flag = Arc::new(AtomicBool::new(p2));
        let f2 = flag.clone();
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        let svc = P2Service::start(sink.clone(), &router, target, Arc::new(move || f2.load(Ordering::Relaxed))).unwrap();
        (svc, sink, router, flag)
    }

    fn wait(svc: &P2Service, f: impl Fn(&P2Snapshot) -> bool) -> P2Snapshot {
        let end = Instant::now() + Duration::from_secs(8);
        while Instant::now() < end {
            let s = svc.snapshot();
            if f(&s) {
                return s;
            }
            thread::sleep(Duration::from_millis(20));
        }
        panic!("timed out: {:?}", svc.snapshot());
    }

    fn vehicle(router: &MessageRouter, m: MavMessage) {
        (router.sink())(&MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &m);
    }

    #[test]
    fn a_p2_gets_data_stream_requests() {
        let (svc, sink, _r, _f) = setup(true);
        wait(&svc, |s| s.streaming);
        let reqs: Vec<(u8, u16)> = sink.0.lock().unwrap().iter().filter_map(|m| if let MavMessage::REQUEST_DATA_STREAM(d) = m { Some((d.req_stream_id, d.req_message_rate)) } else { None }).collect();
        assert_eq!(reqs, STREAMS.to_vec());
    }

    /// The important regression guard: other autopilots must never receive P2 traffic.
    #[test]
    fn a_normal_vehicle_gets_nothing() {
        let (svc, sink, _r, _f) = setup(false);
        thread::sleep(Duration::from_millis(500));
        svc.send(P2Command::StartFcTest);
        thread::sleep(Duration::from_millis(500));
        assert!(sink.0.lock().unwrap().is_empty(), "{:?}", sink.0.lock().unwrap());
        let s = svc.snapshot();
        assert!(!s.link_is_p2 && !s.streaming);
        assert_eq!(s.test.phase, TestPhase::Idle);
    }

    #[test]
    fn requests_stop_when_the_link_stops_being_p2() {
        let (svc, sink, _r, flag) = setup(true);
        wait(&svc, |s| s.streaming);
        flag.store(false, Ordering::Relaxed);
        wait(&svc, |s| !s.streaming);
        let n = sink.0.lock().unwrap().len();
        thread::sleep(Duration::from_millis(400));
        assert_eq!(sink.0.lock().unwrap().len(), n);
    }

    #[test]
    fn self_test_sorts_prearm_messages_by_sensor() {
        let (svc, sink, router, _f) = setup(true);
        wait(&svc, |s| s.streaming);
        svc.send(P2Command::StartFcTest);
        wait(&svc, |s| s.test.phase == TestPhase::Running);
        let sent = || sink.0.lock().unwrap().iter().any(|m| matches!(m, MavMessage::COMMAND_LONG(d) if d.command == MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION && d.param6 == 2.0 && d.param5 == 0.0));
        let end = Instant::now() + Duration::from_secs(3);
        while !sent() && Instant::now() < end {
            thread::sleep(Duration::from_millis(20));
        }
        assert!(sent(), "self test must send PREFLIGHT_CALIBRATION with param6 = 2");
        vehicle(&router, text("PreArm: Compass not calibrated"));
        vehicle(&router, text("PreArm: Compass not calibrated")); // repeated by the board
        vehicle(&router, text("PreArm: Need 3D Fix"));
        vehicle(&router, text("Some unrelated message"));
        let s = wait(&svc, |s| s.test.phase == TestPhase::Done);
        assert_eq!((s.test.compass, s.test.gps), (Check::Problem, Check::Problem));
        assert_eq!((s.test.rc, s.test.accel, s.test.baro), (Check::Ok, Check::Ok, Check::Ok));
        assert_eq!(s.test.problems, vec!["Compass not calibrated", "Need 3D Fix"]);
        assert!(!s.test.passed);
    }

    #[test]
    fn a_quiet_board_passes() {
        let (svc, _sink, _router, _f) = setup(true);
        svc.send(P2Command::StartFcTest);
        let s = wait(&svc, |s| s.test.phase == TestPhase::Done);
        assert!(s.test.passed && s.test.problems.is_empty());
    }

    #[test]
    fn messages_outside_a_test_are_ignored() {
        let (svc, _sink, router, _f) = setup(true);
        vehicle(&router, text("PreArm: RC not calibrated"));
        thread::sleep(Duration::from_millis(300));
        assert_eq!(svc.snapshot().test.phase, TestPhase::Idle);
        assert!(svc.snapshot().test.problems.is_empty());
    }

    // ---- the whole receive → router → service → transmit chain, on the wire format -------------

    mod wire {
        use super::*;
        use crate::core::transport::stream::{encode, ChannelReader, StreamConnection};
        use mavlink::ardupilotmega::{HEARTBEAT_DATA, MavAutopilot, MavType};
        use mavlink::{MavConnection, MavlinkVersion};
        use std::io::Write;
        use std::sync::mpsc;

        #[derive(Clone, Default)]
        struct Bytes(Arc<Mutex<Vec<u8>>>);
        impl Write for Bytes {
            fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
                self.0.lock().unwrap().extend_from_slice(b);
                Ok(b.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }

        type Conn = StreamConnection<ChannelReader, Bytes>;
        struct ConnSender(Arc<Conn>);
        impl MavSender for ConnSender {
            fn send(&self, m: &MavMessage) -> Result<(), String> {
                self.0.send(&MavHeader { system_id: 255, component_id: 190, sequence: 0 }, m).map(|_| ()).map_err(|e| e.to_string())
            }
        }

        /// A vehicle's heartbeats arrive on the wire, the way the link thread consumes them.
        fn run(p2: bool) -> (P2Service, Bytes, Arc<AtomicBool>, mpsc::Sender<Vec<u8>>) {
            let (tx, rx) = mpsc::channel();
            let out = Bytes::default();
            let conn = Arc::new(StreamConnection::new(ChannelReader::new(rx, Duration::from_millis(20)), out.clone(), Duration::from_millis(200)));
            let flags = conn.flags();
            let router = MessageRouter::new();
            let stop = Arc::new(AtomicBool::new(false));
            let (c2, sink, st2) = (conn.clone(), router.sink(), stop.clone());
            thread::spawn(move || {
                while !st2.load(Ordering::Relaxed) {
                    if let Ok((h, m)) = c2.recv() {
                        sink(&h, &m);
                    }
                }
            });
            let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
            let f2 = flags.clone();
            let svc = P2Service::start(Arc::new(ConnSender(conn)), &router, target, Arc::new(move || f2.p2())).unwrap();
            // The subscription lives as long as the router; this is a short-lived test.
            std::mem::forget(router);
            let h = MavHeader { system_id: 1, component_id: 1, sequence: 0 };
            let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA { autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA, mavtype: MavType::MAV_TYPE_QUADROTOR, ..Default::default() });
            let mut frame = encode(if p2 { MavlinkVersion::V1 } else { MavlinkVersion::V2 }, h, &hb);
            if p2 {
                frame[0] = 0xEB;
            }
            tx.send(frame).unwrap();
            (svc, out, stop, tx)
        }

        /// Message ids of the MAVLink 1 style frames (`stx` first) found in `bytes`.
        fn v1_ids(bytes: &[u8], stx: u8) -> Vec<u8> {
            let mut ids = Vec::new();
            let mut i = 0;
            while i + 8 <= bytes.len() {
                let len = bytes[i + 1] as usize;
                if bytes[i] == stx && i + 8 + len <= bytes.len() {
                    ids.push(bytes[i + 5]);
                    i += 8 + len;
                } else {
                    i += 1;
                }
            }
            ids
        }

        #[test]
        fn a_p2_heartbeat_makes_the_gcs_request_streams_in_the_p2_dialect() {
            let (svc, out, stop, _tx) = run(true);
            let s = wait(&svc, |s| s.streaming);
            assert!(s.link_is_p2);
            let bytes = out.0.lock().unwrap().clone();
            let ids = v1_ids(&bytes, 0xEB);
            assert_eq!(ids.iter().filter(|&&i| i == 66).count(), STREAMS.len(), "one REQUEST_DATA_STREAM (66) per stream, as a 0xEB frame");
            assert!(!bytes.contains(&0xFD) && !bytes.contains(&0xFE), "no standard frame may reach a P2");
            stop.store(true, Ordering::Relaxed);
        }

        #[test]
        fn a_standard_heartbeat_makes_the_gcs_send_this_service_nothing() {
            let (svc, out, stop, _tx) = run(false);
            thread::sleep(Duration::from_millis(800));
            svc.send(P2Command::StartFcTest);
            thread::sleep(Duration::from_millis(400));
            assert!(!svc.snapshot().link_is_p2);
            assert!(out.0.lock().unwrap().is_empty(), "a standard vehicle must receive no P2 traffic: {:?}", out.0.lock().unwrap());
            stop.store(true, Ordering::Relaxed);
        }
    }
}
