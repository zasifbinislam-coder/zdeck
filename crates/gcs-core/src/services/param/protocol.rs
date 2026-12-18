//! MAVLink parameter microservice client (https://mavlink.io/en/services/parameter.html).
//!
//! Runs on its own `gcs-params` thread. Inputs (UI commands and PARAM_VALUE messages forwarded
//! from the link thread by a router subscription) arrive on a single channel; a 50 ms tick drives
//! timeouts. Nothing here ever blocks the link thread or the UI.
//!
//! * Full download: PARAM_REQUEST_LIST, then track indices. When the stream stalls, missing
//!   indices are re-requested with PARAM_REQUEST_READ(index). Rounds without progress are capped.
//! * Read / write: PARAM_REQUEST_READ(name) / PARAM_SET, acknowledged by a PARAM_VALUE with the
//!   same id. Retries after `ack_timeout`, up to `max_retries`, then reports failure.
use super::meta::ParamMetaDb;
use super::store::{DownloadProgress, ParamStore};
use super::value::{validate_name, ParamEncoding, ParamValue};
use super::{wire, ParamError};
pub use crate::core::mavlink::{target_from_state, MavSender, Target, TargetFn};
use crate::core::mavlink::{Autopilot, MavMessage, MessageRouter, Subscription};
use mavlink::ardupilotmega::PARAM_VALUE_DATA;
use mavlink::MavHeader;
use serde::Serialize;
use std::collections::{HashMap, VecDeque};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub struct RetryPolicy {
    pub ack_timeout: Duration,
    pub max_retries: u32,
    /// Download considered stalled after this long without a PARAM_VALUE.
    pub list_stall: Duration,
    /// Consecutive stalled rounds (no new index received) before giving up.
    pub max_stall_rounds: u32,
    /// Missing indices re-requested per round (don't flood a 57k radio).
    pub gap_batch: usize,
    /// Concurrent PARAM_SET/READ in flight.
    pub max_inflight: usize,
}

impl Default for RetryPolicy {
    fn default() -> Self {
        Self {
            ack_timeout: Duration::from_millis(500),
            max_retries: 3,
            list_stall: Duration::from_millis(1000),
            max_stall_rounds: 3,
            gap_batch: 20,
            max_inflight: 4,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
#[serde(tag = "type")]
pub enum ParamEvent {
    DownloadComplete { received: usize },
    DownloadIncomplete { received: usize, total: usize, missing: Vec<u16> },
    WriteOk { name: String },
    WriteFailed { name: String, reason: String },
    ReadOk { name: String },
    ReadFailed { name: String },
    Error { message: String },
}

enum Input {
    RequestAll,
    Read(String),
    Write(String, ParamValue),
    Commit,
    Value { sysid: u8, compid: u8, data: PARAM_VALUE_DATA },
    Shutdown,
}

pub struct ParamService {
    tx: Sender<Input>,
    store: Arc<Mutex<ParamStore>>,
    pub events: Receiver<ParamEvent>,
    _sub: Subscription,
}

impl ParamService {
    pub fn start(
        sender: Arc<dyn MavSender>,
        router: &MessageRouter,
        target: TargetFn,
        meta: Arc<ParamMetaDb>,
        policy: RetryPolicy,
    ) -> std::io::Result<Self> {
        let (tx, rx) = mpsc::channel();
        let (ev_tx, ev_rx) = mpsc::channel();
        let mut store = ParamStore::new(Autopilot::Other);
        store.set_meta(meta);
        let store = Arc::new(Mutex::new(store));

        // Runs on the link thread: filter + forward only.
        let fwd = Mutex::new(tx.clone());
        let sub = router.subscribe(Arc::new(move |hdr: &MavHeader, msg: &MavMessage| {
            if let MavMessage::PARAM_VALUE(d) = msg {
                let tx = fwd.lock().unwrap_or_else(|e| e.into_inner());
                let _ = tx.send(Input::Value { sysid: hdr.system_id, compid: hdr.component_id, data: d.clone() });
            }
        }));

        let worker = Worker {
            sender,
            target_fn: target,
            store: store.clone(),
            events: ev_tx,
            policy,
            target: None,
            enc: ParamEncoding::CCast,
            dl: None,
            inflight: HashMap::new(),
            queue: VecDeque::new(),
        };
        thread::Builder::new().name("gcs-params".into()).spawn(move || worker.run(rx))?;
        Ok(Self { tx, store, events: ev_rx, _sub: sub })
    }

    pub fn request_all(&self) {
        let _ = self.tx.send(Input::RequestAll);
    }

    pub fn read(&self, name: &str) -> Result<(), ParamError> {
        validate_name(name)?;
        self.tx.send(Input::Read(name.to_string())).map_err(|_| ParamError::Stopped)
    }

    /// Writes one parameter immediately, independent of other staged edits
    /// (used by setup wizards: RC limits, flight modes). Value is coerced to the param's type.
    pub fn write(&self, name: &str, value: ParamValue) -> Result<(), ParamError> {
        validate_name(name)?;
        self.tx.send(Input::Write(name.to_string(), value)).map_err(|_| ParamError::Stopped)
    }

    /// Writes all staged edits to the vehicle.
    pub fn commit(&self) {
        let _ = self.tx.send(Input::Commit);
    }

    pub fn store(&self) -> MutexGuard<'_, ParamStore> {
        self.store.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn set_meta(&self, meta: Arc<ParamMetaDb>) {
        self.store().set_meta(meta);
    }
}

impl super::client::ParamClient for ParamService {
    fn request_all(&self) {
        ParamService::request_all(self)
    }
    fn read(&self, name: &str) -> Result<(), ParamError> {
        ParamService::read(self, name)
    }
    fn write(&self, name: &str, value: ParamValue) -> Result<(), ParamError> {
        ParamService::write(self, name, value)
    }
    fn commit(&self) {
        ParamService::commit(self)
    }
    fn store(&self) -> MutexGuard<'_, ParamStore> {
        ParamService::store(self)
    }
    fn set_meta(&self, meta: Arc<ParamMetaDb>) {
        ParamService::set_meta(self, meta)
    }
    fn try_event(&self) -> Option<ParamEvent> {
        self.events.try_recv().ok()
    }
}

impl Drop for ParamService {
    fn drop(&mut self) {
        let _ = self.tx.send(Input::Shutdown);
    }
}

#[derive(Clone)]
enum OpKind {
    Read,
    Write(ParamValue),
}

struct Op {
    name: String,
    kind: OpKind,
    attempts: u32,
    sent_at: Instant,
}

struct Download {
    total: Option<u16>,
    seen: Vec<bool>,
    received: usize,
    last_activity: Instant,
    list_requests: u32,
    stall_rounds: u32,
}

struct Worker {
    sender: Arc<dyn MavSender>,
    target_fn: TargetFn,
    store: Arc<Mutex<ParamStore>>,
    events: Sender<ParamEvent>,
    policy: RetryPolicy,
    target: Option<Target>,
    enc: ParamEncoding,
    dl: Option<Download>,
    inflight: HashMap<String, Op>,
    queue: VecDeque<Op>,
}

impl Worker {
    fn run(mut self, rx: Receiver<Input>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(Input::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
                Ok(Input::Value { sysid, compid, data }) => self.on_value(sysid, compid, &data),
                Ok(Input::RequestAll) => self.start_download(),
                Ok(Input::Read(name)) => self.enqueue(name, OpKind::Read),
                Ok(Input::Write(name, v)) => self.write_one(name, v),
                Ok(Input::Commit) => self.commit(),
                Err(RecvTimeoutError::Timeout) => {}
            }
            self.tick();
        }
    }

    fn store(&self) -> MutexGuard<'_, ParamStore> {
        self.store.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn emit(&self, ev: ParamEvent) {
        let _ = self.events.send(ev);
    }

    fn refresh_target(&mut self) -> Option<Target> {
        self.target = (self.target_fn)();
        if let Some(t) = self.target {
            self.enc = ParamEncoding::for_autopilot(t.autopilot);
        }
        self.target
    }

    fn send(&self, msg: MavMessage) {
        if let Err(e) = self.sender.send(&msg) {
            log::debug!("param send failed: {e}");
        }
    }

    fn start_download(&mut self) {
        let Some(t) = self.refresh_target() else {
            return self.emit(ParamEvent::Error { message: ParamError::NoVehicle.to_string() });
        };
        self.store().begin_download(t.autopilot);
        self.dl = Some(Download {
            total: None,
            seen: Vec::new(),
            received: 0,
            last_activity: Instant::now(),
            list_requests: 1,
            stall_rounds: 0,
        });
        self.send(wire::request_list(t.system_id, t.component_id));
    }

    fn enqueue(&mut self, name: String, kind: OpKind) {
        // A newer request for the same param supersedes a queued one.
        self.queue.retain(|op| op.name != name);
        self.queue.push_back(Op { name, kind, attempts: 0, sent_at: Instant::now() });
    }

    fn ensure_target(&mut self) -> Option<Target> {
        if self.target.is_none() {
            self.refresh_target();
        }
        self.target
    }

    fn commit(&mut self) {
        if self.refresh_target().is_none() {
            return self.emit(ParamEvent::Error { message: ParamError::NoVehicle.to_string() });
        }
        let pending: Vec<(String, ParamValue)> = self.store().pending().map(|(k, v)| (k.clone(), *v)).collect();
        for (name, v) in pending {
            let already = matches!(self.inflight.get(&name), Some(Op { kind: OpKind::Write(w), .. }) if w.same(v));
            if already {
                continue; // double-click on "Write": don't restart an in-flight write
            }
            self.store().mark_writing(&name);
            self.enqueue(name, OpKind::Write(v));
        }
    }

    fn write_one(&mut self, name: String, v: ParamValue) {
        if self.ensure_target().is_none() {
            let reason = ParamError::NoVehicle.to_string();
            return self.emit(ParamEvent::WriteFailed { name, reason });
        }
        let staged = self.store().stage(&name, v).map(|_| ());
        if let Err(e) = staged {
            return self.emit(ParamEvent::WriteFailed { name, reason: e.to_string() });
        }
        let pending = self.store().pending_value(&name);
        match pending {
            Some(v) => {
                self.store().mark_writing(&name);
                self.enqueue(name, OpKind::Write(v));
            }
            None => self.emit(ParamEvent::WriteOk { name }), // already equal on the vehicle
        }
    }

    fn on_value(&mut self, sysid: u8, compid: u8, d: &PARAM_VALUE_DATA) {
        let Some(t) = self.ensure_target() else { return };
        if sysid != t.system_id || compid != t.component_id {
            return; // another vehicle, or a peripheral (gimbal, camera) with its own params
        }
        let name = wire::id_to_string(&d.param_id);
        let ptype = wire::from_mav(d.param_type);
        let value = self.enc.decode(d.param_value, ptype);
        let index = (d.param_index != u16::MAX && d.param_index < d.param_count).then_some(d.param_index);
        self.store().upsert(name.clone(), value, ptype, index);

        if let Some(dl) = self.dl.as_mut() {
            dl.last_activity = Instant::now();
            if d.param_count > 0 && dl.total != Some(d.param_count) {
                dl.total = Some(d.param_count);
                dl.seen.resize(d.param_count as usize, false);
            }
            if let Some(i) = index {
                if let Some(slot) = dl.seen.get_mut(i as usize) {
                    if !*slot {
                        *slot = true;
                        dl.received += 1;
                        dl.stall_rounds = 0;
                    }
                }
            }
            let (received, total) = (dl.received, dl.total.map(usize::from));
            let complete = total == Some(received);
            self.store().set_progress(DownloadProgress { received, total, active: !complete, complete });
            if complete {
                self.dl = None;
                self.emit(ParamEvent::DownloadComplete { received });
            }
        }

        if let Some(kind) = self.inflight.get(&name).map(|op| op.kind.clone()) {
            match kind {
                OpKind::Read => {
                    self.inflight.remove(&name);
                    self.emit(ParamEvent::ReadOk { name });
                }
                OpKind::Write(expected) if value.same(expected) => {
                    self.inflight.remove(&name);
                    self.store().write_ok(&name, expected);
                    self.emit(ParamEvent::WriteOk { name });
                }
                // Mismatch while a list download is streaming: likely a stale value; wait for the ack.
                OpKind::Write(_) if self.dl.is_some() => {}
                OpKind::Write(_) => {
                    self.inflight.remove(&name);
                    let reason = format!("vehicle kept {value} (rejected or clamped)");
                    self.store().write_failed(&name, reason.clone());
                    self.emit(ParamEvent::WriteFailed { name, reason });
                }
            }
        }
    }

    fn send_op(&mut self, mut op: Op) {
        let Some(t) = self.ensure_target() else {
            return self.fail_op(op, ParamError::NoVehicle.to_string());
        };
        let msg = match &op.kind {
            OpKind::Read => wire::request_read_by_name(t.system_id, t.component_id, &op.name),
            OpKind::Write(v) => {
                // Bind first: the store guard must be released before fail_op locks it again.
                let ptype = self.store().get(&op.name).map(|p| p.ptype);
                let Some(ptype) = ptype else {
                    let reason = ParamError::Unknown(op.name.clone()).to_string();
                    return self.fail_op(op, reason);
                };
                match self.enc.encode(*v, ptype) {
                    Ok(raw) => wire::set(t.system_id, t.component_id, &op.name, raw, ptype),
                    Err(e) => return self.fail_op(op, e.to_string()),
                }
            }
        };
        op.attempts += 1;
        op.sent_at = Instant::now();
        self.send(msg);
        self.inflight.insert(op.name.clone(), op);
    }

    fn fail_op(&mut self, op: Op, reason: String) {
        match op.kind {
            OpKind::Read => self.emit(ParamEvent::ReadFailed { name: op.name }),
            OpKind::Write(_) => {
                self.store().write_failed(&op.name, reason.clone());
                self.emit(ParamEvent::WriteFailed { name: op.name, reason });
            }
        }
    }

    fn tick(&mut self) {
        let now = Instant::now();

        // Ack timeouts → retry or fail.
        let expired: Vec<String> = self
            .inflight
            .iter()
            .filter(|(_, op)| now.duration_since(op.sent_at) >= self.policy.ack_timeout)
            .map(|(k, _)| k.clone())
            .collect();
        for name in expired {
            let op = self.inflight.remove(&name).expect("present");
            if op.attempts <= self.policy.max_retries {
                log::debug!("param {name}: no ack, retry {}", op.attempts);
                self.send_op(op);
            } else {
                let reason = format!("no response after {} retries", self.policy.max_retries);
                self.fail_op(op, reason);
            }
        }

        // Download stall handling: decide under the `dl` borrow, act after it.
        enum Stall {
            RetryList,
            Gaps(Vec<u16>),
            GiveUp,
        }
        let policy = &self.policy;
        let stall = match self.dl.as_mut() {
            Some(dl) if now.duration_since(dl.last_activity) >= policy.list_stall => {
                dl.last_activity = now;
                Some(match dl.total {
                    None if dl.list_requests <= policy.max_retries => {
                        dl.list_requests += 1;
                        Stall::RetryList
                    }
                    Some(_) if dl.stall_rounds < policy.max_stall_rounds => {
                        dl.stall_rounds += 1;
                        Stall::Gaps(missing(&dl.seen).take(policy.gap_batch).collect())
                    }
                    _ => Stall::GiveUp,
                })
            }
            _ => None,
        };
        if let (Some(stall), Some(t)) = (stall, self.target) {
            match stall {
                Stall::RetryList => self.send(wire::request_list(t.system_id, t.component_id)),
                Stall::Gaps(idx) => {
                    for i in idx {
                        self.send(wire::request_read_by_index(t.system_id, t.component_id, i));
                    }
                }
                Stall::GiveUp => {
                    let dl = self.dl.take().expect("download active");
                    let total = dl.total.map(usize::from);
                    self.store().set_progress(DownloadProgress { received: dl.received, total, active: false, complete: false });
                    let missing: Vec<u16> = missing(&dl.seen).collect();
                    self.emit(ParamEvent::DownloadIncomplete { received: dl.received, total: total.unwrap_or(0), missing });
                }
            }
        }

        // Fill the in-flight window.
        while self.inflight.len() < self.policy.max_inflight {
            let Some(op) = self.queue.pop_front() else { break };
            if let Some(prev) = self.inflight.remove(&op.name) {
                drop(prev); // superseded by a newer request
            }
            self.send_op(op);
        }
    }
}

fn missing(seen: &[bool]) -> impl Iterator<Item = u16> + '_ {
    seen.iter().enumerate().filter(|(_, s)| !**s).map(|(i, _)| i as u16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::MessageSink;
    use mavlink::ardupilotmega::MavParamType;

    /// Simulated autopilot answering through the router, like a real link would.
    struct FakeVehicle {
        params: Mutex<Vec<(String, f32, MavParamType)>>,
        sink: Mutex<Option<MessageSink>>,
        drop_index_on_list: Option<u16>,
        ignore_sets: bool,
        clamp_to: Option<f32>,
    }

    impl FakeVehicle {
        fn new(params: Vec<(&str, f32, MavParamType)>) -> Self {
            Self {
                params: Mutex::new(params.into_iter().map(|(n, v, t)| (n.to_string(), v, t)).collect()),
                sink: Mutex::new(None),
                drop_index_on_list: None,
                ignore_sets: false,
                clamp_to: None,
            }
        }
        fn emit(&self, i: usize) {
            let params = self.params.lock().unwrap();
            let (name, v, t) = &params[i];
            let msg = MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
                param_value: *v,
                param_count: params.len() as u16,
                param_index: i as u16,
                param_id: wire::string_to_id(name),
                param_type: *t,
            });
            drop(params);
            let sink = self.sink.lock().unwrap().clone().unwrap();
            sink(&MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &msg);
        }
        fn index_of(&self, name: &str) -> Option<usize> {
            self.params.lock().unwrap().iter().position(|p| p.0 == name)
        }
    }

    impl MavSender for FakeVehicle {
        fn send(&self, msg: &MavMessage) -> Result<(), String> {
            match msg {
                MavMessage::PARAM_REQUEST_LIST(_) => {
                    let n = self.params.lock().unwrap().len();
                    for i in 0..n {
                        if self.drop_index_on_list != Some(i as u16) {
                            self.emit(i);
                        }
                    }
                }
                MavMessage::PARAM_REQUEST_READ(d) => {
                    let i = if d.param_index >= 0 {
                        Some(d.param_index as usize)
                    } else {
                        self.index_of(&wire::id_to_string(&d.param_id))
                    };
                    if let Some(i) = i {
                        self.emit(i);
                    }
                }
                MavMessage::PARAM_SET(d) if !self.ignore_sets => {
                    if let Some(i) = self.index_of(&wire::id_to_string(&d.param_id)) {
                        self.params.lock().unwrap()[i].1 = self.clamp_to.unwrap_or(d.param_value);
                        self.emit(i);
                    }
                }
                _ => {}
            }
            Ok(())
        }
    }

    fn start(fake: Arc<FakeVehicle>, ap: Autopilot) -> (ParamService, MessageRouter) {
        let router = MessageRouter::new();
        *fake.sink.lock().unwrap() = Some(router.sink());
        let target: TargetFn = Arc::new(move || {
            Some(Target { system_id: 1, component_id: 1, autopilot: ap, class: crate::core::mavlink::VehicleClass::Copter })
        });
        let policy = RetryPolicy {
            ack_timeout: Duration::from_millis(60),
            list_stall: Duration::from_millis(100),
            ..Default::default()
        };
        let svc = ParamService::start(fake, &router, target, Arc::new(ParamMetaDb::default()), policy).unwrap();
        (svc, router)
    }

    fn wait_event(svc: &ParamService, pred: impl Fn(&ParamEvent) -> bool) -> ParamEvent {
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            if let Ok(ev) = svc.events.recv_timeout(Duration::from_millis(50)) {
                if pred(&ev) {
                    return ev;
                }
            }
        }
        panic!("timed out waiting for event");
    }

    #[test]
    fn download_fills_gaps() {
        let mut fake = FakeVehicle::new(vec![
            ("BATT_MONITOR", 4.0, MavParamType::MAV_PARAM_TYPE_INT8),
            ("MOT_SPIN_ARM", 0.1, MavParamType::MAV_PARAM_TYPE_REAL32),
            ("INS_GYRO_FILTER", 20.0, MavParamType::MAV_PARAM_TYPE_INT16),
        ]);
        fake.drop_index_on_list = Some(1);
        let (svc, _r) = start(Arc::new(fake), Autopilot::ArduPilot);
        svc.request_all();
        wait_event(&svc, |e| matches!(e, ParamEvent::DownloadComplete { received: 3 }));
        let s = svc.store();
        assert_eq!(s.get("MOT_SPIN_ARM").unwrap().value, ParamValue::Float(0.1));
        assert_eq!(s.get("BATT_MONITOR").unwrap().value, ParamValue::Int(4));
        assert!(s.progress().complete);
    }

    #[test]
    fn px4_bytewise_roundtrip_write() {
        let fake = FakeVehicle::new(vec![("COM_RC_IN_MODE", f32::from_bits(1), MavParamType::MAV_PARAM_TYPE_INT32)]);
        let (svc, _r) = start(Arc::new(fake), Autopilot::Px4);
        svc.request_all();
        wait_event(&svc, |e| matches!(e, ParamEvent::DownloadComplete { .. }));
        assert_eq!(svc.store().get("COM_RC_IN_MODE").unwrap().value, ParamValue::Int(1));
        svc.store().stage_str("COM_RC_IN_MODE", "4").unwrap();
        svc.commit();
        wait_event(&svc, |e| matches!(e, ParamEvent::WriteOk { .. }));
        let s = svc.store();
        assert_eq!(s.get("COM_RC_IN_MODE").unwrap().value, ParamValue::Int(4));
        assert_eq!(s.dirty_count(), 0);
    }

    #[test]
    fn write_without_ack_fails_after_retries() {
        let mut fake = FakeVehicle::new(vec![("MOT_SPIN_ARM", 0.1, MavParamType::MAV_PARAM_TYPE_REAL32)]);
        fake.ignore_sets = true;
        let (svc, _r) = start(Arc::new(fake), Autopilot::ArduPilot);
        svc.request_all();
        wait_event(&svc, |e| matches!(e, ParamEvent::DownloadComplete { .. }));
        svc.store().stage_str("MOT_SPIN_ARM", "0.15").unwrap();
        svc.commit();
        wait_event(&svc, |e| matches!(e, ParamEvent::WriteFailed { .. }));
        assert_eq!(svc.store().dirty_count(), 1, "edit kept for retry");
    }

    #[test]
    fn clamped_write_is_reported() {
        let mut fake = FakeVehicle::new(vec![("MOT_SPIN_ARM", 0.1, MavParamType::MAV_PARAM_TYPE_REAL32)]);
        fake.clamp_to = Some(0.2);
        let (svc, _r) = start(Arc::new(fake), Autopilot::ArduPilot);
        svc.request_all();
        wait_event(&svc, |e| matches!(e, ParamEvent::DownloadComplete { .. }));
        svc.store().stage_str("MOT_SPIN_ARM", "0.5").unwrap();
        svc.commit();
        wait_event(&svc, |e| matches!(e, ParamEvent::WriteFailed { .. }));
    }
}
