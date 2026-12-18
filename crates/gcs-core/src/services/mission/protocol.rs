//! MAVLink mission microservice client (https://mavlink.io/en/services/mission.html), on its own
//! `gcs-mission` thread.
//!
//! * Upload:   MISSION_COUNT → (vehicle) MISSION_REQUEST_INT(seq) → MISSION_ITEM_INT … → MISSION_ACK
//! * Download: MISSION_REQUEST_LIST → MISSION_COUNT → MISSION_REQUEST_INT(seq) / MISSION_ITEM_INT … → MISSION_ACK
//! * Clear:    MISSION_CLEAR_ALL → MISSION_ACK
//! * Current:  MISSION_SET_CURRENT → MISSION_CURRENT(seq)
//!
//! Timeout 1.5 s, 5 retries (spec defaults). On timeout the last message is resent.
//! ArduPilot reserves seq 0 for home: we hide that offset from the editor (indices are
//! always "mission items without home").
use super::item::{home_item, GeoPoint, MissionItem, Plan};
use super::MissionError;
use crate::core::mavlink::command::command_long;
use crate::core::mavlink::{Autopilot, MavHeader, MavMessage, MavSender, MessageRouter, Subscription, Target, TargetFn};
use mavlink::ardupilotmega::{
    MavCmd, MavMissionResult, MavMissionType, MISSION_ACK_DATA, MISSION_CLEAR_ALL_DATA, MISSION_COUNT_DATA, MISSION_ITEM_INT_DATA,
    MISSION_REQUEST_INT_DATA, MISSION_REQUEST_LIST_DATA, MISSION_SET_CURRENT_DATA,
};
use serde::Serialize;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

const TIMEOUT: Duration = Duration::from_millis(1500);
const MAX_RETRIES: u32 = 5;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum TransferKind {
    Upload,
    Download,
    Clear,
    SetCurrent,
}

#[derive(Debug, Clone, Serialize)]
pub struct TransferResult {
    pub kind: TransferKind,
    pub ok: bool,
    pub message: String,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct VehiclePos {
    pub lat: f64,
    pub lon: f64,
    pub alt_rel: f32,
    pub alt_amsl: f32,
    /// Degrees, 0 = north.
    pub heading: f32,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct MissionSnapshot {
    pub version: u64,
    pub busy: Option<TransferKind>,
    pub done: usize,
    pub total: usize,
    pub last: Option<TransferResult>,
    /// Bumped on every finished transfer (UI shows each result once).
    pub result_seq: u64,
    /// Bumped when a downloaded plan is ready (fetch with `MissionService::downloaded`).
    pub download_seq: u64,
    /// Current mission item index (editor numbering, home excluded).
    pub current: Option<u16>,
    pub reached: Option<u16>,
    pub vehicle: Option<VehiclePos>,
    pub home: Option<GeoPoint>,
}

#[derive(Default)]
struct Shared {
    snap: MissionSnapshot,
    downloaded: Option<Plan>,
}

enum Input {
    Upload(Plan),
    Download,
    Clear,
    SetCurrent(u16),
    Stream(bool),
    Msg(MavHeader, MavMessage),
    Shutdown,
}

pub struct MissionService {
    tx: Sender<Input>,
    shared: Arc<Mutex<Shared>>,
    _sub: Subscription,
}

impl MissionService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> std::io::Result<Self> {
        let (tx, rx) = mpsc::channel();
        let shared = Arc::new(Mutex::new(Shared::default()));
        let fwd = Mutex::new(tx.clone());
        let sub = router.subscribe(Arc::new(move |hdr: &MavHeader, msg: &MavMessage| {
            // Fence and rally transfers (mission_type != 0) belong to `GeoService`.
            let other_type = match msg {
                MavMessage::MISSION_REQUEST_INT(d) => d.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION,
                MavMessage::MISSION_ITEM_INT(d) => d.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION,
                MavMessage::MISSION_COUNT(d) => d.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION,
                MavMessage::MISSION_ACK(d) => d.mission_type != MavMissionType::MAV_MISSION_TYPE_MISSION,
                _ => false,
            };
            let wanted = !other_type && matches!(
                msg,
                MavMessage::MISSION_REQUEST_INT(_)
                    | MavMessage::MISSION_REQUEST(_)
                    | MavMessage::MISSION_ITEM_INT(_)
                    | MavMessage::MISSION_ITEM(_)
                    | MavMessage::MISSION_COUNT(_)
                    | MavMessage::MISSION_ACK(_)
                    | MavMessage::MISSION_CURRENT(_)
                    | MavMessage::MISSION_ITEM_REACHED(_)
                    | MavMessage::GLOBAL_POSITION_INT(_)
                    | MavMessage::HOME_POSITION(_)
            );
            if wanted {
                let tx = fwd.lock().unwrap_or_else(|e| e.into_inner());
                let _ = tx.send(Input::Msg(hdr.clone(), msg.clone()));
            }
        }));
        let worker = Worker { sender, target_fn: target, shared: shared.clone(), target: None, xfer: None, last_pos_bump: None };
        thread::Builder::new().name("gcs-mission".into()).spawn(move || worker.run(rx))?;
        Ok(Self { tx, shared, _sub: sub })
    }

    pub fn upload(&self, plan: Plan) {
        let _ = self.tx.send(Input::Upload(plan));
    }
    pub fn download(&self) {
        let _ = self.tx.send(Input::Download);
    }
    pub fn clear(&self) {
        let _ = self.tx.send(Input::Clear);
    }
    /// `index` in editor numbering (home excluded).
    pub fn set_current(&self, index: u16) {
        let _ = self.tx.send(Input::SetCurrent(index));
    }
    /// Map page opened: ask for the home position (vehicle position streams via telemetry).
    pub fn stream(&self, on: bool) {
        let _ = self.tx.send(Input::Stream(on));
    }

    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }
    pub fn snapshot(&self) -> MissionSnapshot {
        self.lock().snap.clone()
    }
    pub fn version(&self) -> u64 {
        self.lock().snap.version
    }
    pub fn downloaded(&self) -> Option<Plan> {
        self.lock().downloaded.clone()
    }
}

impl super::client::MissionClient for MissionService {
    fn upload(&self, plan: Plan) {
        MissionService::upload(self, plan)
    }
    fn download(&self) {
        MissionService::download(self)
    }
    fn clear(&self) {
        MissionService::clear(self)
    }
    fn set_current(&self, index: u16) {
        MissionService::set_current(self, index)
    }
    fn stream(&self, on: bool) {
        MissionService::stream(self, on)
    }
    fn snapshot(&self) -> MissionSnapshot {
        MissionService::snapshot(self)
    }
    fn version(&self) -> u64 {
        MissionService::version(self)
    }
    fn downloaded(&self) -> Option<Plan> {
        MissionService::downloaded(self)
    }
}

impl Drop for MissionService {
    fn drop(&mut self) {
        let _ = self.tx.send(Input::Shutdown);
    }
}

struct Transfer {
    kind: TransferKind,
    /// Upload: wire items (incl. ArduPilot home at seq 0).
    wire: Vec<MISSION_ITEM_INT_DATA>,
    /// Download: received items by wire seq.
    got: Vec<Option<MissionItem>>,
    count: Option<u16>,
    /// Download: next seq to request. SetCurrent: target wire seq.
    expect: u16,
    last_sent: Option<u16>,
    last_tx: Instant,
    retries: u32,
}

struct Worker {
    sender: Arc<dyn MavSender>,
    target_fn: TargetFn,
    shared: Arc<Mutex<Shared>>,
    target: Option<Target>,
    xfer: Option<Transfer>,
    last_pos_bump: Option<Instant>,
}

impl Worker {
    fn run(mut self, rx: Receiver<Input>) {
        loop {
            match rx.recv_timeout(Duration::from_millis(50)) {
                Ok(Input::Shutdown) | Err(RecvTimeoutError::Disconnected) => break,
                Ok(Input::Msg(h, m)) => self.on_msg(&h, &m),
                Ok(Input::Upload(p)) => self.begin(TransferKind::Upload, Some(p), 0),
                Ok(Input::Download) => self.begin(TransferKind::Download, None, 0),
                Ok(Input::Clear) => self.begin(TransferKind::Clear, None, 0),
                Ok(Input::SetCurrent(i)) => self.begin(TransferKind::SetCurrent, None, i),
                Ok(Input::Stream(on)) => self.stream(on),
                Err(RecvTimeoutError::Timeout) => {}
            }
            self.tick();
        }
    }

    fn update<R>(&self, f: impl FnOnce(&mut Shared) -> R) -> R {
        let mut g = self.shared.lock().unwrap_or_else(|e| e.into_inner());
        let r = f(&mut g);
        g.snap.version = g.snap.version.wrapping_add(1);
        r
    }

    fn send(&self, msg: MavMessage) {
        if let Err(e) = self.sender.send(&msg) {
            log::debug!("mission send: {e}");
        }
    }

    /// ArduPilot keeps home at seq 0.
    fn offset(&self) -> u16 {
        match self.target {
            Some(t) if t.autopilot == Autopilot::ArduPilot => 1,
            _ => 0,
        }
    }

    fn finish(&mut self, ok: bool, message: impl Into<String>) {
        let Some(x) = self.xfer.take() else { return };
        let message = message.into();
        log::info!("mission {:?}: ok={ok} {message}", x.kind);
        self.update(|s| {
            s.snap.busy = None;
            s.snap.last = Some(TransferResult { kind: x.kind, ok, message });
            s.snap.result_seq += 1;
        });
    }

    fn stream(&mut self, on: bool) {
        self.target = (self.target_fn)();
        let Some(t) = self.target else { return };
        // Position rate is owned by the telemetry service (changing it here would fight the HUD).
        if on {
            self.send(command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_GET_HOME_POSITION, [0.0; 7]));
        }
    }

    fn begin(&mut self, kind: TransferKind, plan: Option<Plan>, index: u16) {
        if let Some(x) = &self.xfer {
            let busy = x.kind;
            return self.update(|s| {
                s.snap.last = Some(TransferResult { kind, ok: false, message: format!("busy with {busy:?}") });
                s.snap.result_seq += 1;
            });
        }
        self.target = (self.target_fn)();
        let Some(t) = self.target else {
            return self.update(|s| {
                s.snap.last = Some(TransferResult { kind, ok: false, message: "no vehicle connected".into() });
                s.snap.result_seq += 1;
            });
        };
        let off = self.offset();
        let mut x = Transfer {
            kind,
            wire: Vec::new(),
            got: Vec::new(),
            count: None,
            expect: 0,
            last_sent: None,
            last_tx: Instant::now(),
            retries: 0,
        };

        if kind == TransferKind::Upload {
            let plan = plan.unwrap_or_default();
            let mut items = Vec::with_capacity(plan.items.len() + 1);
            if off == 1 {
                let home = plan.home.or_else(|| self.shared.lock().unwrap_or_else(|e| e.into_inner()).snap.home).unwrap_or_default();
                items.push(home_item(home));
            }
            items.extend(plan.items);
            if items.len() > u16::MAX as usize {
                return self.fail_now(kind, MissionError::Survey("mission has too many items".into()).to_string());
            }
            for (seq, it) in items.iter().enumerate() {
                match it.to_wire(seq as u16, t.system_id, t.component_id) {
                    Ok(w) => x.wire.push(w),
                    Err(e) => return self.fail_now(kind, format!("item {}: {e}", seq as i64 - off as i64 + 1)),
                }
            }
            x.count = Some(x.wire.len() as u16);
        }
        if kind == TransferKind::SetCurrent {
            x.expect = index + off;
        }
        let total = match kind {
            TransferKind::Upload => x.wire.len(),
            _ => 0,
        };
        self.xfer = Some(x);
        self.update(|s| {
            s.snap.busy = Some(kind);
            s.snap.done = 0;
            s.snap.total = total;
        });
        self.resend();
    }

    fn fail_now(&mut self, kind: TransferKind, message: String) {
        self.update(|s| {
            s.snap.last = Some(TransferResult { kind, ok: false, message });
            s.snap.result_seq += 1;
        });
    }

    /// (Re)send whatever the current transfer is waiting on.
    fn resend(&mut self) {
        let (Some(t), Some(x)) = (self.target, self.xfer.as_mut()) else { return };
        let (sys, comp) = (t.system_id, t.component_id);
        x.last_tx = Instant::now();
        let msg = match x.kind {
            TransferKind::Upload => match x.last_sent {
                None => MavMessage::MISSION_COUNT(MISSION_COUNT_DATA {
                    count: x.wire.len() as u16,
                    target_system: sys,
                    target_component: comp,
                    ..Default::default()
                }),
                Some(seq) => MavMessage::MISSION_ITEM_INT(x.wire[seq as usize].clone()),
            },
            TransferKind::Download => match x.count {
                None => MavMessage::MISSION_REQUEST_LIST(MISSION_REQUEST_LIST_DATA { target_system: sys, target_component: comp, ..Default::default() }),
                Some(_) => MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA { seq: x.expect, target_system: sys, target_component: comp, ..Default::default() }),
            },
            TransferKind::Clear => MavMessage::MISSION_CLEAR_ALL(MISSION_CLEAR_ALL_DATA { target_system: sys, target_component: comp, ..Default::default() }),
            TransferKind::SetCurrent => {
                MavMessage::MISSION_SET_CURRENT(MISSION_SET_CURRENT_DATA { seq: x.expect, target_system: sys, target_component: comp })
            }
        };
        self.send(msg);
    }

    fn tick(&mut self) {
        let Some(x) = self.xfer.as_mut() else { return };
        if x.last_tx.elapsed() < TIMEOUT {
            return;
        }
        x.retries += 1;
        if x.retries > MAX_RETRIES {
            let what = match (x.kind, x.count, x.last_sent) {
                (TransferKind::Upload, _, None) => "vehicle never requested items".to_string(),
                (TransferKind::Upload, _, Some(s)) => format!("vehicle stopped requesting after item {s}"),
                (TransferKind::Download, None, _) => "vehicle did not send the item count".to_string(),
                (TransferKind::Download, Some(_), _) => format!("item {} never arrived", x.expect),
                (k, _, _) => format!("no response to {k:?}"),
            };
            return self.finish(false, format!("timed out: {what}"));
        }
        self.resend();
    }

    fn on_msg(&mut self, hdr: &MavHeader, msg: &MavMessage) {
        if self.target.is_none() {
            self.target = (self.target_fn)();
        }
        let Some(t) = self.target else { return };
        if hdr.system_id != t.system_id {
            return;
        }
        let off = self.offset();

        match msg {
            MavMessage::GLOBAL_POSITION_INT(d) => {
                let pos = VehiclePos {
                    lat: d.lat as f64 / 1e7,
                    lon: d.lon as f64 / 1e7,
                    alt_rel: d.relative_alt as f32 / 1000.0,
                    alt_amsl: d.alt as f32 / 1000.0,
                    heading: if d.hdg == u16::MAX { 0.0 } else { d.hdg as f32 / 100.0 },
                };
                // Position arrives at up to 50 Hz on some links; the map needs ~10 Hz.
                if self.last_pos_bump.is_none_or(|t| t.elapsed() >= Duration::from_millis(100)) {
                    self.last_pos_bump = Some(Instant::now());
                    self.update(|s| s.snap.vehicle = Some(pos));
                }
                return;
            }
            MavMessage::HOME_POSITION(d) => {
                let h = GeoPoint { lat: d.latitude as f64 / 1e7, lon: d.longitude as f64 / 1e7, alt: d.altitude as f32 / 1000.0 };
                self.update(|s| s.snap.home = Some(h));
                return;
            }
            MavMessage::MISSION_CURRENT(d) => {
                let cur = d.seq.checked_sub(off);
                let changed = self.shared.lock().unwrap_or_else(|e| e.into_inner()).snap.current != cur;
                if changed {
                    self.update(|s| s.snap.current = cur);
                }
                if let Some(x) = &self.xfer {
                    if x.kind == TransferKind::SetCurrent && d.seq == x.expect {
                        self.finish(true, format!("current item set to {}", d.seq - off + 1));
                    }
                }
                return;
            }
            MavMessage::MISSION_ITEM_REACHED(d) => {
                let r = d.seq.checked_sub(off);
                self.update(|s| s.snap.reached = r);
                return;
            }
            _ => {}
        }

        let Some(kind) = self.xfer.as_ref().map(|x| x.kind) else { return };
        match (kind, msg) {
            (TransferKind::Upload, MavMessage::MISSION_REQUEST_INT(d)) => self.serve_request(d.seq, true),
            (TransferKind::Upload, MavMessage::MISSION_REQUEST(d)) => self.serve_request(d.seq, false),
            (TransferKind::Upload, MavMessage::MISSION_ACK(d)) => {
                if d.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED {
                    let n = self.xfer.as_ref().map_or(0, |x| x.wire.len()) as u16;
                    self.finish(true, format!("uploaded {} items", n - off));
                } else {
                    self.finish(false, format!("vehicle rejected the mission: {}", mission_result(d.mavtype)));
                }
            }
            (TransferKind::Clear, MavMessage::MISSION_ACK(d)) => {
                let ok = d.mavtype == MavMissionResult::MAV_MISSION_ACCEPTED;
                self.finish(ok, if ok { "mission cleared".to_string() } else { format!("clear rejected: {}", mission_result(d.mavtype)) });
            }
            (TransferKind::Download, MavMessage::MISSION_COUNT(d)) => {
                let Some(x) = self.xfer.as_mut() else { return };
                if x.count.is_some() {
                    return; // duplicate (our REQUEST_LIST was resent)
                }
                x.count = Some(d.count);
                x.got = vec![None; d.count as usize];
                x.retries = 0;
                let n = d.count as usize;
                self.update(|s| s.snap.total = n);
                if d.count == 0 {
                    self.complete_download();
                } else {
                    self.resend();
                }
            }
            (TransferKind::Download, MavMessage::MISSION_ITEM_INT(d)) => self.receive(d.seq, MissionItem::from_wire(d)),
            (TransferKind::Download, MavMessage::MISSION_ITEM(d)) => self.receive(d.seq, MissionItem::from_wire_float(d)),
            _ => {}
        }
    }

    fn serve_request(&mut self, seq: u16, int: bool) {
        let Some(x) = self.xfer.as_mut() else { return };
        let Some(w) = x.wire.get(seq as usize).cloned() else { return };
        x.last_sent = Some(seq);
        x.retries = 0;
        x.last_tx = Instant::now();
        let done = seq as usize + 1;
        self.send(if int { MavMessage::MISSION_ITEM_INT(w) } else { MavMessage::MISSION_ITEM(MissionItem::to_wire_float(&w)) });
        self.update(|s| s.snap.done = s.snap.done.max(done));
    }

    fn receive(&mut self, seq: u16, item: MissionItem) {
        let Some(x) = self.xfer.as_mut() else { return };
        if seq != x.expect || x.count.is_none() {
            return; // out of order / stale; our timeout re-requests `expect`
        }
        x.got[seq as usize] = Some(item);
        x.expect += 1;
        x.retries = 0;
        let (done, all) = (x.expect as usize, Some(x.expect) == x.count);
        self.update(|s| s.snap.done = done);
        if all {
            self.complete_download();
        } else {
            self.resend();
        }
    }

    fn complete_download(&mut self) {
        let (Some(t), Some(x)) = (self.target, self.xfer.as_mut()) else { return };
        let mut items: Vec<MissionItem> = x.got.drain(..).flatten().collect();
        self.send(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
            target_system: t.system_id,
            target_component: t.component_id,
            mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
            ..Default::default()
        }));
        let home = if self.offset() == 1 && !items.is_empty() {
            let h = items.remove(0);
            Some(GeoPoint { lat: h.lat, lon: h.lon, alt: h.alt }).filter(|h| h.lat != 0.0 || h.lon != 0.0)
        } else {
            None
        };
        let n = items.len();
        self.update(|s| {
            s.downloaded = Some(Plan { home, items });
            s.snap.download_seq += 1;
        });
        self.finish(true, format!("downloaded {n} items"));
    }
}

fn mission_result(r: MavMissionResult) -> String {
    format!("{r:?}").trim_start_matches("MAV_MISSION_").replace('_', " ").to_lowercase()
}

#[cfg(test)]
mod tests {
    use super::super::item::{cmd, frame};
    use super::*;
    use crate::core::mavlink::VehicleClass;
    use mavlink::ardupilotmega::{MISSION_CURRENT_DATA, MISSION_REQUEST_DATA};

    /// Simulated autopilot mission store that answers through the router.
    struct FakeVehicle {
        store: Mutex<Vec<MISSION_ITEM_INT_DATA>>,
        incoming: Mutex<Vec<MISSION_ITEM_INT_DATA>>,
        expected: Mutex<u16>,
        sink: Mutex<Option<crate::core::mavlink::MessageSink>>,
        /// Ignore the first request for this seq (lost packet).
        drop_once: Mutex<Option<u16>>,
        legacy_requests: bool,
    }

    impl FakeVehicle {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                store: Mutex::new(Vec::new()),
                incoming: Mutex::new(Vec::new()),
                expected: Mutex::new(0),
                sink: Mutex::new(None),
                drop_once: Mutex::new(None),
                legacy_requests: false,
            })
        }
        fn reply(&self, m: MavMessage) {
            let sink = self.sink.lock().unwrap().clone().unwrap();
            sink(&MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &m);
        }
        fn request(&self, seq: u16) {
            if self.legacy_requests {
                self.reply(MavMessage::MISSION_REQUEST(MISSION_REQUEST_DATA { seq, target_system: 255, target_component: 0, ..Default::default() }));
            } else {
                self.reply(MavMessage::MISSION_REQUEST_INT(MISSION_REQUEST_INT_DATA { seq, target_system: 255, target_component: 0, ..Default::default() }));
            }
        }
        fn ack(&self) {
            self.reply(MavMessage::MISSION_ACK(MISSION_ACK_DATA {
                target_system: 255,
                target_component: 0,
                mavtype: MavMissionResult::MAV_MISSION_ACCEPTED,
                ..Default::default()
            }));
        }
    }

    impl MavSender for FakeVehicle {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            match m {
                MavMessage::MISSION_COUNT(d) => {
                    self.incoming.lock().unwrap().clear();
                    *self.expected.lock().unwrap() = d.count;
                    if d.count == 0 {
                        self.store.lock().unwrap().clear();
                        self.ack();
                    } else {
                        self.request(0);
                    }
                }
                MavMessage::MISSION_ITEM_INT(d) => {
                    let mut inc = self.incoming.lock().unwrap();
                    if d.seq as usize == inc.len() {
                        inc.push(d.clone());
                    }
                    let next = inc.len() as u16;
                    let total = *self.expected.lock().unwrap();
                    drop(inc);
                    if next == total {
                        *self.store.lock().unwrap() = self.incoming.lock().unwrap().clone();
                        self.ack();
                    } else {
                        let mut d1 = self.drop_once.lock().unwrap();
                        if *d1 == Some(next) {
                            *d1 = None; // lose this request; GCS must resend the last item
                        } else {
                            drop(d1);
                            self.request(next);
                        }
                    }
                }
                MavMessage::MISSION_ITEM(d) => {
                    // legacy float item → store as int
                    let mut w = MISSION_ITEM_INT_DATA { seq: d.seq, command: d.command, frame: d.frame, z: d.z, ..Default::default() };
                    w.x = (d.x as f64 * 1e7) as i32;
                    w.y = (d.y as f64 * 1e7) as i32;
                    self.incoming.lock().unwrap().push(w);
                    let next = self.incoming.lock().unwrap().len() as u16;
                    if next == *self.expected.lock().unwrap() {
                        *self.store.lock().unwrap() = self.incoming.lock().unwrap().clone();
                        self.ack();
                    } else {
                        self.request(next);
                    }
                }
                MavMessage::MISSION_REQUEST_LIST(_) => {
                    let n = self.store.lock().unwrap().len() as u16;
                    self.reply(MavMessage::MISSION_COUNT(MISSION_COUNT_DATA { count: n, target_system: 255, target_component: 0, ..Default::default() }));
                }
                MavMessage::MISSION_REQUEST_INT(d) => {
                    let it = self.store.lock().unwrap()[d.seq as usize].clone();
                    self.reply(MavMessage::MISSION_ITEM_INT(it));
                }
                MavMessage::MISSION_CLEAR_ALL(_) => {
                    self.store.lock().unwrap().clear();
                    self.ack();
                }
                MavMessage::MISSION_SET_CURRENT(d) => {
                    self.reply(MavMessage::MISSION_CURRENT(MISSION_CURRENT_DATA { seq: d.seq, ..Default::default() }));
                }
                _ => {}
            }
            Ok(())
        }
    }

    fn start(fake: Arc<FakeVehicle>, ap: Autopilot) -> (MissionService, MessageRouter) {
        let router = MessageRouter::new();
        *fake.sink.lock().unwrap() = Some(router.sink());
        let target: TargetFn =
            Arc::new(move || Some(Target { system_id: 1, component_id: 1, autopilot: ap, class: VehicleClass::Copter }));
        (MissionService::start(fake, &router, target).unwrap(), router)
    }

    fn wait_result(svc: &MissionService, seq: u64, secs: u64) -> MissionSnapshot {
        let end = Instant::now() + Duration::from_secs(secs);
        loop {
            let s = svc.snapshot();
            if s.result_seq >= seq {
                return s;
            }
            assert!(Instant::now() < end, "timeout: {s:?}");
            thread::sleep(Duration::from_millis(10));
        }
    }

    fn plan() -> Plan {
        Plan {
            home: Some(GeoPoint { lat: 23.81, lon: 90.41, alt: 10.0 }),
            items: vec![
                MissionItem { command: cmd::TAKEOFF, ..MissionItem::waypoint(0.0, 0.0, 20.0, frame::RELATIVE) },
                MissionItem::waypoint(23.811, 90.411, 30.0, frame::RELATIVE),
                MissionItem::waypoint(23.812, 90.412, 30.0, frame::RELATIVE),
                MissionItem::new(cmd::RTL),
            ],
        }
    }

    #[test]
    fn ardupilot_upload_download_roundtrip_with_home() {
        let fake = FakeVehicle::new();
        let (svc, _r) = start(fake.clone(), Autopilot::ArduPilot);
        svc.upload(plan());
        let s = wait_result(&svc, 1, 3);
        assert!(s.last.as_ref().unwrap().ok, "{s:?}");
        assert_eq!(fake.store.lock().unwrap().len(), 5, "home + 4");
        assert_eq!(fake.store.lock().unwrap()[0].x, 238_100_000, "home at seq 0");

        svc.download();
        let s = wait_result(&svc, 2, 3);
        assert!(s.last.as_ref().unwrap().ok);
        let p = svc.downloaded().unwrap();
        assert_eq!(p.items.len(), 4);
        assert_eq!(p.items[3].command, cmd::RTL);
        assert!((p.items[1].lat - 23.811).abs() < 1e-7);
        assert_eq!(p.home.unwrap().alt, 10.0);
    }

    #[test]
    fn px4_has_no_home_offset() {
        let fake = FakeVehicle::new();
        let (svc, _r) = start(fake.clone(), Autopilot::Px4);
        svc.upload(plan());
        assert!(wait_result(&svc, 1, 3).last.unwrap().ok);
        assert_eq!(fake.store.lock().unwrap().len(), 4);
        svc.set_current(2);
        let s = wait_result(&svc, 2, 3);
        assert!(s.last.unwrap().ok);
        assert_eq!(s.current, Some(2));
    }

    #[test]
    fn lost_request_is_recovered_by_resending_item() {
        let fake = FakeVehicle::new();
        *fake.drop_once.lock().unwrap() = Some(2);
        let (svc, _r) = start(fake.clone(), Autopilot::Px4);
        svc.upload(plan());
        let s = wait_result(&svc, 1, 5);
        assert!(s.last.unwrap().ok);
        assert_eq!(fake.store.lock().unwrap().len(), 4);
    }

    #[test]
    fn clear_and_empty_download() {
        let fake = FakeVehicle::new();
        let (svc, _r) = start(fake.clone(), Autopilot::Px4);
        svc.upload(plan());
        wait_result(&svc, 1, 3);
        svc.clear();
        assert!(wait_result(&svc, 2, 3).last.unwrap().ok);
        svc.download();
        assert!(wait_result(&svc, 3, 3).last.unwrap().ok);
        assert!(svc.downloaded().unwrap().items.is_empty());
    }

    #[test]
    fn unknown_command_fails_before_sending() {
        let fake = FakeVehicle::new();
        let (svc, _r) = start(fake.clone(), Autopilot::Px4);
        svc.upload(Plan { home: None, items: vec![MissionItem::new(60000)] });
        let s = wait_result(&svc, 1, 2);
        assert!(!s.last.as_ref().unwrap().ok);
        assert!(s.last.unwrap().message.contains("item 1"));
    }
}
