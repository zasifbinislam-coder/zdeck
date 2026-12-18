//! Onboard flight logs over MAVLink (ArduPilot dataflash `.bin`): list, download, erase.
//!
//! * list     — LOG_REQUEST_LIST → LOG_ENTRY per log (id, size, UTC time of the last write)
//! * download — LOG_REQUEST_DATA streams 90-byte LOG_DATA chunks in order. UDP/radio links
//!              drop chunks, so only the chunk at the expected offset is accepted; when the
//!              stream stalls (or a gap appears) the request is repeated from the first
//!              missing byte.
//! * erase    — LOG_ERASE (all logs)
//!
//! Operations run on short-lived worker threads and report through [`LogService::snapshot`],
//! which the UI polls. The downloaded bytes are handed to a caller-supplied sink so the shell
//! decides where they go (file path, Android content URI).
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use mavlink::ardupilotmega::{LOG_ERASE_DATA, LOG_REQUEST_DATA_DATA, LOG_REQUEST_END_DATA, LOG_REQUEST_LIST_DATA};
use serde::Serialize;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const CHUNK: usize = 90;
/// Idle time after which a download request is repeated from the first missing byte.
const STALL: Duration = Duration::from_millis(600);
const MAX_STALLS: u32 = 25;

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct LogEntryInfo {
    pub id: u16,
    /// Unix seconds of the log's last write; 0 when the vehicle has no clock.
    pub time_utc: u32,
    pub size: u32,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct DownloadState {
    pub id: u16,
    pub received: u32,
    pub total: u32,
    pub active: bool,
    pub done: bool,
    pub error: Option<String>,
    /// Bytes per second over the last second.
    pub rate: u32,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct LogSnapshot {
    pub entries: Vec<LogEntryInfo>,
    pub listing: bool,
    /// A list has completed at least once this session.
    pub listed: bool,
    pub error: Option<String>,
    pub download: Option<DownloadState>,
}

struct Chunk {
    id: u16,
    ofs: u32,
    data: Vec<u8>,
}

#[derive(Default)]
struct Inbox {
    entries: BTreeMap<u16, LogEntryInfo>,
    num_logs: Option<u16>,
    /// Bumped on every LOG_ENTRY, so the list worker can tell "still arriving" from "done".
    entry_seq: u64,
    chunks: Option<Sender<Chunk>>,
}

pub struct LogService {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    inbox: Arc<Mutex<Inbox>>,
    snap: Arc<Mutex<LogSnapshot>>,
    busy: Arc<AtomicBool>,
    cancel: Arc<AtomicBool>,
    _sub: Subscription,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl LogService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> Self {
        let inbox = Arc::new(Mutex::new(Inbox::default()));
        let ib = inbox.clone();
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, msg: &MavMessage| match msg {
            MavMessage::LOG_ENTRY(d) => {
                let mut g = lock(&ib);
                g.num_logs = Some(d.num_logs);
                g.entry_seq += 1;
                if d.num_logs > 0 {
                    g.entries.insert(d.id, LogEntryInfo { id: d.id, time_utc: d.time_utc, size: d.size });
                }
            }
            MavMessage::LOG_DATA(d) => {
                let g = lock(&ib);
                if let Some(tx) = &g.chunks {
                    let n = (d.count as usize).min(CHUNK);
                    let _ = tx.send(Chunk { id: d.id, ofs: d.ofs, data: d.data[..n].to_vec() });
                }
            }
            _ => {}
        }));
        Self {
            sender,
            target,
            inbox,
            snap: Arc::new(Mutex::new(LogSnapshot::default())),
            busy: Arc::new(AtomicBool::new(false)),
            cancel: Arc::new(AtomicBool::new(false)),
            _sub: sub,
        }
    }

    pub fn snapshot(&self) -> LogSnapshot {
        lock(&self.snap).clone()
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Release);
    }

    fn begin(&self) -> Result<(), String> {
        if self.busy.swap(true, Ordering::AcqRel) {
            return Err("another log operation is running".into());
        }
        self.cancel.store(false, Ordering::Release);
        Ok(())
    }

    /// Asks the vehicle for its log list; results appear in the snapshot.
    pub fn list(&self) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        self.begin()?;
        {
            let mut ib = lock(&self.inbox);
            ib.entries.clear();
            ib.num_logs = None;
        }
        {
            let mut s = lock(&self.snap);
            s.entries.clear();
            s.listing = true;
            s.error = None;
        }
        let (sender, inbox, snap, busy, cancel) = (self.sender.clone(), self.inbox.clone(), self.snap.clone(), self.busy.clone(), self.cancel.clone());
        std::thread::Builder::new()
            .name("log-list".into())
            .spawn(move || {
                let req = || sender.send(&MavMessage::LOG_REQUEST_LIST(LOG_REQUEST_LIST_DATA { start: 0, end: 0xFFFF, target_system: t.system_id, target_component: t.component_id }));
                let mut err = req().err();
                let mut last_seq = 0;
                let mut last_change = Instant::now();
                let mut retries = 0;
                while err.is_none() && !cancel.load(Ordering::Acquire) {
                    std::thread::sleep(Duration::from_millis(100));
                    let (seq, have, want) = {
                        let g = lock(&inbox);
                        (g.entry_seq, g.entries.len(), g.num_logs)
                    };
                    {
                        let mut s = lock(&snap);
                        s.entries = lock(&inbox).entries.values().cloned().collect();
                    }
                    if seq != last_seq {
                        last_seq = seq;
                        last_change = Instant::now();
                    }
                    if want.is_some_and(|n| have >= n as usize) {
                        break;
                    }
                    if last_change.elapsed() > Duration::from_secs(2) {
                        // Silence: nothing yet (lost request) or the last entries went missing.
                        if retries >= 3 {
                            if want.is_none() {
                                err = Some("the vehicle did not answer the log request".into());
                            }
                            break;
                        }
                        retries += 1;
                        err = req().err();
                        last_change = Instant::now();
                    }
                }
                let mut s = lock(&snap);
                s.entries = lock(&inbox).entries.values().cloned().collect();
                s.listing = false;
                s.listed = err.is_none();
                s.error = err;
                busy.store(false, Ordering::Release);
            })
            .map_err(|e| e.to_string())?;
        Ok(())
    }

    /// Downloads log `id` and passes the bytes to `sink` (which writes them somewhere).
    pub fn download(&self, id: u16, sink: Box<dyn FnOnce(Vec<u8>) -> Result<(), String> + Send>) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        let size = lock(&self.snap).entries.iter().find(|e| e.id == id).map(|e| e.size).ok_or("unknown log: refresh the list")?;
        if size == 0 {
            return Err("that log is empty".into());
        }
        self.begin()?;
        let (tx, rx) = mpsc::channel();
        lock(&self.inbox).chunks = Some(tx);
        lock(&self.snap).download = Some(DownloadState { id, total: size, active: true, ..Default::default() });
        let (sender, inbox, snap, busy, cancel) = (self.sender.clone(), self.inbox.clone(), self.snap.clone(), self.busy.clone(), self.cancel.clone());
        std::thread::Builder::new()
            .name("log-download".into())
            .spawn(move || {
                let request = |ofs: u32| {
                    sender.send(&MavMessage::LOG_REQUEST_DATA(LOG_REQUEST_DATA_DATA { ofs, count: size - ofs, id, target_system: t.system_id, target_component: t.component_id }))
                };
                let progress = |received: u32, rate: u32| {
                    if let Some(d) = lock(&snap).download.as_mut() {
                        d.received = received;
                        d.rate = rate;
                    }
                };
                let result = (|| -> Result<Vec<u8>, String> {
                    let mut buf: Vec<u8> = Vec::with_capacity(size as usize);
                    let mut next = 0u32;
                    request(0)?;
                    let mut last_progress = Instant::now();
                    let mut stalls = 0;
                    let (mut rate_t, mut rate_b, mut rate) = (Instant::now(), 0u32, 0u32);
                    while (next as usize) < size as usize {
                        if cancel.load(Ordering::Acquire) {
                            return Err("Cancelled".into());
                        }
                        match rx.recv_timeout(Duration::from_millis(200)) {
                            Ok(c) if c.id == id && c.ofs == next => {
                                if c.data.is_empty() {
                                    return Err("the vehicle ended the log early".into());
                                }
                                next += c.data.len() as u32;
                                buf.extend_from_slice(&c.data);
                                last_progress = Instant::now();
                                stalls = 0;
                                if rate_t.elapsed() >= Duration::from_secs(1) {
                                    rate = ((next - rate_b) as f32 / rate_t.elapsed().as_secs_f32()) as u32;
                                    rate_t = Instant::now();
                                    rate_b = next;
                                }
                                progress(next, rate);
                            }
                            // Out-of-order (after a lost chunk) or another log: wait for the re-request.
                            Ok(_) => {}
                            Err(RecvTimeoutError::Timeout) => {}
                            Err(RecvTimeoutError::Disconnected) => return Err("link closed".into()),
                        }
                        if last_progress.elapsed() >= STALL {
                            stalls += 1;
                            if stalls > MAX_STALLS {
                                return Err("the vehicle stopped sending data (is it armed? logs can't be read while flying)".into());
                            }
                            request(next)?;
                            last_progress = Instant::now();
                        }
                    }
                    buf.truncate(size as usize);
                    Ok(buf)
                })();
                lock(&inbox).chunks = None;
                let _ = sender.send(&MavMessage::LOG_REQUEST_END(LOG_REQUEST_END_DATA { target_system: t.system_id, target_component: t.component_id }));
                let outcome = result.and_then(|bytes| sink(bytes));
                if let Some(d) = lock(&snap).download.as_mut() {
                    d.active = false;
                    d.done = outcome.is_ok();
                    d.error = outcome.err();
                }
                busy.store(false, Ordering::Release);
            })
            .map_err(|e| e.to_string())?;
        Ok(())
    }

    /// Erases every log on the vehicle.
    pub fn erase_all(&self) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        if lock(&self.snap).download.as_ref().is_some_and(|d| d.active) || self.busy.load(Ordering::Acquire) {
            return Err("wait for the running log operation to finish".into());
        }
        self.sender.send(&MavMessage::LOG_ERASE(LOG_ERASE_DATA { target_system: t.system_id, target_component: t.component_id }))?;
        let mut s = lock(&self.snap);
        s.entries.clear();
        s.download = None;
        s.listed = false;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, Target, VehicleClass};
    use mavlink::ardupilotmega::{LOG_DATA_DATA, LOG_ENTRY_DATA};
    use std::sync::OnceLock;

    fn pattern(i: usize) -> u8 {
        (i.wrapping_mul(31) ^ (i >> 7)) as u8
    }

    /// A vehicle with one log; drops the 5th chunk of the first pass to exercise re-requests.
    struct FakeVehicle {
        sink: OnceLock<crate::core::mavlink::link::MessageSink>,
        size: u32,
        dropped: AtomicBool,
        requests: Mutex<Vec<u32>>,
    }
    impl MavSender for FakeVehicle {
        fn send(&self, msg: &MavMessage) -> Result<(), String> {
            let h = MavHeader::default();
            let sink = self.sink.get().unwrap().clone();
            match msg {
                MavMessage::LOG_REQUEST_LIST(_) => {
                    for id in 1..=2u16 {
                        sink(&h, &MavMessage::LOG_ENTRY(LOG_ENTRY_DATA { id, num_logs: 2, last_log_num: 2, time_utc: 1_700_000_000 + id as u32, size: if id == 1 { self.size } else { 10 } }));
                    }
                }
                MavMessage::LOG_REQUEST_DATA(r) => {
                    self.requests.lock().unwrap().push(r.ofs);
                    let end = r.ofs + r.count;
                    let mut ofs = r.ofs;
                    let mut n = 0;
                    while ofs < end {
                        let c = ((end - ofs) as usize).min(CHUNK);
                        n += 1;
                        let skip = r.ofs == 0 && n == 5 && !self.dropped.swap(true, Ordering::SeqCst);
                        if !skip {
                            let mut data = [0u8; 90];
                            for k in 0..c {
                                data[k] = pattern(ofs as usize + k);
                            }
                            sink(&h, &MavMessage::LOG_DATA(LOG_DATA_DATA { ofs, id: r.id, count: c as u8, data }));
                        }
                        ofs += c as u32;
                    }
                }
                _ => {}
            }
            Ok(())
        }
    }

    fn setup(size: u32) -> (LogService, Arc<FakeVehicle>) {
        let router = MessageRouter::new();
        let fake = Arc::new(FakeVehicle { sink: OnceLock::new(), size, dropped: AtomicBool::new(false), requests: Mutex::new(vec![]) });
        let _ = fake.sink.set(router.sink());
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        let svc = LogService::start(fake.clone(), &router, target);
        // keep the router alive for the subscription
        std::mem::forget(router);
        (svc, fake)
    }

    fn wait(svc: &LogService, f: impl Fn(&LogSnapshot) -> bool) -> LogSnapshot {
        let end = Instant::now() + Duration::from_secs(15);
        loop {
            let s = svc.snapshot();
            if f(&s) {
                return s;
            }
            assert!(Instant::now() < end, "timeout: {s:?}");
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    #[test]
    fn lists_logs() {
        let (svc, _f) = setup(1000);
        svc.list().unwrap();
        let s = wait(&svc, |s| s.listed);
        assert_eq!(s.entries.len(), 2);
        assert_eq!(s.entries[0], LogEntryInfo { id: 1, time_utc: 1_700_000_001, size: 1000 });
    }

    #[test]
    fn downloads_and_recovers_from_a_lost_chunk() {
        let (svc, fake) = setup(5000);
        svc.list().unwrap();
        wait(&svc, |s| s.listed);
        let got = Arc::new(Mutex::new(Vec::new()));
        let g2 = got.clone();
        svc.download(1, Box::new(move |b| { *g2.lock().unwrap() = b; Ok(()) })).unwrap();
        let s = wait(&svc, |s| s.download.as_ref().is_some_and(|d| !d.active));
        assert!(s.download.as_ref().unwrap().done, "{s:?}");
        let bytes = got.lock().unwrap().clone();
        assert_eq!(bytes.len(), 5000);
        assert!(bytes.iter().enumerate().all(|(i, b)| *b == pattern(i)));
        // The lost chunk (offset 4*90 = 360) forced a second request from there.
        assert!(fake.requests.lock().unwrap().contains(&360), "{:?}", fake.requests.lock().unwrap());
    }

    #[test]
    fn cancel_stops_download() {
        let (svc, _f) = setup(5000);
        svc.list().unwrap();
        wait(&svc, |s| s.listed);
        // Make the sink irrelevant: cancel immediately after starting.
        svc.download(1, Box::new(|_| Ok(()))).unwrap();
        svc.cancel();
        let s = wait(&svc, |s| s.download.as_ref().is_some_and(|d| !d.active));
        let d = s.download.unwrap();
        assert!(d.done || d.error.as_deref() == Some("Cancelled"));
    }
}

/// Protocol-neutral onboard-log boundary used by the UI shell. `LogService` is the MAVLink implementation.
pub trait LogClient: Send {
    fn snapshot(&self) -> LogSnapshot;
    fn cancel(&self);
    fn list(&self) -> Result<(), String>;
    fn download(&self, id: u16, sink: Box<dyn FnOnce(Vec<u8>) -> Result<(), String> + Send>) -> Result<(), String>;
    fn erase_all(&self) -> Result<(), String>;
}

impl LogClient for LogService {
    fn snapshot(&self) -> LogSnapshot {
        LogService::snapshot(self)
    }
    fn cancel(&self) {
        LogService::cancel(self)
    }
    fn list(&self) -> Result<(), String> {
        LogService::list(self)
    }
    fn download(&self, id: u16, sink: Box<dyn FnOnce(Vec<u8>) -> Result<(), String> + Send>) -> Result<(), String> {
        LogService::download(self, id, sink)
    }
    fn erase_all(&self) -> Result<(), String> {
        LogService::erase_all(self)
    }
}
