//! MAVLink FTP (MAVFTP): browse, download, upload and delete files on the autopilot's storage
//! (SD card logs, scripts, terrain, `@PARAM`, `@SYS`).
//!
//! Wire format: a `FILE_TRANSFER_PROTOCOL` message carries a 251-byte payload
//! `seq u16 | session u8 | opcode u8 | size u8 | req_opcode u8 | burst u8 | pad u8 | offset u32 | data[239]`.
//! Every request is answered by an ACK (opcode 128) or NAK (129) whose `seq` is the request's + 1.
//! Requests are retried when a reply is lost, and replies that are not for the current request
//! (late duplicates) are ignored, so UDP and radio links are safe.
//!
//! Operations are blocking and one-at-a-time; run them on a worker thread.
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use mavlink::ardupilotmega::FILE_TRANSFER_PROTOCOL_DATA;
use serde::Serialize;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const MAX_DATA: usize = 239;
const HEADER: usize = 12;
const REPLY_TIMEOUT: Duration = Duration::from_millis(700);
const TRIES: u32 = 4;

mod op {
    pub const TERMINATE: u8 = 1;
    pub const LIST: u8 = 3;
    pub const OPEN_RO: u8 = 4;
    pub const READ: u8 = 5;
    pub const BURST_READ: u8 = 15;
    pub const CREATE: u8 = 6;
    pub const WRITE: u8 = 7;
    pub const REMOVE_FILE: u8 = 8;
    pub const MKDIR: u8 = 9;
    pub const RMDIR: u8 = 10;
    pub const ACK: u8 = 128;
    pub const NAK: u8 = 129;
}

const NAK_EOF: u8 = 6;
const UNSUPPORTED: &str = "burst reads are not supported";

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct FtpEntry {
    pub name: String,
    pub is_dir: bool,
    pub size: u32,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct FtpProgress {
    pub busy: bool,
    /// "list", "download", "upload", ...
    pub op: String,
    pub path: String,
    pub done: u32,
    pub total: u32,
    pub error: Option<String>,
}

#[derive(Clone, Debug)]
struct Packet {
    seq: u16,
    session: u8,
    opcode: u8,
    size: u8,
    req_opcode: u8,
    /// Set on the last packet of a burst.
    burst_done: bool,
    offset: u32,
    data: Vec<u8>,
}

impl Packet {
    fn encode(&self) -> [u8; 251] {
        let mut b = [0u8; 251];
        b[0..2].copy_from_slice(&self.seq.to_le_bytes());
        b[2] = self.session;
        b[3] = self.opcode;
        b[4] = self.size;
        b[5] = self.req_opcode;
        b[6] = self.burst_done as u8;
        b[8..12].copy_from_slice(&self.offset.to_le_bytes());
        let n = self.data.len().min(MAX_DATA);
        b[HEADER..HEADER + n].copy_from_slice(&self.data[..n]);
        b
    }
    fn decode(b: &[u8; 251]) -> Packet {
        let size = b[4];
        let n = (size as usize).min(MAX_DATA);
        Packet {
            seq: u16::from_le_bytes([b[0], b[1]]),
            session: b[2],
            opcode: b[3],
            size,
            req_opcode: b[5],
            burst_done: b[6] != 0,
            offset: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            data: b[HEADER..HEADER + n].to_vec(),
        }
    }
}

fn nak_text(p: &Packet) -> String {
    let code = p.data.first().copied().unwrap_or(1);
    match code {
        2 => format!("the vehicle reported an error (errno {})", p.data.get(1).copied().unwrap_or(0)),
        3 => "invalid request size".into(),
        4 => "invalid session".into(),
        5 => "the vehicle has no free file sessions: try again".into(),
        7 => "this vehicle does not support that file command".into(),
        8 => "that file already exists".into(),
        9 => "that file is protected".into(),
        10 => "file not found".into(),
        _ => "the vehicle refused the request".into(),
    }
}

/// Parses a directory listing reply: `Dname`, `Fname\tsize` and `Sname` entries, NUL separated.
fn parse_listing(data: &[u8]) -> Vec<FtpEntry> {
    data.split(|&b| b == 0)
        .filter(|s| !s.is_empty())
        .filter_map(|s| {
            let text = String::from_utf8_lossy(&s[1..]).into_owned();
            match s[0] {
                b'D' => Some(FtpEntry { name: text, is_dir: true, size: 0 }),
                b'F' => {
                    let (name, size) = text.split_once('\t').unwrap_or((&text, "0"));
                    Some(FtpEntry { name: name.to_string(), is_dir: false, size: size.trim().parse().unwrap_or(0) })
                }
                _ => None, // 'S' = skipped, unknown kinds: ignore
            }
        })
        .collect()
}

pub struct FtpService {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    replies: Mutex<Receiver<Packet>>,
    seq: Mutex<u16>,
    busy: AtomicBool,
    cancel: AtomicBool,
    progress: Mutex<FtpProgress>,
    _sub: Subscription,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Clears `busy` however the operation ends.
struct Busy<'a>(&'a FtpService);
impl Drop for Busy<'_> {
    fn drop(&mut self) {
        lock(&self.0.progress).busy = false;
        self.0.busy.store(false, Ordering::Release);
    }
}

impl FtpService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> Self {
        let (tx, rx): (Sender<Packet>, Receiver<Packet>) = mpsc::channel();
        let tx = Mutex::new(tx);
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, m: &MavMessage| {
            if let MavMessage::FILE_TRANSFER_PROTOCOL(d) = m {
                let p = Packet::decode(&d.payload);
                if p.opcode == op::ACK || p.opcode == op::NAK {
                    let _ = lock(&tx).send(p);
                }
            }
        }));
        Self {
            sender,
            target,
            replies: Mutex::new(rx),
            seq: Mutex::new(0),
            busy: AtomicBool::new(false),
            cancel: AtomicBool::new(false),
            progress: Mutex::new(FtpProgress::default()),
            _sub: sub,
        }
    }

    pub fn progress(&self) -> FtpProgress {
        lock(&self.progress).clone()
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Release);
    }

    fn begin(&self, what: &str, path: &str) -> Result<Busy<'_>, String> {
        if self.busy.swap(true, Ordering::AcqRel) {
            return Err("another file operation is running".into());
        }
        self.cancel.store(false, Ordering::Release);
        *lock(&self.progress) = FtpProgress { busy: true, op: what.into(), path: path.into(), ..Default::default() };
        Ok(Busy(self))
    }

    fn fail<T>(&self, e: String) -> Result<T, String> {
        lock(&self.progress).error = Some(e.clone());
        Err(e)
    }

    /// Sends one request and waits for its answer, repeating the request if it is lost.
    fn call(&self, opcode: u8, session: u8, offset: u32, size: u8, data: &[u8]) -> Result<Packet, String> {
        let t = (self.target)().ok_or("no vehicle")?;
        let rx = lock(&self.replies);
        while rx.try_recv().is_ok() {} // late answers to earlier requests
        let seq = {
            let mut s = lock(&self.seq);
            *s = s.wrapping_add(1);
            *s
        };
        let req = Packet { seq, session, opcode, size, req_opcode: 0, burst_done: false, offset, data: data.to_vec() };
        for _ in 0..TRIES {
            self.sender.send(&MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA {
                target_network: 0,
                target_system: t.system_id,
                target_component: t.component_id,
                payload: req.encode(),
            }))?;
            let deadline = Instant::now() + REPLY_TIMEOUT;
            loop {
                if self.cancel.load(Ordering::Acquire) {
                    return Err("cancelled".into());
                }
                let left = deadline.saturating_duration_since(Instant::now());
                match rx.recv_timeout(left.min(Duration::from_millis(100))) {
                    Ok(p) if p.seq == seq.wrapping_add(1) && p.req_opcode == opcode => return Ok(p),
                    Ok(_) => {}
                    Err(RecvTimeoutError::Timeout) if Instant::now() < deadline => {}
                    Err(RecvTimeoutError::Timeout) => break,
                    Err(RecvTimeoutError::Disconnected) => return Err("link closed".into()),
                }
            }
        }
        Err("the vehicle did not answer (does it support file transfer on this link?)".into())
    }

    /// `call` that turns a NAK into an error (except `allow_eof`, returned as `None`).
    fn ok(&self, opcode: u8, session: u8, offset: u32, size: u8, data: &[u8], allow_eof: bool) -> Result<Option<Packet>, String> {
        let p = self.call(opcode, session, offset, size, data)?;
        if p.opcode == op::ACK {
            return Ok(Some(p));
        }
        if allow_eof && p.data.first() == Some(&NAK_EOF) {
            return Ok(None);
        }
        Err(nak_text(&p))
    }

    pub fn list(&self, dir: &str) -> Result<Vec<FtpEntry>, String> {
        let _g = self.begin("list", dir)?;
        let run = || -> Result<Vec<FtpEntry>, String> {
            let path = dir.as_bytes();
            if path.len() > MAX_DATA {
                return Err("path too long".into());
            }
            let mut all: Vec<FtpEntry> = Vec::new();
            let mut index = 0u32;
            loop {
                match self.ok(op::LIST, 0, index, path.len() as u8, path, true)? {
                    None => break,
                    Some(p) => {
                        let got = parse_listing(&p.data);
                        // The offset counts entries (including skipped ones), so count raw items.
                        let raw = p.data.split(|&b| b == 0).filter(|s| !s.is_empty()).count() as u32;
                        if raw == 0 {
                            break;
                        }
                        index += raw;
                        all.extend(got);
                        lock(&self.progress).done = all.len() as u32;
                    }
                }
                if all.len() > 20_000 {
                    return Err("that folder has too many entries".into());
                }
            }
            all.retain(|e| e.name != "." && e.name != "..");
            all.sort_by(|a, b| b.is_dir.cmp(&a.is_dir).then_with(|| a.name.to_lowercase().cmp(&b.name.to_lowercase())));
            Ok(all)
        };
        run().or_else(|e| self.fail(e))
    }

    /// Downloads `path`. Returns the whole file.
    pub fn read(&self, path: &str) -> Result<Vec<u8>, String> {
        let _g = self.begin("download", path)?;
        let run = || -> Result<Vec<u8>, String> {
            if path.len() > MAX_DATA {
                return Err("path too long".into());
            }
            let open = self.ok(op::OPEN_RO, 0, 0, path.len() as u8, path.as_bytes(), false)?.ok_or("open failed")?;
            let session = open.session;
            let total = if open.data.len() >= 4 { u32::from_le_bytes([open.data[0], open.data[1], open.data[2], open.data[3]]) } else { 0 };
            lock(&self.progress).total = total;
            let mut out: Vec<u8> = Vec::with_capacity(total as usize);
            let mut burst = true;
            let result = (|| -> Result<(), String> {
                loop {
                    if total > 0 && out.len() as u32 >= total {
                        return Ok(());
                    }
                    if burst {
                        match self.burst(session, &mut out) {
                            Ok(true) => return Ok(()),
                            Ok(false) => continue,
                            Err(e) if e == UNSUPPORTED => burst = false, // an old firmware: one request per chunk
                            Err(e) => return Err(e),
                        }
                        continue;
                    }
                    match self.ok(op::READ, session, out.len() as u32, MAX_DATA as u8, &[], true)? {
                        None => return Ok(()),
                        Some(p) if p.data.is_empty() => return Ok(()),
                        Some(p) => {
                            if p.offset != out.len() as u32 {
                                return Err("the vehicle answered with the wrong part of the file".into());
                            }
                            out.extend_from_slice(&p.data);
                            lock(&self.progress).done = out.len() as u32;
                        }
                    }
                }
            })();
            let _ = self.call(op::TERMINATE, session, 0, 0, &[]);
            result.map(|_| out)
        };
        run().or_else(|e| self.fail(e))
    }

    /// One burst: a single request makes the vehicle stream many packets. Appends the ones that
    /// arrive in order (a lost packet ends the useful part; the next burst restarts from there).
    /// `Ok(true)` = end of file.
    fn burst(&self, session: u8, out: &mut Vec<u8>) -> Result<bool, String> {
        let t = (self.target)().ok_or("no vehicle")?;
        let rx = lock(&self.replies);
        while rx.try_recv().is_ok() {}
        let seq = {
            let mut s = lock(&self.seq);
            *s = s.wrapping_add(1);
            *s
        };
        let req = Packet { seq, session, opcode: op::BURST_READ, size: MAX_DATA as u8, req_opcode: 0, burst_done: false, offset: out.len() as u32, data: vec![] };
        for _ in 0..TRIES {
            self.sender.send(&MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA { target_network: 0, target_system: t.system_id, target_component: t.component_id, payload: req.encode() }))?;
            let mut last = Instant::now();
            let mut progressed = false;
            loop {
                if self.cancel.load(Ordering::Acquire) {
                    return Err("cancelled".into());
                }
                match rx.recv_timeout(Duration::from_millis(100)) {
                    Ok(p) if p.req_opcode == op::BURST_READ && p.session == session => {
                        last = Instant::now();
                        if p.opcode == op::NAK {
                            if p.data.first() == Some(&NAK_EOF) {
                                return Ok(true);
                            }
                            return Err(if p.data.first() == Some(&7) { UNSUPPORTED.to_string() } else { nak_text(&p) });
                        }
                        if p.offset == out.len() as u32 && !p.data.is_empty() {
                            out.extend_from_slice(&p.data);
                            progressed = true;
                            lock(&self.progress).done = out.len() as u32;
                        }
                        if p.burst_done {
                            return Ok(false);
                        }
                    }
                    Ok(_) => {}
                    Err(RecvTimeoutError::Timeout) => {
                        if last.elapsed() > REPLY_TIMEOUT {
                            break;
                        }
                    }
                    Err(RecvTimeoutError::Disconnected) => return Err("link closed".into()),
                }
            }
            if progressed {
                return Ok(false); // the burst stalled after some data: ask again from where we are
            }
        }
        Err("the vehicle stopped answering during the download".into())
    }

    /// Creates (or truncates) `path` and writes `data` to it.
    pub fn write(&self, path: &str, data: &[u8]) -> Result<(), String> {
        let _g = self.begin("upload", path)?;
        let run = || -> Result<(), String> {
            if path.len() > MAX_DATA {
                return Err("path too long".into());
            }
            lock(&self.progress).total = data.len() as u32;
            let open = self.ok(op::CREATE, 0, 0, path.len() as u8, path.as_bytes(), false)?.ok_or("create failed")?;
            let session = open.session;
            let result = (|| -> Result<(), String> {
                for (i, chunk) in data.chunks(MAX_DATA).enumerate() {
                    let ofs = (i * MAX_DATA) as u32;
                    self.ok(op::WRITE, session, ofs, chunk.len() as u8, chunk, false)?;
                    lock(&self.progress).done = ofs + chunk.len() as u32;
                }
                Ok(())
            })();
            let _ = self.call(op::TERMINATE, session, 0, 0, &[]);
            result
        };
        run().or_else(|e| self.fail(e))
    }

    fn path_op(&self, what: &str, opcode: u8, path: &str) -> Result<(), String> {
        let _g = self.begin(what, path)?;
        if path.is_empty() || path.len() > MAX_DATA {
            return self.fail("bad path".into());
        }
        self.ok(opcode, 0, 0, path.len() as u8, path.as_bytes(), false).map(|_| ()).or_else(|e| self.fail(e))
    }
    pub fn remove(&self, path: &str) -> Result<(), String> {
        self.path_op("delete", op::REMOVE_FILE, path)
    }
    pub fn mkdir(&self, path: &str) -> Result<(), String> {
        self.path_op("mkdir", op::MKDIR, path)
    }
    pub fn rmdir(&self, path: &str) -> Result<(), String> {
        self.path_op("rmdir", op::RMDIR, path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// An in-process vehicle that speaks the FTP side of the protocol, optionally losing replies.
    struct Fake {
        router: Arc<MessageRouter>,
        files: Mutex<HashMap<String, Vec<u8>>>,
        dirs: Mutex<Vec<String>>,
        open: Mutex<HashMap<u8, (String, bool)>>,
        drop_every: u32,
        count: Mutex<u32>,
        /// Packets per burst; 0 = this "firmware" does not know burst reads.
        burst_len: usize,
        /// Lose the third packet of the first burst.
        gap_once: Mutex<bool>,
        bursts: Mutex<u32>,
    }
    impl Fake {
        fn reply(&self, req: &Packet, opcode: u8, size: u8, data: &[u8], session: u8, offset: u32) {
            let r = Packet { seq: req.seq.wrapping_add(1), session, opcode, size, req_opcode: req.opcode, burst_done: false, offset, data: data.to_vec() };
            let m = MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA { target_network: 0, target_system: 255, target_component: 0, payload: r.encode() });
            (self.router.sink())(&MavHeader::default(), &m);
        }
        fn nak(&self, req: &Packet, code: u8) {
            self.reply(req, op::NAK, 1, &[code], req.session, 0);
        }
    }
    impl MavSender for Fake {
        fn send(&self, msg: &MavMessage) -> Result<(), String> {
            let MavMessage::FILE_TRANSFER_PROTOCOL(d) = msg else { return Ok(()) };
            let req = Packet::decode(&d.payload);
            {
                let mut c = self.count.lock().unwrap();
                *c += 1;
                if self.drop_every > 0 && *c % self.drop_every == 0 {
                    return Ok(()); // the reply is lost: the client must repeat the request
                }
            }
            let path = String::from_utf8_lossy(&req.data).into_owned();
            match req.opcode {
                op::LIST => {
                    let files = self.files.lock().unwrap();
                    let dirs = self.dirs.lock().unwrap();
                    let mut items: Vec<String> = dirs.iter().filter(|d| d.starts_with(&format!("{}/", path.trim_end_matches('/')))).map(|d| format!("D{}", d.rsplit('/').next().unwrap())).collect();
                    let mut names: Vec<_> = files.iter().filter(|(k, _)| k.rsplit_once('/').is_some_and(|(p, _)| p == path.trim_end_matches('/'))).collect();
                    names.sort();
                    items.extend(names.iter().map(|(k, v)| format!("F{}\t{}", k.rsplit('/').next().unwrap(), v.len())));
                    let start = req.offset as usize;
                    if start >= items.len() {
                        return Ok(self.nak(&req, NAK_EOF));
                    }
                    let mut buf = Vec::new();
                    for it in &items[start..] {
                        if buf.len() + it.len() + 1 > MAX_DATA {
                            break;
                        }
                        buf.extend_from_slice(it.as_bytes());
                        buf.push(0);
                    }
                    self.reply(&req, op::ACK, buf.len() as u8, &buf, 0, 0);
                }
                op::OPEN_RO => match self.files.lock().unwrap().get(&path) {
                    Some(f) => {
                        self.open.lock().unwrap().insert(7, (path.clone(), false));
                        self.reply(&req, op::ACK, 4, &(f.len() as u32).to_le_bytes(), 7, 0)
                    }
                    None => self.nak(&req, 10),
                },
                op::READ => {
                    let open = self.open.lock().unwrap();
                    let Some((p, _)) = open.get(&req.session) else { return Ok(self.nak(&req, 4)) };
                    let f = &self.files.lock().unwrap()[p];
                    let ofs = req.offset as usize;
                    if ofs >= f.len() {
                        return Ok(self.nak(&req, NAK_EOF));
                    }
                    let end = (ofs + req.size as usize).min(f.len());
                    self.reply(&req, op::ACK, (end - ofs) as u8, &f[ofs..end], req.session, req.offset);
                }
                op::BURST_READ => {
                    if self.burst_len == 0 {
                        return Ok(self.nak(&req, 7));
                    }
                    *self.bursts.lock().unwrap() += 1;
                    let open = self.open.lock().unwrap();
                    let Some((p, _)) = open.get(&req.session) else { return Ok(self.nak(&req, 4)) };
                    let f = self.files.lock().unwrap()[p].clone();
                    let mut ofs = req.offset as usize;
                    if ofs >= f.len() {
                        return Ok(self.nak(&req, NAK_EOF));
                    }
                    let lose = std::mem::replace(&mut *self.gap_once.lock().unwrap(), false);
                    for i in 0..self.burst_len {
                        if ofs >= f.len() {
                            break;
                        }
                        let end = (ofs + MAX_DATA).min(f.len());
                        if !(lose && i == 2) {
                            let last = i == self.burst_len - 1 || end == f.len();
                            let pk = Packet { seq: req.seq.wrapping_add(1 + i as u16), session: req.session, opcode: op::ACK, size: (end - ofs) as u8, req_opcode: op::BURST_READ, burst_done: last, offset: ofs as u32, data: f[ofs..end].to_vec() };
                            let m = MavMessage::FILE_TRANSFER_PROTOCOL(FILE_TRANSFER_PROTOCOL_DATA { target_network: 0, target_system: 255, target_component: 0, payload: pk.encode() });
                            (self.router.sink())(&MavHeader::default(), &m);
                        }
                        ofs = end;
                    }
                }
                op::CREATE => {
                    self.files.lock().unwrap().insert(path.clone(), Vec::new());
                    self.open.lock().unwrap().insert(9, (path, true));
                    self.reply(&req, op::ACK, 0, &[], 9, 0);
                }
                op::WRITE => {
                    let open = self.open.lock().unwrap();
                    let Some((p, true)) = open.get(&req.session) else { return Ok(self.nak(&req, 4)) };
                    let mut files = self.files.lock().unwrap();
                    let f = files.get_mut(p).unwrap();
                    if f.len() < req.offset as usize {
                        return Ok(self.nak(&req, 1));
                    }
                    f.truncate(req.offset as usize);
                    f.extend_from_slice(&req.data);
                    self.reply(&req, op::ACK, 0, &[], req.session, req.offset);
                }
                op::REMOVE_FILE => {
                    if self.files.lock().unwrap().remove(&path).is_some() { self.reply(&req, op::ACK, 0, &[], 0, 0) } else { self.nak(&req, 10) }
                }
                op::MKDIR => {
                    self.dirs.lock().unwrap().push(path);
                    self.reply(&req, op::ACK, 0, &[], 0, 0);
                }
                op::TERMINATE => {
                    self.open.lock().unwrap().remove(&req.session);
                    self.reply(&req, op::ACK, 0, &[], 0, 0);
                }
                _ => self.nak(&req, 7),
            }
            Ok(())
        }
    }

    fn setup(drop_every: u32) -> (FtpService, Arc<Fake>) {
        setup_with(drop_every, 0, false)
    }

    fn setup_with(drop_every: u32, burst_len: usize, gap: bool) -> (FtpService, Arc<Fake>) {
        let router = Arc::new(MessageRouter::new());
        let fake = Arc::new(Fake { router: router.clone(), files: Default::default(), dirs: Default::default(), open: Default::default(), drop_every, count: Default::default(), burst_len, gap_once: Mutex::new(gap), bursts: Default::default() });
        let target: TargetFn = Arc::new(|| Some(crate::core::mavlink::Target { system_id: 1, component_id: 1, autopilot: crate::core::mavlink::Autopilot::ArduPilot, class: crate::core::mavlink::VehicleClass::Copter }));
        let svc = FtpService::start(fake.clone(), &router, target);
        // keep the router alive for the subscription's lifetime
        std::mem::forget(router);
        (svc, fake)
    }

    fn blob(n: usize) -> Vec<u8> {
        (0..n).map(|i| (i * 31 % 251) as u8).collect()
    }

    #[test]
    fn packet_round_trips() {
        let p = Packet { seq: 513, session: 3, opcode: 5, size: 3, req_opcode: 4, burst_done: true, offset: 0x01020304, data: vec![9, 8, 7] };
        let q = Packet::decode(&p.encode());
        assert_eq!((q.seq, q.session, q.opcode, q.size, q.req_opcode, q.burst_done, q.offset, q.data), (513, 3, 5, 3, 4, true, 0x01020304, vec![9, 8, 7]));
    }

    #[test]
    fn listing_parses_files_dirs_and_skips() {
        let l = parse_listing(b"Dlogs\0Fa.txt\t120\0Sskipped\0Fb\t7\0");
        assert_eq!(l.len(), 3);
        assert!(l[0].is_dir && l[0].name == "logs");
        assert_eq!((l[1].name.as_str(), l[1].size), ("a.txt", 120));
        assert_eq!(l[2].size, 7);
    }

    #[test]
    fn downloads_a_multi_chunk_file_exactly() {
        let (svc, fake) = setup(0);
        let data = blob(239 * 5 + 17);
        fake.files.lock().unwrap().insert("/APM/big.bin".into(), data.clone());
        assert_eq!(svc.read("/APM/big.bin").unwrap(), data);
        assert!(!svc.progress().busy);
        assert_eq!(svc.progress().done as usize, data.len());
    }

    #[test]
    fn burst_download_is_exact_and_uses_few_requests() {
        let (svc, fake) = setup_with(0, 16, false);
        let data = blob(239 * 100 + 5);
        fake.files.lock().unwrap().insert("/big".into(), data.clone());
        assert_eq!(svc.read("/big").unwrap(), data);
        let n = *fake.bursts.lock().unwrap();
        assert!((6..=8).contains(&n), "101 chunks at 16 per burst need about 7 requests, got {n}");
    }

    #[test]
    fn burst_download_recovers_from_a_lost_packet() {
        let (svc, fake) = setup_with(0, 8, true);
        let data = blob(239 * 30);
        fake.files.lock().unwrap().insert("/g".into(), data.clone());
        assert_eq!(svc.read("/g").unwrap(), data, "a gap must be re-requested, never skipped");
    }

    #[test]
    fn burst_download_with_lossy_link_and_exact_multiple_of_the_chunk() {
        let (svc, fake) = setup_with(5, 8, false);
        let data = blob(239 * 12);
        fake.files.lock().unwrap().insert("/h".into(), data.clone());
        assert_eq!(svc.read("/h").unwrap(), data);
    }

    #[test]
    fn download_survives_lost_replies() {
        let (svc, fake) = setup(3); // every third reply is lost
        let data = blob(2000);
        fake.files.lock().unwrap().insert("/f".into(), data.clone());
        assert_eq!(svc.read("/f").unwrap(), data);
    }

    #[test]
    fn upload_then_download_matches_and_empty_file_works() {
        let (svc, fake) = setup(0);
        let data = blob(1000);
        svc.write("/APM/scripts/a.lua", &data).unwrap();
        assert_eq!(fake.files.lock().unwrap()["/APM/scripts/a.lua"], data);
        assert_eq!(svc.read("/APM/scripts/a.lua").unwrap(), data);
        svc.write("/empty", &[]).unwrap();
        assert!(svc.read("/empty").unwrap().is_empty());
    }

    #[test]
    fn missing_file_and_unknown_command_give_readable_errors() {
        let (svc, _f) = setup(0);
        assert_eq!(svc.read("/nope").unwrap_err(), "file not found");
        assert!(svc.progress().error.is_some());
        assert!(svc.remove("/nope").unwrap_err().contains("not found"));
        assert!(svc.rmdir("/x").unwrap_err().contains("does not support"));
        assert!(!svc.progress().busy, "busy flag must clear after an error");
    }

    #[test]
    fn lists_folders_in_pages_and_sorts_dirs_first() {
        let (svc, fake) = setup(0);
        for i in 0..40 {
            fake.files.lock().unwrap().insert(format!("/APM/LOGS/{i:08}.BIN"), vec![0; i]);
        }
        fake.dirs.lock().unwrap().push("/APM/LOGS/old".into());
        let l = svc.list("/APM/LOGS").unwrap();
        assert_eq!(l.len(), 41);
        assert!(l[0].is_dir && l[0].name == "old");
        assert_eq!(l[1].name, "00000000.BIN");
        assert_eq!(l[40].size, 39);
        assert!(svc.list("/APM/EMPTY").unwrap().is_empty());
    }

    #[test]
    fn no_answer_gives_up_with_a_clear_message() {
        let (svc, _f) = setup(1); // every reply is lost
        let t = Instant::now();
        let e = svc.remove("/x").unwrap_err();
        assert!(e.contains("did not answer"), "{e}");
        assert!(t.elapsed() < Duration::from_secs(5));
    }
}
