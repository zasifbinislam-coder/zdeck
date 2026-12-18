//! DroneCAN: discover the nodes on the autopilot's CAN bus, read their identity, and list, change
//! and save their parameters, all through the autopilot ("MAVCAN"), so it works on any link the
//! GCS already supports (USB, telemetry radio, UDP).
//!
//! How it works: `MAV_CMD_CAN_FORWARD` makes ArduPilot copy every frame of one CAN bus to us as
//! `CAN_FRAME` messages (it stops after 5 s, so the command is repeated every 2 s while enabled),
//! and `CAN_FRAME` messages we send are put on that bus. [`wire`] turns frames into transfers,
//! [`dsdl`] encodes the few data types we need. The GCS takes a node id of its own (126 or the
//! highest free one) to send service requests from.
//!
//! Blocking operations (`fetch_info`, `param_*`, `restart`...) wait for the node's answer and
//! repeat the request when it is lost; run them on a worker thread, not the UI thread.
pub mod dsdl;
pub mod wire;

use crate::core::mavlink::command::command_long;
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use dsdl::{NodeInfo, NodeParam, NodeStatus, ParamValue};
use mavlink::ardupilotmega::{MavCmd, CANFD_FRAME_DATA, CAN_FRAME_DATA};
use serde::Serialize;
use std::collections::{BTreeMap, HashMap};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use wire::{Assembler, FrameId, Kind, Transfer, EXTENDED_FLAG};

const FORWARD_EVERY: Duration = Duration::from_secs(2);
/// NodeStatus is broadcast at least every second; a node silent for longer is shown as offline.
const ONLINE_WITHIN: Duration = Duration::from_millis(3500);
const REPLY_TIMEOUT: Duration = Duration::from_millis(600);
const TRIES: u32 = 3;
const SERVICE_PRIORITY: u8 = 24;
const INFO_RETRY: Duration = Duration::from_secs(5);
/// Parameters are numbered from 0; real nodes have a few hundred at most.
const MAX_PARAMS: u16 = 4000;
/// Largest firmware image offered (a peripheral's flash is far smaller).
const MAX_IMAGE: usize = 4 << 20;
/// Marks an ArduPilot firmware image (`app_descriptor`); the bootloader refuses images without it.
const APP_DESCRIPTOR_MAGIC: [u8; 8] = [0x40, 0xa2, 0xe4, 0xf1, 0x64, 0x68, 0x91, 0x06];
/// What the node is told to fetch (it hands this path back in every `file.Read`).
const IMAGE_PATH: &str = "firmware.bin";

/// The `app_descriptor` ArduPilot builds into every firmware image (AP_CheckFirmware.h).
struct AppDescriptor {
    image_size: u32,
    board_id: u16,
}

impl AppDescriptor {
    /// Locates the marker and reads size and board id after it (sig 8, crc1 4, crc2 4, size 4, git 4,
    /// version 2, board id 2, little endian).
    fn find(image: &[u8]) -> Option<Self> {
        let at = image.windows(APP_DESCRIPTOR_MAGIC.len()).position(|w| w == APP_DESCRIPTOR_MAGIC)?;
        let d = image.get(at..at + 28)?;
        Some(Self { image_size: u32::from_le_bytes(d[16..20].try_into().ok()?), board_id: u16::from_le_bytes(d[26..28].try_into().ok()?) })
    }
}

/// How long each stage of a firmware update may take.
#[derive(Clone, Copy)]
struct Timing {
    /// The node did not answer BeginFirmwareUpdate (it may already have rebooted): wait this long for its first read.
    no_answer_grace: Duration,
    /// Time for the bootloader to start and ask for the first chunk.
    first_read: Duration,
    /// Silence between two reads that ends the update.
    idle: Duration,
    /// After the last chunk: time for the node to come back running the new firmware.
    finish: Duration,
}

impl Default for Timing {
    fn default() -> Self {
        Self { no_answer_grace: Duration::from_secs(4), first_read: Duration::from_secs(25), idle: Duration::from_secs(20), finish: Duration::from_secs(40) }
    }
}

/// The image being offered to a node, served through `file.Read`.
struct Serving {
    node: u8,
    image: Arc<Vec<u8>>,
    last_read: Option<Instant>,
    /// Highest byte offset handed out so far.
    sent: usize,
    reads: u32,
    /// The last (short) chunk has gone out.
    finished_at: Option<Instant>,
}

/// Progress of the latest firmware update, for the UI.
#[derive(Debug, Clone, Serialize)]
pub struct UpdateView {
    pub node: u8,
    pub total: u32,
    pub sent: u32,
    /// "starting", "sending", "finishing", "done" or "failed".
    pub phase: &'static str,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct NodeView {
    pub id: u8,
    /// The node talks CAN FD (its last NodeStatus came in FD frames).
    pub fd: bool,
    pub online: bool,
    pub age_ms: u64,
    pub status: NodeStatus,
    pub info: Option<NodeInfo>,
}

#[derive(Debug, Clone, Serialize)]
pub struct Listing {
    pub node: u8,
    pub done: u16,
}

#[derive(Debug, Clone, Serialize)]
pub struct Snapshot {
    pub enabled: bool,
    /// 1-based, as the autopilot numbers its CAN buses in `CAN_P1_...`/`CAN_P2_...`.
    pub bus: u8,
    /// The node id this GCS sends requests from.
    pub node_id: u8,
    pub frames: u64,
    pub nodes: Vec<NodeView>,
    pub listing: Option<Listing>,
    /// The latest firmware update (kept after it ends, until the next one starts).
    pub update: Option<UpdateView>,
}

struct NodeRec {
    /// Its last NodeStatus came in CAN FD frames: talk to it in FD (no tail-array optimization).
    fd: bool,
    status: NodeStatus,
    last_seen: Instant,
    info: Option<NodeInfo>,
    info_busy: bool,
    info_tried: Option<Instant>,
}

struct Waiter {
    source: u8,
    type_id: u8,
    transfer_id: u8,
    /// The answer's payload and whether it came in CAN FD frames.
    tx: Sender<(Vec<u8>, bool)>,
}

struct State {
    enabled: bool,
    bus: u8,
    node_id: u8,
    last_forward: Option<Instant>,
    frames: u64,
    nodes: BTreeMap<u8, NodeRec>,
    waiters: Vec<Waiter>,
    tids: HashMap<(u8, u8), u8>,
    listing: Option<Listing>,
    serving: Option<Serving>,
    update: Option<UpdateView>,
    /// A firmware update owns the service (claimed before anything else is checked).
    updating: bool,
    cancel_update: bool,
    timing: Timing,
}

struct Inner {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    state: Mutex<State>,
    stop: AtomicBool,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

pub struct DroneCanService {
    inner: Arc<Inner>,
    _sub: Subscription,
}

struct RawFrame {
    id: u32,
    bus: u8,
    data: Vec<u8>,
    fd: bool,
}

impl DroneCanService {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> Self {
        let inner = Arc::new(Inner {
            sender,
            target,
            state: Mutex::new(State {
                enabled: false,
                bus: 1,
                node_id: 126,
                last_forward: None,
                frames: 0,
                nodes: BTreeMap::new(),
                waiters: Vec::new(),
                tids: HashMap::new(),
                listing: None,
                serving: None,
                update: None,
                updating: false,
                cancel_update: false,
                timing: Timing::default(),
            }),
            stop: AtomicBool::new(false),
        });
        let (tx, rx) = mpsc::channel::<RawFrame>();
        let tx = Mutex::new(tx);
        // The router's callback must stay cheap: just hand the frame to the worker.
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, m: &MavMessage| {
            match m {
                MavMessage::CAN_FRAME(f) => {
                    let n = (f.len as usize).min(8);
                    let _ = lock(&tx).send(RawFrame { id: f.id, bus: f.bus, data: f.data[..n].to_vec(), fd: false });
                }
                MavMessage::CANFD_FRAME(f) => {
                    let n = (f.len as usize).min(64);
                    let _ = lock(&tx).send(RawFrame { id: f.id, bus: f.bus, data: f.data[..n].to_vec(), fd: true });
                }
                _ => {}
            }
        }));
        let worker = inner.clone();
        let _ = std::thread::Builder::new().name("gcs-dronecan".into()).spawn(move || {
            let mut asm = Assembler::new();
            while !worker.stop.load(Ordering::Acquire) {
                match rx.recv_timeout(Duration::from_millis(100)) {
                    Ok(f) => worker.on_frame(&mut asm, f),
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => break,
                }
                worker.keep_forwarding();
            }
        });
        Self { inner, _sub: sub }
    }

    /// Starts or stops watching `bus` (1 or 2). Stopping also asks the autopilot to stop forwarding.
    pub fn set_enabled(&self, enabled: bool, bus: u8) -> Result<(), String> {
        if !(1..=2).contains(&bus) {
            return Err("the autopilot has CAN bus 1 and 2".into());
        }
        {
            let mut s = lock(&self.inner.state);
            if s.updating {
                // Switching the bus off (or to the other one) would starve the node's file reads.
                return Err("a firmware update is running: cancel it first".into());
            }
            if enabled && (s.bus != bus || !s.enabled) {
                s.nodes.clear();
            }
            s.enabled = enabled;
            s.bus = bus;
            s.last_forward = None;
        }
        if enabled {
            self.inner.send_forward(bus)
        } else {
            self.inner.send_forward(0)
        }
    }

    pub fn snapshot(&self) -> Snapshot {
        let s = lock(&self.inner.state);
        let now = Instant::now();
        Snapshot {
            enabled: s.enabled,
            bus: s.bus,
            node_id: s.node_id,
            frames: s.frames,
            nodes: s
                .nodes
                .iter()
                .map(|(id, n)| {
                    let age = now.duration_since(n.last_seen);
                    NodeView { id: *id, fd: n.fd, online: age < ONLINE_WITHIN, age_ms: age.as_millis() as u64, status: n.status, info: n.info.clone() }
                })
                .collect(),
            listing: s.listing.clone(),
            update: s.update.clone(),
        }
    }

    /// Reads (and remembers) a node's name, versions and unique id.
    pub fn fetch_info(&self, node: u8) -> Result<NodeInfo, String> {
        self.inner.fetch_info(node)
    }

    /// One parameter by position; `None` past the last one.
    pub fn param_by_index(&self, node: u8, index: u16) -> Result<Option<NodeParam>, String> {
        let (r, fd) = self.inner.call(node, dsdl::GET_SET_ID, dsdl::GET_SET_SIG, &|tao| dsdl::encode_get_set_request(index, &ParamValue::Empty, "", tao))?;
        Ok(dsdl::decode_get_set_response(&r, !fd))
    }

    pub fn param_get(&self, node: u8, name: &str) -> Result<NodeParam, String> {
        let (r, fd) = self.inner.call(node, dsdl::GET_SET_ID, dsdl::GET_SET_SIG, &|tao| dsdl::encode_get_set_request(0, &ParamValue::Empty, name, tao))?;
        dsdl::decode_get_set_response(&r, !fd).ok_or_else(|| format!("node {node} has no parameter {name}"))
    }

    /// Writes a parameter and returns what the node now holds (it may clamp the value). The value's
    /// type must be the parameter's own (integer, real, boolean or string).
    pub fn param_set(&self, node: u8, name: &str, value: &ParamValue) -> Result<NodeParam, String> {
        if matches!(value, ParamValue::Empty) {
            return Err("nothing to write".into());
        }
        let (r, fd) = self.inner.call(node, dsdl::GET_SET_ID, dsdl::GET_SET_SIG, &|tao| dsdl::encode_get_set_request(0, value, name, tao))?;
        dsdl::decode_get_set_response(&r, !fd).ok_or_else(|| format!("node {node} has no parameter {name}"))
    }

    /// Reads every parameter of a node. Progress shows in [`Snapshot::listing`].
    pub fn param_list(&self, node: u8) -> Result<Vec<NodeParam>, String> {
        struct Clear<'a>(&'a Inner);
        impl Drop for Clear<'_> {
            fn drop(&mut self) {
                lock(&self.0.state).listing = None;
            }
        }
        let _clear = Clear(&self.inner);
        lock(&self.inner.state).listing = Some(Listing { node, done: 0 });
        let mut out = Vec::new();
        for index in 0..MAX_PARAMS {
            match self.param_by_index(node, index)? {
                Some(p) => out.push(p),
                None => break,
            }
            if let Some(l) = lock(&self.inner.state).listing.as_mut() {
                l.done = out.len() as u16;
            }
        }
        Ok(out)
    }

    /// Stores the node's parameters in its flash (`ExecuteOpcode` SAVE).
    pub fn save_params(&self, node: u8) -> Result<(), String> {
        let (r, _) = self.inner.call(node, dsdl::EXECUTE_OPCODE_ID, dsdl::EXECUTE_OPCODE_SIG, &|_| dsdl::encode_execute_opcode(0, 0))?;
        let (_, ok) = dsdl::decode_execute_opcode_response(&r);
        ok.then_some(()).ok_or_else(|| format!("node {node} refused to save its parameters"))
    }

    /// Puts new firmware on a peripheral: tells the node to start its bootloader (`BeginFirmwareUpdate`),
    /// then serves `image` to it through `file.Read` until the last chunk has gone out, then waits for the
    /// node to come back running. Blocks for the whole update (minutes on a slow link); progress is in
    /// [`Snapshot::update`] and [`DroneCanService::cancel_update`] stops it. The bootloader checks the
    /// image itself and keeps waiting for a good one if it refuses, so a failed update is recoverable.
    pub fn update_firmware(&self, node: u8, image: Vec<u8>) -> Result<(), String> {
        self.inner.update_firmware(node, image)
    }

    /// A firmware update is in progress (the link must not be torn down or the bus switched off).
    pub fn update_running(&self) -> bool {
        lock(&self.inner.state).updating
    }

    /// Stops a running firmware update (the node stays in its bootloader and can be updated again).
    pub fn cancel_update(&self) {
        lock(&self.inner.state).cancel_update = true;
    }

    /// Restarts a node (`RestartNode`). The request is sent once and never repeated: many nodes (AP_Periph
    /// among them) reboot on the spot and send no answer, and a repeat would restart them again. An
    /// answer, when there is one, is honoured: `ok = false` means the node refused.
    pub fn restart(&self, node: u8) -> Result<(), String> {
        match self.inner.call_once(node, dsdl::RESTART_NODE_ID, dsdl::RESTART_NODE_SIG, &|_| dsdl::encode_restart_request())? {
            Some((r, _)) if !dsdl::decode_restart_response(&r) => Err(format!("node {node} refused to restart")),
            _ => Ok(()),
        }
    }
}

impl Drop for DroneCanService {
    fn drop(&mut self) {
        self.inner.stop.store(true, Ordering::Release);
    }
}

impl Inner {
    fn send_forward(&self, bus_one_based: u8) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        self.sender.send(&command_long(t.system_id, t.component_id, MavCmd::MAV_CMD_CAN_FORWARD, [bus_one_based as f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    }

    /// Repeats `CAN_FORWARD` while enabled: the autopilot drops the forwarding after 5 s of silence.
    fn keep_forwarding(&self) {
        let bus = {
            let mut s = lock(&self.state);
            if !s.enabled || s.last_forward.is_some_and(|t| t.elapsed() < FORWARD_EVERY) {
                return;
            }
            s.last_forward = Some(Instant::now());
            s.bus
        };
        let _ = self.send_forward(bus);
    }

    fn on_frame(self: &Arc<Self>, asm: &mut Assembler, f: RawFrame) {
        let bus_ok = {
            let mut s = lock(&self.state);
            s.frames += 1;
            s.enabled && f.bus + 1 == s.bus
        };
        if !bus_ok {
            return;
        }
        let Some(t) = asm.push_fd(f.id, &f.data, f.fd, Instant::now(), &dsdl::signature_for) else { return };
        self.on_transfer(t);
    }

    fn on_transfer(self: &Arc<Self>, t: Transfer) {
        match t.id.kind {
            Kind::Message { type_id: dsdl::NODE_STATUS_ID } => {
                let status = NodeStatus::decode(&t.payload);
                let fetch = {
                    let mut s = lock(&self.state);
                    // (During a firmware update the id is pinned: the node was told it and sends every read there.)
                    if t.id.source == s.node_id && !s.updating {
                        // Someone else uses our id: move to the highest free one.
                        let taken: Vec<u8> = s.nodes.keys().copied().chain([t.id.source]).collect();
                        if let Some(free) = (1..=126u8).rev().find(|n| !taken.contains(n)) {
                            s.node_id = free;
                        }
                    }
                    let n = s.nodes.entry(t.id.source).or_insert_with(|| NodeRec { fd: t.fd, status, last_seen: Instant::now(), info: None, info_busy: false, info_tried: None });
                    n.fd = t.fd;
                    n.status = status;
                    n.last_seen = Instant::now();
                    let due = n.info.is_none() && !n.info_busy && n.info_tried.is_none_or(|at| at.elapsed() >= INFO_RETRY);
                    if due {
                        n.info_busy = true;
                        n.info_tried = Some(Instant::now());
                    }
                    due
                };
                if fetch {
                    let me = self.clone();
                    let node = t.id.source;
                    let _ = std::thread::Builder::new().name("gcs-dronecan-info".into()).spawn(move || {
                        let _ = me.fetch_info(node);
                    });
                }
            }
            Kind::Service { type_id: dsdl::FILE_READ_ID, request: true, dest } => self.serve_read(&t, dest),
            Kind::Service { type_id, request: false, dest } => {
                let mut s = lock(&self.state);
                if dest != s.node_id {
                    return;
                }
                if let Some(i) = s.waiters.iter().position(|w| w.source == t.id.source && w.type_id == type_id && w.transfer_id == t.transfer_id) {
                    let w = s.waiters.swap_remove(i);
                    let _ = w.tx.send((t.payload, t.fd));
                }
            }
            _ => {}
        }
    }

    /// Answers a node's `file.Read` with a slice of the image being offered. Anything else is "not found".
    fn serve_read(&self, t: &Transfer, dest: u8) {
        let (offset, path) = dsdl::decode_file_read_request(&t.payload, !t.fd);
        let (me, reply) = {
            let mut s = lock(&self.state);
            if dest != s.node_id {
                return;
            }
            let me = s.node_id;
            let now = Instant::now();
            // Only the image we offered, to the node we offered it to. Anything else gets NO answer:
            // AP_Bootloader ignores the error code and takes an empty answer for "end of file", so a
            // "not found" would make it erase its flash and then judge an empty image.
            let Some(sv) = s.serving.as_mut().filter(|sv| sv.node == t.id.source && path == IMAGE_PATH) else { return };
            let start = (offset as usize).min(sv.image.len());
            let end = (start + dsdl::FILE_READ_CHUNK).min(sv.image.len());
            sv.last_read = Some(now);
            sv.reads += 1;
            sv.sent = sv.sent.max(end);
            if end - start < dsdl::FILE_READ_CHUNK && sv.finished_at.is_none() {
                // A chunk shorter than 256 bytes is how the node learns the file has ended.
                sv.finished_at = Some(now);
            }
            (me, dsdl::encode_file_read_response(0, &sv.image[start..end], !t.fd))
        };
        let id = FrameId { priority: t.id.priority, kind: Kind::Service { type_id: dsdl::FILE_READ_ID, request: false, dest: t.id.source }, source: me };
        let frames = if t.fd { wire::encode_transfer_fd(&id, t.transfer_id, &reply, dsdl::FILE_READ_SIG) } else { wire::encode_transfer(&id, t.transfer_id, &reply, dsdl::FILE_READ_SIG) };
        let _ = self.send_frames(&frames);
    }

    fn set_update(&self, node: u8, total: usize, sent: usize, phase: &'static str, error: Option<String>) {
        lock(&self.state).update = Some(UpdateView { node, total: total as u32, sent: sent as u32, phase, error });
    }

    fn update_firmware(&self, node: u8, image: Vec<u8>) -> Result<(), String> {
        // Claim the service before anything else, so a second call can neither run beside this one
        // nor disturb its state when its own checks fail.
        {
            let mut s = lock(&self.state);
            if s.updating {
                return Err("another firmware update is running".into());
            }
            s.updating = true;
            s.cancel_update = false;
        }
        struct Release<'a>(&'a Inner);
        impl Drop for Release<'_> {
            fn drop(&mut self) {
                let mut s = lock(&self.0.state);
                s.serving = None;
                s.updating = false;
                s.cancel_update = false;
            }
        }
        let _release = Release(self);

        let total = image.len();
        let fail = |e: String| -> Result<(), String> {
            let mut s = lock(&self.state);
            s.serving = None;
            s.update = Some(UpdateView { node, total: total as u32, sent: s.update.as_ref().map_or(0, |u| u.sent), phase: "failed", error: Some(e.clone()) });
            Err(e)
        };
        let cancelled = || lock(&self.state).cancel_update;

        if image.is_empty() || image.len() > MAX_IMAGE {
            return fail(format!("the firmware file must be between 1 byte and {} MB", MAX_IMAGE >> 20));
        }
        let Some(descriptor) = AppDescriptor::find(&image) else {
            return fail("this is not an ArduPilot firmware image (use the AP_Periph .bin file for this board)".into());
        };
        if (descriptor.image_size as usize) > image.len() {
            return fail(format!("the firmware file is cut short: it should be {} bytes but has {}", descriptor.image_size, image.len()));
        }
        if !lock(&self.state).enabled {
            return fail("DroneCAN is switched off".into());
        }
        // Never touch the flight controller's own node, and be sure the node is what we think it is
        // (read fresh now, not from the cache).
        let info = match self.fetch_info(node) {
            Ok(i) => i,
            Err(e) => return fail(e),
        };
        if info.name.starts_with("org.ardupilot:") {
            return fail("that node is the flight controller itself: update it from the Firmware page".into());
        }
        // The image carries the board id it was built for; the node reports its own (high byte in
        // hardware major, low byte in minor). A GPS image on a battery monitor would erase it for nothing.
        let node_board = (info.hw_major as u16) << 8 | info.hw_minor as u16;
        if node_board != 0 && descriptor.board_id != node_board {
            return fail(format!("this firmware is for board {} but the device is board {}: pick the file for this exact board", descriptor.board_id, node_board));
        }
        if cancelled() {
            return fail("update cancelled".into());
        }
        let (me, timing) = {
            let mut s = lock(&self.state);
            s.serving = Some(Serving { node, image: Arc::new(image), last_read: None, sent: 0, reads: 0, finished_at: None });
            (s.node_id, s.timing)
        };
        self.set_update(node, total, 0, "starting", None);

        // Ask the node to reboot into its bootloader and fetch the image from us.
        let answered = match self.call(node, dsdl::BEGIN_FIRMWARE_UPDATE_ID, dsdl::BEGIN_FIRMWARE_UPDATE_SIG, &|tao| dsdl::encode_begin_update_request(me, IMAGE_PATH, tao)) {
            Ok((r, fd)) => match dsdl::decode_begin_update_response(&r, !fd) {
                (0, _) | (2, _) => true, // accepted, or already updating
                (1, _) => return fail("this device cannot update right now (wrong mode)".into()),
                (code, msg) => return fail(format!("the device refused the update (code {code}){}", if msg.is_empty() { String::new() } else { format!(": {msg}") })),
            },
            Err(e) if e.contains("did not answer") => false, // it may have rebooted before the answer got through
            Err(e) => return fail(e),
        };

        // Serve until the last chunk has gone out.
        let begun = Instant::now();
        let first_read_by = begun + if answered { timing.first_read } else { timing.no_answer_grace };
        loop {
            std::thread::sleep(Duration::from_millis(50));
            let (sent, reads, last, finished, cancel) = {
                let s = lock(&self.state);
                let Some(sv) = s.serving.as_ref() else { drop(s); return fail("the update was stopped".into()) };
                (sv.sent, sv.reads, sv.last_read, sv.finished_at, s.cancel_update)
            };
            if reads > 0 {
                self.set_update(node, total, sent, if finished.is_some() { "finishing" } else { "sending" }, None);
            }
            if cancel {
                return fail("update cancelled".into());
            }
            if finished.is_some() {
                break;
            }
            let now = Instant::now();
            match last {
                None if now > first_read_by => {
                    return fail(if answered { "the device accepted the update but never asked for the file".into() } else { format!("node {node} did not answer") });
                }
                Some(t) if now.duration_since(t) > timing.idle => return fail("the device stopped asking for data in the middle of the update".into()),
                _ => {}
            }
        }

        // The node checks the image, then starts it: wait for it to report in with the new firmware running.
        let done_at = lock(&self.state).serving.as_ref().and_then(|s| s.finished_at).unwrap_or_else(Instant::now);
        let end = Instant::now() + timing.finish;
        while Instant::now() < end {
            std::thread::sleep(Duration::from_millis(100));
            let (back, cancel) = {
                let s = lock(&self.state);
                (s.nodes.get(&node).is_some_and(|n| n.last_seen > done_at && n.status.mode == 0), s.cancel_update)
            };
            if back {
                {
                    // The node runs new software now: forget what it said about itself so it is asked again.
                    let mut s = lock(&self.state);
                    if let Some(n) = s.nodes.get_mut(&node) {
                        n.info = None;
                        n.info_tried = None;
                    }
                }
                self.set_update(node, total, total, "done", None);
                return Ok(());
            }
            if cancel {
                return fail("stopped waiting for the device (the whole file was sent)".into());
            }
        }
        fail("the whole file was sent but the device did not come back running it: it may have rejected the image (wrong board?). It waits in its bootloader, so you can send a correct file".into())
    }

    fn fetch_info(&self, node: u8) -> Result<NodeInfo, String> {
        let result = self.call(node, dsdl::GET_NODE_INFO_ID, dsdl::GET_NODE_INFO_SIG, &|_| Vec::new()).map(|(r, fd)| NodeInfo::decode_response(&r, !fd));
        let mut s = lock(&self.state);
        if let Some(n) = s.nodes.get_mut(&node) {
            n.info_busy = false;
            if let Ok(i) = &result {
                n.info = Some(i.clone());
            }
        }
        result
    }

    fn send_frames(&self, frames: &[wire::CanFrame]) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        let bus = lock(&self.state).bus.saturating_sub(1);
        for f in frames {
            let id = f.id | EXTENDED_FLAG;
            if f.fd {
                let mut data = [0u8; 64];
                data[..f.data.len()].copy_from_slice(&f.data);
                self.sender.send(&MavMessage::CANFD_FRAME(CANFD_FRAME_DATA { id, target_system: t.system_id, target_component: t.component_id, bus, len: f.data.len() as u8, data }))?;
            } else {
                let mut data = [0u8; 8];
                data[..f.data.len()].copy_from_slice(&f.data);
                self.sender.send(&MavMessage::CAN_FRAME(CAN_FRAME_DATA { id, target_system: t.system_id, target_component: t.component_id, bus, len: f.data.len() as u8, data }))?;
            }
        }
        Ok(())
    }

    /// Sends a service request and returns the response payload (and whether it came as CAN FD), repeating
    /// the request if it is lost. `payload` builds the request body; it is told whether the node takes
    /// tail-array optimization (classic CAN) or not (CAN FD).
    fn call(&self, node: u8, type_id: u8, signature: u64, payload: &dyn Fn(bool) -> Vec<u8>) -> Result<(Vec<u8>, bool), String> {
        self.request(node, type_id, signature, payload, TRIES)?.ok_or_else(|| format!("node {node} did not answer"))
    }

    /// Sends a request exactly once; `None` when no answer came within the reply timeout.
    fn call_once(&self, node: u8, type_id: u8, signature: u64, payload: &dyn Fn(bool) -> Vec<u8>) -> Result<Option<(Vec<u8>, bool)>, String> {
        self.request(node, type_id, signature, payload, 1)
    }

    fn request(&self, node: u8, type_id: u8, signature: u64, payload: &dyn Fn(bool) -> Vec<u8>, tries: u32) -> Result<Option<(Vec<u8>, bool)>, String> {
        let (me, tid, rx, fd) = {
            let mut s = lock(&self.state);
            if !s.enabled {
                return Err("DroneCAN is switched off".into());
            }
            let fd = s.nodes.get(&node).is_some_and(|n| n.fd);
            let tid = s.tids.entry((node, type_id)).or_insert(0);
            *tid = (*tid + 1) & 0x1F;
            let tid = *tid;
            let (tx, rx) = mpsc::channel();
            s.waiters.push(Waiter { source: node, type_id, transfer_id: tid, tx });
            (s.node_id, tid, rx, fd)
        };
        let id = FrameId { priority: SERVICE_PRIORITY, kind: Kind::Service { type_id, request: true, dest: node }, source: me };
        let body = payload(!fd);
        let frames = if fd { wire::encode_transfer_fd(&id, tid, &body, signature) } else { wire::encode_transfer(&id, tid, &body, signature) };
        let mut result = Ok(None);
        for _ in 0..tries {
            if let Err(e) = self.send_frames(&frames) {
                result = Err(e);
                break;
            }
            if let Ok(r) = rx.recv_timeout(REPLY_TIMEOUT) {
                result = Ok(Some(r));
                break;
            }
        }
        lock(&self.state).waiters.retain(|w| !(w.source == node && w.type_id == type_id && w.transfer_id == tid));
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, Target, VehicleClass};
    use dsdl::Numeric;
    use std::sync::atomic::AtomicUsize;

    const NODE: u8 = 42;

    /// A MAVLink-side stand-in for the autopilot plus one DroneCAN node (id 42) on the bus.
    struct Bus {
        router: Arc<MessageRouter>,
        asm: Mutex<Assembler>,
        params: Mutex<Vec<NodeParam>>,
        saved: AtomicBool,
        restarted: AtomicBool,
        /// Requests of type RestartNode received (a silent node must see exactly one).
        restart_requests: AtomicUsize,
        /// Reboot without answering RestartNode, like AP_Periph.
        silent_restart: AtomicBool,
        /// Answer RestartNode with `ok = false`.
        refuse_restart: AtomicBool,
        forwards: AtomicUsize,
        /// Lose the reply to this many requests before answering.
        lose: AtomicUsize,
        node_name: Mutex<String>,
        /// The bus runs CAN FD: the node sends and expects FD frames and no tail-array optimization.
        fd: AtomicBool,
        /// BeginFirmwareUpdate requests seen, and the (server node, path) of the last one.
        begin_requests: AtomicUsize,
        begin_args: Mutex<Option<(u8, String)>>,
        /// 0 = accept, 1 = "wrong mode", 2 = say nothing (a node that already rebooted, or a dead one).
        begin_mode: AtomicUsize,
        /// Answers to our own `file.Read` requests, as (transfer id, payload).
        read_answers: Mutex<Vec<(u8, Vec<u8>)>>,
    }

    impl Bus {
        fn new(router: Arc<MessageRouter>) -> Arc<Self> {
            let p = |name: &str, v: ParamValue| NodeParam { name: name.into(), value: v.clone(), default: v, min: Numeric::Empty, max: Numeric::Empty };
            Arc::new(Self {
                router,
                asm: Mutex::new(Assembler::new()),
                params: Mutex::new(vec![
                    NodeParam { min: Numeric::Int(0), max: Numeric::Int(100), ..p("GPS_TYPE", ParamValue::Int(9)) },
                    NodeParam { min: Numeric::Real(0.0), max: Numeric::Real(10.0), ..p("GAIN", ParamValue::Real(1.5)) },
                    p("NAME", ParamValue::Str("front".into())),
                ]),
                saved: AtomicBool::new(false),
                restarted: AtomicBool::new(false),
                restart_requests: AtomicUsize::new(0),
                silent_restart: AtomicBool::new(false),
                refuse_restart: AtomicBool::new(false),
                forwards: AtomicUsize::new(0),
                lose: AtomicUsize::new(0),
                node_name: Mutex::new("org.test.node".into()),
                fd: AtomicBool::new(false),
                begin_requests: AtomicUsize::new(0),
                begin_args: Mutex::new(None),
                begin_mode: AtomicUsize::new(0),
                read_answers: Mutex::new(Vec::new()),
            })
        }

        fn inject(&self, f: &wire::CanFrame) {
            let id = f.id | EXTENDED_FLAG;
            let m = if f.fd {
                let mut data = [0u8; 64];
                data[..f.data.len()].copy_from_slice(&f.data);
                MavMessage::CANFD_FRAME(CANFD_FRAME_DATA { id, target_system: 255, target_component: 0, bus: 0, len: f.data.len() as u8, data })
            } else {
                let mut data = [0u8; 8];
                data[..f.data.len()].copy_from_slice(&f.data);
                MavMessage::CAN_FRAME(CAN_FRAME_DATA { id, target_system: 255, target_component: 0, bus: 0, len: f.data.len() as u8, data })
            };
            (self.router.sink())(&MavHeader::default(), &m);
        }

        fn is_fd(&self) -> bool {
            self.fd.load(Ordering::SeqCst)
        }

        fn frames(&self, id: &FrameId, tid: u8, payload: &[u8], sig: u64) -> Vec<wire::CanFrame> {
            if self.is_fd() { wire::encode_transfer_fd(id, tid, payload, sig) } else { wire::encode_transfer(id, tid, payload, sig) }
        }

        fn broadcast_status(&self) {
            let id = FrameId { priority: 31, kind: Kind::Message { type_id: dsdl::NODE_STATUS_ID }, source: NODE };
            for f in self.frames(&id, 0, &NodeStatus { uptime_sec: 77, ..Default::default() }.encode(), dsdl::NODE_STATUS_SIG) {
                self.inject(&f);
            }
        }

        fn answer(&self, t: &Transfer, type_id: u8, sig: u64) {
            let reply = match type_id {
                dsdl::GET_NODE_INFO_ID => Some(NodeInfo { name: self.node_name.lock().unwrap().clone(), hw_major: 2, unique_id: [7; 16], certificate: vec![1, 2, 3], ..Default::default() }.encode_response(!self.is_fd())),
                dsdl::GET_SET_ID => {
                    let (index, value, name) = dsdl::decode_get_set_request(&t.payload, !t.fd);
                    let mut params = self.params.lock().unwrap();
                    let at = if name.is_empty() { Some(index as usize) } else { params.iter().position(|p| p.name == name) };
                    Some(match at.filter(|&i| i < params.len()) {
                        None => dsdl::encode_get_set_response(&NodeParam { name: String::new(), value: ParamValue::Empty, default: ParamValue::Empty, min: Numeric::Empty, max: Numeric::Empty }, !t.fd),
                        Some(i) => {
                            if !matches!(value, ParamValue::Empty) {
                                params[i].value = value;
                            }
                            dsdl::encode_get_set_response(&params[i], !t.fd)
                        }
                    })
                }
                dsdl::EXECUTE_OPCODE_ID => {
                    self.saved.store(true, Ordering::SeqCst);
                    Some(dsdl::encode_execute_opcode_response(0, true))
                }
                dsdl::RESTART_NODE_ID => {
                    self.restarted.store(true, Ordering::SeqCst);
                    self.restart_requests.fetch_add(1, Ordering::SeqCst);
                    (!self.silent_restart.load(Ordering::SeqCst)).then(|| vec![if self.refuse_restart.load(Ordering::SeqCst) { 0x00 } else { 0x80 }])
                }
                dsdl::BEGIN_FIRMWARE_UPDATE_ID => {
                    self.begin_requests.fetch_add(1, Ordering::SeqCst);
                    *self.begin_args.lock().unwrap() = Some(dsdl::decode_begin_update_request(&t.payload, !t.fd));
                    match self.begin_mode.load(Ordering::SeqCst) {
                        0 => Some(dsdl::encode_begin_update_response(0, "", !t.fd)),
                        1 => Some(dsdl::encode_begin_update_response(1, "in flight", !t.fd)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let Some(reply) = reply else { return };
            if self.lose.load(Ordering::SeqCst) > 0 {
                self.lose.fetch_sub(1, Ordering::SeqCst);
                return;
            }
            let id = FrameId { priority: SERVICE_PRIORITY, kind: Kind::Service { type_id, request: false, dest: t.id.source }, source: NODE };
            for f in self.frames(&id, t.transfer_id, &reply, sig) {
                self.inject(&f);
            }
        }
    }

    impl MavSender for Bus {
        fn send(&self, msg: &MavMessage) -> Result<(), String> {
            match msg {
                MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_CAN_FORWARD => {
                    self.forwards.fetch_add(1, Ordering::SeqCst);
                }
                MavMessage::CAN_FRAME(_) | MavMessage::CANFD_FRAME(_) => {
                    let (id, data, fd) = match msg {
                        MavMessage::CAN_FRAME(f) => (f.id, f.data[..f.len as usize].to_vec(), false),
                        MavMessage::CANFD_FRAME(f) => (f.id, f.data[..f.len as usize].to_vec(), true),
                        _ => unreachable!(),
                    };
                    assert_eq!(fd, self.is_fd(), "the GCS must use the bus's frame type");
                    let t = self.asm.lock().unwrap().push_fd(id, &data, fd, Instant::now(), &dsdl::signature_for);
                    if let Some(t) = t {
                        if let Kind::Service { type_id, request: true, dest: NODE } = t.id.kind {
                            self.answer(&t, type_id, dsdl::signature_for(&t.id).unwrap());
                        }
                        if let Kind::Service { type_id: dsdl::FILE_READ_ID, request: false, dest: NODE } = t.id.kind {
                            self.read_answers.lock().unwrap().push((t.transfer_id, t.payload));
                        }
                    }
                }
                _ => {}
            }
            Ok(())
        }
    }

    fn setup() -> (Arc<Bus>, DroneCanService) {
        let router = Arc::new(MessageRouter::new());
        let bus = Bus::new(router.clone());
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        let svc = DroneCanService::start(bus.clone(), &router, target);
        svc.set_enabled(true, 1).unwrap();
        (bus, svc)
    }

    fn wait_for<T>(mut f: impl FnMut() -> Option<T>) -> T {
        for _ in 0..100 {
            if let Some(v) = f() {
                return v;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        panic!("timed out");
    }

    #[test]
    fn discovers_node_and_reads_info() {
        let (bus, svc) = setup();
        assert_eq!(bus.forwards.load(Ordering::SeqCst), 1);
        bus.broadcast_status();
        // The service asks for GetNodeInfo (a multi-frame answer) on its own.
        let node = wait_for(|| svc.snapshot().nodes.into_iter().find(|n| n.id == NODE && n.info.is_some()));
        assert!(node.online);
        assert_eq!(node.status.uptime_sec, 77);
        let info = node.info.unwrap();
        assert_eq!(info.name, "org.test.node");
        assert_eq!(info.hw_major, 2);
        assert_eq!(info.unique_id, [7; 16]);
        assert_eq!(info.certificate, vec![1, 2, 3]);
    }

    #[test]
    fn lists_reads_and_writes_params() {
        let (bus, svc) = setup();
        bus.broadcast_status();
        let all = svc.param_list(NODE).unwrap();
        assert_eq!(all.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), ["GPS_TYPE", "GAIN", "NAME"]);
        assert_eq!(all[1].max, Numeric::Real(10.0));
        assert!(svc.snapshot().listing.is_none());
        assert_eq!(svc.param_get(NODE, "GAIN").unwrap().value, ParamValue::Real(1.5));
        let now = svc.param_set(NODE, "GPS_TYPE", &ParamValue::Int(1)).unwrap();
        assert_eq!(now.value, ParamValue::Int(1));
        assert_eq!(svc.param_get(NODE, "GPS_TYPE").unwrap().value, ParamValue::Int(1));
        assert!(svc.param_get(NODE, "NOPE").unwrap_err().contains("no parameter"));
        assert_eq!(svc.param_set(NODE, "NAME", &ParamValue::Str("rear".into())).unwrap().value, ParamValue::Str("rear".into()));
        assert!(svc.param_set(NODE, "NAME", &ParamValue::Empty).is_err());
    }

    #[test]
    fn save_and_restart() {
        let (bus, svc) = setup();
        svc.save_params(NODE).unwrap();
        assert!(bus.saved.load(Ordering::SeqCst));
        svc.restart(NODE).unwrap();
        assert!(bus.restarted.load(Ordering::SeqCst));
    }

    #[test]
    fn restart_is_sent_once_and_needs_no_answer() {
        let (bus, svc) = setup();
        bus.silent_restart.store(true, Ordering::SeqCst);
        svc.restart(NODE).unwrap();
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(bus.restart_requests.load(Ordering::SeqCst), 1, "a silent reboot must not be repeated");
    }

    #[test]
    fn restart_refusal_is_reported() {
        let (bus, svc) = setup();
        bus.refuse_restart.store(true, Ordering::SeqCst);
        assert!(svc.restart(NODE).unwrap_err().contains("refused"));
    }

    #[test]
    fn lost_replies_are_retried() {
        let (bus, svc) = setup();
        bus.lose.store(2, Ordering::SeqCst);
        assert_eq!(svc.param_get(NODE, "GAIN").unwrap().name, "GAIN");
    }

    #[test]
    fn silent_node_times_out_and_disabled_refuses() {
        let (bus, svc) = setup();
        bus.lose.store(99, Ordering::SeqCst);
        let e = svc.param_get(NODE, "GAIN").unwrap_err();
        assert!(e.contains("did not answer"), "{e}");
        bus.lose.store(0, Ordering::SeqCst);
        svc.set_enabled(false, 1).unwrap();
        assert!(svc.param_get(NODE, "GAIN").unwrap_err().contains("switched off"));
        assert!(svc.set_enabled(true, 3).is_err());
    }

    #[test]
    fn frames_from_the_other_bus_are_ignored() {
        let (bus, svc) = setup();
        svc.set_enabled(true, 2).unwrap(); // watch bus 2; the fake node talks on bus index 0
        bus.broadcast_status();
        std::thread::sleep(Duration::from_millis(300));
        assert!(svc.snapshot().nodes.is_empty());
    }

    // ---- firmware update: a node whose bootloader pulls the image through file.Read, like AP_Bootloader ----

    fn image(len: usize) -> Vec<u8> {
        let mut v: Vec<u8> = (0..len).map(|i| (i * 7 + 3) as u8).collect();
        v[..8].copy_from_slice(&APP_DESCRIPTOR_MAGIC);
        // app_descriptor: image size at 16, board id at 26 (the fake node reports hardware 2.0 = board 0x0200)
        v[16..20].copy_from_slice(&(len as u32).to_le_bytes());
        v[26..28].copy_from_slice(&0x0200u16.to_le_bytes());
        v
    }

    fn fast(svc: &DroneCanService) {
        lock(&svc.inner.state).timing = Timing { no_answer_grace: Duration::from_millis(400), first_read: Duration::from_millis(800), idle: Duration::from_millis(600), finish: Duration::from_millis(800) };
    }

    impl Bus {
        /// One `file.Read` from the node to the GCS; waits for the answer.
        fn read_chunk(&self, gcs: u8, tid: u8, offset: u64, path: &str) -> (i16, Vec<u8>) {
            self.send_read(gcs, tid, offset, path);
            self.wait_read(tid)
        }

        fn send_read(&self, gcs: u8, tid: u8, offset: u64, path: &str) {
            let id = FrameId { priority: 8, kind: Kind::Service { type_id: dsdl::FILE_READ_ID, request: true, dest: gcs }, source: NODE };
            for f in self.frames(&id, tid, &dsdl::encode_file_read_request(offset, path, !self.is_fd()), dsdl::FILE_READ_SIG) {
                self.inject(&f);
            }
        }

        /// A read the GCS may refuse to answer: `None` when nothing comes back.
        fn try_read(&self, gcs: u8, tid: u8, offset: u64, path: &str) -> Option<(i16, Vec<u8>)> {
            self.send_read(gcs, tid, offset, path);
            for _ in 0..30 {
                let mut a = self.read_answers.lock().unwrap();
                if let Some(i) = a.iter().position(|(t, _)| *t == tid) {
                    return Some(dsdl::decode_file_read_response(&a.remove(i).1, !self.is_fd()));
                }
                drop(a);
                std::thread::sleep(Duration::from_millis(10));
            }
            None
        }

        fn wait_read(&self, tid: u8) -> (i16, Vec<u8>) {
            for _ in 0..200 {
                let mut a = self.read_answers.lock().unwrap();
                if let Some(i) = a.iter().position(|(t, _)| *t == tid) {
                    return dsdl::decode_file_read_response(&a.remove(i).1, !self.is_fd());
                }
                drop(a);
                std::thread::sleep(Duration::from_millis(10));
            }
            panic!("no file.Read answer for transfer {tid}");
        }

        /// Waits for BeginFirmwareUpdate, then pulls the file with 4 reads in flight and announces itself
        /// again (`announce`), exactly as the bootloader does. Returns the bytes it received.
        fn run_bootloader(self: &Arc<Self>, gcs: u8, announce: bool) -> std::thread::JoinHandle<Vec<u8>> {
            let bus = self.clone();
            std::thread::spawn(move || {
                for _ in 0..300 {
                    if bus.begin_requests.load(Ordering::SeqCst) > 0 {
                        break;
                    }
                    std::thread::sleep(Duration::from_millis(10));
                }
                let (server, path) = bus.begin_args.lock().unwrap().clone().expect("BeginFirmwareUpdate arrived");
                assert_eq!(server, gcs, "the node must fetch from the GCS");
                let (mut out, mut ofs, mut tid) = (Vec::new(), 0u64, 0u8);
                'file: loop {
                    let batch: Vec<(u8, u64)> = (0..4).map(|i| ((tid + i) & 31, ofs + i as u64 * 256)).collect();
                    tid = (tid + 4) & 31;
                    for (t, o) in &batch {
                        bus.send_read(server, *t, *o, &path);
                    }
                    for (t, _) in &batch {
                        let (err, data) = bus.wait_read(*t);
                        assert_eq!(err, 0);
                        out.extend_from_slice(&data);
                        if data.len() < dsdl::FILE_READ_CHUNK {
                            break 'file;
                        }
                    }
                    ofs += 1024;
                }
                if announce {
                    bus.broadcast_status();
                }
                out
            })
        }
    }

    #[test]
    fn firmware_update_serves_every_byte_even_at_chunk_boundaries() {
        // 1000 = not a multiple of 256; 1024 = exact multiple (the file ends with an empty chunk); 5 chunks + 1 byte.
        for len in [1000usize, 1024, 1281, 40_000] {
            let (bus, svc) = setup();
            fast(&svc);
            bus.broadcast_status();
            wait_for(|| svc.snapshot().nodes.into_iter().find(|n| n.id == NODE && n.info.is_some()));
            let img = image(len);
            let boot = bus.run_bootloader(svc.snapshot().node_id, true);
            svc.update_firmware(NODE, img.clone()).unwrap_or_else(|e| panic!("{len} bytes: {e}"));
            assert!(boot.join().unwrap() == img, "{len} bytes: the node received something else");
            let u = svc.snapshot().update.unwrap();
            assert_eq!((u.phase, u.sent, u.total), ("done", len as u32, len as u32), "{len}");
            assert!(lock(&svc.inner.state).serving.is_none());
        }
    }

    #[test]
    fn firmware_update_refuses_bad_images_and_the_flight_controller_before_touching_the_node() {
        let (bus, svc) = setup();
        fast(&svc);
        bus.broadcast_status();
        wait_for(|| svc.snapshot().nodes.into_iter().find(|n| n.id == NODE && n.info.is_some()));
        assert!(svc.update_firmware(NODE, Vec::new()).unwrap_err().contains("between"));
        assert!(svc.update_firmware(NODE, vec![1; 500]).unwrap_err().contains("not an ArduPilot firmware"));
        assert_eq!(svc.snapshot().update.unwrap().phase, "failed");
        *bus.node_name.lock().unwrap() = "org.ardupilot:0".into();
        // forget the cached name so it is read again
        for n in lock(&svc.inner.state).nodes.values_mut() {
            n.info = None;
        }
        assert!(svc.update_firmware(NODE, image(600)).unwrap_err().contains("flight controller"));
        assert_eq!(bus.begin_requests.load(Ordering::SeqCst), 0, "nothing may be sent to the node");
    }

    #[test]
    fn firmware_update_reports_a_refusal_and_a_silent_node() {
        let (bus, svc) = setup();
        fast(&svc);
        bus.broadcast_status();
        bus.begin_mode.store(1, Ordering::SeqCst);
        assert!(svc.update_firmware(NODE, image(600)).unwrap_err().contains("wrong mode"));
        assert!(lock(&svc.inner.state).serving.is_none(), "a failed update must stop serving");
        // No answer and no read: the node is not updating.
        bus.begin_mode.store(2, Ordering::SeqCst);
        assert!(svc.update_firmware(NODE, image(600)).unwrap_err().contains("did not answer"));
        // Accepted but the bootloader never comes.
        bus.begin_mode.store(0, Ordering::SeqCst);
        assert!(svc.update_firmware(NODE, image(600)).unwrap_err().contains("never asked"));
    }

    #[test]
    fn firmware_update_survives_a_lost_answer_when_the_node_already_rebooted() {
        let (bus, svc) = setup();
        fast(&svc);
        bus.broadcast_status();
        bus.begin_mode.store(2, Ordering::SeqCst); // answer lost: the bootloader is running anyway
        let img = image(700);
        let boot = bus.run_bootloader(svc.snapshot().node_id, true);
        svc.update_firmware(NODE, img.clone()).unwrap();
        assert!(boot.join().unwrap() == img);
    }

    #[test]
    fn firmware_update_notices_an_image_the_node_did_not_start() {
        let (bus, svc) = setup();
        fast(&svc);
        bus.broadcast_status();
        let boot = bus.run_bootloader(svc.snapshot().node_id, false); // never reports back running
        let e = svc.update_firmware(NODE, image(700)).unwrap_err();
        assert!(e.contains("did not come back"), "{e}");
        boot.join().unwrap();
    }

    #[test]
    fn file_reads_get_the_offered_image_only_and_everything_else_gets_silence() {
        // AP_Bootloader takes ANY answer with fewer than 256 data bytes (an error code is not looked at)
        // as the end of the file and starts erasing flash: refused reads must therefore get no answer.
        let (bus, svc) = setup();
        fast(&svc);
        lock(&svc.inner.state).timing.first_read = Duration::from_secs(20);
        lock(&svc.inner.state).timing.idle = Duration::from_secs(20);
        bus.broadcast_status();
        let gcs = svc.snapshot().node_id;
        assert!(bus.try_read(gcs, 1, 0, IMAGE_PATH).is_none(), "no update running: nothing is served");
        let img = image(5000);
        let svc = Arc::new(svc);
        let worker = {
            let svc = svc.clone();
            let img = img.clone();
            std::thread::spawn(move || svc.update_firmware(NODE, img))
        };
        wait_for(|| (bus.begin_requests.load(Ordering::SeqCst) > 0).then_some(()));
        assert!(bus.try_read(gcs, 2, 0, "other.bin").is_none(), "a different path is not our image");
        let (err, data) = bus.read_chunk(gcs, 3, 256, IMAGE_PATH);
        assert_eq!((err, data.as_slice()), (0, &img[256..512]), "reads may come in any order");
        wait_for(|| (svc.snapshot().update.as_ref().is_some_and(|u| u.phase == "sending" && u.sent == 512)).then_some(()));
        assert!(svc.update_running());
        svc.cancel_update();
        let e = worker.join().unwrap().unwrap_err();
        assert!(e.contains("cancelled"), "{e}");
        assert!(lock(&svc.inner.state).serving.is_none(), "cancelling must stop serving");
        assert!(!svc.update_running());
        assert!(bus.try_read(gcs, 5, 0, IMAGE_PATH).is_none(), "after a cancel the node's reads stay unanswered");
    }

    #[test]
    fn a_second_update_cannot_disturb_a_running_one() {
        let (bus, svc) = setup();
        fast(&svc);
        lock(&svc.inner.state).timing.first_read = Duration::from_secs(20);
        lock(&svc.inner.state).timing.idle = Duration::from_secs(20);
        bus.broadcast_status();
        let gcs = svc.snapshot().node_id;
        let svc = Arc::new(svc);
        let worker = {
            let svc = svc.clone();
            std::thread::spawn(move || svc.update_firmware(NODE, image(3000)))
        };
        wait_for(|| (bus.begin_requests.load(Ordering::SeqCst) > 0).then_some(()));
        // Even calls whose own checks fail (empty file, no descriptor) must leave the first update alone.
        assert!(svc.update_firmware(NODE, Vec::new()).unwrap_err().contains("another firmware update"));
        assert!(svc.update_firmware(99, vec![1; 100]).unwrap_err().contains("another firmware update"));
        assert!(svc.update_firmware(NODE, image(900)).unwrap_err().contains("another firmware update"));
        let (err, data) = bus.read_chunk(gcs, 1, 0, IMAGE_PATH);
        assert_eq!((err, data.len()), (0, 256), "the running update still serves its image");
        assert!(svc.update_running());
        svc.cancel_update();
        assert!(worker.join().unwrap().unwrap_err().contains("cancelled"));
    }

    #[test]
    fn the_bus_cannot_be_switched_off_or_moved_during_an_update() {
        let (bus, svc) = setup();
        fast(&svc);
        lock(&svc.inner.state).timing.first_read = Duration::from_secs(20);
        bus.broadcast_status();
        let svc = Arc::new(svc);
        let worker = {
            let svc = svc.clone();
            std::thread::spawn(move || svc.update_firmware(NODE, image(3000)))
        };
        wait_for(|| (bus.begin_requests.load(Ordering::SeqCst) > 0).then_some(()));
        assert!(svc.set_enabled(false, 1).unwrap_err().contains("firmware update"));
        assert!(svc.set_enabled(true, 2).unwrap_err().contains("firmware update"));
        assert!(svc.snapshot().enabled && svc.snapshot().bus == 1);
        svc.cancel_update();
        worker.join().unwrap().unwrap_err();
        svc.set_enabled(false, 1).unwrap(); // allowed again once it is over
    }

    #[test]
    fn our_node_id_stays_put_during_an_update() {
        let (bus, svc) = setup();
        fast(&svc);
        lock(&svc.inner.state).timing.first_read = Duration::from_secs(20);
        bus.broadcast_status();
        let gcs = svc.snapshot().node_id;
        let svc = Arc::new(svc);
        let worker = {
            let svc = svc.clone();
            std::thread::spawn(move || svc.update_firmware(NODE, image(3000)))
        };
        wait_for(|| (bus.begin_requests.load(Ordering::SeqCst) > 0).then_some(()));
        // Another device announces our id: normally we would move, but the node was told this id.
        let id = FrameId { priority: 31, kind: Kind::Message { type_id: dsdl::NODE_STATUS_ID }, source: gcs };
        for f in bus.frames(&id, 0, &NodeStatus::default().encode(), dsdl::NODE_STATUS_SIG) {
            bus.inject(&f);
        }
        std::thread::sleep(Duration::from_millis(150));
        assert_eq!(svc.snapshot().node_id, gcs);
        assert_eq!(bus.read_chunk(gcs, 1, 0, IMAGE_PATH).1.len(), 256);
        svc.cancel_update();
        worker.join().unwrap().unwrap_err();
    }

    #[test]
    fn cancel_works_while_waiting_for_the_node_to_come_back() {
        let (bus, svc) = setup();
        fast(&svc);
        lock(&svc.inner.state).timing.finish = Duration::from_secs(20);
        bus.broadcast_status();
        let gcs = svc.snapshot().node_id;
        let svc = Arc::new(svc);
        let worker = {
            let svc = svc.clone();
            std::thread::spawn(move || svc.update_firmware(NODE, image(500)))
        };
        wait_for(|| (bus.begin_requests.load(Ordering::SeqCst) > 0).then_some(()));
        let (_, tail) = bus.read_chunk(gcs, 1, 256, IMAGE_PATH); // the short final chunk
        assert!(tail.len() < 256);
        wait_for(|| (svc.snapshot().update.as_ref().is_some_and(|u| u.phase == "finishing")).then_some(()));
        let started = Instant::now();
        svc.cancel_update();
        assert!(worker.join().unwrap().unwrap_err().contains("stopped waiting"));
        assert!(started.elapsed() < Duration::from_secs(5), "cancel must not wait out the 20 s");
    }

    #[test]
    fn a_finished_update_makes_the_node_be_asked_about_itself_again() {
        let (bus, svc) = setup();
        fast(&svc);
        bus.broadcast_status();
        wait_for(|| svc.snapshot().nodes.into_iter().find(|n| n.id == NODE && n.info.is_some()));
        *bus.node_name.lock().unwrap() = "org.test.node.v2".into(); // the new firmware reports a new name
        let img = image(700);
        let boot = bus.run_bootloader(svc.snapshot().node_id, true);
        svc.update_firmware(NODE, img).unwrap();
        boot.join().unwrap();
        bus.broadcast_status();
        let n = wait_for(|| svc.snapshot().nodes.into_iter().find(|n| n.id == NODE && n.info.as_ref().is_some_and(|i| i.name == "org.test.node.v2")));
        assert_eq!(n.info.unwrap().name, "org.test.node.v2");
    }

    #[test]
    fn firmware_for_another_board_or_cut_short_is_refused_before_the_node_is_touched() {
        let (bus, svc) = setup();
        fast(&svc);
        bus.broadcast_status();
        let mut wrong_board = image(800);
        wrong_board[26..28].copy_from_slice(&0x0abcu16.to_le_bytes());
        let e = svc.update_firmware(NODE, wrong_board).unwrap_err();
        assert!(e.contains("board") && e.contains("2748") && e.contains("512"), "{e}");
        let mut truncated = image(800);
        truncated[16..20].copy_from_slice(&2000u32.to_le_bytes()); // descriptor says 2000 bytes, file has 800
        assert!(svc.update_firmware(NODE, truncated).unwrap_err().contains("cut short"));
        assert_eq!(bus.begin_requests.load(Ordering::SeqCst), 0, "nothing may be sent to the node");
        assert!(!svc.update_running(), "a refused update releases the service");
    }

    // ---- CAN FD ----

    /// A bus that runs CAN FD: the node's NodeStatus arrives in FD frames, so the GCS answers in kind.
    fn setup_fd() -> (Arc<Bus>, DroneCanService) {
        let (bus, svc) = setup();
        bus.fd.store(true, Ordering::SeqCst);
        bus.broadcast_status();
        wait_for(|| svc.snapshot().nodes.into_iter().find(|n| n.id == NODE && n.info.is_some()));
        (bus, svc)
    }

    #[test]
    fn fd_bus_identity_and_parameters() {
        let (_bus, svc) = setup_fd();
        let info = svc.fetch_info(NODE).unwrap();
        assert_eq!((info.name.as_str(), info.certificate.as_slice()), ("org.test.node", &[1u8, 2, 3][..]));
        let all = svc.param_list(NODE).unwrap();
        assert_eq!(all.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), ["GPS_TYPE", "GAIN", "NAME"]);
        assert_eq!(svc.param_get(NODE, "GAIN").unwrap().value, ParamValue::Real(1.5));
        assert_eq!(svc.param_set(NODE, "NAME", &ParamValue::Str("rear".into())).unwrap().value, ParamValue::Str("rear".into()));
        assert!(svc.param_get(NODE, "NOPE").unwrap_err().contains("no parameter"));
        svc.save_params(NODE).unwrap();
        svc.restart(NODE).unwrap();
    }

    #[test]
    fn fd_firmware_update_delivers_every_byte() {
        for len in [300usize, 1024, 1281, 20_000] {
            let (bus, svc) = setup_fd();
            fast(&svc);
            let img = image(len);
            let boot = bus.run_bootloader(svc.snapshot().node_id, true);
            svc.update_firmware(NODE, img.clone()).unwrap_or_else(|e| panic!("{len} bytes: {e}"));
            assert!(boot.join().unwrap() == img, "{len} bytes");
        }
    }

    #[test]
    fn frame_type_is_tracked_per_node_and_follows_the_nodes_latest_status() {
        let (bus, svc) = setup_fd(); // node 42 talks FD
        // A second node (43) on the same bus is classic-only.
        let id = FrameId { priority: 31, kind: Kind::Message { type_id: dsdl::NODE_STATUS_ID }, source: 43 };
        for f in wire::encode_transfer(&id, 0, &NodeStatus::default().encode(), dsdl::NODE_STATUS_SIG) {
            bus.inject(&f);
        }
        let snap = wait_for(|| Some(svc.snapshot()).filter(|s| s.nodes.iter().any(|n| n.id == 43)));
        let fd_of = |snap: &Snapshot, id: u8| snap.nodes.iter().find(|n| n.id == id).map(|n| n.fd);
        assert_eq!((fd_of(&snap, 42), fd_of(&snap, 43)), (Some(true), Some(false)), "a classic node must not turn the FD one off, or the reverse");
        assert_eq!(svc.param_get(NODE, "GAIN").unwrap().name, "GAIN", "requests to the FD node stay FD (Bus.send asserts the frame type)");
        // The same node switches back to classic (its FD mode was turned off): the next request follows.
        bus.fd.store(false, Ordering::SeqCst);
        bus.broadcast_status();
        wait_for(|| Some(()).filter(|_| fd_of(&svc.snapshot(), 42) == Some(false)));
        assert_eq!(svc.param_get(NODE, "GAIN").unwrap().name, "GAIN");
    }

    /// Frames produced by pydronecan for `file.Read.Response` with `data = (i*5+1) % 256` over CAN FD
    /// (source 42 -> 126, transfer id 9): the array length prefix, the bit shift it causes, the padding
    /// and the CRC over it must all agree.
    #[test]
    fn fd_framing_matches_pydronecan() {
        let hex = |s: &str| -> Vec<u8> { (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap()).collect() };
        let id = FrameId { priority: 24, kind: Kind::Service { type_id: dsdl::FILE_READ_ID, request: false, dest: 126 }, source: 42 };
        let cases: [(usize, &[&str]); 3] = [
            (5, &["000005008305880a800000c9"]),
            (100, &[
                "b645000064008305880a8d0f921497199c1ea123a628ab2db032b537ba3cbf41c446c94bce50d355d85add5fe264e769ec6ef173f678fb7d800285078a0c8f89",
                "119416991b9e20a325a82aad2fb234b739bc3ec143c648cb4dd052d557da5cdf61e466e96bee70f375f8000000000069",
            ]),
            (250, &[
                "44ca0000fa008305880a8d0f921497199c1ea123a628ab2db032b537ba3cbf41c446c94bce50d355d85add5fe264e769ec6ef173f678fb7d800285078a0c8f89",
                "119416991b9e20a325a82aad2fb234b739bc3ec143c648cb4dd052d557da5cdf61e466e96bee70f375f87afd7f820487098c0e911396189b1da022a527aa2c29",
                "af31b436b93bbe40c345c84acd4fd254d759dc5ee163e668eb6df072f577fa7cff018406890b8e109315981a9d1fa224a729ac2eb133b638bb3dc042c547ca09",
                "4ccf51d456d95bde60e365e86aed6ff274f779fc7e810386088b0d901295179a1c9f21a426a92bae30b335b83abd3fc244c749cc4ed153d658db5de062e56729",
                "ea6cef0049",
            ]),
        ];
        for (n, want) in cases {
            let data: Vec<u8> = (0..n).map(|i| (i * 5 + 1) as u8).collect();
            let got = wire::encode_transfer_fd(&id, 9, &dsdl::encode_file_read_response(0, &data, false), dsdl::FILE_READ_SIG);
            assert_eq!(got.iter().map(|f| f.data.clone()).collect::<Vec<_>>(), want.iter().map(|w| hex(w)).collect::<Vec<_>>(), "{n} bytes");
        }
    }
}
