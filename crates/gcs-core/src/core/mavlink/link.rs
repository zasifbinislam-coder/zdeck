//! Thread-isolated MAVLink connection manager.
//!
//! Threads (none of them is the UI thread):
//!   * `gcs-link`      — connect/reconnect loop + blocking recv + parse + state update
//!   * `gcs-heartbeat` — one per live connection, 1 Hz GCS heartbeat
//! The UI/Tauri side only touches `SharedState` snapshots and the `LinkEvent` channel.
use super::autopilot::{is_flight_controller, vehicle_info, Autopilot, VehicleInfo};
use super::heartbeat::gcs_heartbeat;
use crate::core::telemetry::SharedState;
use crate::core::transport::stream::LinkFlags;
use crate::core::transport::{Backoff, Conn, TransportConfig};
use mavlink::ardupilotmega::MavMessage;
use mavlink::error::MessageReadError;
use mavlink::MavHeader;
use std::io::ErrorKind;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// Called on the link thread for every parsed message (Phase 2: telemetry/param/mission routers).
/// Must be fast and non-blocking.
pub type MessageSink = Arc<dyn Fn(&MavHeader, &MavMessage) + Send + Sync>;

#[derive(Debug, Clone)]
pub struct LinkConfig {
    pub transport: TransportConfig,
    pub gcs_system_id: u8,
    pub gcs_component_id: u8,
    pub backoff_initial: Duration,
    pub backoff_max: Duration,
    /// Serial/TCP: drop & reconnect if no bytes parsed for this long.
    pub rx_silence_timeout: Duration,
    /// Several vehicles on the link: control this system id. None = the first one heard.
    pub vehicle_id: Option<u8>,
}

impl LinkConfig {
    pub fn new(transport: TransportConfig) -> Self {
        Self {
            transport,
            gcs_system_id: 255,
            gcs_component_id: 190, // MAV_COMP_ID_MISSIONPLANNER
            backoff_initial: Duration::from_millis(500),
            backoff_max: Duration::from_secs(10),
            rx_silence_timeout: Duration::from_secs(5),
            vehicle_id: None,
        }
    }
}

#[derive(Debug, Clone, serde::Serialize)]
#[serde(tag = "type")]
pub enum LinkEvent {
    Connecting { attempt: u32 },
    Connected,
    Disconnected { reason: String, retry_in: Duration },
    /// First heartbeat from a flight controller (or the autopilot type changed).
    VehicleDetected(VehicleInfo),
}

/// Cheap clonable handle for sending from services (param/mission/etc).
#[derive(Clone)]
pub struct LinkHandle {
    conn: Arc<Mutex<Option<Conn>>>,
    header: MavHeader,
}

impl LinkHandle {
    pub fn send(&self, msg: &MavMessage) -> Result<(), String> {
        let conn = self.conn.lock().map_err(|_| "poisoned")?.clone().ok_or("link down")?;
        conn.send(&self.header, msg).map(|_| ()).map_err(|e| e.to_string())
    }
}

pub struct LinkManager {
    stop: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
    pub state: Arc<SharedState>,
    pub events: Receiver<LinkEvent>,
    handle: LinkHandle,
}

impl LinkManager {
    pub fn start(cfg: LinkConfig, sink: Option<MessageSink>) -> std::io::Result<Self> {
        let stop = Arc::new(AtomicBool::new(false));
        let state = Arc::new(SharedState::default());
        let (tx, rx) = mpsc::channel();
        let conn_slot: Arc<Mutex<Option<Conn>>> = Arc::new(Mutex::new(None));
        let header = MavHeader { system_id: cfg.gcs_system_id, component_id: cfg.gcs_component_id, sequence: 0 };

        let ctx = Worker { cfg, stop: stop.clone(), state: state.clone(), tx, conn_slot: conn_slot.clone(), sink };
        let worker = thread::Builder::new().name("gcs-link".into()).spawn(move || ctx.run())?;
        Ok(Self { stop, worker: Some(worker), state, events: rx, handle: LinkHandle { conn: conn_slot, header } })
    }

    pub fn handle(&self) -> LinkHandle {
        self.handle.clone()
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Release);
        // NOTE: a blocking UDP recv() can't be interrupted; the thread exits on the next packet/timeout.
        // We deliberately don't join here to keep the caller (UI) non-blocking.
        self.worker.take();
    }
}

impl Drop for LinkManager {
    fn drop(&mut self) {
        self.stop();
    }
}

struct Worker {
    cfg: LinkConfig,
    stop: Arc<AtomicBool>,
    state: Arc<SharedState>,
    tx: Sender<LinkEvent>,
    conn_slot: Arc<Mutex<Option<Conn>>>,
    sink: Option<MessageSink>,
}

impl Worker {
    fn run(self) {
        let mut backoff = Backoff::new(self.cfg.backoff_initial, self.cfg.backoff_max);
        let mut attempt = 0u32;
        while !self.stop.load(Ordering::Acquire) {
            attempt += 1;
            let _ = self.tx.send(LinkEvent::Connecting { attempt });
            let reason = match self.connect() {
                Ok((conn, resolved, flags)) => {
                    self.state.update(|s| {
                        s.resolved = Some(resolved);
                        s.last_error = None;
                        true
                    });
                    let got_data = self.session(conn, flags);
                    if got_data {
                        backoff.reset();
                        attempt = 0;
                    }
                    "link lost".to_string()
                }
                Err(e) => {
                    let msg = e.to_string();
                    self.state.update(|s| {
                        s.last_error = Some(msg.clone());
                        true
                    });
                    format!("connect failed: {msg}")
                }
            };
            self.state.update(|s| std::mem::replace(&mut s.link_up, false) | std::mem::replace(&mut s.p2_link, false));
            *self.conn_slot.lock().unwrap_or_else(|e| e.into_inner()) = None;
            if self.stop.load(Ordering::Acquire) {
                break;
            }
            let retry_in = backoff.next_delay();
            log::warn!("{reason}; retry in {retry_in:?}");
            let _ = self.tx.send(LinkEvent::Disconnected { reason, retry_in });
            self.sleep_interruptible(retry_in);
        }
    }

    fn connect(&self) -> Result<(Conn, TransportConfig, Arc<LinkFlags>), std::io::Error> {
        let stop = self.stop.clone();
        // Once auto-baud found the rate, reconnects reuse it (a reboot doesn't change the baud).
        let cfg = self.state.snapshot().resolved.unwrap_or_else(|| self.cfg.transport.clone());
        cfg.open_with_flags(&move || stop.load(Ordering::Acquire))
    }

    /// Runs one connection until it dies. Returns whether any valid packet was received.
    fn session(&self, conn: Conn, flags: Arc<LinkFlags>) -> bool {
        *self.conn_slot.lock().unwrap_or_else(|e| e.into_inner()) = Some(conn.clone());
        self.state.update(|s| {
            s.link_up = true;
            true
        });
        let _ = self.tx.send(LinkEvent::Connected);

        let alive = Arc::new(AtomicBool::new(true));
        let hb_thread = self.spawn_heartbeat(conn.clone(), alive.clone());

        let mut got_data = false;
        let mut last_rx = Instant::now();
        let mut last_ap: Option<Autopilot> = None;
        let mut lock = super::lock::VehicleLock::new(self.cfg.vehicle_id);
        let udp = matches!(self.cfg.transport, TransportConfig::Udp { .. });

        while !self.stop.load(Ordering::Acquire) {
            match conn.recv() {
                Ok((hdr, msg)) => {
                    got_data = true;
                    last_rx = Instant::now();
                    let p2 = flags.p2();
                    self.state.update(|s| std::mem::replace(&mut s.p2_link, p2) != p2);
                    self.state.update(|s| {
                        s.packets_rx += 1;
                        false // don't wake the UI per packet
                    });
                    if let MavMessage::HEARTBEAT(hb) = &msg {
                        if is_flight_controller(hb, hdr.system_id) {
                            let info = vehicle_info(hb, hdr.system_id, hdr.component_id);
                            let now = Instant::now();
                            let mine = lock.on_heartbeat(&info, now);
                            let others = lock.others(now);
                            let live = lock.others_live(now);
                            self.state.update(|s| {
                                let a = std::mem::replace(&mut s.others, others.clone()) != others;
                                let b = std::mem::replace(&mut s.others_live, live.clone()) != live;
                                a || b
                            });
                            if !mine {
                                // Another vehicle: never commanded. It is only asked, at most every 20 s, to
                                // stream position / battery that it is not already sending.
                                for id in lock.rates_wanted(hdr.system_id, now) {
                                    let h = MavHeader { system_id: self.cfg.gcs_system_id, component_id: self.cfg.gcs_component_id, sequence: 0 };
                                    let _ = conn.send(&h, &super::command::set_message_interval(hdr.system_id, hdr.component_id, id, 1.0));
                                }
                                continue;
                            }
                            let changed_ap = last_ap != Some(info.autopilot);
                            last_ap = Some(info.autopilot);
                            self.state.update(|s| {
                                let changed = s.vehicle.as_ref() != Some(&info);
                                s.vehicle = Some(info.clone());
                                s.last_heartbeat = Some(Instant::now());
                                changed
                            });
                            if changed_ap {
                                let _ = self.tx.send(LinkEvent::VehicleDetected(info));
                            }
                        }
                    }
                    if let MavMessage::HEARTBEAT(hb) = &msg {
                        if !is_flight_controller(hb, hdr.system_id) && hdr.system_id != 255 {
                            lock.on_helper_heartbeat(hdr.system_id);
                        }
                    }
                    if let Some(sink) = self.sink.as_ref().filter(|_| lock.allows(hdr.system_id)) {
                        sink(&hdr, &msg);
                    } else {
                        lock.note_other(hdr.system_id, &msg, Instant::now());
                    }
                }
                Err(MessageReadError::Io(e)) => match e.kind() {
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted => {}
                    _ => {
                        log::warn!("io error: {e}");
                        break;
                    }
                },
                Err(_) => {} // CRC / parse errors: noise on a lossy radio, keep reading
            }
            if !udp && last_rx.elapsed() > self.cfg.rx_silence_timeout {
                log::warn!("rx silence > {:?}", self.cfg.rx_silence_timeout);
                break;
            }
        }
        alive.store(false, Ordering::Release);
        let _ = hb_thread.map(|h| h.join());
        got_data
    }

    fn spawn_heartbeat(&self, conn: Conn, alive: Arc<AtomicBool>) -> Option<JoinHandle<()>> {
        let stop = self.stop.clone();
        let header = MavHeader { system_id: self.cfg.gcs_system_id, component_id: self.cfg.gcs_component_id, sequence: 0 };
        thread::Builder::new()
            .name("gcs-heartbeat".into())
            .spawn(move || {
                let msg = gcs_heartbeat();
                let mut next = Instant::now();
                while alive.load(Ordering::Acquire) && !stop.load(Ordering::Acquire) {
                    if Instant::now() >= next {
                        // udpin errors until the first inbound packet reveals the peer; that's expected.
                        if let Err(e) = conn.send(&header, &msg) {
                            log::debug!("heartbeat send: {e}");
                        }
                        next += Duration::from_secs(1);
                    }
                    thread::sleep(Duration::from_millis(50));
                }
            })
            .ok()
    }

    fn sleep_interruptible(&self, d: Duration) {
        let end = Instant::now() + d;
        while Instant::now() < end && !self.stop.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(50));
        }
    }
}
