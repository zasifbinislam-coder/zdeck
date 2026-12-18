//! MAVLink shell ("console"): the autopilot's NSH / ChibiOS shell over SERIAL_CONTROL
//! (device SHELL). Used for `ver`, `free`, `ls`, `param show`, `dmesg`, sensor tests…
//!
//! Output is appended to a text buffer the UI reads with a byte offset. While the console is
//! open a worker polls the vehicle (an empty RESPOND request) about 5 times a second, because
//! the shell only answers when asked.
use crate::core::mavlink::{MavHeader, MavMessage, MavSender, MessageRouter, Subscription, TargetFn};
use mavlink::ardupilotmega::{SerialControlDev, SerialControlFlag, SERIAL_CONTROL_DATA};
use serde::Serialize;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

const MAX_BUF: usize = 64 * 1024;
const CHUNK: usize = 70;

#[derive(Default)]
struct Buf {
    /// Everything received, lossily decoded; trimmed from the front past `MAX_BUF`.
    text: String,
    /// Characters dropped from the front so far (offsets stay absolute).
    dropped: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct ConsoleRead {
    /// Total length so far; pass it back as `from` next time.
    pub next: usize,
    pub text: String,
}

pub struct Console {
    sender: Arc<dyn MavSender>,
    target: TargetFn,
    buf: Arc<Mutex<Buf>>,
    open: Arc<AtomicBool>,
    _sub: Subscription,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

fn request(t: &crate::core::mavlink::Target, data: &[u8], respond: bool) -> MavMessage {
    let mut d = [0u8; CHUNK];
    d[..data.len()].copy_from_slice(data);
    let mut flags = SerialControlFlag::SERIAL_CONTROL_FLAG_EXCLUSIVE | SerialControlFlag::SERIAL_CONTROL_FLAG_MULTI;
    if respond {
        flags |= SerialControlFlag::SERIAL_CONTROL_FLAG_RESPOND;
    }
    MavMessage::SERIAL_CONTROL(SERIAL_CONTROL_DATA {
        baudrate: 0,
        timeout: 0,
        device: SerialControlDev::SERIAL_CONTROL_DEV_SHELL,
        flags,
        count: data.len() as u8,
        data: d,
        target_system: t.system_id,
        target_component: t.component_id,
    })
}

impl Console {
    pub fn start(sender: Arc<dyn MavSender>, router: &MessageRouter, target: TargetFn) -> Self {
        let buf: Arc<Mutex<Buf>> = Arc::default();
        let b = buf.clone();
        let sub = router.subscribe(Arc::new(move |_: &MavHeader, msg: &MavMessage| {
            let MavMessage::SERIAL_CONTROL(d) = msg else { return };
            if d.device != SerialControlDev::SERIAL_CONTROL_DEV_SHELL || d.count == 0 {
                return;
            }
            let bytes = &d.data[..(d.count as usize).min(CHUNK)];
            let mut g = lock(&b);
            g.text.push_str(&String::from_utf8_lossy(bytes));
            if g.text.len() > MAX_BUF {
                let mut cut = g.text.len() - MAX_BUF / 2;
                while !g.text.is_char_boundary(cut) {
                    cut += 1;
                }
                g.text.drain(..cut);
                g.dropped += cut;
            }
        }));
        Self { sender, target, buf, open: Arc::new(AtomicBool::new(false)), _sub: sub }
    }

    /// Starts polling the vehicle for output. Idempotent.
    pub fn open(&self) {
        if self.open.swap(true, Ordering::AcqRel) {
            return;
        }
        let (sender, target, open) = (self.sender.clone(), self.target.clone(), self.open.clone());
        let _ = std::thread::Builder::new().name("gcs-console".into()).spawn(move || {
            while open.load(Ordering::Acquire) {
                if let Some(t) = target() {
                    let _ = sender.send(&request(&t, &[], true));
                }
                std::thread::sleep(Duration::from_millis(200));
            }
        });
    }

    pub fn close(&self) {
        self.open.store(false, Ordering::Release);
    }

    /// Sends `line` plus a newline. Long lines are split into 70-byte messages.
    pub fn send(&self, line: &str) -> Result<(), String> {
        let t = (self.target)().ok_or("no vehicle")?;
        let mut bytes = line.as_bytes().to_vec();
        bytes.push(b'\n');
        for c in bytes.chunks(CHUNK) {
            self.sender.send(&request(&t, c, true))?;
        }
        Ok(())
    }

    /// Output since `from` (an earlier `next`). If the buffer was trimmed past `from`, starts at the oldest kept text.
    pub fn read(&self, from: usize) -> ConsoleRead {
        let g = lock(&self.buf);
        let total = g.dropped + g.text.len();
        let start = from.saturating_sub(g.dropped).min(g.text.len());
        let mut s = start;
        while !g.text.is_char_boundary(s) {
            s += 1;
        }
        ConsoleRead { next: total, text: g.text[s..].to_string() }
    }

    pub fn clear(&self) {
        let mut g = lock(&self.buf);
        g.dropped += g.text.len();
        g.text.clear();
    }
}

impl Drop for Console {
    fn drop(&mut self) {
        self.open.store(false, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::{Autopilot, Target, VehicleClass};

    #[derive(Default)]
    struct Rec(Mutex<Vec<SERIAL_CONTROL_DATA>>);
    impl MavSender for Rec {
        fn send(&self, m: &MavMessage) -> Result<(), String> {
            if let MavMessage::SERIAL_CONTROL(d) = m {
                self.0.lock().unwrap().push(d.clone());
            }
            Ok(())
        }
    }

    fn reply(sink: &crate::core::mavlink::MessageSink, text: &str) {
        let mut data = [0u8; CHUNK];
        data[..text.len()].copy_from_slice(text.as_bytes());
        sink(&MavHeader::default(), &MavMessage::SERIAL_CONTROL(SERIAL_CONTROL_DATA { device: SerialControlDev::SERIAL_CONTROL_DEV_SHELL, count: text.len() as u8, data, ..Default::default() }));
    }

    fn setup() -> (Console, Arc<Rec>, MessageRouter) {
        let router = MessageRouter::new();
        let rec = Arc::new(Rec::default());
        let target: TargetFn = Arc::new(|| Some(Target { system_id: 1, component_id: 1, autopilot: Autopilot::ArduPilot, class: VehicleClass::Copter }));
        (Console::start(rec.clone(), &router, target), rec, router)
    }

    #[test]
    fn collects_output_and_reads_incrementally() {
        let (c, _rec, router) = setup();
        let sink = router.sink();
        reply(&sink, "nsh> ver\n");
        let r = c.read(0);
        assert_eq!(r.text, "nsh> ver\n");
        reply(&sink, "PX4 v1.14\n");
        let r2 = c.read(r.next);
        assert_eq!(r2.text, "PX4 v1.14\n");
        assert_eq!(c.read(r2.next).text, "");
        c.clear();
        assert_eq!(c.read(0).text, "");
    }

    #[test]
    fn ignores_other_devices_and_splits_long_lines() {
        let (c, rec, router) = setup();
        router.sink()(&MavHeader::default(), &MavMessage::SERIAL_CONTROL(SERIAL_CONTROL_DATA { device: SerialControlDev::SERIAL_CONTROL_DEV_GPS1, count: 3, ..Default::default() }));
        assert_eq!(c.read(0).text, "");
        c.send(&"x".repeat(150)).unwrap();
        let sent = rec.0.lock().unwrap();
        assert_eq!(sent.iter().map(|d| d.count as usize).collect::<Vec<_>>(), vec![70, 70, 11]); // 150 + '\n'
        assert!(sent[0].flags.contains(SerialControlFlag::SERIAL_CONTROL_FLAG_RESPOND));
    }

    #[test]
    fn buffer_is_bounded_and_offsets_stay_absolute() {
        let (c, _rec, router) = setup();
        let sink = router.sink();
        let line = "a".repeat(60);
        for _ in 0..1200 {
            reply(&sink, &line);
        }
        let all = c.read(0);
        assert_eq!(all.next, 1200 * 60);
        assert!(all.text.len() <= MAX_BUF);
        assert_eq!(c.read(all.next).text, "");
    }
}

/// Protocol-neutral vehicle-console boundary used by the UI shell. `Console` is the MAVLink (SERIAL_CONTROL) implementation.
pub trait ConsoleClient: Send {
    fn open(&self);
    fn close(&self);
    fn send(&self, line: &str) -> Result<(), String>;
    fn read(&self, from: usize) -> ConsoleRead;
    fn clear(&self);
}

impl ConsoleClient for Console {
    fn open(&self) {
        Console::open(self)
    }
    fn close(&self) {
        Console::close(self)
    }
    fn send(&self, line: &str) -> Result<(), String> {
        Console::send(self, line)
    }
    fn read(&self, from: usize) -> ConsoleRead {
        Console::read(self, from)
    }
    fn clear(&self) {
        Console::clear(self)
    }
}
