//! Byte-stream MAVLink connection used for serial (USB, Bluetooth Classic SPP) and BLE.
//!
//! Why not `mavlink`'s own serial connection:
//! * its `recv` holds the port lock while blocking, so `send` (heartbeats, commands) waits for
//!   the next inbound frame; here reader and writer are separate halves with separate locks;
//! * its `recv` never returns on silence or on a stream of garbage (wrong baud), so neither the
//!   link's silence timeout nor auto-baud could work. Every `recv` here returns within
//!   `recv_budget` (`ErrorKind::TimedOut` if no valid frame arrived);
//! * MAVLink 1 and 2 are both accepted. Once the vehicle is heard speaking v1 (common on
//!   Bluetooth modules configured with `SERIALn_PROTOCOL = 1`), we send v1 too.
//! * JIYI P2 flight controllers speak MAVLink 1 with a different start byte (0xEB instead of
//!   0xFE; found by reverse-engineering the vendor tool). A frame starting with 0xEB is accepted
//!   only if it carries a valid MAVLink 1 CRC once the start byte is rewritten, so line noise
//!   can't switch a normal vehicle into P2 mode. Once a P2 is heard we answer in its dialect;
//!   hearing a normal frame switches back. Vehicles that never send 0xEB are not affected.
//!
//! A timeout that lands in the middle of a frame drops that frame; on these links that's the
//! same as a CRC error, which the link already tolerates.
use mavlink::error::{MessageReadError, MessageWriteError};
use mavlink::peek_reader::PeekReader;
use mavlink::{MavConnection, MavHeader, MavlinkVersion, Message};
use std::io::{self, ErrorKind, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const STX_V1: u8 = 0xFE;
const STX_V2: u8 = 0xFD;
/// Start byte of JIYI P2 (MAVLink 1 framing otherwise).
pub const STX_P2: u8 = 0xEB;

/// Facts about the link that the transport learns while reading, shared with whoever opened it.
#[derive(Debug, Default)]
pub struct LinkFlags {
    p2: AtomicBool,
    /// Switches the JIYI P2 dialect off for this one link (tests, per-link control).
    p2_off: AtomicBool,
}

/// App-wide kill switch for the JIYI P2 dialect ("P2 mode: Off"). Live: it applies to links already open.
static P2_DISABLED: AtomicBool = AtomicBool::new(false);

pub fn set_p2_enabled(on: bool) {
    P2_DISABLED.store(!on, Ordering::Relaxed);
}

pub fn p2_enabled() -> bool {
    !P2_DISABLED.load(Ordering::Relaxed)
}

impl LinkFlags {
    fn enabled(&self) -> bool {
        p2_enabled() && !self.p2_off.load(Ordering::Relaxed)
    }

    /// Turns the P2 dialect off (or back on) for this link only.
    pub fn set_p2_enabled(&self, on: bool) {
        self.p2_off.store(!on, Ordering::Relaxed);
    }

    /// The link is speaking the JIYI P2 dialect: the peer's last valid frame was a P2 (0xEB) frame,
    /// and P2 mode has not been switched off.
    pub fn p2(&self) -> bool {
        self.p2.load(Ordering::Relaxed) && self.enabled()
    }
}

/// Wraps a reader so that reads fail with `TimedOut` once `deadline` has passed, even if the
/// inner reader keeps producing bytes (garbage at the wrong baud rate never "times out").
pub struct DeadlineReader<R> {
    inner: R,
    deadline: Instant,
}

impl<R: Read> Read for DeadlineReader<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if Instant::now() >= self.deadline {
            return Err(io::Error::new(ErrorKind::TimedOut, "recv budget exhausted"));
        }
        match self.inner.read(buf) {
            // Some serial drivers report a timeout as a 0-byte read; that is not EOF here.
            Ok(0) if !buf.is_empty() => Err(io::Error::new(ErrorKind::TimedOut, "no data")),
            r => r,
        }
    }
}

/// Does a P2 header (message id, payload length) name a message we know, with a payload that fits it?
///
/// The P2 speaks the old MAVLink 1 definitions, which lack the extension fields that newer
/// dialects append (SYS_STATUS, GPS_RAW_INT, MISSION_CURRENT, STATUSTEXT, ...). Those frames are
/// *shorter* than the dialect's full length, so the length may be anything up to the full length
/// (missing trailing fields read as zero). An exact match here rejected them, and skipping them
/// byte by byte exposed their payload bytes (0xFD / 0xFE) to the MAVLink 1/2 start-byte paths,
/// which then waited for up to 270 bytes: the HUD froze for ~0.5 s and good frames were lost.
fn p2_header_plausible<M: Message>(msgid: u8, len: usize) -> bool {
    M::default_message_from_id(msgid as u32).map_or(false, |m| len <= m.ser(MavlinkVersion::V1, &mut [0u8; 255]))
}

pub struct StreamConnection<R, W> {
    reader: Mutex<PeekReader<DeadlineReader<R>>>,
    writer: Mutex<W>,
    sequence: AtomicU8,
    /// Version we send with. Starts at the configured version, follows what the vehicle speaks.
    send_v1: AtomicBool,
    recv_budget: Duration,
    flags: Arc<LinkFlags>,
}

impl<R: Read, W: Write> StreamConnection<R, W> {
    /// `reader` should itself time out reasonably fast (≈100–250 ms) so the budget is honored.
    pub fn new(reader: R, writer: W, recv_budget: Duration) -> Self {
        Self {
            reader: Mutex::new(PeekReader::new(DeadlineReader { inner: reader, deadline: Instant::now() })),
            writer: Mutex::new(writer),
            sequence: AtomicU8::new(0),
            send_v1: AtomicBool::new(false),
            recv_budget,
            flags: Arc::new(LinkFlags::default()),
        }
    }

    /// Shared handle on what the reader has learned about the peer (see [`LinkFlags`]).
    pub fn flags(&self) -> Arc<LinkFlags> {
        self.flags.clone()
    }

    /// True once the peer was heard speaking MAVLink 1.
    pub fn peer_is_v1(&self) -> bool {
        self.send_v1.load(Ordering::Relaxed)
    }

    fn read_one<M: Message>(&self) -> Result<(MavHeader, M), MessageReadError> {
        let mut r = self.reader.lock().unwrap_or_else(|e| e.into_inner());
        r.reader_mut().deadline = Instant::now() + self.recv_budget;
        loop {
            let first = r.peek_exact(1)?[0];
            match first {
                STX_V2 => {
                    let out = mavlink::read_v2_msg(&mut r);
                    if out.is_ok() {
                        self.send_v1.store(false, Ordering::Relaxed);
                        self.flags.p2.store(false, Ordering::Relaxed);
                    }
                    return out;
                }
                STX_V1 => {
                    let out = mavlink::read_v1_msg(&mut r);
                    if out.is_ok() {
                        self.send_v1.store(true, Ordering::Relaxed);
                        self.flags.p2.store(false, Ordering::Relaxed);
                    }
                    return out;
                }
                STX_P2 if !self.flags.enabled() => {
                    r.consume(1); // P2 mode is off: 0xEB is just a byte
                }
                STX_P2 => {
                    // STX LEN SEQ SYS COMP MSGID PAYLOAD CRC(2): 8 + LEN bytes. Re-frame as
                    // MAVLink 1 and let the library check the CRC; consume the real frame only
                    // when it is valid, otherwise treat the byte as noise.
                    //
                    // Check the header before waiting for the whole frame: a stray 0xEB in the
                    // noise of a normal link would otherwise make us wait for up to 243 more
                    // bytes, which on a quiet link is seconds. A real header names a known
                    // message whose MAVLink 1 length matches exactly.
                    let (len, id) = {
                        let h = r.peek_exact(6)?;
                        (h[1] as usize, h[5])
                    };
                    if !p2_header_plausible::<M>(id, len) {
                        r.consume(1);
                        continue;
                    }
                    let mut frame = r.peek_exact(8 + len)?.to_vec();
                    frame[0] = STX_V1;
                    let mut cur = PeekReader::new(io::Cursor::new(frame));
                    match mavlink::read_v1_msg::<M, _>(&mut cur) {
                        Ok(msg) => {
                            r.consume(8 + len);
                            self.send_v1.store(true, Ordering::Relaxed);
                            self.flags.p2.store(true, Ordering::Relaxed);
                            return Ok(msg);
                        }
                        Err(_) => {
                            r.consume(1);
                        }
                    }
                }
                _ => {
                    r.consume(1);
                }
            }
        }
    }
}

impl<M: Message, R: Read + Send, W: Write + Send> MavConnection<M> for StreamConnection<R, W> {
    fn recv(&self) -> Result<(MavHeader, M), MessageReadError> {
        self.read_one()
    }

    fn send(&self, header: &MavHeader, data: &M) -> Result<usize, MessageWriteError> {
        let header = MavHeader { sequence: self.sequence.fetch_add(1, Ordering::Relaxed), ..*header };
        let p2 = self.flags.p2();
        let version = if self.peer_is_v1() || p2 { MavlinkVersion::V1 } else { MavlinkVersion::V2 };
        // Encode first so the frame goes out in one write (BLE chunking / serial atomicity).
        let mut buf = Vec::with_capacity(280);
        mavlink::write_versioned_msg(&mut buf, version, header, data)?;
        if p2 && buf.first() == Some(&STX_V1) {
            buf[0] = STX_P2; // the CRC does not cover the start byte
        }
        let mut w = self.writer.lock().unwrap_or_else(|e| e.into_inner());
        w.write_all(&buf)?;
        w.flush()?;
        Ok(buf.len())
    }

    /// The version is negotiated from what the vehicle sends; an explicit V1 forces v1 sends.
    fn set_protocol_version(&mut self, version: MavlinkVersion) {
        self.send_v1.store(version == MavlinkVersion::V1, Ordering::Relaxed);
    }

    fn get_protocol_version(&self) -> MavlinkVersion {
        if self.peer_is_v1() {
            MavlinkVersion::V1
        } else {
            MavlinkVersion::V2
        }
    }
}

/// In-memory pipe for tests and for adapting push-style transports (BLE notifications) to `Read`.
/// Reads block for at most `timeout`, then return `TimedOut`; after the sender is dropped they
/// return `BrokenPipe` (the link treats that as "connection lost").
pub struct ChannelReader {
    rx: std::sync::mpsc::Receiver<Vec<u8>>,
    pending: Vec<u8>,
    pos: usize,
    timeout: Duration,
}

impl ChannelReader {
    pub fn new(rx: std::sync::mpsc::Receiver<Vec<u8>>, timeout: Duration) -> Self {
        Self { rx, pending: Vec::new(), pos: 0, timeout }
    }
}

impl Read for ChannelReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        use std::sync::mpsc::RecvTimeoutError;
        while self.pos >= self.pending.len() {
            match self.rx.recv_timeout(self.timeout) {
                Ok(chunk) => {
                    self.pending = chunk;
                    self.pos = 0;
                }
                Err(RecvTimeoutError::Timeout) => return Err(io::Error::new(ErrorKind::TimedOut, "no data")),
                Err(RecvTimeoutError::Disconnected) => return Err(io::Error::new(ErrorKind::BrokenPipe, "stream closed")),
            }
        }
        let n = buf.len().min(self.pending.len() - self.pos);
        buf[..n].copy_from_slice(&self.pending[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

/// Encodes one message the way a vehicle would (tests, probes).
pub fn encode<M: Message>(version: MavlinkVersion, header: MavHeader, msg: &M) -> Vec<u8> {
    let mut buf = Vec::new();
    let _ = mavlink::write_versioned_msg(&mut buf, version, header, msg);
    buf
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::ardupilotmega::{MavMessage, HEARTBEAT_DATA};
    use std::sync::mpsc;
    use std::sync::{Arc, Mutex as StdMutex};

    #[derive(Clone, Default)]
    struct Sink(Arc<StdMutex<Vec<u8>>>);
    impl Write for Sink {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(b);
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn hb() -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA::default())
    }
    const VEH: MavHeader = MavHeader { system_id: 1, component_id: 1, sequence: 0 };

    fn conn(budget_ms: u64) -> (StreamConnection<ChannelReader, Sink>, mpsc::Sender<Vec<u8>>, Sink) {
        let (tx, rx) = mpsc::channel();
        let sink = Sink::default();
        (StreamConnection::new(ChannelReader::new(rx, Duration::from_millis(20)), sink.clone(), Duration::from_millis(budget_ms)), tx, sink)
    }

    #[test]
    fn parses_v2_split_across_chunks_with_leading_noise() {
        let (c, tx, _) = conn(500);
        let mut bytes = vec![0x00, 0x13, 0x37];
        bytes.extend(encode(MavlinkVersion::V2, VEH, &hb()));
        // BLE delivers 20-byte notifications
        for chunk in bytes.chunks(7) {
            tx.send(chunk.to_vec()).unwrap();
        }
        let (h, m): (MavHeader, MavMessage) = c.recv().unwrap();
        assert_eq!(h.system_id, 1);
        assert!(matches!(m, MavMessage::HEARTBEAT(_)));
        assert!(!c.peer_is_v1());
    }

    #[test]
    fn v1_peer_switches_send_version() {
        let (c, tx, sink) = conn(500);
        tx.send(encode(MavlinkVersion::V1, VEH, &hb())).unwrap();
        let _: (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(c.peer_is_v1());
        MavConnection::<MavMessage>::send(&c, &MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb()).unwrap();
        assert_eq!(sink.0.lock().unwrap()[0], STX_V1);
    }

    /// X.25 CRC as MAVLink uses it (test helper; independent of the library under test).
    fn x25(bytes: &[u8], extra: u8) -> u16 {
        let mut crc = 0xFFFFu16;
        for &b in bytes.iter().chain(std::iter::once(&extra)) {
            let mut t = b ^ (crc & 0xFF) as u8;
            t ^= t << 4;
            let t = t as u16;
            crc = (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4);
        }
        crc
    }

    /// Regression: the P2 sends the old MAVLink 1 SYS_STATUS (31 bytes). Newer dialects append
    /// extension fields, so the full length is longer; those frames were rejected and their payload
    /// bytes then stalled the parser (HUD froze ~0.5 s, frames lost).
    #[test]
    fn p2_frames_without_dialect_extensions_are_accepted() {
        let (c, tx, _) = conn(500);
        let mut payload = vec![0u8; 31];
        payload[14] = 0x98; // voltage_battery = 0x3A98 = 15000 mV
        payload[15] = 0x3A;
        // a payload full of start-byte lookalikes must not confuse the parser either
        payload[20] = 0xFD;
        payload[22] = 0xFE;
        let mut f = vec![STX_P2, 31, 7, 1, 1, 1];
        f.extend(&payload);
        let crc = x25(&f[1..], 124);
        f.extend(crc.to_le_bytes());
        let mut bytes = f.clone();
        bytes.extend(p2_frame(&hb()));
        tx.send(bytes).unwrap();
        let (_, m): (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(matches!(m, MavMessage::SYS_STATUS(ref d) if d.voltage_battery == 15000), "{m:?}");
        let (_, m): (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(matches!(m, MavMessage::HEARTBEAT(_)));
    }

    /// A frame as a JIYI P2 sends it: MAVLink 1 with start byte 0xEB.
    fn p2_frame(msg: &MavMessage) -> Vec<u8> {
        let mut b = encode(MavlinkVersion::V1, VEH, msg);
        b[0] = STX_P2;
        b
    }

    #[test]
    fn p2_frame_is_parsed_and_switches_replies_to_p2_dialect() {
        let (c, tx, sink) = conn(500);
        let flags = c.flags();
        assert!(!flags.p2());
        // split into small chunks: the frame arrives piecemeal on a real serial port
        for chunk in p2_frame(&hb()).chunks(3) {
            tx.send(chunk.to_vec()).unwrap();
        }
        let (h, m): (MavHeader, MavMessage) = c.recv().unwrap();
        assert_eq!(h.system_id, 1);
        assert!(matches!(m, MavMessage::HEARTBEAT(_)));
        assert!(flags.p2());
        MavConnection::<MavMessage>::send(&c, &MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb()).unwrap();
        let sent = sink.0.lock().unwrap().clone();
        assert_eq!(sent[0], STX_P2, "reply must use the P2 start byte");
        // identical to a MAVLink 1 frame apart from the start byte (CRC does not cover it)
        let mut v1 = encode(MavlinkVersion::V1, MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb());
        v1[0] = STX_P2;
        assert_eq!(sent, v1);
    }

    #[test]
    fn p2_frame_with_bad_crc_is_noise_and_does_not_switch_mode() {
        let (c, tx, _) = conn(300);
        let mut bad = p2_frame(&hb());
        let n = bad.len();
        bad[n - 1] ^= 0x55;
        tx.send(bad).unwrap();
        // a good frame follows; the bad one must be skipped without eating it
        tx.send(encode(MavlinkVersion::V2, VEH, &hb())).unwrap();
        let (_, m): (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(matches!(m, MavMessage::HEARTBEAT(_)));
        assert!(!c.flags().p2(), "noise must not put a normal vehicle into P2 mode");
        assert!(!c.peer_is_v1());
    }

    #[test]
    fn normal_vehicles_never_trigger_p2_mode() {
        for v in [MavlinkVersion::V1, MavlinkVersion::V2] {
            let (c, tx, sink) = conn(500);
            // payload-free noise containing 0xEB bytes in front of a valid frame
            let mut bytes = vec![0xEB, 0xEB, 0x03, 0xEB, 0x00, 0x01];
            bytes.extend(encode(v, VEH, &hb()));
            tx.send(bytes).unwrap();
            let _: (MavHeader, MavMessage) = c.recv().unwrap();
            assert!(!c.flags().p2());
            MavConnection::<MavMessage>::send(&c, &MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb()).unwrap();
            assert_ne!(sink.0.lock().unwrap()[0], STX_P2);
        }
    }

    #[test]
    fn p2_mode_off_ignores_p2_frames_and_never_replies_in_p2() {
        let (c, tx, sink) = conn(300);
        c.flags().set_p2_enabled(false);
        tx.send(p2_frame(&hb())).unwrap();
        assert!(MavConnection::<MavMessage>::recv(&c).is_err(), "a P2 frame is noise while P2 mode is off");
        assert!(!c.flags().p2());
        // A standard vehicle still works with P2 mode off.
        tx.send(encode(MavlinkVersion::V2, VEH, &hb())).unwrap();
        let _: (MavHeader, MavMessage) = c.recv().unwrap();
        MavConnection::<MavMessage>::send(&c, &MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb()).unwrap();
        assert_eq!(sink.0.lock().unwrap()[0], STX_V2);
    }

    #[test]
    fn switching_p2_mode_off_mid_session_stops_p2_replies() {
        let (c, tx, sink) = conn(500);
        tx.send(p2_frame(&hb())).unwrap();
        let _: (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(c.flags().p2());
        c.flags().set_p2_enabled(false);
        assert!(!c.flags().p2());
        MavConnection::<MavMessage>::send(&c, &MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb()).unwrap();
        assert_ne!(sink.0.lock().unwrap()[0], STX_P2, "no P2 frame may be sent once P2 mode is off");
    }

    #[test]
    fn hearing_a_normal_frame_after_p2_switches_back() {
        let (c, tx, sink) = conn(500);
        tx.send(p2_frame(&hb())).unwrap();
        let _: (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(c.flags().p2());
        tx.send(encode(MavlinkVersion::V2, VEH, &hb())).unwrap();
        let _: (MavHeader, MavMessage) = c.recv().unwrap();
        assert!(!c.flags().p2());
        MavConnection::<MavMessage>::send(&c, &MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &hb()).unwrap();
        assert_eq!(sink.0.lock().unwrap()[0], STX_V2);
    }

    #[test]
    fn silence_times_out() {
        let (c, _tx, _) = conn(100);
        let t = Instant::now();
        match MavConnection::<MavMessage>::recv(&c) {
            Err(MessageReadError::Io(e)) => assert_eq!(e.kind(), ErrorKind::TimedOut),
            other => panic!("{other:?}"),
        }
        assert!(t.elapsed() < Duration::from_millis(400));
    }

    #[test]
    fn endless_garbage_still_returns_within_budget() {
        let (c, tx, _) = conn(150);
        let stop = Arc::new(AtomicBool::new(false));
        let s2 = stop.clone();
        // garbage full of fake STX bytes, like a wrong baud rate produces
        let feeder = std::thread::spawn(move || {
            while !s2.load(Ordering::Relaxed) {
                if tx.send(vec![0xFD, 0x09, 0x00, 0x00, 0x11, 0xFE, 0x22, 0xFD, 0x33, 0x44, 0x55, 0x66]).is_err() {
                    break;
                }
                std::thread::sleep(Duration::from_millis(1));
            }
        });
        let t = Instant::now();
        let r = MavConnection::<MavMessage>::recv(&c);
        stop.store(true, Ordering::Relaxed);
        feeder.join().unwrap();
        assert!(r.is_err());
        assert!(t.elapsed() < Duration::from_millis(600), "{:?}", t.elapsed());
    }

    #[test]
    fn closed_stream_is_broken_pipe() {
        let (c, tx, _) = conn(500);
        drop(tx);
        match MavConnection::<MavMessage>::recv(&c) {
            Err(MessageReadError::Io(e)) => assert_eq!(e.kind(), ErrorKind::BrokenPipe),
            other => panic!("{other:?}"),
        }
    }
}
