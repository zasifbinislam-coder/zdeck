//! DroneCAN (UAVCAN v0) transport layer: CAN identifiers, tail bytes and multi-frame transfers.
//!
//! Layout follows the UAVCAN v0.1 specification (as implemented by libcanard and pydronecan):
//!
//! * message frame id  = `priority(5) | type_id(16) | 0 | source(7)`
//! * service frame id  = `priority(5) | type_id(8) | request(1) | dest(7) | 1 | source(7)`
//! * the last data byte of every frame is the *tail byte*: `SOT | EOT | toggle | transfer_id(5)`
//! * payloads over 7 bytes are split in 7-byte chunks; a CRC-16/CCITT-FALSE seeded with the data
//!   type signature is prepended (little endian) to the first chunk, the toggle bit starts at 0 and
//!   alternates.
//!
//! Anonymous frames (source 0) are not used by anything this GCS talks to and are ignored.
use std::collections::HashMap;
use std::time::{Duration, Instant};

/// Bit 31 of the MAVLink `CAN_FRAME.id` field marks an extended (29-bit) identifier.
pub const EXTENDED_FLAG: u32 = 0x8000_0000;
const ID_MASK: u32 = 0x1FFF_FFFF;
/// Longest payload we will reassemble; real DroneCAN payloads stay well below this.
const MAX_PAYLOAD: usize = 1024;
/// A partly received multi-frame transfer older than this is dropped.
const TRANSFER_TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    Message { type_id: u16 },
    Service { type_id: u8, request: bool, dest: u8 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FrameId {
    pub priority: u8,
    pub kind: Kind,
    pub source: u8,
}

impl FrameId {
    /// The 29-bit CAN identifier (without the extended flag).
    pub fn encode(&self) -> u32 {
        let p = (self.priority as u32 & 0x1F) << 24;
        match self.kind {
            Kind::Message { type_id } => p | (type_id as u32) << 8 | (self.source as u32 & 0x7F),
            Kind::Service { type_id, request, dest } => {
                p | (type_id as u32) << 16 | (request as u32) << 15 | (dest as u32 & 0x7F) << 8 | 0x80 | (self.source as u32 & 0x7F)
            }
        }
    }

    /// Parses a 29-bit identifier. `None` for anonymous messages (source node 0).
    pub fn decode(raw: u32) -> Option<FrameId> {
        let raw = raw & ID_MASK;
        let source = (raw & 0x7F) as u8;
        if source == 0 {
            return None;
        }
        let priority = (raw >> 24) as u8;
        let kind = if raw & 0x80 != 0 {
            Kind::Service { type_id: (raw >> 16) as u8, request: raw & 0x8000 != 0, dest: ((raw >> 8) & 0x7F) as u8 }
        } else {
            Kind::Message { type_id: (raw >> 8) as u16 }
        };
        Some(FrameId { priority, kind, source })
    }
}

/// One CAN frame ready to put on the bus (id includes no extended flag).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u32,
    pub data: Vec<u8>,
    /// A CAN FD frame (up to 64 data bytes, lengths rounded up to 12, 16, 20, 24, 32, 48 or 64).
    pub fd: bool,
}

/// The next CAN FD frame length (in bytes) that can carry `n` bytes.
fn fd_round_up(n: usize) -> usize {
    match n {
        0..=8 => n,
        9..=12 => 12,
        13..=16 => 16,
        17..=20 => 20,
        21..=24 => 24,
        25..=32 => 32,
        33..=48 => 48,
        _ => 64,
    }
}

fn crc_add_byte(mut crc: u16, byte: u8) -> u16 {
    crc ^= (byte as u16) << 8;
    for _ in 0..8 {
        crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
    }
    crc
}

/// CRC-16/CCITT-FALSE over the 8 signature bytes (least significant first), then the payload.
pub fn transfer_crc(signature: u64, payload: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for i in 0..8 {
        crc = crc_add_byte(crc, (signature >> (8 * i)) as u8);
    }
    for &b in payload {
        crc = crc_add_byte(crc, b);
    }
    crc
}

fn tail(sot: bool, eot: bool, toggle: bool, transfer_id: u8) -> u8 {
    (sot as u8) << 7 | (eot as u8) << 6 | (toggle as u8) << 5 | (transfer_id & 0x1F)
}

/// Splits one transfer into CAN frames (classic CAN, 8 bytes per frame).
pub fn encode_transfer(id: &FrameId, transfer_id: u8, payload: &[u8], signature: u64) -> Vec<CanFrame> {
    let can_id = id.encode();
    if payload.len() <= 7 {
        let mut data = payload.to_vec();
        data.push(tail(true, true, false, transfer_id));
        return vec![CanFrame { id: can_id, data, fd: false }];
    }
    let crc = transfer_crc(signature, payload);
    let mut stream = Vec::with_capacity(payload.len() + 2);
    stream.extend_from_slice(&crc.to_le_bytes());
    stream.extend_from_slice(payload);
    let chunks: Vec<&[u8]> = stream.chunks(7).collect();
    let last = chunks.len() - 1;
    chunks
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let mut data = c.to_vec();
            data.push(tail(i == 0, i == last, i % 2 == 1, transfer_id));
            CanFrame { id: can_id, data, fd: false }
        })
        .collect()
}

/// Splits one transfer into CAN FD frames, the way libcanard does: up to 63 data bytes plus the tail
/// byte per frame, and the last (or only) frame padded with zeros up to the next valid FD length. The
/// padding sits before the tail byte, and in a multi-frame transfer it is covered by the CRC, so the
/// receiver's payload ends with it (FD types therefore never use tail-array optimization).
pub fn encode_transfer_fd(id: &FrameId, transfer_id: u8, payload: &[u8], signature: u64) -> Vec<CanFrame> {
    const DATA: usize = 63;
    let can_id = id.encode();
    if payload.len() <= DATA {
        let mut data = payload.to_vec();
        data.resize(fd_round_up(payload.len() + 1) - 1, 0);
        data.push(tail(true, true, false, transfer_id));
        return vec![CanFrame { id: can_id, data, fd: true }];
    }
    // The last frame carries (payload + 2) % 63 bytes, rounded up with zeros that the CRC also covers.
    let rem = (payload.len() + 2) % DATA;
    let pad = if rem == 0 { 0 } else { fd_round_up(rem + 1) - 1 - rem };
    let mut padded = payload.to_vec();
    padded.resize(payload.len() + pad, 0);
    let crc = transfer_crc(signature, &padded);
    let mut stream = Vec::with_capacity(padded.len() + 2);
    stream.extend_from_slice(&crc.to_le_bytes());
    stream.extend_from_slice(&padded);
    let chunks: Vec<&[u8]> = stream.chunks(DATA).collect();
    let last = chunks.len() - 1;
    chunks
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let mut data = c.to_vec();
            data.push(tail(i == 0, i == last, i % 2 == 1, transfer_id));
            CanFrame { id: can_id, data, fd: true }
        })
        .collect()
}

/// A fully reassembled transfer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Transfer {
    pub id: FrameId,
    pub transfer_id: u8,
    pub payload: Vec<u8>,
    /// Arrived as CAN FD frames: the sender uses no tail-array optimization, so arrays carry a length.
    pub fd: bool,
}

struct Partial {
    buf: Vec<u8>,
    next_toggle: bool,
    transfer_id: u8,
    started: Instant,
}

/// Reassembles incoming frames into transfers.
#[derive(Default)]
pub struct Assembler {
    partial: HashMap<u32, Partial>,
}

impl Assembler {
    pub fn new() -> Self {
        Self::default()
    }

    /// Feeds one frame (`raw_id` may carry the extended flag). Returns a transfer when it completes.
    /// `signature` maps a frame id to its data type signature (needed to check multi-frame CRCs);
    /// multi-frame transfers of unknown types are dropped.
    pub fn push(&mut self, raw_id: u32, data: &[u8], now: Instant, signature: &dyn Fn(&FrameId) -> Option<u64>) -> Option<Transfer> {
        self.push_fd(raw_id, data, false, now, signature)
    }

    /// Like [`push`](Self::push), saying whether the frame was a CAN FD frame.
    pub fn push_fd(&mut self, raw_id: u32, data: &[u8], fd: bool, now: Instant, signature: &dyn Fn(&FrameId) -> Option<u64>) -> Option<Transfer> {
        let (&tail_byte, body) = data.split_last()?;
        let id = FrameId::decode(raw_id)?;
        let (sot, eot, toggle, tid) = (tail_byte & 0x80 != 0, tail_byte & 0x40 != 0, tail_byte & 0x20 != 0, tail_byte & 0x1F);
        // Same source/destination/type share one reassembly slot, whatever the priority.
        let key = raw_id & ID_MASK & !(0x1F << 24);

        self.partial.retain(|_, p| now.duration_since(p.started) < TRANSFER_TIMEOUT);

        if sot && eot {
            self.partial.remove(&key);
            return Some(Transfer { id, transfer_id: tid, payload: body.to_vec(), fd });
        }
        if sot {
            self.partial.insert(key, Partial { buf: body.to_vec(), next_toggle: !toggle, transfer_id: tid, started: now });
            return None;
        }
        let p = self.partial.get_mut(&key)?;
        if p.transfer_id != tid || p.next_toggle != toggle {
            return None; // a stray or duplicated frame: keep waiting for the right one
        }
        p.buf.extend_from_slice(body);
        if p.buf.len() > MAX_PAYLOAD + 2 {
            self.partial.remove(&key);
            return None;
        }
        if !eot {
            p.next_toggle = !p.next_toggle;
            return None;
        }
        let p = self.partial.remove(&key)?;
        if p.buf.len() < 2 {
            return None;
        }
        let sig = signature(&id)?;
        let want = u16::from_le_bytes([p.buf[0], p.buf[1]]);
        let payload = p.buf[2..].to_vec();
        (transfer_crc(sig, &payload) == want).then_some(Transfer { id, transfer_id: tid, payload, fd })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sig(_: &FrameId) -> Option<u64> {
        Some(0xee468a8121c46a9e)
    }

    #[test]
    fn id_round_trip() {
        let m = FrameId { priority: 31, kind: Kind::Message { type_id: 341 }, source: 10 };
        assert_eq!(m.encode(), 0x1F01_550A);
        assert_eq!(FrameId::decode(0x9F01_550A), Some(m)); // extended flag is ignored
        let s = FrameId { priority: 24, kind: Kind::Service { type_id: 1, request: true, dest: 10, }, source: 126 };
        assert_eq!(FrameId::decode(s.encode()), Some(s));
        assert_eq!(s.encode(), 0x1801_8A00 | 0x80 | 126);
        assert_eq!(FrameId::decode(0x1F01_5500), None); // anonymous
    }

    /// Identifiers seen on the wire from a real ArduPilot SITL node (id 10).
    #[test]
    fn real_sitl_ids() {
        let id = FrameId::decode(0x984e_270a).unwrap();
        assert_eq!(id.source, 10);
        assert_eq!(id.kind, Kind::Message { type_id: 0x4e27 });
        assert_eq!(id.priority, 24);
    }

    #[test]
    fn crc_known_value() {
        // The standard CRC-16/CCITT-FALSE check value: "123456789" -> 0x29B1.
        let mut crc = 0xFFFFu16;
        for &b in b"123456789" {
            crc = super::crc_add_byte(crc, b);
        }
        assert_eq!(crc, 0x29B1);
    }

    #[test]
    fn single_frame() {
        let id = FrameId { priority: 24, kind: Kind::Message { type_id: 341 }, source: 5 };
        let f = encode_transfer(&id, 3, &[1, 2, 3], 0);
        assert_eq!(f.len(), 1);
        assert_eq!(f[0].data, vec![1, 2, 3, 0xC3]);
    }

    #[test]
    fn multi_frame_round_trip() {
        let id = FrameId { priority: 24, kind: Kind::Service { type_id: 1, request: false, dest: 126 }, source: 42 };
        let payload: Vec<u8> = (0..100u8).collect();
        let frames = encode_transfer(&id, 7, &payload, 0xee468a8121c46a9e);
        assert!(frames.len() > 2);
        assert_eq!(frames[0].data.last().unwrap() & 0xE0, 0x80); // SOT, toggle 0
        assert_eq!(frames[1].data.last().unwrap() & 0xE0, 0x20); // toggle 1
        assert!(frames.last().unwrap().data.last().unwrap() & 0x40 != 0); // EOT
        let mut a = Assembler::new();
        let now = Instant::now();
        let mut got = None;
        for f in &frames {
            got = a.push(f.id | EXTENDED_FLAG, &f.data, now, &sig).or(got);
        }
        let t = got.expect("transfer completes");
        assert_eq!(t.payload, payload);
        assert_eq!(t.transfer_id, 7);
        assert_eq!(t.id, id);
    }

    /// FD framing rules as libcanard applies them (the byte-exact comparison with pydronecan is in `mod.rs`).
    #[test]
    fn fd_framing_matches_libcanard_rules() {
        let id = FrameId { priority: 24, kind: Kind::Message { type_id: 341 }, source: 5 };
        // Single frame: padded up to a valid FD length, tail byte last.
        let f = encode_transfer_fd(&id, 3, &[1, 2, 3, 4, 5, 6, 7, 8, 9], 0);
        assert_eq!(f.len(), 1);
        assert_eq!(f[0].data.len(), 12);
        assert_eq!(f[0].data[..9], [1, 2, 3, 4, 5, 6, 7, 8, 9]);
        assert_eq!(f[0].data[9..11], [0, 0]);
        assert_eq!(*f[0].data.last().unwrap(), 0xC3);
        assert!(f[0].fd);
        // 63 bytes is the most a single frame holds; 64 needs two.
        assert_eq!(encode_transfer_fd(&id, 0, &[7; 63], 0)[0].data.len(), 64);
        assert_eq!(encode_transfer_fd(&id, 0, &[7; 64], 0).len(), 2);
        // Small payloads need no padding at all.
        assert_eq!(encode_transfer_fd(&id, 0, &[1, 2, 3], 0)[0].data, vec![1, 2, 3, 0xC0]);
    }

    #[test]
    fn fd_round_trip_at_every_boundary() {
        let id = FrameId { priority: 24, kind: Kind::Service { type_id: 48, request: false, dest: 126 }, source: 42 };
        for len in (0..400usize).chain([500, 1000]) {
            let payload: Vec<u8> = (0..len).map(|i| (i * 5 + 1) as u8).collect();
            let frames = encode_transfer_fd(&id, 9, &payload, 0x8dcdca939f33f678);
            assert!(frames.iter().all(|f| f.fd && f.data.len() <= 64 && [0usize, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64].contains(&f.data.len())), "len {len}");
            let mut a = Assembler::new();
            let now = Instant::now();
            let mut got = None;
            for f in &frames {
                got = a.push_fd(f.id | EXTENDED_FLAG, &f.data, true, now, &|_| Some(0x8dcdca939f33f678)).or(got);
            }
            let t = got.unwrap_or_else(|| panic!("len {len} did not complete"));
            assert!(t.fd);
            // The receiver sees the payload plus whatever zero padding the last frame carried.
            assert!(t.payload.starts_with(&payload) && t.payload[payload.len()..].iter().all(|&b| b == 0) && t.payload.len() - payload.len() < 16, "len {len}");
        }
    }

    #[test]
    fn corrupt_crc_rejected() {
        let id = FrameId { priority: 24, kind: Kind::Message { type_id: 341 }, source: 5 };
        let mut frames = encode_transfer(&id, 1, &[9u8; 20], 0xee468a8121c46a9e);
        frames[1].data[0] ^= 0xFF;
        let mut a = Assembler::new();
        let now = Instant::now();
        assert!(frames.iter().all(|f| a.push(f.id, &f.data, now, &sig).is_none()));
    }

    #[test]
    fn duplicate_and_stale_frames() {
        let id = FrameId { priority: 24, kind: Kind::Message { type_id: 341 }, source: 5 };
        let payload = vec![0xAB; 30];
        let frames = encode_transfer(&id, 2, &payload, 0xee468a8121c46a9e);
        let mut a = Assembler::new();
        let t0 = Instant::now();
        a.push(frames[0].id, &frames[0].data, t0, &sig);
        a.push(frames[0].id, &frames[0].data, t0, &sig); // a duplicate start just restarts
        let mut got = None;
        for f in &frames[1..] {
            got = a.push(f.id, &f.data, t0, &sig).or(got);
        }
        assert_eq!(got.unwrap().payload, payload);
        // Too old: the partial transfer is dropped before the rest arrives.
        a.push(frames[0].id, &frames[0].data, t0, &sig);
        let late = t0 + Duration::from_secs(5);
        assert!(frames[1..].iter().all(|f| a.push(f.id, &f.data, late, &sig).is_none()));
    }

    #[test]
    fn unknown_multiframe_type_dropped() {
        let id = FrameId { priority: 24, kind: Kind::Message { type_id: 9999 }, source: 5 };
        let frames = encode_transfer(&id, 0, &[1u8; 20], 1);
        let mut a = Assembler::new();
        let now = Instant::now();
        assert!(frames.iter().all(|f| a.push(f.id, &f.data, now, &|_| None).is_none()));
    }
}
