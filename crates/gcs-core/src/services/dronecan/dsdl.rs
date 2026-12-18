//! Serialization of the few DroneCAN data types the GCS uses, written by hand against the DSDL
//! definitions in ArduPilot's `modules/DroneCAN/DSDL` and checked byte for byte against pydronecan
//! (see the tests).
//!
//! Bit order (UAVCAN v0): the stream is filled most significant bit first, but a multi-byte field
//! is split into 8-bit chunks starting from its *least* significant byte; a last short chunk holds
//! the field's top bits. Arrays at the very end of a structure drop their length prefix ("tail
//! array optimization"). Missing bits at the end of a received payload read as zero.
use super::wire::{FrameId, Kind};
use serde::{Deserialize, Serialize};

pub const NODE_STATUS_ID: u16 = 341;
pub const NODE_STATUS_SIG: u64 = 0x0f0868d0c1a7c6f1;
pub const GET_NODE_INFO_ID: u8 = 1;
pub const GET_NODE_INFO_SIG: u64 = 0xee468a8121c46a9e;
pub const RESTART_NODE_ID: u8 = 5;
pub const RESTART_NODE_SIG: u64 = 0x569e05394a3017f0;
pub const EXECUTE_OPCODE_ID: u8 = 10;
pub const EXECUTE_OPCODE_SIG: u64 = 0x3b131ac5eb69d2cd;
pub const GET_SET_ID: u8 = 11;
pub const GET_SET_SIG: u64 = 0xa7b622f939d1a4d5;
pub const BEGIN_FIRMWARE_UPDATE_ID: u8 = 40;
pub const BEGIN_FIRMWARE_UPDATE_SIG: u64 = 0xb7d725df72724126;
pub const FILE_READ_ID: u8 = 48;
pub const FILE_READ_SIG: u64 = 0x8dcdca939f33f678;
/// `uavcan.protocol.file.Read` returns at most this many bytes per answer; a shorter answer ends the file.
pub const FILE_READ_CHUNK: usize = 256;
pub const MAX_PATH: usize = 200;
pub const RESTART_MAGIC: u64 = 0xACCE551B1E;
/// Longest parameter name the GetSet service carries.
pub const MAX_PARAM_NAME: usize = 92;

/// Data type signature of the type a frame carries (needed for multi-frame CRCs).
pub fn signature_for(id: &FrameId) -> Option<u64> {
    match id.kind {
        Kind::Message { type_id: NODE_STATUS_ID } => Some(NODE_STATUS_SIG),
        Kind::Service { type_id: GET_NODE_INFO_ID, .. } => Some(GET_NODE_INFO_SIG),
        Kind::Service { type_id: RESTART_NODE_ID, .. } => Some(RESTART_NODE_SIG),
        Kind::Service { type_id: EXECUTE_OPCODE_ID, .. } => Some(EXECUTE_OPCODE_SIG),
        Kind::Service { type_id: GET_SET_ID, .. } => Some(GET_SET_SIG),
        Kind::Service { type_id: BEGIN_FIRMWARE_UPDATE_ID, .. } => Some(BEGIN_FIRMWARE_UPDATE_SIG),
        Kind::Service { type_id: FILE_READ_ID, .. } => Some(FILE_READ_SIG),
        _ => None,
    }
}

#[derive(Default)]
pub struct BitWriter {
    bytes: Vec<u8>,
    bits: usize,
}

impl BitWriter {
    pub fn new() -> Self {
        Self::default()
    }

    fn bit(&mut self, b: bool) {
        if self.bits % 8 == 0 {
            self.bytes.push(0);
        }
        if b {
            *self.bytes.last_mut().unwrap() |= 0x80 >> (self.bits % 8);
        }
        self.bits += 1;
    }

    /// Writes the low `width` bits of `value` (two's complement for negative numbers).
    pub fn put(&mut self, value: u64, width: u32) {
        let mut v = value;
        let mut left = width;
        while left > 0 {
            let n = left.min(8);
            let chunk = (v & ((1u64 << n) - 1)) as u8;
            for i in (0..n).rev() {
                self.bit(chunk >> i & 1 != 0);
            }
            v = v.checked_shr(8).unwrap_or(0);
            left -= n;
        }
    }

    pub fn put_signed(&mut self, value: i64, width: u32) {
        self.put(value as u64, width);
    }

    pub fn put_bytes(&mut self, data: &[u8]) {
        for &b in data {
            self.put(b as u64, 8);
        }
    }

    pub fn finish(self) -> Vec<u8> {
        self.bytes
    }
}

pub struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> BitReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn bit(&mut self) -> bool {
        let b = self.data.get(self.pos / 8).is_some_and(|byte| byte & (0x80 >> (self.pos % 8)) != 0);
        self.pos += 1;
        b
    }

    pub fn get(&mut self, width: u32) -> u64 {
        let mut out = 0u64;
        let mut shift = 0u32;
        let mut left = width;
        while left > 0 {
            let n = left.min(8);
            let mut chunk = 0u64;
            for _ in 0..n {
                chunk = chunk << 1 | self.bit() as u64;
            }
            if shift < 64 {
                out |= chunk << shift;
            }
            shift += 8;
            left -= n;
        }
        out
    }

    pub fn get_signed(&mut self, width: u32) -> i64 {
        let v = self.get(width);
        if width >= 64 {
            v as i64
        } else if v >> (width - 1) & 1 != 0 {
            (v | !0u64 << width) as i64
        } else {
            v as i64
        }
    }

    pub fn skip(&mut self, bits: usize) {
        self.pos += bits;
    }

    /// Whole bytes left (the reader is expected to be byte aligned when this is used).
    pub fn rest_bytes(&mut self) -> Vec<u8> {
        let start = self.pos.div_ceil(8);
        self.pos = self.data.len() * 8;
        self.data.get(start..).unwrap_or(&[]).to_vec()
    }
}

/// A dynamic `uint8[<=N]` array that ends its message. Classic CAN uses tail-array optimization (`tao`:
/// no length, the array runs to the end); CAN FD never does, so the length (`len_bits` wide) comes first.
fn put_tail_array(w: &mut BitWriter, data: &[u8], len_bits: u32, tao: bool) {
    if !tao {
        w.put(data.len() as u64, len_bits);
    }
    w.put_bytes(data);
}

fn get_tail_array(r: &mut BitReader, len_bits: u32, tao: bool) -> Vec<u8> {
    if tao {
        return r.rest_bytes();
    }
    let n = r.get(len_bits) as usize;
    (0..n).map(|_| r.get(8) as u8).collect()
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

// ---------------------------------------------------------------- uavcan.protocol.NodeStatus

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Default)]
pub struct NodeStatus {
    pub uptime_sec: u32,
    /// 0 ok, 1 warning, 2 error, 3 critical.
    pub health: u8,
    /// 0 operational, 1 initialization, 2 maintenance, 3 software update, 7 offline.
    pub mode: u8,
    pub sub_mode: u8,
    pub vendor_code: u16,
}

impl NodeStatus {
    fn write(&self, w: &mut BitWriter) {
        w.put(self.uptime_sec as u64, 32);
        w.put(self.health as u64, 2);
        w.put(self.mode as u64, 3);
        w.put(self.sub_mode as u64, 3);
        w.put(self.vendor_code as u64, 16);
    }

    fn read(r: &mut BitReader) -> Self {
        Self {
            uptime_sec: r.get(32) as u32,
            health: r.get(2) as u8,
            mode: r.get(3) as u8,
            sub_mode: r.get(3) as u8,
            vendor_code: r.get(16) as u16,
        }
    }

    pub fn encode(&self) -> Vec<u8> {
        let mut w = BitWriter::new();
        self.write(&mut w);
        w.finish()
    }

    pub fn decode(payload: &[u8]) -> Self {
        Self::read(&mut BitReader::new(payload))
    }
}

// ---------------------------------------------------------------- uavcan.protocol.GetNodeInfo

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Default)]
pub struct NodeInfo {
    pub status: NodeStatus,
    pub sw_major: u8,
    pub sw_minor: u8,
    /// Bit 0: `vcs_commit` is valid, bit 1: `image_crc` is valid.
    pub sw_flags: u8,
    pub vcs_commit: u32,
    pub image_crc: u64,
    pub hw_major: u8,
    pub hw_minor: u8,
    pub unique_id: [u8; 16],
    pub certificate: Vec<u8>,
    pub name: String,
}

impl NodeInfo {
    /// `GetNodeInfo` has an empty request.
    pub fn encode_response(&self, tao: bool) -> Vec<u8> {
        let mut w = BitWriter::new();
        self.status.write(&mut w);
        w.put(self.sw_major as u64, 8);
        w.put(self.sw_minor as u64, 8);
        w.put(self.sw_flags as u64, 8);
        w.put(self.vcs_commit as u64, 32);
        w.put(self.image_crc, 64);
        w.put(self.hw_major as u64, 8);
        w.put(self.hw_minor as u64, 8);
        w.put_bytes(&self.unique_id);
        let cert = &self.certificate[..self.certificate.len().min(255)];
        w.put(cert.len() as u64, 8);
        w.put_bytes(cert);
        put_tail_array(&mut w, &self.name.as_bytes()[..self.name.len().min(80)], 7, tao);
        w.finish()
    }

    pub fn decode_response(payload: &[u8], tao: bool) -> Self {
        let mut r = BitReader::new(payload);
        let status = NodeStatus::read(&mut r);
        let sw_major = r.get(8) as u8;
        let sw_minor = r.get(8) as u8;
        let sw_flags = r.get(8) as u8;
        let vcs_commit = r.get(32) as u32;
        let image_crc = r.get(64);
        let hw_major = r.get(8) as u8;
        let hw_minor = r.get(8) as u8;
        let mut unique_id = [0u8; 16];
        for b in unique_id.iter_mut() {
            *b = r.get(8) as u8;
        }
        let n = r.get(8) as usize;
        let certificate: Vec<u8> = (0..n).map(|_| r.get(8) as u8).collect();
        let name = text(&get_tail_array(&mut r, 7, tao));
        Self { status, sw_major, sw_minor, sw_flags, vcs_commit, image_crc, hw_major, hw_minor, unique_id, certificate, name }
    }

    pub fn has_vcs_commit(&self) -> bool {
        self.sw_flags & 1 != 0
    }
}

// ---------------------------------------------------------------- uavcan.protocol.param.*

/// `uavcan.protocol.param.Value`
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", content = "value", rename_all = "lowercase")]
pub enum ParamValue {
    Empty,
    Int(i64),
    Real(f32),
    Bool(bool),
    Str(String),
}

/// `uavcan.protocol.param.NumericValue` (limits and defaults)
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "type", content = "value", rename_all = "lowercase")]
pub enum Numeric {
    Empty,
    Int(i64),
    Real(f32),
}

impl ParamValue {
    fn write(&self, w: &mut BitWriter) {
        match self {
            ParamValue::Empty => w.put(0, 3),
            ParamValue::Int(v) => {
                w.put(1, 3);
                w.put_signed(*v, 64);
            }
            ParamValue::Real(v) => {
                w.put(2, 3);
                w.put(v.to_bits() as u64, 32);
            }
            ParamValue::Bool(v) => {
                w.put(3, 3);
                w.put(*v as u64, 8);
            }
            ParamValue::Str(s) => {
                w.put(4, 3);
                let b = &s.as_bytes()[..s.len().min(128)];
                w.put(b.len() as u64, 8);
                w.put_bytes(b);
            }
        }
    }

    fn read(r: &mut BitReader) -> Self {
        match r.get(3) {
            1 => ParamValue::Int(r.get_signed(64)),
            2 => ParamValue::Real(f32::from_bits(r.get(32) as u32)),
            3 => ParamValue::Bool(r.get(8) != 0),
            4 => {
                let n = r.get(8) as usize;
                let b: Vec<u8> = (0..n).map(|_| r.get(8) as u8).collect();
                ParamValue::Str(text(&b))
            }
            _ => ParamValue::Empty,
        }
    }

    /// Number for display and editing (`None` for empty and string values).
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            ParamValue::Int(v) => Some(*v as f64),
            ParamValue::Real(v) => Some(*v as f64),
            ParamValue::Bool(v) => Some(*v as u8 as f64),
            _ => None,
        }
    }
}

impl Numeric {
    fn write(&self, w: &mut BitWriter) {
        match self {
            Numeric::Empty => w.put(0, 2),
            Numeric::Int(v) => {
                w.put(1, 2);
                w.put_signed(*v, 64);
            }
            Numeric::Real(v) => {
                w.put(2, 2);
                w.put(v.to_bits() as u64, 32);
            }
        }
    }

    fn read(r: &mut BitReader) -> Self {
        match r.get(2) {
            1 => Numeric::Int(r.get_signed(64)),
            2 => Numeric::Real(f32::from_bits(r.get(32) as u32)),
            _ => Numeric::Empty,
        }
    }
}

/// One parameter as a node reports it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NodeParam {
    pub name: String,
    pub value: ParamValue,
    pub default: ParamValue,
    pub min: Numeric,
    pub max: Numeric,
}

/// `GetSet` request: look up by `index` when `name` is empty, otherwise by name; a non-empty
/// `value` also writes it.
pub fn encode_get_set_request(index: u16, value: &ParamValue, name: &str, tao: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(index as u64, 13);
    value.write(&mut w);
    put_tail_array(&mut w, &name.as_bytes()[..name.len().min(MAX_PARAM_NAME)], 7, tao);
    w.finish()
}

pub fn decode_get_set_request(payload: &[u8], tao: bool) -> (u16, ParamValue, String) {
    let mut r = BitReader::new(payload);
    let index = r.get(13) as u16;
    let value = ParamValue::read(&mut r);
    (index, value, text(&get_tail_array(&mut r, 7, tao)))
}

pub fn encode_get_set_response(p: &NodeParam, tao: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(0, 5);
    p.value.write(&mut w);
    w.put(0, 5);
    p.default.write(&mut w);
    w.put(0, 6);
    p.max.write(&mut w);
    w.put(0, 6);
    p.min.write(&mut w);
    put_tail_array(&mut w, &p.name.as_bytes()[..p.name.len().min(MAX_PARAM_NAME)], 7, tao);
    w.finish()
}

/// `None` when the answer carries no name: the node has no parameter at that index.
pub fn decode_get_set_response(payload: &[u8], tao: bool) -> Option<NodeParam> {
    let mut r = BitReader::new(payload);
    r.skip(5);
    let value = ParamValue::read(&mut r);
    r.skip(5);
    let default = ParamValue::read(&mut r);
    r.skip(6);
    let max = Numeric::read(&mut r);
    r.skip(6);
    let min = Numeric::read(&mut r);
    let name = text(&get_tail_array(&mut r, 7, tao));
    if name.is_empty() {
        return None;
    }
    Some(NodeParam { name, value, default, min, max })
}

/// `ExecuteOpcode`: 0 = save to flash, 1 = erase.
pub fn encode_execute_opcode(opcode: u8, argument: i64) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(opcode as u64, 8);
    w.put_signed(argument, 48);
    w.finish()
}

pub fn decode_execute_opcode_response(payload: &[u8]) -> (i64, bool) {
    let mut r = BitReader::new(payload);
    let arg = r.get_signed(48);
    (arg, r.get(1) != 0)
}

pub fn encode_execute_opcode_response(argument: i64, ok: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put_signed(argument, 48);
    w.put(ok as u64, 1);
    w.finish()
}

pub fn encode_restart_request() -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(RESTART_MAGIC, 40);
    w.finish()
}

pub fn decode_restart_response(payload: &[u8]) -> bool {
    BitReader::new(payload).get(1) != 0
}

/// `BeginFirmwareUpdate` request: where to fetch the image from (node 0 = the sender) and its path.
pub fn encode_begin_update_request(server_node: u8, path: &str, tao: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(server_node as u64, 8);
    put_tail_array(&mut w, &path.as_bytes()[..path.len().min(MAX_PATH)], 8, tao);
    w.finish()
}

pub fn decode_begin_update_request(payload: &[u8], tao: bool) -> (u8, String) {
    let mut r = BitReader::new(payload);
    let node = r.get(8) as u8;
    (node, text(&get_tail_array(&mut r, 8, tao)))
}

/// `BeginFirmwareUpdate` response: 0 = accepted, 1 = wrong mode, 2 = already updating, 255 = unknown.
pub fn decode_begin_update_response(payload: &[u8], tao: bool) -> (u8, String) {
    let mut r = BitReader::new(payload);
    let code = r.get(8) as u8;
    (code, text(&get_tail_array(&mut r, 7, tao)))
}

pub fn encode_begin_update_response(code: u8, message: &str, tao: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(code as u64, 8);
    put_tail_array(&mut w, &message.as_bytes()[..message.len().min(127)], 7, tao);
    w.finish()
}

/// `file.Read` request: byte offset and the path the node was told to fetch.
pub fn encode_file_read_request(offset: u64, path: &str, tao: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put(offset & 0xFF_FFFF_FFFF, 40);
    put_tail_array(&mut w, &path.as_bytes()[..path.len().min(MAX_PATH)], 8, tao);
    w.finish()
}

pub fn decode_file_read_request(payload: &[u8], tao: bool) -> (u64, String) {
    let mut r = BitReader::new(payload);
    let offset = r.get(40);
    (offset, text(&get_tail_array(&mut r, 8, tao)))
}

/// `file.Read` response: an error code (0 = ok, 2 = not found...) and up to 256 data bytes.
pub fn encode_file_read_response(error: i16, data: &[u8], tao: bool) -> Vec<u8> {
    let mut w = BitWriter::new();
    w.put_signed(error as i64, 16);
    put_tail_array(&mut w, &data[..data.len().min(FILE_READ_CHUNK)], 9, tao);
    w.finish()
}

pub fn decode_file_read_response(payload: &[u8], tao: bool) -> (i16, Vec<u8>) {
    let mut r = BitReader::new(payload);
    let error = r.get_signed(16) as i16;
    (error, get_tail_array(&mut r, 9, tao))
}

pub const FILE_ERROR_NOT_FOUND: i16 = 2;
pub const FILE_ERROR_IO: i16 = 5;

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap()).collect()
    }

    // Reference bytes produced by pydronecan (`dronecan.transport`), see scratch script vectors.py.

    #[test]
    fn node_status_matches_pydronecan() {
        let s = NodeStatus { uptime_sec: 123456, health: 1, mode: 2, sub_mode: 3, vendor_code: 0xBEEF };
        assert_eq!(s.encode(), hex("40e2010053efbe"));
        assert_eq!(NodeStatus::decode(&hex("40e2010053efbe")), s);
    }

    #[test]
    fn node_info_matches_pydronecan() {
        let info = NodeInfo {
            status: NodeStatus { uptime_sec: 123456, health: 1, mode: 2, sub_mode: 3, vendor_code: 0xBEEF },
            sw_major: 1,
            sw_minor: 2,
            sw_flags: 3,
            vcs_commit: 0xdeadbeef,
            image_crc: 0x0123456789abcdef,
            hw_major: 3,
            hw_minor: 4,
            unique_id: std::array::from_fn(|i| i as u8),
            certificate: vec![9, 8, 7],
            name: "org.ardupilot.test".into(),
        };
        let bytes = hex("40e2010053efbe010203efbeaddeefcdab89674523010304000102030405060708090a0b0c0d0e0f030908076f72672e6172647570696c6f742e74657374");
        assert_eq!(info.encode_response(true), bytes);
        assert_eq!(NodeInfo::decode_response(&bytes, true), info);
        assert!(info.has_vcs_commit());
    }

    #[test]
    fn get_set_requests_match_pydronecan() {
        assert_eq!(encode_get_set_request(5, &ParamValue::Int(-2), "SERVO1_MIN", true), hex("0501feffffffffffffff534552564f315f4d494e"));
        assert_eq!(encode_get_set_request(0, &ParamValue::Real(1.5), "X", true), hex("00020000c03f58"));
        assert_eq!(encode_get_set_request(8191, &ParamValue::Str("hi".into()), "NAME", true), hex("fffc0268694e414d45"));
        assert_eq!(encode_get_set_request(3, &ParamValue::Bool(true), "", true), hex("030301"));
        assert_eq!(encode_get_set_request(9, &ParamValue::Empty, "ONLYNAME", true), hex("09004f4e4c594e414d45"));
        for (bytes, idx, val, name) in [
            ("0501feffffffffffffff534552564f315f4d494e", 5, ParamValue::Int(-2), "SERVO1_MIN"),
            ("fffc0268694e414d45", 8191, ParamValue::Str("hi".into()), "NAME"),
            ("09004f4e4c594e414d45", 9, ParamValue::Empty, "ONLYNAME"),
        ] {
            assert_eq!(decode_get_set_request(&hex(bytes), true), (idx, val, name.to_string()));
        }
    }

    #[test]
    fn get_set_responses_match_pydronecan() {
        let int = NodeParam { name: "FOO".into(), value: ParamValue::Int(7), default: ParamValue::Int(3), min: Numeric::Int(-1), max: Numeric::Int(10) };
        let bytes = hex("010700000000000000010300000000000000010a0000000000000001ffffffffffffffff464f4f");
        assert_eq!(encode_get_set_response(&int, true), bytes);
        assert_eq!(decode_get_set_response(&bytes, true), Some(int));

        let real = NodeParam { name: "BAR_GAIN".into(), value: ParamValue::Real(2.25), default: ParamValue::Real(1.0), min: Numeric::Real(-100.0), max: Numeric::Real(100.0) };
        let bytes = hex("0200001040020000803f020000c842020000c8c24241525f4741494e");
        assert_eq!(encode_get_set_response(&real, true), bytes);
        assert_eq!(decode_get_set_response(&bytes, true), Some(real));

        let s = decode_get_set_response(&hex("0403616263000000535452"), true).unwrap();
        assert_eq!((s.name.as_str(), s.value), ("STR", ParamValue::Str("abc".into())));
        // No name: past the last parameter.
        assert_eq!(decode_get_set_response(&hex("00000000"), true), None);
    }

    #[test]
    fn execute_opcode_and_restart_match_pydronecan() {
        assert_eq!(encode_execute_opcode(1, -5), hex("01fbffffffffff"));
        assert_eq!(decode_execute_opcode_response(&hex("141a99be1c0080")), (123456789012, true));
        assert_eq!(encode_execute_opcode_response(123456789012, true), hex("141a99be1c0080"));
        assert_eq!(decode_execute_opcode_response(&hex("00000000000000")), (0, false));
        assert_eq!(encode_restart_request(), hex("1e1b55ceac"));
        assert!(decode_restart_response(&hex("80")));
        assert!(!decode_restart_response(&hex("00")));
    }

    #[test]
    fn firmware_update_types_match_pydronecan() {
        assert_eq!(encode_begin_update_request(126, "fw/AP_Periph.bin", true), hex("7e66772f41505f5065726970682e62696e"));
        assert_eq!(decode_begin_update_request(&hex("7e66772f41505f5065726970682e62696e"), true), (126, "fw/AP_Periph.bin".to_string()));
        assert_eq!(encode_begin_update_response(2, "busy", true), hex("0262757379"));
        assert_eq!(decode_begin_update_response(&hex("0262757379"), true), (2, "busy".to_string()));
        assert_eq!(decode_begin_update_response(&hex("00"), true), (0, String::new()));
        assert_eq!(encode_file_read_request(0x1234567890, "fw.bin", true), hex("907856341266772e62696e"));
        assert_eq!(decode_file_read_request(&hex("907856341266772e62696e"), true), (0x1234567890, "fw.bin".to_string()));
        assert_eq!(encode_file_read_response(0, &[1, 2, 3, 4, 5], true), hex("00000102030405"));
        assert_eq!(decode_file_read_response(&hex("00000102030405"), true), (0, vec![1, 2, 3, 4, 5]));
        assert_eq!(encode_file_read_response(FILE_ERROR_NOT_FOUND, &[], true), hex("0200"));
        assert_eq!(decode_file_read_response(&hex("0200"), true), (2, vec![]));
        // Never longer than the type allows.
        assert_eq!(encode_file_read_response(0, &[7; 300], true).len(), 2 + 256);
    }

    #[test]
    fn short_payload_reads_as_zero() {
        // A truncated NodeStatus (trailing zero bytes are legally trimmed by senders).
        assert_eq!(NodeStatus::decode(&[1, 0, 0, 0]), NodeStatus { uptime_sec: 1, ..Default::default() });
    }
}
