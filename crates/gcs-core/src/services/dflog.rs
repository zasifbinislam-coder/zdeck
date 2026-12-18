//! ArduPilot DataFlash (`.bin`) log reader: the binary format the autopilot writes to its SD card
//! and that `services::logs` downloads.
//!
//! Layout (same format Mission Planner's `DFLog` reads): every message starts with `A3 95 <type>`;
//! type 128 is `FMT` and defines the others (type, length, 4-char name, format string, comma
//! separated field names). `FMTU`/`UNIT` add unit labels per field. The format string has one
//! character per field (`b B h H i I f d q Q n N Z c C e E L M a`, see [`kind_size`]).
//!
//! The file is held in memory with a per-type index of message offsets, so a series is decoded
//! on demand and a 20 MB log opens in well under a second. A corrupt or truncated stretch is
//! skipped by scanning for the next valid header (counted in [`DfLog::skipped_bytes`]).
use serde::Serialize;
use std::collections::{BTreeMap, HashMap};

const HEAD1: u8 = 0xA3;
const HEAD2: u8 = 0x95;
const FMT_ID: u8 = 128;
const FMT_LEN: usize = 89;

/// Bytes a format character occupies; `None` for an unknown character (the type is then unusable).
pub fn kind_size(k: char) -> Option<usize> {
    Some(match k {
        'b' | 'B' | 'M' => 1,
        'h' | 'H' | 'c' | 'C' => 2,
        'i' | 'I' | 'f' | 'e' | 'E' | 'L' => 4,
        'd' | 'q' | 'Q' => 8,
        'n' => 4,
        'N' => 16,
        'Z' => 64,
        'a' => 64,
        _ => return None,
    })
}

#[derive(Debug, Clone)]
pub struct Field {
    pub name: String,
    pub kind: char,
    pub off: usize,
    pub unit: String,
}

impl Field {
    pub fn is_text(&self) -> bool {
        matches!(self.kind, 'n' | 'N' | 'Z')
    }
    pub fn is_numeric(&self) -> bool {
        !self.is_text() && self.kind != 'a'
    }
}

#[derive(Debug, Clone)]
pub struct MsgType {
    pub id: u8,
    pub name: String,
    pub len: usize,
    pub fields: Vec<Field>,
}

impl MsgType {
    pub fn field_index(&self, name: &str) -> Option<usize> {
        self.fields.iter().position(|f| f.name == name)
    }
    /// Index of the field that tells several sensors of one kind apart (IMU 0/1/2, BAT 0/1).
    /// Only small integers qualify: `PIDR.I` is the integrator, not an instance.
    pub fn instance_field(&self) -> Option<usize> {
        self.fields.iter().position(|f| matches!(f.name.as_str(), "I" | "Inst" | "Instance" | "C") && matches!(f.kind, 'b' | 'B'))
    }
    /// Seconds per tick of the leading time field, and its index.
    fn time_field(&self) -> Option<(usize, f64)> {
        let f = self.fields.first()?;
        match f.name.as_str() {
            "TimeUS" => Some((0, 1e-6)),
            "TimeMS" => Some((0, 1e-3)),
            _ => None,
        }
    }
}

#[derive(Debug)]
pub struct DfLog {
    data: Vec<u8>,
    types: BTreeMap<u8, MsgType>,
    by_name: HashMap<String, u8>,
    /// Offsets of each message's payload (just after the 3 header bytes), in file order.
    rows: HashMap<u8, Vec<u32>>,
    pub skipped_bytes: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct FieldInfo {
    pub name: String,
    pub unit: String,
    /// False for text fields, arrays, the time column and the instance column.
    pub plot: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct MsgInfo {
    pub name: String,
    pub count: usize,
    pub fields: Vec<FieldInfo>,
    /// Distinct instance numbers (IMU 0/1/2); empty when the message has no instance column.
    pub instances: Vec<u8>,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct Series {
    /// `[seconds since boot, value]`, decimated to the requested size (min/max kept per bucket).
    pub points: Vec<[f64; 2]>,
    pub count: usize,
    pub min: f64,
    pub max: f64,
    pub mean: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct LogEvent {
    pub t: f64,
    /// `mode`, `msg`, `err`, `event`
    pub kind: String,
    pub text: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct LogOverview {
    pub size: usize,
    pub messages: usize,
    /// Seconds since boot of the first and last sample: the viewer's time axis.
    pub start_s: f64,
    pub duration_s: f64,
    pub skipped_bytes: usize,
    pub firmware: String,
    pub vehicle: String,
    pub types: Vec<MsgInfo>,
}

/// One decoded message.
pub struct Row<'a> {
    ty: &'a MsgType,
    bytes: &'a [u8],
}

impl Row<'_> {
    pub fn num(&self, i: usize) -> Option<f64> {
        let f = self.ty.fields.get(i)?;
        let b = self.bytes.get(f.off..f.off + kind_size(f.kind)?)?;
        read_num(f.kind, b)
    }
    pub fn text(&self, i: usize) -> Option<String> {
        let f = self.ty.fields.get(i)?;
        if !f.is_text() {
            return None;
        }
        let b = self.bytes.get(f.off..f.off + kind_size(f.kind)?)?;
        Some(cstr(b))
    }
    pub fn named(&self, name: &str) -> Option<f64> {
        self.num(self.ty.field_index(name)?)
    }
    /// An `a` field: 32 signed 16-bit samples (the batch sampler's raw sensor data).
    pub fn array_i16(&self, i: usize) -> Option<Vec<i16>> {
        let f = self.ty.fields.get(i)?;
        if f.kind != 'a' {
            return None;
        }
        let b = self.bytes.get(f.off..f.off + 64)?;
        Some(b.chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]])).collect())
    }
}

fn cstr(b: &[u8]) -> String {
    let end = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    String::from_utf8_lossy(&b[..end]).trim().to_string()
}

fn read_num(kind: char, b: &[u8]) -> Option<f64> {
    Some(match kind {
        'b' => i8::from_le_bytes([*b.first()?]) as f64,
        'B' | 'M' => *b.first()? as f64,
        'h' => i16::from_le_bytes(b.get(..2)?.try_into().ok()?) as f64,
        'H' => u16::from_le_bytes(b.get(..2)?.try_into().ok()?) as f64,
        'c' => i16::from_le_bytes(b.get(..2)?.try_into().ok()?) as f64 * 0.01,
        'C' => u16::from_le_bytes(b.get(..2)?.try_into().ok()?) as f64 * 0.01,
        'i' => i32::from_le_bytes(b.get(..4)?.try_into().ok()?) as f64,
        'I' => u32::from_le_bytes(b.get(..4)?.try_into().ok()?) as f64,
        'e' => i32::from_le_bytes(b.get(..4)?.try_into().ok()?) as f64 * 0.01,
        'E' => u32::from_le_bytes(b.get(..4)?.try_into().ok()?) as f64 * 0.01,
        'L' => i32::from_le_bytes(b.get(..4)?.try_into().ok()?) as f64 * 1e-7,
        'f' => f32::from_le_bytes(b.get(..4)?.try_into().ok()?) as f64,
        'd' => f64::from_le_bytes(b.get(..8)?.try_into().ok()?),
        'q' => i64::from_le_bytes(b.get(..8)?.try_into().ok()?) as f64,
        'Q' => u64::from_le_bytes(b.get(..8)?.try_into().ok()?) as f64,
        _ => return None,
    })
}

fn builtin_fmt() -> MsgType {
    let kinds = ['B', 'B', 'n', 'N', 'Z'];
    let names = ["Type", "Length", "Name", "Format", "Columns"];
    let mut off = 0;
    let fields = kinds
        .iter()
        .zip(names)
        .map(|(&k, n)| {
            let f = Field { name: n.into(), kind: k, off, unit: String::new() };
            off += kind_size(k).unwrap();
            f
        })
        .collect();
    MsgType { id: FMT_ID, name: "FMT".into(), len: FMT_LEN, fields }
}

fn parse_fmt(p: &[u8]) -> Option<MsgType> {
    if p.len() < FMT_LEN - 3 {
        return None;
    }
    let id = p[0];
    let len = p[1] as usize;
    let name = cstr(&p[2..6]);
    let format = cstr(&p[6..22]);
    let labels = cstr(&p[22..86]);
    let names: Vec<&str> = labels.split(',').collect();
    if name.is_empty() || len < 3 {
        return None;
    }
    let mut off = 0;
    let mut fields = Vec::new();
    for (i, k) in format.chars().enumerate() {
        let size = kind_size(k)?;
        fields.push(Field { name: names.get(i).map(|s| s.trim().to_string()).unwrap_or_default(), kind: k, off, unit: String::new() });
        off += size;
    }
    // A type whose declared length disagrees with its format cannot be decoded safely.
    if off + 3 != len {
        return None;
    }
    Some(MsgType { id, name, len, fields })
}

impl DfLog {
    pub fn parse(data: Vec<u8>) -> Result<DfLog, String> {
        let mut types: BTreeMap<u8, MsgType> = BTreeMap::new();
        types.insert(FMT_ID, builtin_fmt());
        let mut rows: HashMap<u8, Vec<u32>> = HashMap::new();
        let (mut i, n, mut skipped) = (0usize, data.len(), 0usize);
        let mut fmts_seen = 0;
        while i + 3 <= n {
            if data[i] != HEAD1 || data[i + 1] != HEAD2 {
                i += 1;
                skipped += 1;
                continue;
            }
            let id = data[i + 2];
            let Some(len) = types.get(&id).map(|t| t.len) else {
                i += 1;
                skipped += 1;
                continue;
            };
            if i + len > n {
                skipped += n - i;
                break;
            }
            if id == FMT_ID {
                if let Some(t) = parse_fmt(&data[i + 3..i + len]) {
                    if t.id != FMT_ID {
                        types.insert(t.id, t);
                        fmts_seen += 1;
                    }
                }
            }
            rows.entry(id).or_default().push((i + 3) as u32);
            i += len;
        }
        skipped += n.saturating_sub(i).min(2);
        if fmts_seen == 0 {
            return Err("this is not an ArduPilot dataflash log (no FMT messages found)".into());
        }
        let by_name = types.values().map(|t| (t.name.clone(), t.id)).collect();
        let mut log = DfLog { data, types, by_name, rows, skipped_bytes: skipped };
        log.load_units();
        Ok(log)
    }

    /// `UNIT` maps a unit id character to a label ("m/s"); `FMTU` gives each field's unit id.
    fn load_units(&mut self) {
        let mut labels: HashMap<u8, String> = HashMap::new();
        for r in self.iter("UNIT") {
            if let (Some(id), Some(ix)) = (r.named("Id"), self.type_by_name("UNIT").and_then(|t| t.field_index("Label"))) {
                if let Some(l) = r.text(ix) {
                    labels.insert(id as u8, l);
                }
            }
        }
        let mut updates: Vec<(u8, Vec<String>)> = Vec::new();
        if let Some(t) = self.type_by_name("FMTU") {
            if let (Some(ft), Some(ui)) = (t.field_index("FmtType"), t.field_index("UnitIds")) {
                for r in self.iter("FMTU") {
                    if let (Some(ty), Some(ids)) = (r.num(ft), r.text(ui)) {
                        let names = ids.bytes().map(|c| labels.get(&c).cloned().unwrap_or_default()).collect();
                        updates.push((ty as u8, names));
                    }
                }
            }
        }
        for (ty, names) in updates {
            if let Some(t) = self.types.get_mut(&ty) {
                for (f, u) in t.fields.iter_mut().zip(names) {
                    f.unit = u;
                }
            }
        }
    }

    /// Like [`iter`], with each message's position in the file, to merge two message types in order.
    pub fn iter_at<'a>(&'a self, name: &str) -> impl Iterator<Item = (u32, Row<'a>)> + 'a {
        let ty = self.type_by_name(name);
        let offs: &[u32] = ty.and_then(|t| self.rows.get(&t.id)).map(|v| v.as_slice()).unwrap_or(&[]);
        offs.iter().filter_map(move |&o| {
            let t = ty?;
            let u = o as usize;
            Some((o, Row { ty: t, bytes: self.data.get(u..u + t.len - 3)? }))
        })
    }

    pub fn type_by_name(&self, name: &str) -> Option<&MsgType> {
        self.types.get(self.by_name.get(name)?)
    }

    pub fn count(&self, name: &str) -> usize {
        self.by_name.get(name).and_then(|id| self.rows.get(id)).map_or(0, |v| v.len())
    }

    /// All messages of one type, in file order.
    pub fn iter<'a>(&'a self, name: &str) -> impl Iterator<Item = Row<'a>> + 'a {
        let ty = self.type_by_name(name);
        let offs: &[u32] = ty.and_then(|t| self.rows.get(&t.id)).map(|v| v.as_slice()).unwrap_or(&[]);
        offs.iter().filter_map(move |&o| {
            let t = ty?;
            let o = o as usize;
            Some(Row { ty: t, bytes: self.data.get(o..o + t.len - 3)? })
        })
    }

    /// First and last timestamp (seconds) of a message type.
    fn time_span(&self, name: &str) -> Option<(f64, f64)> {
        let t = self.type_by_name(name)?;
        let offs = self.rows.get(&t.id)?;
        let at = |o: u32| -> Option<f64> {
            let o = o as usize;
            Self::row_time(&Row { ty: t, bytes: self.data.get(o..o + t.len - 3)? })
        };
        Some((at(*offs.first()?)?, at(*offs.last()?)?))
    }

    fn row_time(r: &Row) -> Option<f64> {
        let (i, scale) = r.ty.time_field()?;
        r.num(i).map(|v| v * scale)
    }

    pub fn instances(&self, name: &str) -> Vec<u8> {
        let Some(ix) = self.type_by_name(name).and_then(|t| t.instance_field()) else { return vec![] };
        let mut set = std::collections::BTreeSet::new();
        for r in self.iter(name) {
            if let Some(v) = r.num(ix) {
                set.insert(v as u8);
                if set.len() > 16 {
                    break;
                }
            }
        }
        set.into_iter().collect()
    }

    /// Every (time, value) of a field, undecimated; `instance` filters multi-sensor messages.
    pub fn raw_series(&self, msg: &str, field: &str, instance: Option<u8>) -> Vec<(f64, f64)> {
        let Some(t) = self.type_by_name(msg) else { return vec![] };
        let (Some(fi), Some(_)) = (t.field_index(field), t.time_field()) else { return vec![] };
        let inst = t.instance_field();
        let mut out = Vec::with_capacity(self.count(msg));
        for r in self.iter(msg) {
            if let (Some(want), Some(ii)) = (instance, inst) {
                if r.num(ii).map(|v| v as u8) != Some(want) {
                    continue;
                }
            }
            if let (Some(t), Some(v)) = (Self::row_time(&r), r.num(fi)) {
                if v.is_finite() {
                    out.push((t, v));
                }
            }
        }
        out
    }

    /// A field over `range` (seconds; all of it when `None`), decimated to about `max_points`.
    /// Zooming in re-asks for a narrower range, so a zoomed view is as detailed as the data.
    pub fn series(&self, msg: &str, field: &str, instance: Option<u8>, range: Option<(f64, f64)>, max_points: usize) -> Series {
        let mut raw = self.raw_series(msg, field, instance);
        if let Some((a, b)) = range {
            // keep one sample either side so the line reaches the edges of the view
            let lo = raw.partition_point(|p| p.0 < a).saturating_sub(1);
            let hi = (raw.partition_point(|p| p.0 <= b) + 1).min(raw.len());
            raw = raw[lo.min(hi)..hi].to_vec();
        }
        if raw.is_empty() {
            return Series::default();
        }
        let (mut min, mut max, mut sum) = (f64::INFINITY, f64::NEG_INFINITY, 0.0);
        for &(_, v) in &raw {
            min = min.min(v);
            max = max.max(v);
            sum += v;
        }
        Series { points: decimate(&raw, max_points), count: raw.len(), min, max, mean: sum / raw.len() as f64 }
    }

    pub fn overview(&self) -> LogOverview {
        let mut types = Vec::new();
        let mut messages = 0;
        for t in self.types.values() {
            let count = self.count(&t.name);
            messages += count;
            if count == 0 || matches!(t.name.as_str(), "FMT" | "FMTU" | "UNIT" | "MULT" | "PARM") {
                continue;
            }
            let inst = t.instance_field();
            let fields = t
                .fields
                .iter()
                .enumerate()
                .map(|(i, f)| FieldInfo { name: f.name.clone(), unit: f.unit.clone(), plot: f.is_numeric() && i != 0 && Some(i) != inst && !f.name.starts_with("TimeUS") && f.name != "TimeMS" })
                .collect();
            types.push(MsgInfo { name: t.name.clone(), count, fields, instances: self.instances(&t.name) });
        }
        types.sort_by(|a, b| a.name.cmp(&b.name));
        let firmware = self.iter("MSG").filter_map(|r| r.text(1)).find(|s| s.starts_with("Ardu") || s.starts_with("Rover") || s.contains("V4.") || s.contains("V3.")).unwrap_or_default();
        let (mut t0, mut t1) = (f64::INFINITY, 0.0f64);
        for name in ["ATT", "GPS", "IMU", "BAT", "CTUN", "XKF1", "NKF1"] {
            if let Some((a, b)) = self.time_span(name) {
                t0 = t0.min(a);
                t1 = t1.max(b);
            }
        }
        let duration_s = if t0.is_finite() && t1 > t0 { t1 - t0 } else { 0.0 };
        LogOverview { size: self.data.len(), messages, start_s: if t0.is_finite() { t0 } else { 0.0 }, duration_s, skipped_bytes: self.skipped_bytes, vehicle: self.vehicle_name(), firmware, types }
    }

    /// "Copter" / "Plane" / "Rover" / "Sub" from the firmware banner (`MSG` "ArduCopter V4.5.1 ...").
    pub fn vehicle_name(&self) -> String {
        for r in self.iter("MSG") {
            if let Some(s) = r.text(1) {
                for (k, v) in [("ArduCopter", "Copter"), ("ArduPlane", "Plane"), ("ArduRover", "Rover"), ("Rover", "Rover"), ("ArduSub", "Sub"), ("Blimp", "Blimp"), ("AntennaTracker", "Tracker")] {
                    if s.starts_with(k) {
                        return v.into();
                    }
                }
            }
        }
        "Copter".into()
    }

    fn mode_table(&self) -> &'static [(i64, &'static str)] {
        use crate::core::mavlink::modes::ardupilot_modes;
        use crate::core::mavlink::VehicleClass as C;
        ardupilot_modes(match self.vehicle_name().as_str() {
            "Plane" => C::Plane,
            "Rover" => C::Rover,
            "Sub" => C::Sub,
            _ => C::Copter,
        })
    }

    /// Mode changes, text messages, errors and arm/disarm events in time order.
    pub fn events(&self) -> Vec<LogEvent> {
        let mut out = Vec::new();
        let table = self.mode_table();
        if let Some(t) = self.type_by_name("MODE") {
            let ix = t.field_index("ModeNum").or_else(|| t.field_index("Mode"));
            for r in self.iter("MODE") {
                if let (Some(tm), Some(m)) = (Self::row_time(&r), ix.and_then(|i| r.num(i))) {
                    let name = table.iter().find(|(n, _)| *n == m as i64).map(|(_, s)| s.to_string()).unwrap_or_else(|| format!("Mode {}", m as i64));
                    out.push(LogEvent { t: tm, kind: "mode".into(), text: name });
                }
            }
        }
        for r in self.iter("MSG") {
            if let (Some(tm), Some(s)) = (Self::row_time(&r), r.text(1)) {
                out.push(LogEvent { t: tm, kind: "msg".into(), text: s });
            }
        }
        for r in self.iter("ERR") {
            if let (Some(tm), Some(sub), Some(code)) = (Self::row_time(&r), r.named("Subsys"), r.named("ECode")) {
                out.push(LogEvent { t: tm, kind: "err".into(), text: format!("{} (code {})", err_subsys(sub as u8), code as i64) });
            }
        }
        for r in self.iter("EV") {
            if let (Some(tm), Some(id)) = (Self::row_time(&r), r.named("Id")) {
                if let Some(n) = event_name(id as u8) {
                    out.push(LogEvent { t: tm, kind: "event".into(), text: n.into() });
                }
            }
        }
        out.sort_by(|a, b| a.t.partial_cmp(&b.t).unwrap_or(std::cmp::Ordering::Equal));
        out
    }

    /// Parameters written at the start of the log.
    pub fn params(&self) -> Vec<(String, f64)> {
        let Some(t) = self.type_by_name("PARM") else { return vec![] };
        let (Some(n), Some(v)) = (t.field_index("Name"), t.field_index("Value")) else { return vec![] };
        let mut seen: BTreeMap<String, f64> = BTreeMap::new();
        for r in self.iter("PARM") {
            if let (Some(name), Some(val)) = (r.text(n), r.num(v)) {
                seen.insert(name, val);
            }
        }
        seen.into_iter().collect()
    }

    /// Flight path as `(lat, lon, alt_m_rel_or_amsl, relative)`: the EKF position (`POS`) when
    /// present, otherwise GPS fixes with a 3D lock.
    pub fn path(&self) -> Vec<[f64; 3]> {
        let mut out = Vec::new();
        if let Some(t) = self.type_by_name("POS") {
            let alt = t.field_index("RelHomeAlt").or_else(|| t.field_index("Alt"));
            if let (Some(la), Some(lo), Some(al)) = (t.field_index("Lat"), t.field_index("Lng"), alt) {
                for r in self.iter("POS") {
                    if let (Some(a), Some(b), Some(c)) = (r.num(la), r.num(lo), r.num(al)) {
                        if a != 0.0 || b != 0.0 {
                            out.push([a, b, c]);
                        }
                    }
                }
            }
        }
        if out.is_empty() {
            if let Some(t) = self.type_by_name("GPS") {
                let (la, lo, al, st) = (t.field_index("Lat"), t.field_index("Lng"), t.field_index("Alt"), t.field_index("Status"));
                let inst = t.instance_field();
                if let (Some(la), Some(lo), Some(al)) = (la, lo, al) {
                    for r in self.iter("GPS") {
                        if inst.and_then(|i| r.num(i)).is_some_and(|i| i != 0.0) {
                            continue;
                        }
                        if st.and_then(|i| r.num(i)).is_some_and(|s| s < 3.0) {
                            continue;
                        }
                        if let (Some(a), Some(b), Some(c)) = (r.num(la), r.num(lo), r.num(al)) {
                            if a != 0.0 || b != 0.0 {
                                out.push([a, b, c]);
                            }
                        }
                    }
                }
            }
        }
        out
    }

    /// True when [`path`] altitudes are metres above home (POS.RelHomeAlt) rather than above sea level.
    pub fn path_is_relative(&self) -> bool {
        self.type_by_name("POS").is_some_and(|t| t.field_index("RelHomeAlt").is_some())
    }

    pub fn to_kml(&self, name: &str) -> Option<String> {
        let p = self.path();
        if p.len() < 2 {
            return None;
        }
        let mode = if self.path_is_relative() { "relativeToGround" } else { "absolute" };
        let coords: String = p.iter().map(|[a, b, c]| format!("{b:.7},{a:.7},{c:.1}")).collect::<Vec<_>>().join(" ");
        let (s, e) = (p[0], p[p.len() - 1]);
        let name = xml_escape(name);
        Some(format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\"><Document><name>{name}</name>\n\
             <Style id=\"trk\"><LineStyle><color>ff00a5ff</color><width>3</width></LineStyle></Style>\n\
             <Placemark><name>Start</name><Point><coordinates>{:.7},{:.7},{:.1}</coordinates></Point></Placemark>\n\
             <Placemark><name>End</name><Point><coordinates>{:.7},{:.7},{:.1}</coordinates></Point></Placemark>\n\
             <Placemark><name>{name}</name><styleUrl>#trk</styleUrl><LineString><extrude>0</extrude><tessellate>0</tessellate><altitudeMode>{mode}</altitudeMode><coordinates>{coords}</coordinates></LineString></Placemark>\n\
             </Document></kml>\n",
            s[1], s[0], s[2], e[1], e[0], e[2]
        ))
    }

    pub fn to_gpx(&self, name: &str) -> Option<String> {
        let p = self.path();
        if p.len() < 2 {
            return None;
        }
        let pts: String = p.iter().map(|[a, b, c]| format!("<trkpt lat=\"{a:.7}\" lon=\"{b:.7}\"><ele>{c:.1}</ele></trkpt>")).collect::<Vec<_>>().join("\n");
        Some(format!(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"GCS\" xmlns=\"http://www.topografix.com/GPX/1/1\"><trk><name>{}</name><trkseg>\n{pts}\n</trkseg></trk></gpx>\n",
            xml_escape(name)
        ))
    }

    /// One message type as CSV (`time_s` plus every field), for spreadsheets / Matlab.
    pub fn to_csv(&self, msg: &str) -> Option<String> {
        let t = self.type_by_name(msg)?;
        let mut out = String::new();
        out.push_str(&t.fields.iter().map(|f| f.name.as_str()).collect::<Vec<_>>().join(","));
        out.push('\n');
        for r in self.iter(msg) {
            let cells: Vec<String> = (0..t.fields.len())
                .map(|i| if t.fields[i].is_text() { r.text(i).unwrap_or_default().replace(',', ";") } else { r.num(i).map(|v| format!("{v}")).unwrap_or_default() })
                .collect();
            out.push_str(&cells.join(","));
            out.push('\n');
        }
        Some(out)
    }
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
}

/// Keeps the shape of a long series: per bucket the minimum and maximum, in time order, so a
/// one-sample spike is never smoothed away.
fn decimate(raw: &[(f64, f64)], max_points: usize) -> Vec<[f64; 2]> {
    let max_points = max_points.max(4);
    if raw.len() <= max_points {
        return raw.iter().map(|&(t, v)| [t, v]).collect();
    }
    let buckets = max_points / 2;
    let per = raw.len() as f64 / buckets as f64;
    let mut out = Vec::with_capacity(max_points + 2);
    for b in 0..buckets {
        let lo = (b as f64 * per) as usize;
        let hi = (((b + 1) as f64 * per) as usize).min(raw.len());
        if lo >= hi {
            continue;
        }
        let (mut imin, mut imax) = (lo, lo);
        for i in lo..hi {
            if raw[i].1 < raw[imin].1 {
                imin = i;
            }
            if raw[i].1 > raw[imax].1 {
                imax = i;
            }
        }
        let (a, c) = if imin <= imax { (imin, imax) } else { (imax, imin) };
        out.push([raw[a].0, raw[a].1]);
        if c != a {
            out.push([raw[c].0, raw[c].1]);
        }
    }
    out
}

/// ArduPilot `LogErrorSubsystem`.
pub fn err_subsys(n: u8) -> String {
    match n {
        1 => "Main",
        2 => "Radio",
        3 => "Compass",
        4 => "Optical flow",
        5 => "Radio failsafe",
        6 => "Battery failsafe",
        7 => "GPS failsafe",
        8 => "GCS failsafe",
        9 => "Fence failsafe",
        10 => "Flight mode",
        11 => "GPS",
        12 => "Crash check",
        13 => "Flip",
        14 => "Autotune",
        15 => "Parachute",
        16 => "EKF check",
        17 => "EKF failsafe",
        18 => "Barometer",
        19 => "CPU load watchdog",
        20 => "ADSB failsafe",
        21 => "Terrain data",
        22 => "Navigation",
        23 => "Terrain failsafe",
        24 => "EKF primary",
        25 => "Thrust loss check",
        26 => "Sensor failsafe",
        27 => "Leak failsafe",
        28 => "Pilot input",
        29 => "Vibration failsafe",
        30 => "Internal error",
        31 => "Dead reckoning failsafe",
        _ => return format!("Subsystem {n}"),
    }
    .to_string()
}

/// ArduPilot `LogEvent` ids worth showing on a timeline.
fn event_name(id: u8) -> Option<&'static str> {
    Some(match id {
        10 => "Armed",
        11 => "Disarmed",
        15 => "Auto armed",
        17 => "Land complete (maybe)",
        18 => "Land complete",
        19 => "Lost GPS",
        25 => "Set home",
        28 => "Not landed",
        29 => "Fence enabled",
        30 => "Fence disabled",
        57 => "Takeoff complete",
        _ => return None,
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn pad(s: &str, n: usize) -> Vec<u8> {
        let mut v = s.as_bytes().to_vec();
        v.resize(n, 0);
        v
    }

    /// Builds a tiny log writer for tests: FMT lines then messages.
    pub(crate) struct W(pub Vec<u8>);
    impl W {
        pub fn fmt(&mut self, id: u8, name: &str, format: &str, labels: &str) {
            let len: usize = 3 + format.chars().map(|c| kind_size(c).unwrap()).sum::<usize>();
            self.0.extend([HEAD1, HEAD2, FMT_ID, id, len as u8]);
            self.0.extend(pad(name, 4));
            self.0.extend(pad(format, 16));
            self.0.extend(pad(labels, 64));
        }
        pub fn head(&mut self, id: u8) {
            self.0.extend([HEAD1, HEAD2, id]);
        }
    }

    pub(crate) fn sample() -> Vec<u8> {
        let mut w = W(Vec::new());
        w.fmt(129, "IMU", "QBff", "TimeUS,I,AccX,GyrX");
        w.fmt(130, "MODE", "QMBB", "TimeUS,Mode,ModeNum,Rsn");
        w.fmt(131, "MSG", "QZ", "TimeUS,Message");
        w.fmt(132, "POS", "QLLff", "TimeUS,Lat,Lng,Alt,RelHomeAlt");
        w.fmt(133, "UNIT", "QbZ", "TimeUS,Id,Label");
        w.fmt(134, "FMTU", "QBNN", "TimeUS,FmtType,UnitIds,MultIds");
        w.fmt(135, "PARM", "QNff", "TimeUS,Name,Value,Default");
        // UNIT 'm' = "m/s/s"
        w.head(133);
        w.0.extend(1u64.to_le_bytes());
        w.0.push(b'o');
        w.0.extend(pad("m/s/s", 64));
        w.head(134);
        w.0.extend(1u64.to_le_bytes());
        w.0.push(129);
        w.0.extend(pad("s-o-", 16));
        w.0.extend(pad("F-0-", 16));
        w.head(131);
        w.0.extend(5u64.to_le_bytes());
        w.0.extend(pad("ArduCopter V4.5.1 (abcd)", 64));
        for k in 0..1000u64 {
            for inst in 0..2u8 {
                w.head(129);
                w.0.extend((k * 10_000).to_le_bytes());
                w.0.push(inst);
                w.0.extend((k as f32 * 0.1 + inst as f32 * 100.0).to_le_bytes());
                w.0.extend(0.5f32.to_le_bytes());
            }
        }
        w.head(130);
        w.0.extend(2_000_000u64.to_le_bytes());
        w.0.extend([5, 5, 1]);
        w.head(135);
        w.0.extend(0u64.to_le_bytes());
        w.0.extend(pad("RTL_ALT", 16));
        w.0.extend(1500.0f32.to_le_bytes());
        w.0.extend(1500.0f32.to_le_bytes());
        for k in 0..10u64 {
            w.head(132);
            w.0.extend((k * 1_000_000).to_le_bytes());
            w.0.extend((238_103_000i32 + k as i32 * 100).to_le_bytes());
            w.0.extend((901_125_000i32 + k as i32 * 100).to_le_bytes());
            w.0.extend(30.0f32.to_le_bytes());
            w.0.extend((k as f32).to_le_bytes());
        }
        w.0
    }

    #[test]
    fn parses_types_and_counts() {
        let log = DfLog::parse(sample()).unwrap();
        assert_eq!(log.count("IMU"), 2000);
        assert_eq!(log.skipped_bytes, 0);
        let o = log.overview();
        assert_eq!(o.vehicle, "Copter");
        assert!(o.firmware.starts_with("ArduCopter"));
        let imu = o.types.iter().find(|t| t.name == "IMU").unwrap();
        assert_eq!(imu.instances, vec![0, 1]);
        // the instance column and the time column are not plottable
        assert_eq!(imu.fields.iter().filter(|f| f.plot).map(|f| f.name.as_str()).collect::<Vec<_>>(), ["AccX", "GyrX"]);
        // units come from FMTU/UNIT
        assert_eq!(imu.fields.iter().find(|f| f.name == "AccX").unwrap().unit, "m/s/s");
    }

    #[test]
    fn series_filters_instance_and_decimates() {
        let log = DfLog::parse(sample()).unwrap();
        let s = log.series("IMU", "AccX", Some(1), None, 100_000);
        assert_eq!(s.count, 1000);
        assert!((s.min - 100.0).abs() < 1e-3 && (s.max - 199.9).abs() < 1e-2);
        assert!((s.points[1][0] - 0.01).abs() < 1e-9); // TimeUS -> seconds
        let d = log.series("IMU", "AccX", Some(0), None, 100);
        assert!(d.points.len() <= 102 && d.points.len() >= 50);
        assert_eq!(d.count, 1000);
        // extremes survive decimation
        assert!(d.points.iter().any(|p| (p[1] - 99.9).abs() < 1e-2) && d.points.iter().any(|p| p[1].abs() < 1e-3));
    }

    #[test]
    fn series_range_zooms_in() {
        let log = DfLog::parse(sample()).unwrap();
        let z = log.series("IMU", "AccX", Some(0), Some((2.0, 3.0)), 100_000);
        // 100 samples a second; the edge samples are included
        assert!(z.count >= 100 && z.count <= 103, "{}", z.count);
        assert!(z.points.first().unwrap()[0] <= 2.0 && z.points.last().unwrap()[0] >= 3.0);
        assert_eq!(log.series("IMU", "AccX", Some(0), Some((50.0, 60.0)), 100).count, 1); // past the end: the last sample only
    }

    #[test]
    fn spike_survives_decimation() {
        let mut raw: Vec<(f64, f64)> = (0..10_000).map(|i| (i as f64, 1.0)).collect();
        raw[4321].1 = 99.0;
        assert!(decimate(&raw, 200).iter().any(|p| p[1] == 99.0));
    }

    #[test]
    fn events_params_path_and_exports() {
        let log = DfLog::parse(sample()).unwrap();
        let ev = log.events();
        assert!(ev.iter().any(|e| e.kind == "mode" && e.text == "Loiter" && (e.t - 2.0).abs() < 1e-9));
        assert!(ev.iter().any(|e| e.kind == "msg" && e.text.starts_with("ArduCopter")));
        assert_eq!(log.params(), vec![("RTL_ALT".to_string(), 1500.0)]);
        let p = log.path();
        assert_eq!(p.len(), 10);
        assert!((p[0][0] - 23.8103).abs() < 1e-6 && (p[0][1] - 90.1125).abs() < 1e-6);
        assert!(log.path_is_relative());
        let kml = log.to_kml("t & <x>").unwrap();
        assert!(kml.contains("relativeToGround") && kml.contains("t &amp; &lt;x&gt;") && kml.contains("90.1125000,23.8103000"));
        assert!(log.to_gpx("t").unwrap().contains("<trkpt lat=\"23.8103000\" lon=\"90.1125000\">"));
        let csv = log.to_csv("POS").unwrap();
        assert!(csv.starts_with("TimeUS,Lat,Lng,Alt,RelHomeAlt\n") && csv.lines().count() == 11);
    }

    #[test]
    fn corrupt_bytes_are_skipped_not_fatal() {
        let mut d = sample();
        let at = d.len() / 2;
        d.splice(at..at, [1, 2, 3, 0xA3, 0x99, 7]);
        let log = DfLog::parse(d).unwrap();
        assert_eq!(log.count("IMU"), 2000);
        assert!(log.skipped_bytes >= 6);
        // a truncated tail is dropped, earlier data kept
        let mut d = sample();
        d.truncate(d.len() - 5);
        assert_eq!(DfLog::parse(d).unwrap().count("POS"), 9);
    }

    #[test]
    fn rejects_non_logs() {
        assert!(DfLog::parse(b"just some text, not a log at all".to_vec()).is_err());
        assert!(DfLog::parse(vec![]).is_err());
    }
}
