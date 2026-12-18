//! MAVLink inspector: every message type seen on the link with its rate, count and last value.
//!
//! The link-thread subscriber only clones the newest message per (system, component, id) into a
//! map; rates are derived when the UI asks for a snapshot, and a message is turned into JSON
//! only when the UI opens it.
use crate::core::mavlink::{MavHeader, MavMessage, MessageRouter, Subscription};
use mavlink::Message;
use serde::Serialize;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Instant;

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct InspectorRow {
    pub sys: u8,
    pub comp: u8,
    pub id: u32,
    pub name: &'static str,
    pub count: u64,
    /// Messages per second over the last snapshot interval.
    pub hz: f32,
    /// Milliseconds since the last one arrived.
    pub age_ms: u64,
}

struct Entry {
    name: &'static str,
    count: u64,
    last: MavMessage,
    first_at: Instant,
    last_at: Instant,
    rate_count: u64,
    rate_at: Instant,
    hz: f32,
}

type Key = (u8, u8, u32);

pub struct Inspector {
    map: Arc<Mutex<HashMap<Key, Entry>>>,
    _sub: Subscription,
}

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Inspector {
    pub fn start(router: &MessageRouter) -> Self {
        let map: Arc<Mutex<HashMap<Key, Entry>>> = Arc::default();
        let m = map.clone();
        let sub = router.subscribe(Arc::new(move |h: &MavHeader, msg: &MavMessage| {
            let id = msg.message_id();
            let now = Instant::now();
            let mut g = lock(&m);
            match g.get_mut(&(h.system_id, h.component_id, id)) {
                Some(e) => {
                    e.count += 1;
                    e.last = msg.clone();
                    e.last_at = now;
                }
                None => {
                    g.insert(
                        (h.system_id, h.component_id, id),
                        Entry { name: msg.message_name(), count: 1, last: msg.clone(), first_at: now, last_at: now, rate_count: 1, rate_at: now, hz: 0.0 },
                    );
                }
            }
        }));
        Self { map, _sub: sub }
    }

    /// All message types, sorted by system, component, then id. Updates the rate estimates.
    pub fn snapshot(&self) -> Vec<InspectorRow> {
        let now = Instant::now();
        let mut g = lock(&self.map);
        let mut rows: Vec<InspectorRow> = g
            .iter_mut()
            .map(|(&(sys, comp, id), e)| {
                // 2 s windows: a 1 Hz message must show 1.0, not flicker between 0 and 2.
                let dt = now.duration_since(e.rate_at).as_secs_f32();
                if dt >= 2.0 {
                    e.hz = (e.count - e.rate_count) as f32 / dt;
                    e.rate_count = e.count;
                    e.rate_at = now;
                } else if e.hz == 0.0 {
                    // First window not finished yet: provisional rate since first seen.
                    let since = now.duration_since(e.first_at).as_secs_f32();
                    if since >= 0.9 {
                        e.hz = (e.count - 1) as f32 / since;
                    }
                }
                // Not heard for a while: the old rate would be misleading.
                if now.duration_since(e.last_at).as_secs_f32() > 3.0 {
                    e.hz = 0.0;
                }
                InspectorRow { sys, comp, id, name: e.name, count: e.count, hz: e.hz, age_ms: now.duration_since(e.last_at).as_millis() as u64 }
            })
            .collect();
        rows.sort_by_key(|r| (r.sys, r.comp, r.id));
        rows
    }

    /// The newest message of one kind as JSON `{ "field": value, ... }` in wire order.
    ///
    /// Built from the message's `Debug` text (`NAME(NAME_DATA { a: 1, b: [1, 2], c: ENUM })`):
    /// the mavlink crate's serde support can't be combined with the extension fields we need.
    pub fn message(&self, sys: u8, comp: u8, id: u32) -> Option<serde_json::Value> {
        let msg = lock(&self.map).get(&(sys, comp, id))?.last.clone();
        Some(fields_from_debug(&format!("{msg:?}")))
    }

    pub fn clear(&self) {
        lock(&self.map).clear();
    }
}

/// Splits `s` at top-level commas (not inside brackets, parens, braces or quotes).
fn split_top(s: &str) -> Vec<&str> {
    let (mut depth, mut in_str, mut esc, mut start) = (0i32, false, false, 0usize);
    let mut out = Vec::new();
    for (i, c) in s.char_indices() {
        if in_str {
            if esc {
                esc = false;
            } else if c == '\\' {
                esc = true;
            } else if c == '"' {
                in_str = false;
            }
            continue;
        }
        match c {
            '"' => in_str = true,
            '[' | '(' | '{' => depth += 1,
            ']' | ')' | '}' => depth -= 1,
            ',' if depth == 0 => {
                out.push(s[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
    }
    let tail = s[start..].trim();
    if !tail.is_empty() {
        out.push(tail);
    }
    out
}

fn value_from_debug(v: &str) -> serde_json::Value {
    use serde_json::Value;
    let v = v.trim();
    if let Ok(n) = v.parse::<i64>() {
        return Value::from(n);
    }
    if let Ok(n) = v.parse::<u64>() {
        return Value::from(n);
    }
    if let Ok(f) = v.parse::<f64>() {
        if let Some(n) = serde_json::Number::from_f64(f) {
            return Value::Number(n);
        }
    }
    if let Some(inner) = v.strip_prefix('[').and_then(|x| x.strip_suffix(']')) {
        return Value::Array(split_top(inner).into_iter().map(value_from_debug).collect());
    }
    // Bit flags print as `Flags(A | B)` / `Flags(0x1)`: show the inside.
    if let (Some(open), true) = (v.find('('), v.ends_with(')')) {
        if v[..open].chars().all(|c| c.is_alphanumeric() || c == '_') {
            let inner = &v[open + 1..v.len() - 1];
            return match inner.strip_prefix("0x").and_then(|h| u64::from_str_radix(h, 16).ok()) {
                Some(n) => serde_json::json!({ "bits": n }),
                None => Value::String(inner.to_string()),
            };
        }
    }
    Value::String(v.trim_matches('"').to_string())
}

/// `NAME(NAME_DATA { a: 1, b: x })` → `{ "a": 1, "b": "x" }`.
fn fields_from_debug(d: &str) -> serde_json::Value {
    let mut obj = serde_json::Map::new();
    if let (Some(a), Some(b)) = (d.find("{ "), d.rfind(" }")) {
        if a + 2 <= b {
            for part in split_top(&d[a + 2..b]) {
                if let Some((k, v)) = part.split_once(": ") {
                    obj.insert(k.trim().to_string(), value_from_debug(v));
                }
            }
        }
    }
    serde_json::Value::Object(obj)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::ardupilotmega::{ATTITUDE_DATA, HEARTBEAT_DATA};

    #[test]
    fn parses_debug_fields() {
        let v = fields_from_debug("PARAM_VALUE(PARAM_VALUE_DATA { param_value: 1.5, param_id: [65, 66, 0], param_type: MAV_PARAM_TYPE_REAL32, f: Flags(0x3), g: Flags(A | B), t: \"a, b\" })");
        assert_eq!(v["param_value"], 1.5);
        assert_eq!(v["param_id"], serde_json::json!([65, 66, 0]));
        assert_eq!(v["param_type"], "MAV_PARAM_TYPE_REAL32");
        assert_eq!(v["f"], serde_json::json!({ "bits": 3 }));
        assert_eq!(v["g"], "A | B");
        assert_eq!(v["t"], "a, b");
    }

    #[test]
    fn tracks_counts_and_last_value() {
        let router = MessageRouter::new();
        let ins = Inspector::start(&router);
        let sink = router.sink();
        let h = MavHeader { system_id: 1, component_id: 1, sequence: 0 };
        sink(&h, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        for i in 0..5 {
            sink(&h, &MavMessage::ATTITUDE(ATTITUDE_DATA { roll: i as f32, ..Default::default() }));
        }
        // another component with the same message stays separate
        sink(&MavHeader { system_id: 1, component_id: 2, sequence: 0 }, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        let rows = ins.snapshot();
        assert_eq!(rows.len(), 3);
        let att = rows.iter().find(|r| r.name == "ATTITUDE").unwrap();
        assert_eq!(att.count, 5);
        let v = ins.message(1, 1, att.id).unwrap();
        assert_eq!(v["roll"], 4.0);
        let hb = rows.iter().find(|r| r.name == "HEARTBEAT" && r.comp == 1).unwrap();
        let h = ins.message(1, 1, hb.id).unwrap();
        assert_eq!(h["mavlink_version"], 0);
        assert!(h["mavtype"].is_string(), "{h}");
        let keys: Vec<&String> = v.as_object().unwrap().keys().collect();
        assert_eq!(keys[0], "time_boot_ms"); // wire order is kept
        ins.clear();
        assert!(ins.snapshot().is_empty());
    }
}

/// Protocol-level message inspector boundary used by the UI shell. `Inspector` is the MAVLink implementation.
pub trait InspectorClient: Send {
    fn snapshot(&self) -> Vec<InspectorRow>;
    fn message(&self, sys: u8, comp: u8, id: u32) -> Option<serde_json::Value>;
    fn clear(&self);
}

impl InspectorClient for Inspector {
    fn snapshot(&self) -> Vec<InspectorRow> {
        Inspector::snapshot(self)
    }
    fn message(&self, sys: u8, comp: u8, id: u32) -> Option<serde_json::Value> {
        Inspector::message(self, sys, comp, id)
    }
    fn clear(&self) {
        Inspector::clear(self)
    }
}
