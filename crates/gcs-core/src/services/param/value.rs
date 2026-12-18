//! Parameter types, values and the two on-wire encodings.
//!
//! `PARAM_VALUE.param_value` is always an f32 field, but autopilots disagree on what it holds:
//! * ArduPilot: the value is C-cast to float (`1` → `1.0f32`). Integer types are informational.
//! * PX4: bytewise (MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE). An INT32 is stored as its raw
//!   bits inside the f32 (`1` → `f32::from_bits(1)`), so it must never be read as a float.
use crate::core::mavlink::Autopilot;
use serde::{Deserialize, Serialize};
use std::fmt;

use super::ParamError;

/// Mirrors MAV_PARAM_TYPE (numeric codes are used in QGC `.params` files).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ParamType {
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    U64,
    I64,
    F32,
    F64,
}

impl ParamType {
    pub fn code(self) -> u8 {
        use ParamType::*;
        match self {
            U8 => 1,
            I8 => 2,
            U16 => 3,
            I16 => 4,
            U32 => 5,
            I32 => 6,
            U64 => 7,
            I64 => 8,
            F32 => 9,
            F64 => 10,
        }
    }

    pub fn from_code(c: u8) -> Option<Self> {
        use ParamType::*;
        Some(match c {
            1 => U8,
            2 => I8,
            3 => U16,
            4 => I16,
            5 => U32,
            6 => I32,
            7 => U64,
            8 => I64,
            9 => F32,
            10 => F64,
            _ => return None,
        })
    }

    /// PX4 `parameters.xml` type attribute.
    pub fn from_px4_xml(s: &str) -> Option<Self> {
        match s {
            "INT32" => Some(Self::I32),
            "FLOAT" => Some(Self::F32),
            _ => None,
        }
    }

    pub fn is_float(self) -> bool {
        matches!(self, Self::F32 | Self::F64)
    }

    fn int_bounds(self) -> (i64, i64) {
        use ParamType::*;
        match self {
            U8 => (0, u8::MAX as i64),
            I8 => (i8::MIN as i64, i8::MAX as i64),
            U16 => (0, u16::MAX as i64),
            I16 => (i16::MIN as i64, i16::MAX as i64),
            U32 => (0, u32::MAX as i64),
            I32 => (i32::MIN as i64, i32::MAX as i64),
            U64 => (0, i64::MAX),
            I64 | F32 | F64 => (i64::MIN, i64::MAX),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ParamValue {
    Int(i64),
    Float(f32),
}

impl ParamValue {
    pub fn as_f64(self) -> f64 {
        match self {
            Self::Int(i) => i as f64,
            Self::Float(f) => f as f64,
        }
    }

    /// Builds a value of type `t` from a number (file import, defaults). Rejects
    /// non-integral or out-of-range values for integer types.
    pub fn from_f64(v: f64, t: ParamType) -> Result<Self, ParamError> {
        if !v.is_finite() {
            return Err(ParamError::InvalidValue(format!("{v} is not a finite number")));
        }
        if t.is_float() {
            return Ok(Self::Float(v as f32));
        }
        let r = v.round();
        if (v - r).abs() > 1e-6 {
            return Err(ParamError::InvalidValue(format!("{v} is not an integer")));
        }
        let (lo, hi) = t.int_bounds();
        if r < lo as f64 || r > hi as f64 {
            return Err(ParamError::InvalidValue(format!("{v} out of range {lo}..={hi}")));
        }
        Ok(Self::Int(r as i64))
    }

    /// Parses user input for a parameter of type `t`.
    pub fn parse(s: &str, t: ParamType) -> Result<Self, ParamError> {
        let s = s.trim();
        if !t.is_float() {
            if let Ok(i) = s.parse::<i64>() {
                return Self::from_f64(i as f64, t).map(|_| Self::Int(i));
            }
        }
        let v: f64 = s.parse().map_err(|_| ParamError::InvalidValue(format!("'{s}' is not a number")))?;
        Self::from_f64(v, t)
    }

    /// Value equality tolerant of float round-trips (e.g. 0.1 via text vs f32).
    pub fn same(self, other: Self) -> bool {
        match (self, other) {
            (Self::Int(a), Self::Int(b)) => a == b,
            _ => values_equal(self.as_f64(), other.as_f64()),
        }
    }
}

/// Numeric equality at f32 precision.
pub fn values_equal(a: f64, b: f64) -> bool {
    a == b || (a as f32) == (b as f32) || (a - b).abs() <= 1e-6 * a.abs().max(b.abs())
}

impl fmt::Display for ParamValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            // Rust prints the shortest representation that round-trips, e.g. 0.1f32 -> "0.1".
            Self::Int(i) => write!(f, "{i}"),
            Self::Float(v) => write!(f, "{v}"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamEncoding {
    /// ArduPilot: value C-cast into the float field.
    CCast,
    /// PX4: raw bytes of the typed value placed in the float field.
    Bytewise,
}

impl ParamEncoding {
    pub fn for_autopilot(ap: Autopilot) -> Self {
        match ap {
            Autopilot::Px4 => Self::Bytewise,
            _ => Self::CCast,
        }
    }

    pub fn encode(self, v: ParamValue, t: ParamType) -> Result<f32, ParamError> {
        use ParamType::*;
        match self {
            Self::CCast => Ok(v.as_f64() as f32),
            Self::Bytewise => {
                if matches!(t, F64 | U64 | I64) {
                    return Err(ParamError::InvalidValue("64-bit parameters require PARAM_EXT".into()));
                }
                if t == F32 {
                    return Ok(v.as_f64() as f32);
                }
                let i = match v {
                    ParamValue::Int(i) => i,
                    ParamValue::Float(_) => {
                        return Err(ParamError::InvalidValue("float value for integer parameter".into()))
                    }
                };
                let bits: u32 = match t {
                    U8 | I8 => i as u8 as u32,
                    U16 | I16 => i as u16 as u32,
                    _ => i as u32,
                };
                Ok(f32::from_bits(bits))
            }
        }
    }

    pub fn decode(self, raw: f32, t: ParamType) -> ParamValue {
        use ParamType::*;
        if t.is_float() {
            return ParamValue::Float(raw);
        }
        match self {
            Self::CCast => ParamValue::Int(if raw.is_finite() { raw.round() as i64 } else { 0 }),
            Self::Bytewise => {
                let b = raw.to_bits();
                ParamValue::Int(match t {
                    U8 => b as u8 as i64,
                    I8 => b as u8 as i8 as i64,
                    U16 => b as u16 as i64,
                    I16 => b as u16 as i16 as i64,
                    U32 => b as i64,
                    _ => b as i32 as i64,
                })
            }
        }
    }
}

/// MAVLink param ids: at most 16 bytes, conventionally `[A-Z0-9_]`.
pub fn validate_name(name: &str) -> Result<(), ParamError> {
    if name.is_empty() || name.len() > 16 || !name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
        return Err(ParamError::InvalidName(name.to_string()));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn px4_int32_is_bytewise() {
        let enc = ParamEncoding::Bytewise;
        let raw = enc.encode(ParamValue::Int(4001), ParamType::I32).unwrap();
        assert_eq!(raw.to_bits(), 4001);
        assert_eq!(enc.decode(raw, ParamType::I32), ParamValue::Int(4001));
        let neg = enc.encode(ParamValue::Int(-1), ParamType::I32).unwrap();
        assert_eq!(enc.decode(neg, ParamType::I32), ParamValue::Int(-1));
        let i8n = enc.encode(ParamValue::Int(-5), ParamType::I8).unwrap();
        assert_eq!(enc.decode(i8n, ParamType::I8), ParamValue::Int(-5));
    }

    #[test]
    fn ardupilot_is_float_cast() {
        let enc = ParamEncoding::CCast;
        let raw = enc.encode(ParamValue::Int(4), ParamType::I8).unwrap();
        assert_eq!(raw, 4.0);
        assert_eq!(enc.decode(4.0, ParamType::I8), ParamValue::Int(4));
        assert_eq!(enc.decode(0.15, ParamType::F32), ParamValue::Float(0.15));
    }

    #[test]
    fn parse_respects_type() {
        assert_eq!(ParamValue::parse("3", ParamType::I8).unwrap(), ParamValue::Int(3));
        assert_eq!(ParamValue::parse("3.0", ParamType::I8).unwrap(), ParamValue::Int(3));
        assert!(ParamValue::parse("3.5", ParamType::I8).is_err());
        assert!(ParamValue::parse("300", ParamType::I8).is_err());
        assert!(ParamValue::parse("abc", ParamType::F32).is_err());
        assert_eq!(ParamValue::parse("0.1", ParamType::F32).unwrap(), ParamValue::Float(0.1));
        assert_eq!(ParamValue::Float(0.1).to_string(), "0.1");
    }

    #[test]
    fn names() {
        assert!(validate_name("BATT_MONITOR").is_ok());
        assert!(validate_name("ABCDEFGHIJKLMNOP").is_ok());
        assert!(validate_name("ABCDEFGHIJKLMNOPQ").is_err());
        assert!(validate_name("BAD NAME").is_err());
    }

    #[test]
    fn approx_equal() {
        assert!(ParamValue::Float(0.1).same(ParamValue::Float(0.1)));
        assert!(values_equal(0.1, 0.1f32 as f64));
        assert!(!values_equal(0.1, 0.2));
    }
}
