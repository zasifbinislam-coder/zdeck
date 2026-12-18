//! Parameter files.
//! * ArduPilot `.param`: `NAME,VALUE` (Mission Planner) or `NAME VALUE` (MAVProxy), `#` comments.
//! * QGC/PX4 `.params`: tab-separated `SysID CompID NAME VALUE TYPE` (TYPE = MAV_PARAM_TYPE code).
//! Parsing auto-detects both formats line by line, so either file loads for either autopilot.
use super::meta::ParamMetaDb;
use super::value::{validate_name, ParamType};
use super::ParamError;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ParamFileFormat {
    /// `.param`
    ArduPilot,
    /// `.params`
    Qgc,
}

impl ParamFileFormat {
    pub fn from_path(p: &Path) -> Self {
        match p.extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase).as_deref() {
            Some("params") => Self::Qgc,
            _ => Self::ArduPilot,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FileEntry {
    pub value: f64,
    pub ptype: Option<ParamType>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParamFile {
    pub entries: BTreeMap<String, FileEntry>,
}

impl ParamFile {
    pub fn parse(text: &str) -> Result<Self, ParamError> {
        let mut entries = BTreeMap::new();
        for (i, raw) in text.lines().enumerate() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let err = |msg: &str| ParamError::Parse { line: i + 1, msg: msg.to_string() };
            let tok: Vec<&str> = line.split(|c: char| c == ',' || c.is_whitespace()).filter(|t| !t.is_empty()).collect();

            let (name, value, ptype) = if tok.len() >= 5 && tok[0].parse::<u8>().is_ok() && tok[1].parse::<u8>().is_ok() {
                let t = tok[4].parse::<u8>().ok().and_then(ParamType::from_code).ok_or_else(|| err("bad type code"))?;
                (tok[2], tok[3], Some(t))
            } else if tok.len() >= 2 {
                (tok[0], tok[1], None)
            } else {
                return Err(err("expected NAME,VALUE"));
            };
            validate_name(name).map_err(|_| err(&format!("invalid parameter name '{name}'")))?;
            let value: f64 = value.parse().map_err(|_| err(&format!("invalid value '{value}'")))?;
            entries.insert(name.to_string(), FileEntry { value, ptype });
        }
        Ok(Self { entries })
    }

    pub fn load(path: &Path) -> Result<Self, ParamError> {
        Self::parse(&std::fs::read_to_string(path)?)
    }

    pub fn save(&self, path: &Path, format: ParamFileFormat, sysid: u8, compid: u8) -> Result<(), ParamError> {
        let text = match format {
            ParamFileFormat::ArduPilot => self.to_ardupilot(),
            ParamFileFormat::Qgc => self.to_qgc(sysid, compid),
        };
        // Write-then-rename so a crash never leaves a truncated file.
        let tmp = path.with_extension("tmp");
        std::fs::write(&tmp, text)?;
        std::fs::rename(&tmp, path)?;
        Ok(())
    }

    pub fn to_ardupilot(&self) -> String {
        let mut s = String::from("# Parameters saved by GCS\n");
        for (name, e) in &self.entries {
            let _ = writeln!(s, "{name},{}", fmt_value(e.value, e.ptype));
        }
        s
    }

    pub fn to_qgc(&self, sysid: u8, compid: u8) -> String {
        let mut s = format!("# Onboard parameters for Vehicle {sysid}\n#\n# Vehicle-Id Component-Id Name Value Type\n");
        for (name, e) in &self.entries {
            let t = e.ptype.unwrap_or(if e.value.fract() == 0.0 { ParamType::I32 } else { ParamType::F32 });
            let _ = writeln!(s, "{sysid}\t{compid}\t{name}\t{}\t{}", fmt_value(e.value, Some(t)), t.code());
        }
        s
    }

    /// A "default profile" built from metadata defaults (PX4 parameters.xml carries them).
    pub fn from_defaults(meta: &ParamMetaDb) -> Self {
        let entries = meta
            .iter()
            .filter_map(|m| m.default.map(|v| (m.name.clone(), FileEntry { value: v, ptype: m.ptype })))
            .collect();
        Self { entries }
    }
}

/// Formats a value for files/UI: integers without a decimal point, floats at f32 precision.
pub fn fmt_value(v: f64, ptype: Option<ParamType>) -> String {
    match ptype {
        Some(t) if !t.is_float() => format!("{}", v.round() as i64),
        Some(_) => format!("{}", v as f32),
        None if v.fract() == 0.0 && v.abs() < 1e15 => format!("{}", v as i64),
        None => format!("{}", v as f32),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_mission_planner_and_mavproxy() {
        let f = ParamFile::parse("# comment\nBATT_MONITOR,4\nMOT_SPIN_ARM 0.1  # inline\n\nINS_GYRO_FILTER\t20\n").unwrap();
        assert_eq!(f.entries.len(), 3);
        assert_eq!(f.entries["MOT_SPIN_ARM"].value, 0.1);
        assert_eq!(f.entries["BATT_MONITOR"].ptype, None);
    }

    #[test]
    fn parses_qgc() {
        let f = ParamFile::parse("# Onboard\n1\t1\tCOM_RC_IN_MODE\t1\t6\n1\t1\tBAT1_V_CHARGED\t4.05000019\t9\n").unwrap();
        assert_eq!(f.entries["COM_RC_IN_MODE"].ptype, Some(ParamType::I32));
        assert_eq!(f.entries["BAT1_V_CHARGED"].ptype, Some(ParamType::F32));
    }

    #[test]
    fn rejects_garbage_with_line_number() {
        match ParamFile::parse("OK,1\nBAD\n") {
            Err(ParamError::Parse { line, .. }) => assert_eq!(line, 2),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn roundtrip_both_formats() {
        let src = ParamFile::parse("1\t1\tA_INT\t-3\t6\n1\t1\tB_FLT\t0.1\t9\n").unwrap();
        let ap = ParamFile::parse(&src.to_ardupilot()).unwrap();
        assert_eq!(ap.entries["A_INT"].value, -3.0);
        assert!(super::super::value::values_equal(ap.entries["B_FLT"].value, 0.1));
        let qgc = ParamFile::parse(&src.to_qgc(1, 1)).unwrap();
        assert_eq!(qgc, src);
    }
}
