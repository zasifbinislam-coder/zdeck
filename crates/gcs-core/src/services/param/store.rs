//! In-memory parameter set + unsaved-edit tracking. Shared (behind a Mutex) between the
//! protocol worker and UI commands; every visible change bumps `version` so the UI can
//! cheaply poll for changes.
use super::files::{FileEntry, ParamFile};
use super::meta::ParamMetaDb;
use super::value::{ParamType, ParamValue};
use super::ParamError;
use crate::core::mavlink::Autopilot;
use serde::Serialize;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

#[derive(Debug, Clone, Serialize)]
pub struct Param {
    pub name: String,
    pub value: ParamValue,
    pub ptype: ParamType,
    pub index: Option<u16>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub struct DownloadProgress {
    pub received: usize,
    pub total: Option<usize>,
    pub active: bool,
    pub complete: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RowStatus {
    Clean,
    /// Edited locally, not yet written to the vehicle.
    Modified,
    Writing,
    Failed,
}

/// Flattened view for the UI (one per parameter, metadata inlined).
#[derive(Debug, Clone, Serialize)]
pub struct ParamRow {
    pub name: String,
    pub group: String,
    pub value: String,
    pub pending: Option<String>,
    pub status: RowStatus,
    pub error: Option<String>,
    pub ptype: ParamType,
    pub display_name: Option<String>,
    pub description: String,
    pub long_description: String,
    pub units: Option<String>,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub values: Vec<(f64, String)>,
    pub bits: Vec<(u8, String)>,
    /// Firmware default, when the metadata has one (PX4 does, ArduPilot's doesn't).
    pub default: Option<f64>,
    pub read_only: bool,
    pub reboot_required: bool,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct StageReport {
    pub staged: usize,
    pub unchanged: usize,
    /// In the file but not on the vehicle.
    pub unknown: Vec<String>,
    /// Read-only or vehicle-specific (calibration IDs, stats, SYSID...) — never auto-loaded.
    pub skipped: Vec<String>,
    pub invalid: Vec<(String, String)>,
}

pub struct ParamStore {
    autopilot: Autopilot,
    params: BTreeMap<String, Param>,
    pending: BTreeMap<String, ParamValue>,
    writing: HashSet<String>,
    errors: HashMap<String, String>,
    meta: Arc<ParamMetaDb>,
    progress: DownloadProgress,
    version: u64,
}

impl ParamStore {
    pub fn new(autopilot: Autopilot) -> Self {
        Self {
            autopilot,
            params: BTreeMap::new(),
            pending: BTreeMap::new(),
            writing: HashSet::new(),
            errors: HashMap::new(),
            meta: Arc::new(ParamMetaDb::default()),
            progress: DownloadProgress::default(),
            version: 0,
        }
    }

    fn bump(&mut self) {
        self.version = self.version.wrapping_add(1);
    }

    pub fn version(&self) -> u64 {
        self.version
    }
    pub fn autopilot(&self) -> Autopilot {
        self.autopilot
    }
    pub fn progress(&self) -> DownloadProgress {
        self.progress
    }
    pub fn meta(&self) -> &Arc<ParamMetaDb> {
        &self.meta
    }
    pub fn get(&self, name: &str) -> Option<&Param> {
        self.params.get(name)
    }
    pub fn len(&self) -> usize {
        self.params.len()
    }
    pub fn is_empty(&self) -> bool {
        self.params.is_empty()
    }
    pub fn dirty_count(&self) -> usize {
        self.pending.len()
    }
    pub fn pending_value(&self, name: &str) -> Option<ParamValue> {
        self.pending.get(name).copied()
    }
    /// Current vehicle value as f64 (for setup pages reading RCMAP_*, FLTMODE_CH, ...).
    pub fn value_f64(&self, name: &str) -> Option<f64> {
        self.params.get(name).map(|p| p.value.as_f64())
    }
    pub fn pending(&self) -> impl Iterator<Item = (&String, &ParamValue)> {
        self.pending.iter()
    }

    pub fn set_meta(&mut self, meta: Arc<ParamMetaDb>) {
        self.meta = meta;
        self.bump();
    }

    /// Called when a full download starts. A different autopilot invalidates everything;
    /// for the same vehicle we keep values and unsaved edits (refresh shouldn't lose work).
    pub fn begin_download(&mut self, autopilot: Autopilot) {
        if autopilot != self.autopilot {
            self.autopilot = autopilot;
            self.params.clear();
            self.pending.clear();
            self.writing.clear();
            self.errors.clear();
        }
        self.progress = DownloadProgress { received: 0, total: None, active: true, complete: false };
        self.bump();
    }

    pub fn set_progress(&mut self, p: DownloadProgress) {
        if p != self.progress {
            self.progress = p;
            self.bump();
        }
    }

    pub fn upsert(&mut self, name: String, value: ParamValue, ptype: ParamType, index: Option<u16>) {
        match self.params.get_mut(&name) {
            Some(p) => {
                p.value = value;
                p.ptype = ptype;
                if index.is_some() {
                    p.index = index;
                }
            }
            None => {
                self.params.insert(name.clone(), Param { name: name.clone(), value, ptype, index });
            }
        }
        // An edit equal to the (new) vehicle value is no longer an edit.
        if self.pending.get(&name).is_some_and(|p| p.same(value)) && !self.writing.contains(&name) {
            self.pending.remove(&name);
        }
        self.bump();
    }

    /// Stage an edit from user text. Parsed strictly against the parameter's type.
    pub fn stage_str(&mut self, name: &str, text: &str) -> Result<(), ParamError> {
        let p = self.params.get(name).ok_or_else(|| ParamError::Unknown(name.into()))?;
        let v = ParamValue::parse(text, p.ptype)?;
        self.stage(name, v)
    }

    pub fn stage(&mut self, name: &str, v: ParamValue) -> Result<(), ParamError> {
        let p = self.params.get(name).ok_or_else(|| ParamError::Unknown(name.into()))?;
        if self.meta.get(name).is_some_and(|m| m.read_only) {
            return Err(ParamError::ReadOnly(name.into()));
        }
        let v = ParamValue::from_f64(v.as_f64(), p.ptype)?;
        if v.same(p.value) {
            self.pending.remove(name);
        } else {
            self.pending.insert(name.to_string(), v);
        }
        self.errors.remove(name);
        self.bump();
        Ok(())
    }

    pub fn discard(&mut self, name: &str) {
        if !self.writing.contains(name) {
            self.pending.remove(name);
        }
        self.errors.remove(name);
        self.bump();
    }

    pub fn discard_all(&mut self) {
        let writing = &self.writing;
        self.pending.retain(|k, _| writing.contains(k));
        self.errors.clear();
        self.bump();
    }

    pub fn mark_writing(&mut self, name: &str) {
        self.writing.insert(name.to_string());
        self.errors.remove(name);
        self.bump();
    }

    /// The vehicle echoed `written`. Clears the edit unless the user changed it again meanwhile.
    pub fn write_ok(&mut self, name: &str, written: ParamValue) {
        self.writing.remove(name);
        if self.pending.get(name).is_some_and(|p| p.same(written)) {
            self.pending.remove(name);
        }
        self.bump();
    }

    /// Write failed or was rejected; the edit stays pending so the user can retry.
    pub fn write_failed(&mut self, name: &str, reason: String) {
        self.writing.remove(name);
        self.errors.insert(name.to_string(), reason);
        self.bump();
    }

    pub fn group_of(&self, name: &str) -> String {
        if self.autopilot == Autopilot::Px4 {
            if let Some(g) = self.meta.get(name).and_then(|m| m.group.clone()) {
                return g;
            }
        }
        prefix_group(name)
    }

    pub fn rows(&self) -> Vec<ParamRow> {
        self.params
            .values()
            .map(|p| {
                let m = self.meta.get(&p.name);
                let pending = self.pending.get(&p.name);
                let status = if self.writing.contains(&p.name) {
                    RowStatus::Writing
                } else if self.errors.contains_key(&p.name) {
                    RowStatus::Failed
                } else if pending.is_some() {
                    RowStatus::Modified
                } else {
                    RowStatus::Clean
                };
                ParamRow {
                    name: p.name.clone(),
                    group: self.group_of(&p.name),
                    value: p.value.to_string(),
                    pending: pending.map(|v| v.to_string()),
                    status,
                    error: self.errors.get(&p.name).cloned(),
                    ptype: p.ptype,
                    display_name: m.and_then(|m| m.display_name.clone()),
                    description: m.map(|m| m.description.clone()).unwrap_or_default(),
                    long_description: m.map(|m| m.long_description.clone()).unwrap_or_default(),
                    units: m.and_then(|m| m.units.clone()),
                    min: m.and_then(|m| m.min),
                    max: m.and_then(|m| m.max),
                    values: m.map(|m| m.values.clone()).unwrap_or_default(),
                    bits: m.map(|m| m.bits.clone()).unwrap_or_default(),
                    default: m.and_then(|m| m.default),
                    read_only: m.is_some_and(|m| m.read_only),
                    reboot_required: m.is_some_and(|m| m.reboot_required),
                }
            })
            .collect()
    }

    /// Current vehicle values as a file (for save / diff).
    pub fn to_file(&self) -> ParamFile {
        let entries = self
            .params
            .values()
            .map(|p| (p.name.clone(), FileEntry { value: p.value.as_f64(), ptype: Some(p.ptype) }))
            .collect();
        ParamFile { entries }
    }

    /// Stages every differing value from a file as an unsaved edit (nothing is written yet).
    pub fn stage_file(&mut self, file: &ParamFile) -> StageReport {
        let mut r = StageReport::default();
        for (name, e) in &file.entries {
            let Some(p) = self.params.get(name) else {
                r.unknown.push(name.clone());
                continue;
            };
            let v = match ParamValue::from_f64(e.value, p.ptype) {
                Ok(v) => v,
                Err(err) => {
                    r.invalid.push((name.clone(), err.to_string()));
                    continue;
                }
            };
            if v.same(p.value) {
                r.unchanged += 1;
                continue;
            }
            if self.meta.get(name).is_some_and(|m| m.read_only) || is_vehicle_specific(name) {
                r.skipped.push(name.clone());
                continue;
            }
            self.pending.insert(name.clone(), v);
            self.errors.remove(name);
            r.staged += 1;
        }
        self.bump();
        r
    }
}

/// `BATT_MONITOR` → `BATT`, `BAT1_V_EMPTY` → `BAT1`, `SYSID` → `SYSID`.
pub fn prefix_group(name: &str) -> String {
    name.split('_').next().filter(|s| !s.is_empty()).unwrap_or(name).to_string()
}

/// Values tied to a specific airframe/board that must not be copied from another vehicle's file.
pub fn is_vehicle_specific(name: &str) -> bool {
    const EXACT: &[&str] = &["FORMAT_VERSION", "SYSID_SW_MREV", "SYSID_SW_TYPE", "SYSID_THISMAV", "MAV_SYS_ID"];
    EXACT.contains(&name)
        || name.starts_with("STAT_")
        || (name.starts_with("INS_") && name.ends_with("_ID"))
        || (name.starts_with("COMPASS_") && (name.contains("DEV_ID") || (name.starts_with("COMPASS_PRIO") && name.ends_with("ID"))))
        || (name.starts_with("CAL_") && name.ends_with("_ID"))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn store() -> ParamStore {
        let mut s = ParamStore::new(Autopilot::ArduPilot);
        s.upsert("BATT_MONITOR".into(), ParamValue::Int(4), ParamType::I8, Some(0));
        s.upsert("MOT_SPIN_ARM".into(), ParamValue::Float(0.1), ParamType::F32, Some(1));
        s.upsert("SYSID_THISMAV".into(), ParamValue::Int(1), ParamType::I16, Some(2));
        s
    }

    #[test]
    fn stage_and_status() {
        let mut s = store();
        s.stage_str("MOT_SPIN_ARM", "0.12").unwrap();
        assert_eq!(s.dirty_count(), 1);
        assert!(s.stage_str("BATT_MONITOR", "1.5").is_err());
        assert!(s.stage_str("NOPE", "1").is_err());
        // staging back to the vehicle value clears the edit
        s.stage_str("MOT_SPIN_ARM", "0.1").unwrap();
        assert_eq!(s.dirty_count(), 0);
    }

    #[test]
    fn write_lifecycle() {
        let mut s = store();
        s.stage_str("BATT_MONITOR", "3").unwrap();
        s.mark_writing("BATT_MONITOR");
        assert_eq!(s.rows()[0].status, RowStatus::Writing);
        s.upsert("BATT_MONITOR".into(), ParamValue::Int(3), ParamType::I8, None);
        s.write_ok("BATT_MONITOR", ParamValue::Int(3));
        assert_eq!(s.dirty_count(), 0);
        s.stage_str("BATT_MONITOR", "5").unwrap();
        s.mark_writing("BATT_MONITOR");
        s.write_failed("BATT_MONITOR", "timeout".into());
        let row = &s.rows()[0];
        assert_eq!(row.status, RowStatus::Failed);
        assert_eq!(row.pending.as_deref(), Some("5"));
    }

    #[test]
    fn stage_file_skips_vehicle_specific() {
        let mut s = store();
        let f = ParamFile::parse("BATT_MONITOR,4\nMOT_SPIN_ARM,0.15\nSYSID_THISMAV,7\nUNKNOWN_P,1\n").unwrap();
        let r = s.stage_file(&f);
        assert_eq!((r.staged, r.unchanged), (1, 1));
        assert_eq!(r.skipped, vec!["SYSID_THISMAV"]);
        assert_eq!(r.unknown, vec!["UNKNOWN_P"]);
    }

    #[test]
    fn grouping() {
        assert_eq!(prefix_group("BATT_MONITOR"), "BATT");
        assert_eq!(prefix_group("SYSID"), "SYSID");
        assert!(is_vehicle_specific("INS_ACC2_ID"));
        assert!(is_vehicle_specific("COMPASS_DEV_ID3"));
        assert!(!is_vehicle_specific("INS_ACCOFFS_X"));
    }

    #[test]
    fn autopilot_change_resets() {
        let mut s = store();
        s.stage_str("BATT_MONITOR", "3").unwrap();
        s.begin_download(Autopilot::ArduPilot);
        assert_eq!((s.len(), s.dirty_count()), (3, 1));
        s.begin_download(Autopilot::Px4);
        assert_eq!((s.len(), s.dirty_count()), (0, 0));
    }
}
