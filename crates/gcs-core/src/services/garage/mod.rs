//! Drone garage: per-vehicle profiles, batteries, a flight logbook, maintenance reminders
//! and parameter snapshots — kept on disk, offline, as plain JSON / `.param` files:
//!
//! ```text
//! <dir>/garage.json              vehicles + batteries
//! <dir>/flights/<vehicle>.jsonl  one FlightRecord per line, append-only
//! <dir>/params/<vehicle>/<unix>.param   snapshots (ArduPilot text format, loadable anywhere)
//! ```
//! Vehicles are keyed by the board UID from AUTOPILOT_VERSION when the autopilot provides
//! one, else by autopilot + type + system id. Writes go to a temp file and are renamed into
//! place, so a crash never leaves a half-written garage.
pub mod recorder;

use crate::core::mavlink::{Autopilot, VehicleClass};
use crate::services::param::ParamFile;
pub use recorder::{FlightSummary, HealthSample, Recorder};
use serde::{Deserialize, Serialize};
use std::fs;
use std::io::{self, BufRead, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

pub fn now_unix() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

fn new_id(prefix: &str) -> String {
    use std::sync::atomic::{AtomicU32, Ordering};
    static N: AtomicU32 = AtomicU32::new(0);
    let ns = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0);
    format!("{prefix}{:x}{:02x}", ns / 1000, N.fetch_add(1, Ordering::Relaxed) & 0xff)
}

/// Stable key for a vehicle.
pub fn vehicle_key(uid: Option<u64>, autopilot: Autopilot, class: VehicleClass, sysid: u8) -> String {
    match uid.filter(|u| *u != 0) {
        Some(u) => format!("uid-{u:016x}"),
        None => format!("{autopilot:?}-{class:?}-sys{sysid}").to_lowercase(),
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Reminder {
    pub id: String,
    pub title: String,
    pub every_hours: f32,
    /// Vehicle flight time (s) when it was last done.
    pub done_at_s: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Vehicle {
    pub id: String,
    pub name: String,
    pub autopilot: Autopilot,
    pub class: VehicleClass,
    pub firmware: Option<String>,
    pub first_seen: f64,
    pub last_seen: f64,
    pub flights: u32,
    pub flight_time_s: f64,
    /// Currently installed battery.
    pub battery_id: Option<String>,
    pub reminders: Vec<Reminder>,
    #[serde(default)]
    pub notes: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BatterySample {
    pub t: f64,
    pub mohm_cell: Option<f32>,
    pub used_pct: Option<f32>,
    pub min_cell_v: Option<f32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Battery {
    pub id: String,
    pub name: String,
    pub capacity_mah: Option<f32>,
    pub cells: Option<u8>,
    /// Smart batteries: serial from SMART_BATTERY_INFO.
    pub serial: Option<String>,
    pub created: f64,
    /// Equivalent full cycles (sum of % used ÷ 100).
    pub cycles: f32,
    pub flights: u32,
    pub retired: bool,
    /// Newest last, capped.
    pub history: Vec<BatterySample>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightRecord {
    pub id: String,
    pub vehicle_id: String,
    pub battery_id: Option<String>,
    #[serde(flatten)]
    pub summary: FlightSummary,
    /// Parameter snapshot the vehicle flew with.
    pub params: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SnapshotInfo {
    pub path: String,
    pub time: f64,
    pub count: usize,
    /// Parameters that differ from the previous (older) snapshot.
    pub changes: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DueReminder {
    pub vehicle_id: String,
    pub reminder_id: String,
    pub title: String,
    /// Hours past due (≥ 0).
    pub overdue_h: f32,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct GarageData {
    pub vehicles: Vec<Vehicle>,
    pub batteries: Vec<Battery>,
}

const HISTORY_CAP: usize = 300;

pub fn default_reminders() -> Vec<Reminder> {
    [
        ("props", "Inspect props, screws and frame", 2.0),
        ("motors", "Check motor bearings (spin by hand and listen)", 10.0),
        ("replace-props", "Replace propellers", 25.0),
        ("service", "Full service: wiring, connectors, vibration mounts", 50.0),
    ]
    .into_iter()
    .map(|(id, title, h)| Reminder { id: id.into(), title: title.into(), every_hours: h, done_at_s: 0.0 })
    .collect()
}

pub struct Garage {
    dir: PathBuf,
    pub data: GarageData,
}

fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    if let Some(p) = path.parent() {
        fs::create_dir_all(p)?;
    }
    let tmp = path.with_extension("tmp");
    {
        let mut f = fs::File::create(&tmp)?;
        f.write_all(bytes)?;
        f.sync_all()?;
    }
    fs::rename(&tmp, path)
}

fn safe(id: &str) -> String {
    id.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect()
}

impl Garage {
    /// Opens (or starts) a garage in `dir`. A corrupt file is kept aside, not overwritten.
    pub fn open(dir: impl Into<PathBuf>) -> Self {
        let dir = dir.into();
        let path = dir.join("garage.json");
        let data = match fs::read(&path) {
            Ok(b) => serde_json::from_slice(&b).unwrap_or_else(|e| {
                log::error!("garage.json unreadable ({e}); keeping it as garage.json.bad");
                let _ = fs::rename(&path, dir.join("garage.json.bad"));
                GarageData::default()
            }),
            Err(_) => GarageData::default(),
        };
        Self { dir, data }
    }

    pub fn save(&self) -> io::Result<()> {
        let json = serde_json::to_vec_pretty(&self.data).map_err(io::Error::other)?;
        write_atomic(&self.dir.join("garage.json"), &json)
    }

    pub fn vehicle(&self, id: &str) -> Option<&Vehicle> {
        self.data.vehicles.iter().find(|v| v.id == id)
    }
    fn vehicle_mut(&mut self, id: &str) -> io::Result<&mut Vehicle> {
        self.data.vehicles.iter_mut().find(|v| v.id == id).ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "unknown vehicle"))
    }
    pub fn battery(&self, id: &str) -> Option<&Battery> {
        self.data.batteries.iter().find(|b| b.id == id)
    }
    fn battery_mut(&mut self, id: &str) -> io::Result<&mut Battery> {
        self.data.batteries.iter_mut().find(|b| b.id == id).ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "unknown battery"))
    }

    /// Registers a connection: creates the vehicle on first sight, updates firmware/last seen.
    pub fn touch_vehicle(&mut self, id: &str, autopilot: Autopilot, class: VehicleClass, firmware: Option<String>, now: f64) -> io::Result<&Vehicle> {
        if self.vehicle(id).is_none() {
            let same = self.data.vehicles.iter().filter(|v| v.class == class).count();
            let base = match class {
                VehicleClass::Copter => "Copter",
                VehicleClass::Plane => "Plane",
                VehicleClass::Rover => "Rover",
                VehicleClass::Sub => "Sub",
                VehicleClass::Other => "Vehicle",
            };
            let name = if same == 0 { format!("My {base}") } else { format!("My {base} {}", same + 1) };
            self.data.vehicles.push(Vehicle {
                id: id.into(),
                name,
                autopilot,
                class,
                firmware: None,
                first_seen: now,
                last_seen: now,
                flights: 0,
                flight_time_s: 0.0,
                battery_id: None,
                reminders: default_reminders(),
                notes: String::new(),
            });
        }
        let v = self.vehicle_mut(id)?;
        v.last_seen = now;
        v.autopilot = autopilot;
        v.class = class;
        if firmware.is_some() {
            v.firmware = firmware;
        }
        self.save()?;
        Ok(self.vehicle(id).expect("just inserted"))
    }

    pub fn update_vehicle(&mut self, id: &str, name: Option<String>, notes: Option<String>) -> io::Result<()> {
        let v = self.vehicle_mut(id)?;
        if let Some(n) = name.map(|n| n.trim().to_string()).filter(|n| !n.is_empty()) {
            v.name = n.chars().take(60).collect();
        }
        if let Some(n) = notes {
            v.notes = n.chars().take(4000).collect();
        }
        self.save()
    }

    pub fn set_reminders(&mut self, id: &str, reminders: Vec<Reminder>) -> io::Result<()> {
        self.vehicle_mut(id)?.reminders = reminders.into_iter().filter(|r| r.every_hours > 0.0 && !r.title.trim().is_empty()).collect();
        self.save()
    }

    pub fn mark_done(&mut self, vehicle: &str, reminder: &str) -> io::Result<()> {
        let v = self.vehicle_mut(vehicle)?;
        let t = v.flight_time_s;
        let r = v.reminders.iter_mut().find(|r| r.id == reminder).ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "unknown reminder"))?;
        r.done_at_s = t;
        self.save()
    }

    pub fn due(&self) -> Vec<DueReminder> {
        let mut out = Vec::new();
        for v in &self.data.vehicles {
            for r in &v.reminders {
                let since_h = ((v.flight_time_s - r.done_at_s) / 3600.0) as f32;
                if since_h >= r.every_hours {
                    out.push(DueReminder { vehicle_id: v.id.clone(), reminder_id: r.id.clone(), title: r.title.clone(), overdue_h: since_h - r.every_hours });
                }
            }
        }
        out
    }

    pub fn add_battery(&mut self, name: &str, capacity_mah: Option<f32>, cells: Option<u8>, serial: Option<String>, now: f64) -> io::Result<String> {
        let id = new_id("bat-");
        let name = if name.trim().is_empty() { format!("Battery {}", self.data.batteries.len() + 1) } else { name.trim().chars().take(40).collect() };
        self.data.batteries.push(Battery {
            id: id.clone(),
            name,
            capacity_mah: capacity_mah.filter(|c| *c > 0.0),
            cells: cells.filter(|c| (1..=16).contains(c)),
            serial,
            created: now,
            cycles: 0.0,
            flights: 0,
            retired: false,
            history: Vec::new(),
        });
        self.save()?;
        Ok(id)
    }

    pub fn update_battery(&mut self, id: &str, name: Option<String>, capacity_mah: Option<f32>, cells: Option<u8>, retired: Option<bool>) -> io::Result<()> {
        let b = self.battery_mut(id)?;
        if let Some(n) = name.map(|n| n.trim().to_string()).filter(|n| !n.is_empty()) {
            b.name = n.chars().take(40).collect();
        }
        if let Some(c) = capacity_mah {
            b.capacity_mah = (c > 0.0).then_some(c);
        }
        if let Some(c) = cells {
            b.cells = (1..=16).contains(&c).then_some(c);
        }
        if let Some(r) = retired {
            b.retired = r;
        }
        if retired == Some(true) {
            for v in self.data.vehicles.iter_mut().filter(|v| v.battery_id.as_deref() == Some(id)) {
                v.battery_id = None;
            }
        }
        self.save()
    }

    /// Smart battery seen on the bus: find it by serial or add it.
    pub fn battery_for_serial(&mut self, serial: &str, name: &str, capacity: Option<f32>, now: f64) -> io::Result<String> {
        if let Some(b) = self.data.batteries.iter().find(|b| b.serial.as_deref() == Some(serial)) {
            return Ok(b.id.clone());
        }
        let label = if name.is_empty() { format!("Smart battery {serial}") } else { format!("{name} ({serial})") };
        self.add_battery(&label, capacity, None, Some(serial.to_string()), now)
    }

    pub fn select_battery(&mut self, vehicle: &str, battery: Option<String>) -> io::Result<()> {
        if let Some(b) = &battery {
            if self.battery(b).is_none() {
                return Err(io::Error::new(io::ErrorKind::NotFound, "unknown battery"));
            }
        }
        self.vehicle_mut(vehicle)?.battery_id = battery;
        self.save()
    }

    fn flights_path(&self, vehicle: &str) -> PathBuf {
        self.dir.join("flights").join(format!("{}.jsonl", safe(vehicle)))
    }

    /// Stores a finished flight and updates vehicle and battery totals.
    pub fn record_flight(&mut self, vehicle: &str, battery: Option<String>, s: FlightSummary, params: Option<String>) -> io::Result<FlightRecord> {
        let rec = FlightRecord { id: new_id("f-"), vehicle_id: vehicle.into(), battery_id: battery.clone(), summary: s, params };
        let path = self.flights_path(vehicle);
        if let Some(p) = path.parent() {
            fs::create_dir_all(p)?;
        }
        let mut line = serde_json::to_vec(&rec).map_err(io::Error::other)?;
        line.push(b'\n');
        fs::OpenOptions::new().create(true).append(true).open(&path)?.write_all(&line)?;

        let v = self.vehicle_mut(vehicle)?;
        v.flights += 1;
        v.flight_time_s += rec.summary.duration_s as f64;
        if let Some(b) = battery.as_deref() {
            let s = &rec.summary;
            let used = match (s.start_pct, s.end_pct) {
                (Some(a), Some(e)) if a >= e => Some(a - e),
                _ => None,
            };
            let mohm = s.health.iter().find(|h| h.id == "battery").and_then(|h| h.metric);
            if let Ok(bat) = self.battery_mut(b) {
                bat.flights += 1;
                bat.cycles += used.unwrap_or(0.0) / 100.0;
                let cells = bat.cells.map(f32::from);
                bat.history.push(BatterySample { t: s.start, mohm_cell: mohm, used_pct: used, min_cell_v: s.min_voltage.zip(cells).map(|(v, c)| v / c) });
                if bat.history.len() > HISTORY_CAP {
                    bat.history.remove(0);
                }
            }
        }
        self.save()?;
        Ok(rec)
    }

    /// Newest first.
    pub fn flights(&self, vehicle: &str, limit: usize) -> Vec<FlightRecord> {
        let Ok(f) = fs::File::open(self.flights_path(vehicle)) else { return Vec::new() };
        let mut v: Vec<FlightRecord> = io::BufReader::new(f).lines().map_while(Result::ok).filter_map(|l| serde_json::from_str(&l).ok()).collect();
        v.reverse();
        v.truncate(limit);
        v
    }

    fn snap_dir(&self, vehicle: &str) -> PathBuf {
        self.dir.join("params").join(safe(vehicle))
    }

    /// Saves a parameter snapshot unless it is identical to the latest one. Returns the
    /// snapshot path the vehicle currently matches (new or latest).
    pub fn snapshot_params(&self, vehicle: &str, file: &ParamFile, now: f64) -> io::Result<Option<String>> {
        if file.entries.is_empty() {
            return Ok(None);
        }
        let list = self.snapshots(vehicle);
        if let Some(latest) = list.first() {
            if let Ok(prev) = ParamFile::load(Path::new(&latest.path)) {
                if diff_count(&prev, file) == 0 {
                    return Ok(Some(latest.path.clone()));
                }
            }
        }
        let path = self.snap_dir(vehicle).join(format!("{}.param", now as u64));
        write_atomic(&path, file.to_ardupilot().as_bytes())?;
        Ok(Some(path.to_string_lossy().into_owned()))
    }

    /// Newest first, each with the number of changes against the next older one.
    pub fn snapshots(&self, vehicle: &str) -> Vec<SnapshotInfo> {
        let Ok(rd) = fs::read_dir(self.snap_dir(vehicle)) else { return Vec::new() };
        let mut files: Vec<(f64, PathBuf)> = rd
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "param"))
            .filter_map(|p| Some((p.file_stem()?.to_str()?.parse::<f64>().ok()?, p)))
            .collect();
        files.sort_by(|a, b| b.0.total_cmp(&a.0));
        let parsed: Vec<Option<ParamFile>> = files.iter().map(|(_, p)| ParamFile::load(p).ok()).collect();
        files
            .iter()
            .enumerate()
            .map(|(i, (t, p))| {
                let me = parsed[i].as_ref();
                let older = parsed.get(i + 1).and_then(|o| o.as_ref());
                SnapshotInfo {
                    path: p.to_string_lossy().into_owned(),
                    time: *t,
                    count: me.map_or(0, |m| m.entries.len()),
                    changes: match (me, older) {
                        (Some(a), Some(b)) => diff_count(b, a),
                        _ => 0,
                    },
                }
            })
            .collect()
    }
}

/// Parameters added, removed or changed between two files (float-tolerant).
pub fn diff_count(a: &ParamFile, b: &ParamFile) -> usize {
    let changed = a.entries.iter().filter(|(k, v)| b.entries.get(*k).is_none_or(|w| (v.value - w.value).abs() > 1e-6 * v.value.abs().max(1.0))).count();
    changed + b.entries.keys().filter(|k| !a.entries.contains_key(*k)).count()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::services::param::ParamFile;

    fn tmp() -> PathBuf {
        let d = std::env::temp_dir().join(new_id("gcs-garage-test-"));
        let _ = fs::remove_dir_all(&d);
        d
    }

    fn summary(start: f64, dur: f32, pct: (f32, f32), mohm: Option<f32>) -> FlightSummary {
        FlightSummary {
            start,
            duration_s: dur,
            max_alt_m: 30.0,
            max_dist_m: 200.0,
            distance_m: 900.0,
            start_pct: Some(pct.0),
            end_pct: Some(pct.1),
            used_mah: Some(2000.0),
            min_voltage: Some(14.8),
            burn_pct_min: Some(6.0),
            health_score: Some(88),
            health: vec![HealthSample { id: "battery".into(), state: "good".into(), value: "9 mΩ/cell".into(), metric: mohm }],
            home: None,
            incomplete: false,
            analysis: None,
        }
    }

    #[test]
    fn vehicles_batteries_and_flights_persist() {
        let dir = tmp();
        let mut g = Garage::open(&dir);
        let vid = vehicle_key(Some(0xABC), Autopilot::ArduPilot, VehicleClass::Copter, 1);
        assert_eq!(vid, "uid-0000000000000abc");
        assert_eq!(g.touch_vehicle(&vid, Autopilot::ArduPilot, VehicleClass::Copter, Some("4.5.7".into()), 100.0).unwrap().name, "My Copter");
        let b = g.add_battery("Pack A", Some(5000.0), Some(4), None, 100.0).unwrap();
        g.select_battery(&vid, Some(b.clone())).unwrap();
        g.record_flight(&vid, Some(b.clone()), summary(200.0, 600.0, (100.0, 40.0), Some(9.0)), None).unwrap();
        g.record_flight(&vid, Some(b.clone()), summary(900.0, 500.0, (95.0, 45.0), Some(11.0)), None).unwrap();

        let g2 = Garage::open(&dir); // reload from disk
        let v = g2.vehicle(&vid).unwrap();
        assert_eq!((v.flights, v.flight_time_s, v.battery_id.as_deref()), (2, 1100.0, Some(b.as_str())));
        let bat = g2.battery(&b).unwrap();
        assert!((bat.cycles - 1.1).abs() < 1e-4);
        assert_eq!(bat.history.iter().map(|h| h.mohm_cell).collect::<Vec<_>>(), vec![Some(9.0), Some(11.0)]);
        assert!((bat.history[0].min_cell_v.unwrap() - 3.7).abs() < 1e-4);
        let f = g2.flights(&vid, 10);
        assert_eq!(f.len(), 2);
        assert_eq!(f[0].summary.start, 900.0); // newest first
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn old_records_without_analysis_still_load() {
        let line = r#"{"id":"f-1","vehicle_id":"v","battery_id":null,"start":1.0,"duration_s":60.0,"max_alt_m":10.0,"max_dist_m":5.0,"distance_m":20.0,"start_pct":90.0,"end_pct":80.0,"used_mah":null,"min_voltage":null,"burn_pct_min":null,"health_score":null,"health":[],"home":null,"incomplete":false,"params":null}"#;
        let r: FlightRecord = serde_json::from_str(line).unwrap();
        assert!(r.summary.analysis.is_none());
    }

    #[test]
    fn reminders_come_due_with_flight_time() {
        let dir = tmp();
        let mut g = Garage::open(&dir);
        g.touch_vehicle("v", Autopilot::Px4, VehicleClass::Copter, None, 0.0).unwrap();
        assert!(g.due().is_empty());
        // 2.5 h of flying → the 2 h prop inspection is due
        g.record_flight("v", None, summary(0.0, 9000.0, (100.0, 30.0), None), None).unwrap();
        let due = g.due();
        assert_eq!(due.len(), 1);
        assert_eq!(due[0].reminder_id, "props");
        assert!((due[0].overdue_h - 0.5).abs() < 1e-3);
        g.mark_done("v", "props").unwrap();
        assert!(g.due().is_empty());
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn param_snapshots_dedupe_and_count_changes() {
        let dir = tmp();
        let g = Garage::open(&dir);
        let a = ParamFile::parse("ATC_RAT_RLL_P,0.135\nBATT_CAPACITY,5000\n").unwrap();
        let p1 = g.snapshot_params("v", &a, 1000.0).unwrap().unwrap();
        assert_eq!(g.snapshot_params("v", &a, 2000.0).unwrap().unwrap(), p1, "identical → no new file");
        let b = ParamFile::parse("ATC_RAT_RLL_P,0.15\nBATT_CAPACITY,5000\nNEW_PARAM,1\n").unwrap();
        g.snapshot_params("v", &b, 3000.0).unwrap();
        let s = g.snapshots("v");
        assert_eq!(s.len(), 2);
        assert_eq!((s[0].time, s[0].count, s[0].changes), (3000.0, 3, 2));
        assert_eq!(s[1].changes, 0);
        // a snapshot is a normal .param file
        assert_eq!(ParamFile::load(Path::new(&s[1].path)).unwrap(), a);
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn corrupt_file_is_kept_aside() {
        let dir = tmp();
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("garage.json"), b"{not json").unwrap();
        let g = Garage::open(&dir);
        assert!(g.data.vehicles.is_empty());
        assert!(dir.join("garage.json.bad").exists());
        let _ = fs::remove_dir_all(dir);
    }

    #[test]
    fn smart_battery_found_by_serial_and_retire_uninstalls() {
        let dir = tmp();
        let mut g = Garage::open(&dir);
        g.touch_vehicle("v", Autopilot::ArduPilot, VehicleClass::Copter, None, 0.0).unwrap();
        let a = g.battery_for_serial("SN123", "TB48", Some(5700.0), 0.0).unwrap();
        assert_eq!(g.battery_for_serial("SN123", "TB48", None, 1.0).unwrap(), a);
        assert_eq!(g.battery(&a).unwrap().name, "TB48 (SN123)");
        g.select_battery("v", Some(a.clone())).unwrap();
        g.update_battery(&a, None, None, None, Some(true)).unwrap();
        assert_eq!(g.vehicle("v").unwrap().battery_id, None);
        let _ = fs::remove_dir_all(dir);
    }
}
