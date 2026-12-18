//! Parameter descriptions, ranges, option lists and bitmasks for ArduPilot vehicles.
//!
//! The vehicle only sends names and values; the human-readable part lives in ArduPilot's
//! `apm.pdef.xml`, one per vehicle type. Like Mission Planner we download it once, keep a copy
//! on disk (usable offline in the field), and refresh it when it is older than a week.
//! A stale copy is still used if the refresh fails; with no copy and no network the parameter
//! list simply shows no descriptions.
use super::meta::ParamMetaDb;
use crate::core::mavlink::{Autopilot, VehicleClass};
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime};

const MAX_AGE: Duration = Duration::from_secs(7 * 24 * 3600);
const MAX_BYTES: u64 = 20 * 1024 * 1024;

const PX4: (&str, &str) = ("px4.parameters.xml", "https://px4-travis.s3.amazonaws.com/Firmware/master/_general/parameters.xml");

/// (cache file name, URL) for a vehicle; None for vehicles with no published metadata.
pub fn source(autopilot: Autopilot, class: VehicleClass) -> Option<(&'static str, &'static str)> {
    match autopilot {
        Autopilot::Px4 => Some(PX4),
        Autopilot::ArduPilot => ardupilot_source(class),
        Autopilot::Other => None,
    }
}

fn ardupilot_source(class: VehicleClass) -> Option<(&'static str, &'static str)> {
    Some(match class {
        VehicleClass::Copter => ("ArduCopter.pdef.xml", "https://autotest.ardupilot.org/Parameters/ArduCopter/apm.pdef.xml"),
        VehicleClass::Plane => ("ArduPlane.pdef.xml", "https://autotest.ardupilot.org/Parameters/ArduPlane/apm.pdef.xml"),
        VehicleClass::Rover => ("Rover.pdef.xml", "https://autotest.ardupilot.org/Parameters/Rover/apm.pdef.xml"),
        VehicleClass::Sub => ("ArduSub.pdef.xml", "https://autotest.ardupilot.org/Parameters/ArduSub/apm.pdef.xml"),
        VehicleClass::Other => return None,
    })
}

fn age(path: &Path) -> Option<Duration> {
    SystemTime::now().duration_since(std::fs::metadata(path).ok()?.modified().ok()?).ok()
}

fn parse_file(path: &Path) -> Option<ParamMetaDb> {
    let xml = std::fs::read_to_string(path).ok()?;
    ParamMetaDb::from_xml(&xml).ok().filter(|db| !db.is_empty())
}

fn download(url: &str, dest: &Path) -> Result<(), String> {
    let agent = ureq::AgentBuilder::new().timeout(Duration::from_secs(30)).build();
    let resp = agent.get(url).call().map_err(|e| e.to_string())?;
    let mut body = Vec::new();
    std::io::Read::read_to_end(&mut std::io::Read::take(resp.into_reader(), MAX_BYTES), &mut body).map_err(|e| e.to_string())?;
    // Parse before replacing the cache: a truncated or error page must not clobber a good copy.
    let text = String::from_utf8(body).map_err(|_| "not text".to_string())?;
    let db = ParamMetaDb::from_xml(&text).map_err(|e| e.to_string())?;
    if db.is_empty() {
        return Err("no parameters in the downloaded file".into());
    }
    if let Some(dir) = dest.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let tmp = dest.with_extension("tmp");
    std::fs::write(&tmp, text).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, dest).map_err(|e| e.to_string())
}

/// Metadata for `class`: fresh cache → download → stale cache. Blocking (network); call from
/// a worker thread.
pub fn load(autopilot: Autopilot, class: VehicleClass, cache_dir: &Path) -> Result<ParamMetaDb, String> {
    let (file, url) = source(autopilot, class).ok_or("no parameter descriptions for this vehicle type")?;
    let path: PathBuf = cache_dir.join(file);
    if age(&path).is_some_and(|a| a < MAX_AGE) {
        if let Some(db) = parse_file(&path) {
            return Ok(db);
        }
    }
    match download(url, &path) {
        Ok(()) => parse_file(&path).ok_or_else(|| "downloaded file could not be read".to_string()),
        Err(e) => {
            log::warn!("parameter metadata download failed: {e}");
            parse_file(&path).ok_or_else(|| format!("no parameter descriptions (offline? {e})"))
        }
    }
}
