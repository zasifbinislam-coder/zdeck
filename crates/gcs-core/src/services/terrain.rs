//! Terrain clearance for missions.
//!
//! Elevation comes from Terrarium PNG tiles (AWS Open Data "Terrain Tiles", SRTM-based, about
//! 30 m resolution), fetched through the same disk `TileCache` as the map — so a checked area
//! keeps working offline. Height = R·256 + G + B/256 − 32768 m.
//!
//! **Bare earth only**: buildings, trees and masts are not in the data. Flagged: below 0 =
//! collision, under 10 m = dangerous, and "check" where rising ground has eaten into the
//! planned height (≥ 8 m and ≥ 30 % of it) while under 30 m. Flying low on purpose over flat
//! ground is the pilot's choice and is not flagged (found in SITL testing: every 20 m mission
//! warned under a plain "< 30 m" rule).
//!
//! Flight-path model (close to what ArduPilot/PX4 do):
//! * relative altitudes are taken above the *terrain at home*, so a systematic DEM offset cancels;
//! * TAKEOFF climbs vertically at the launch point; between items altitude changes linearly;
//! * LAND flies to the point at the previous altitude, then descends vertically (not checked);
//! * RTL climbs to at least 15 m above home (RTL_ALT default) and flies home at that height;
//! * TERRAIN-frame items are above the ground at the item, interpolated between items.
//! Legs are sampled every 15 m.
use super::mission::item::{cmd, frame};
use super::mission::{GeoPoint, MissionItem};
use super::tiles::{TileCache, TileLayer};
use crate::core::telemetry::energy::haversine_m;
use serde::Serialize;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

pub const ZOOM: u8 = 13;
const STEP_M: f64 = 15.0;
const RTL_MIN_ALT: f32 = 15.0;
pub const WARN_M: f32 = 30.0;
pub const BAD_M: f32 = 10.0;
const MAX_PROFILE: usize = 400;

/// Decodes a Terrarium tile to metres (row-major, width × height).
pub fn decode_terrarium(bytes: &[u8]) -> Option<(usize, usize, Vec<f32>)> {
    let mut dec = png::Decoder::new(bytes);
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = dec.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).ok()?;
    let ch = match info.color_type {
        png::ColorType::Rgb => 3,
        png::ColorType::Rgba => 4,
        _ => return None,
    };
    let (w, h) = (info.width as usize, info.height as usize);
    let px = &buf[..info.buffer_size()];
    let out = px.chunks_exact(ch).map(|p| p[0] as f32 * 256.0 + p[1] as f32 + p[2] as f32 / 256.0 - 32768.0).collect();
    Some((w, h, out))
}

/// Global Web-Mercator pixel coordinates at zoom `z` (256-px tiles).
pub fn global_px(lat: f64, lon: f64, z: u8) -> (f64, f64) {
    let n = (1u64 << z) as f64 * 256.0;
    let lat = lat.clamp(-85.05, 85.05).to_radians();
    ((lon + 180.0) / 360.0 * n, (1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / PI) / 2.0 * n)
}

type Tile = Arc<(usize, Vec<f32>)>;

/// Elevation lookups for one check (decoded tiles are kept for its duration).
pub struct Terrain {
    cache: Arc<TileCache>,
    tiles: Mutex<HashMap<(u32, u32), Option<Tile>>>,
}

impl Terrain {
    pub fn new(cache: Arc<TileCache>) -> Self {
        Self { cache, tiles: Mutex::new(HashMap::new()) }
    }

    fn tile(&self, x: u32, y: u32) -> Option<Tile> {
        let mut g = self.tiles.lock().unwrap_or_else(|e| e.into_inner());
        g.entry((x, y))
            .or_insert_with(|| {
                let bytes = self.cache.get(TileLayer::Terrain, ZOOM, x, y, None).ok()?;
                let (w, h, v) = decode_terrarium(&bytes)?;
                (w == h).then(|| Arc::new((w, v)))
            })
            .clone()
    }

    fn pixel(&self, gx: i64, gy: i64) -> Option<f32> {
        let n = 1i64 << ZOOM;
        let (tx, ty) = (gx.div_euclid(256), gy.div_euclid(256));
        if ty < 0 || ty >= n {
            return None;
        }
        let t = self.tile(tx.rem_euclid(n) as u32, ty as u32)?;
        let (w, v) = (&t.0, &t.1);
        let s = *w as f64 / 256.0; // tiles may be 512 px
        let (px, py) = ((gx.rem_euclid(256) as f64 * s) as usize, (gy.rem_euclid(256) as f64 * s) as usize);
        v.get(py * w + px).copied()
    }

    /// Bilinear elevation (m AMSL), None when the tile is missing (offline and not cached).
    pub fn elevation(&self, lat: f64, lon: f64) -> Option<f32> {
        let (gx, gy) = global_px(lat, lon, ZOOM);
        let (x0, y0) = ((gx - 0.5).floor(), (gy - 0.5).floor());
        let (fx, fy) = ((gx - 0.5 - x0) as f32, (gy - 0.5 - y0) as f32);
        let (x0, y0) = (x0 as i64, y0 as i64);
        let a = self.pixel(x0, y0)?;
        let b = self.pixel(x0 + 1, y0)?;
        let c = self.pixel(x0, y0 + 1)?;
        let d = self.pixel(x0 + 1, y0 + 1)?;
        Some((a * (1.0 - fx) + b * fx) * (1.0 - fy) + (c * (1.0 - fx) + d * fx) * fy)
    }

    /// Highest of the 4 surrounding samples. Used for clearance checks: the DEM already smooths
    /// peaks and ridges (Everest reads ~130 m low at z13), so never interpolate them down further.
    pub fn elevation_max(&self, lat: f64, lon: f64) -> Option<f32> {
        let (gx, gy) = global_px(lat, lon, ZOOM);
        let (x0, y0) = ((gx - 0.5).floor() as i64, (gy - 0.5).floor() as i64);
        let mut m = f32::MIN;
        for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
            m = m.max(self.pixel(x0 + dx, y0 + dy)?);
        }
        Some(m)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum TerrainStatus {
    Ok,
    /// < 30 m somewhere: buildings/trees could be in the way.
    Warn,
    /// < 10 m somewhere.
    Bad,
    /// Below the ground somewhere.
    Collision,
    /// Elevation data missing (offline, area not cached) or nothing to check.
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TerrainIssue {
    /// Editor index of the item the leg flies *to*.
    pub item: usize,
    pub clearance_m: f32,
    pub lat: f64,
    pub lon: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TerrainReport {
    pub status: TerrainStatus,
    pub min_clearance_m: Option<f32>,
    /// Lowest point per leg that is under the warning margin, worst first.
    pub issues: Vec<TerrainIssue>,
    /// [distance from start m, vehicle AMSL m, terrain AMSL m], ≤ 400 points.
    pub profile: Vec<[f32; 3]>,
    pub message: String,
}

struct Pt {
    lat: f64,
    lon: f64,
    /// Vehicle altitude AMSL.
    amsl: f32,
    /// Item this point belongs to; `usize::MAX` marks the end of a vertical (unchecked) segment.
    item: usize,
}

/// Checks a mission against `elev(lat, lon)` (AMSL). Pure: the real lookup is `Terrain::elevation`.
pub fn check_mission(elev: &dyn Fn(f64, f64) -> Option<f32>, home: Option<GeoPoint>, items: &[MissionItem]) -> TerrainReport {
    let unknown = |m: &str| TerrainReport { status: TerrainStatus::Unknown, min_clearance_m: None, issues: vec![], profile: vec![], message: m.into() };
    let positional = |i: &MissionItem| (i.lat != 0.0 || i.lon != 0.0) && !matches!(i.command, cmd::DO_SET_ROI | cmd::DO_SET_ROI_LOCATION);
    let Some(first) = items.iter().find(|i| positional(i)) else {
        return unknown("No waypoints to check.");
    };
    let launch = home.filter(|h| h.lat != 0.0 || h.lon != 0.0).map(|h| (h.lat, h.lon)).unwrap_or((first.lat, first.lon));
    let Some(ground_home) = elev(launch.0, launch.1) else {
        return unknown("No elevation data for this area (offline?). Connect to the internet once to download it.");
    };

    // Build the 3D path.
    let mut path: Vec<Pt> = Vec::new();
    let mut cur = Pt { lat: launch.0, lon: launch.1, amsl: ground_home, item: 0 };
    let mut missing = false;
    path.push(Pt { ..cur });
    for (i, it) in items.iter().enumerate() {
        let amsl_at = |lat: f64, lon: f64, missing: &mut bool| -> f32 {
            match it.frame {
                frame::GLOBAL => it.alt,
                frame::TERRAIN => match elev(lat, lon) {
                    Some(g) => g + it.alt,
                    None => {
                        *missing = true;
                        ground_home + it.alt
                    }
                },
                _ => ground_home + it.alt,
            }
        };
        match it.command {
            cmd::TAKEOFF => {
                // vertical climb at the current spot: not checked against the ground it starts on
                cur = Pt { lat: cur.lat, lon: cur.lon, amsl: amsl_at(cur.lat, cur.lon, &mut missing), item: i };
                path.push(Pt { item: usize::MAX, ..cur }); // marker: break, don't sample the vertical
            }
            cmd::RTL => {
                let alt = cur.amsl.max(ground_home + RTL_MIN_ALT);
                if alt > cur.amsl {
                    cur = Pt { amsl: alt, item: usize::MAX, ..cur };
                    path.push(Pt { ..cur });
                }
                cur = Pt { lat: launch.0, lon: launch.1, amsl: alt, item: i };
                path.push(Pt { ..cur });
                break;
            }
            cmd::LAND if positional(it) => {
                cur = Pt { lat: it.lat, lon: it.lon, amsl: cur.amsl, item: i };
                path.push(Pt { ..cur });
                break;
            }
            _ if positional(it) => {
                cur = Pt { lat: it.lat, lon: it.lon, amsl: amsl_at(it.lat, it.lon, &mut missing), item: i };
                path.push(Pt { ..cur });
            }
            _ => {}
        }
    }

    // Sample legs.
    let mut dist = 0.0f64;
    let mut profile: Vec<[f32; 3]> = Vec::new();
    let mut worst_per_leg: Vec<TerrainIssue> = Vec::new();
    let mut min_c: Option<f32> = None;
    let mut worst_warn: Option<f32> = None;
    for w in path.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        if b.item == usize::MAX {
            continue; // vertical segment
        }
        let d = haversine_m((a.lat, a.lon), (b.lat, b.lon));
        let n = (d / STEP_M).ceil().max(1.0) as usize;
        let mut leg_worst: Option<TerrainIssue> = None;
        let mut leg_warn = false;
        for k in 0..=n {
            let f = k as f64 / n as f64;
            let (lat, lon) = (a.lat + (b.lat - a.lat) * f, a.lon + (b.lon - a.lon) * f);
            let v = a.amsl + (b.amsl - a.amsl) * f as f32;
            let Some(g) = elev(lat, lon) else {
                missing = true;
                continue;
            };
            let c = v - g;
            let planned = v - ground_home; // height the pilot asked for (above home)
            let lost = planned - c;
            if c < BAD_M || (c < WARN_M && lost >= 8.0 && lost >= 0.3 * planned) {
                leg_warn = true;
                worst_warn = Some(worst_warn.map_or(c, |w: f32| w.min(c)));
            }
            profile.push([(dist + d * f) as f32, v, g]);
            min_c = Some(min_c.map_or(c, |m| m.min(c)));
            if leg_worst.as_ref().is_none_or(|w| c < w.clearance_m) {
                leg_worst = Some(TerrainIssue { item: b.item, clearance_m: c, lat, lon });
            }
        }
        if let Some(w) = leg_worst.filter(|_| leg_warn) {
            worst_per_leg.push(w);
        }
        dist += d;
    }
    worst_per_leg.sort_by(|a, b| a.clearance_m.total_cmp(&b.clearance_m));
    if profile.len() > MAX_PROFILE {
        // keep the minima visible: take the lowest-clearance sample of each bucket
        let bucket = profile.len().div_ceil(MAX_PROFILE);
        profile = profile.chunks(bucket).map(|c| *c.iter().min_by(|x, y| (x[1] - x[2]).total_cmp(&(y[1] - y[2]))).unwrap()).collect();
    }
    let Some(m) = min_c else {
        return unknown("No elevation data for this area (offline?). Connect to the internet once to download it.");
    };
    let status = if m < 0.0 {
        TerrainStatus::Collision
    } else if m < BAD_M {
        TerrainStatus::Bad
    } else if worst_warn.is_some() {
        TerrainStatus::Warn
    } else {
        TerrainStatus::Ok
    };
    let mut message = match status {
        TerrainStatus::Collision => format!("The path goes {:.0} m into the ground. Raise the altitude of the marked legs.", -m),
        TerrainStatus::Bad => format!("Only {m:.0} m above the ground at the lowest point. Raise the altitude."),
        TerrainStatus::Warn => format!(
            "Rising ground: only {:.0} m above it on the marked legs. Buildings and trees aren't in the elevation data — check them.",
            worst_warn.unwrap_or(m)
        ),
        _ => format!("At least {m:.0} m above the ground everywhere (terrain only; buildings and trees not included)."),
    };
    if profile.iter().any(|p| p[2] - ground_home > 150.0) {
        message.push_str(" Hilly area: the elevation data can read sharp ridges and peaks lower than they are — keep extra margin.");
    }
    if missing {
        message.push_str(" Some elevation tiles were missing, so parts weren't checked.");
    }
    TerrainReport { status, min_clearance_m: Some(m), issues: worst_per_leg, profile, message }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOME: (f64, f64) = (27.70, 85.30);
    fn north(m: f64) -> (f64, f64) {
        (HOME.0 + m / 111_195.0, HOME.1)
    }
    /// 1300 m ground with a 120 m hill centred 1 km north of home (σ ≈ 150 m).
    fn hilly(lat: f64, lon: f64) -> Option<f32> {
        let d = haversine_m((lat, lon), north(1000.0));
        Some(1300.0 + 120.0 * (-(d * d) / (2.0 * 150.0 * 150.0)).exp() as f32)
    }
    fn wp(c: u16, p: (f64, f64), alt: f32, f: u8) -> MissionItem {
        MissionItem { command: c, frame: f, params: [0.0; 4], lat: p.0, lon: p.1, alt, autocontinue: true }
    }
    fn mission(alt: f32) -> Vec<MissionItem> {
        vec![wp(cmd::TAKEOFF, (0.0, 0.0), alt, frame::RELATIVE), wp(cmd::WAYPOINT, north(2000.0), alt, frame::RELATIVE), MissionItem::new(cmd::RTL)]
    }
    fn home() -> Option<GeoPoint> {
        Some(GeoPoint { lat: HOME.0, lon: HOME.1, alt: 1305.0 })
    }

    #[test]
    fn hill_in_the_way() {
        let r = check_mission(&hilly, home(), &mission(50.0));
        assert_eq!(r.status, TerrainStatus::Collision, "{r:?}");
        assert!((r.min_clearance_m.unwrap() + 70.0).abs() < 1.0);
        // both the outbound leg (item 1) and the RTL leg (item 2) cross the hill
        let items: Vec<usize> = r.issues.iter().map(|i| i.item).collect();
        assert!(items.contains(&1) && items.contains(&2), "{items:?}");
        assert!(haversine_m((r.issues[0].lat, r.issues[0].lon), north(1000.0)) < 20.0);
    }

    #[test]
    fn high_enough_is_ok_and_margins() {
        assert_eq!(check_mission(&hilly, home(), &mission(200.0)).status, TerrainStatus::Ok);
        assert_eq!(check_mission(&hilly, home(), &mission(140.0)).status, TerrainStatus::Warn); // 20 m over the top
        assert_eq!(check_mission(&hilly, home(), &mission(125.0)).status, TerrainStatus::Bad); // 5 m
    }

    /// Found in SITL testing: a deliberate 20 m flight over flat ground must not warn,
    /// but the same height over ground rising 12 m should.
    #[test]
    fn low_flight_over_flat_ground_is_ok() {
        let flat = |_: f64, _: f64| Some(10.0f32);
        assert_eq!(check_mission(&flat, home(), &mission(20.0)).status, TerrainStatus::Ok);
        let rising = |lat: f64, _: f64| Some(if lat > north(500.0).0 { 22.0f32 } else { 10.0 });
        let r = check_mission(&rising, home(), &mission(25.0));
        assert_eq!(r.status, TerrainStatus::Warn, "{r:?}"); // 13 m left of a planned 25 m
    }

    #[test]
    fn terrain_frame_follows_ground() {
        let items = vec![wp(cmd::TAKEOFF, (0.0, 0.0), 40.0, frame::TERRAIN), wp(cmd::WAYPOINT, north(1000.0), 40.0, frame::TERRAIN), wp(cmd::WAYPOINT, north(2000.0), 40.0, frame::TERRAIN)];
        let r = check_mission(&hilly, home(), &items);
        // points are 40 m above ground; the straight lines between them cut the hill's shoulders a bit
        assert!(r.min_clearance_m.unwrap() < 40.0 && r.min_clearance_m.unwrap() > 0.0, "{r:?}");
    }

    #[test]
    fn missing_data_is_unknown() {
        let r = check_mission(&|_, _| None, home(), &mission(50.0));
        assert_eq!(r.status, TerrainStatus::Unknown);
        assert!(check_mission(&hilly, home(), &[MissionItem::new(cmd::RTL)]).message.contains("No waypoints"));
    }

    #[test]
    fn land_descent_not_counted_and_profile_capped() {
        let items = vec![wp(cmd::TAKEOFF, (0.0, 0.0), 30.0, frame::RELATIVE), wp(cmd::WAYPOINT, north(300.0), 30.0, frame::RELATIVE), wp(cmd::LAND, north(9000.0), 0.0, frame::RELATIVE)];
        let flat = |_: f64, _: f64| Some(100.0f32);
        let r = check_mission(&flat, home(), &items);
        assert_eq!(r.status, TerrainStatus::Ok);
        assert!((r.min_clearance_m.unwrap() - 30.0).abs() < 1e-3);
        assert!(r.profile.len() <= MAX_PROFILE);
    }

    #[test]
    fn decodes_terrarium_png() {
        // 2×2 RGB: 0 m, 100.5 m, −10 m, 8848 m
        let enc = |m: f32| {
            let v = m + 32768.0;
            [(v / 256.0).floor() as u8, (v.floor() as u32 % 256) as u8, ((v - v.floor()) * 256.0) as u8]
        };
        let px: Vec<u8> = [0.0, 100.5, -10.0, 8848.0].iter().flat_map(|m| enc(*m)).collect();
        let mut bytes = Vec::new();
        {
            let mut e = png::Encoder::new(&mut bytes, 2, 2);
            e.set_color(png::ColorType::Rgb);
            e.set_depth(png::BitDepth::Eight);
            e.write_header().unwrap().write_image_data(&px).unwrap();
        }
        let (w, h, v) = decode_terrarium(&bytes).unwrap();
        assert_eq!((w, h), (2, 2));
        assert_eq!(v, vec![0.0, 100.5, -10.0, 8848.0]);
    }

    #[test]
    fn mercator_pixels() {
        let (x, y) = global_px(0.0, 0.0, 1);
        assert_eq!((x, y), (256.0, 256.0));
        let (x, _) = global_px(0.0, -180.0, 3);
        assert_eq!(x, 0.0);
    }
}
