//! Map tile cache. The webview asks `tiles://localhost/{layer}/{z}/{x}/{y}`; the desktop shell
//! routes that here: serve from disk if cached, otherwise fetch upstream, store, and serve.
//! Once a tile was seen (or prefetched) it works offline.
//!
//! Providers: OpenStreetMap (standard), Esri World Imagery (satellite, no key), Esri reference
//! labels (hybrid overlay), Mapbox satellite (user token). Bing/Google are not included: their
//! terms require their own SDKs/keys and forbid direct tile access.
use serde::{Deserialize, Serialize};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum TileLayer {
    Osm,
    Satellite,
    Labels,
    Mapbox,
    /// Terrarium elevation PNGs (AWS Open Data "Terrain Tiles"); not a display layer.
    Terrain,
}

#[derive(Debug, thiserror::Error)]
pub enum TileError {
    #[error("bad tile request")]
    BadRequest,
    #[error("tile not cached and download failed: {0}")]
    Fetch(String),
    #[error("{0}")]
    Policy(String),
    #[error(transparent)]
    Io(#[from] std::io::Error),
}

impl TileLayer {
    pub fn from_id(s: &str) -> Option<Self> {
        Some(match s {
            "osm" => Self::Osm,
            "satellite" => Self::Satellite,
            "labels" => Self::Labels,
            "mapbox" => Self::Mapbox,
            "terrain" => Self::Terrain,
            _ => return None,
        })
    }

    pub fn id(self) -> &'static str {
        match self {
            Self::Osm => "osm",
            Self::Satellite => "satellite",
            Self::Labels => "labels",
            Self::Mapbox => "mapbox",
            Self::Terrain => "terrain",
        }
    }

    pub fn max_zoom(self) -> u8 {
        match self {
            Self::Osm => 19,
            Self::Terrain => 15,
            _ => 20,
        }
    }

    fn url(self, z: u8, x: u32, y: u32, token: Option<&str>) -> Option<String> {
        Some(match self {
            Self::Osm => format!("https://tile.openstreetmap.org/{z}/{x}/{y}.png"),
            Self::Satellite => format!("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"),
            Self::Labels => format!(
                "https://server.arcgisonline.com/ArcGIS/rest/services/Reference/World_Boundaries_and_Places/MapServer/tile/{z}/{y}/{x}"
            ),
            Self::Mapbox => format!("https://api.mapbox.com/v4/mapbox.satellite/{z}/{x}/{y}.jpg90?access_token={}", token?),
            Self::Terrain => format!("https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"),
        })
    }

    /// OpenStreetMap's tile usage policy forbids bulk downloading.
    pub fn bulk_allowed(self) -> bool {
        self != Self::Osm
    }
}

pub fn content_type(bytes: &[u8]) -> &'static str {
    if bytes.starts_with(&[0x89, b'P', b'N', b'G']) {
        "image/png"
    } else if bytes.starts_with(&[0xFF, 0xD8]) {
        "image/jpeg"
    } else if bytes.len() > 12 && &bytes[8..12] == b"WEBP" {
        "image/webp"
    } else {
        "application/octet-stream"
    }
}

/// Web-Mercator tile containing (lon, lat) at zoom z.
pub fn lonlat_to_tile(lon: f64, lat: f64, z: u8) -> (u32, u32) {
    let n = (1u64 << z) as f64;
    let lat = lat.clamp(-85.051_128, 85.051_128).to_radians();
    let x = ((lon + 180.0) / 360.0 * n).floor();
    let y = ((1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / std::f64::consts::PI) / 2.0 * n).floor();
    let max = n - 1.0;
    (x.clamp(0.0, max) as u32, y.clamp(0.0, max) as u32)
}

/// Tile ranges for a `[west, south, east, north]` box.
fn ranges(bbox: [f64; 4], z: u8) -> (u32, u32, u32, u32) {
    let (x0, y0) = lonlat_to_tile(bbox[0], bbox[3], z);
    let (x1, y1) = lonlat_to_tile(bbox[2], bbox[1], z);
    (x0.min(x1), x0.max(x1), y0.min(y1), y0.max(y1))
}

pub fn count_tiles(bbox: [f64; 4], zmin: u8, zmax: u8) -> u64 {
    (zmin..=zmax)
        .map(|z| {
            let (x0, x1, y0, y1) = ranges(bbox, z);
            (x1 - x0 + 1) as u64 * (y1 - y0 + 1) as u64
        })
        .sum()
}

pub const MAX_PREFETCH: u64 = 20_000;

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct PrefetchReport {
    pub total: u64,
    pub downloaded: u64,
    pub cached: u64,
    pub failed: u64,
}

pub struct TileCache {
    root: PathBuf,
    agent: ureq::Agent,
}

impl TileCache {
    pub fn new(root: PathBuf) -> Self {
        let agent = ureq::AgentBuilder::new()
            .timeout(Duration::from_secs(15))
            .user_agent(concat!("gcs-desktop/", env!("CARGO_PKG_VERSION"), " (ground control station; tile cache)"))
            .build();
        Self { root, agent }
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    fn path(&self, layer: TileLayer, z: u8, x: u32, y: u32) -> PathBuf {
        self.root.join(layer.id()).join(z.to_string()).join(x.to_string()).join(format!("{y}.tile"))
    }

    fn valid(layer: TileLayer, z: u8, x: u32, y: u32) -> bool {
        z <= layer.max_zoom() && (x as u64) < (1u64 << z) && (y as u64) < (1u64 << z)
    }

    pub fn cached(&self, layer: TileLayer, z: u8, x: u32, y: u32) -> Option<Vec<u8>> {
        std::fs::read(self.path(layer, z, x, y)).ok()
    }

    /// Cached tile, or download + cache it.
    pub fn get(&self, layer: TileLayer, z: u8, x: u32, y: u32, token: Option<&str>) -> Result<Vec<u8>, TileError> {
        if !Self::valid(layer, z, x, y) {
            return Err(TileError::BadRequest);
        }
        if let Some(b) = self.cached(layer, z, x, y) {
            return Ok(b);
        }
        self.fetch(layer, z, x, y, token)
    }

    fn fetch(&self, layer: TileLayer, z: u8, x: u32, y: u32, token: Option<&str>) -> Result<Vec<u8>, TileError> {
        let url = layer.url(z, x, y, token).ok_or_else(|| TileError::Fetch("Mapbox needs an access token".into()))?;
        let resp = self.agent.get(&url).call().map_err(|e| TileError::Fetch(e.to_string()))?;
        let mut bytes = Vec::new();
        resp.into_reader().take(4 << 20).read_to_end(&mut bytes)?;
        if content_type(&bytes) == "application/octet-stream" {
            return Err(TileError::Fetch("server did not return an image".into()));
        }
        let path = self.path(layer, z, x, y);
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let tmp = path.with_extension("part");
        std::fs::write(&tmp, &bytes)?;
        std::fs::rename(&tmp, &path)?;
        Ok(bytes)
    }

    /// Download every tile in `bbox` for zooms `zmin..=zmax` (for offline use in the field).
    pub fn prefetch(
        &self,
        layer: TileLayer,
        bbox: [f64; 4],
        zmin: u8,
        zmax: u8,
        token: Option<&str>,
        cancel: &AtomicBool,
        mut progress: impl FnMut(PrefetchReport),
    ) -> Result<PrefetchReport, TileError> {
        if !layer.bulk_allowed() {
            return Err(TileError::Policy(
                "OpenStreetMap's tile policy forbids bulk downloads; prefetch the satellite layer instead".into(),
            ));
        }
        let zmax = zmax.min(layer.max_zoom());
        let total = count_tiles(bbox, zmin, zmax);
        if total > MAX_PREFETCH {
            return Err(TileError::Policy(format!("{total} tiles requested (limit {MAX_PREFETCH}); zoom in or lower the max zoom")));
        }
        let mut r = PrefetchReport { total, ..Default::default() };
        for z in zmin..=zmax {
            let (x0, x1, y0, y1) = ranges(bbox, z);
            for x in x0..=x1 {
                for y in y0..=y1 {
                    if cancel.load(Ordering::Relaxed) {
                        return Ok(r);
                    }
                    if self.path(layer, z, x, y).exists() {
                        r.cached += 1;
                    } else if self.fetch(layer, z, x, y, token).is_ok() {
                        r.downloaded += 1;
                    } else {
                        r.failed += 1;
                    }
                    progress(r);
                }
            }
        }
        Ok(r)
    }
}

/// Parses `/{layer}/{z}/{x}/{y}` (as sent by the map) into its parts.
pub fn parse_tile_path(path: &str) -> Option<(TileLayer, u8, u32, u32)> {
    let mut it = path.trim_start_matches('/').split('/');
    let layer = TileLayer::from_id(it.next()?)?;
    let z = it.next()?.parse().ok()?;
    let x = it.next()?.parse().ok()?;
    let y = it.next()?.trim_end_matches(".png").parse().ok()?;
    if it.next().is_some() {
        return None;
    }
    Some((layer, z, x, y))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tile_math() {
        assert_eq!(lonlat_to_tile(0.0, 0.0, 0), (0, 0));
        assert_eq!(lonlat_to_tile(0.1, 0.1, 1), (1, 0));
        assert_eq!(lonlat_to_tile(-0.1, -0.1, 1), (0, 1));
        // Dhaka at z12 (reference: OSM slippy-map formula in Python)
        assert_eq!(lonlat_to_tile(90.4125, 23.8103, 12), (3076, 1768));
        assert_eq!(count_tiles([-180.0, -85.0, 180.0, 85.0], 0, 2), 1 + 4 + 16);
    }

    #[test]
    fn path_parsing_rejects_traversal() {
        assert_eq!(parse_tile_path("/satellite/12/3076/1753"), Some((TileLayer::Satellite, 12, 3076, 1753)));
        assert_eq!(parse_tile_path("/osm/3/1/2.png"), Some((TileLayer::Osm, 3, 1, 2)));
        assert!(parse_tile_path("/osm/../../etc/passwd").is_none());
        assert!(parse_tile_path("/nope/1/1/1").is_none());
        assert!(!TileCache::valid(TileLayer::Osm, 2, 4, 0), "x out of range");
    }

    #[test]
    fn serves_from_cache_without_network() {
        let dir = std::env::temp_dir().join(format!("gcs-tiles-test-{}", std::process::id()));
        let cache = TileCache::new(dir.clone());
        let p = cache.path(TileLayer::Satellite, 3, 4, 5);
        std::fs::create_dir_all(p.parent().unwrap()).unwrap();
        std::fs::write(&p, [0xFF, 0xD8, 1, 2]).unwrap();
        let b = cache.get(TileLayer::Satellite, 3, 4, 5, None).unwrap();
        assert_eq!(content_type(&b), "image/jpeg");
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn osm_bulk_refused() {
        let cache = TileCache::new(std::env::temp_dir().join("gcs-tiles-never"));
        let r = cache.prefetch(TileLayer::Osm, [90.0, 23.0, 90.1, 23.1], 10, 12, None, &AtomicBool::new(false), |_| {});
        assert!(matches!(r, Err(TileError::Policy(_))));
    }
}
