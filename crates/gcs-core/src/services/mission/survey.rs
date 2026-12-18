//! Survey (lawnmower) grid generator.
//!
//! Camera geometry → ground footprint → line spacing (side overlap) and trigger distance
//! (front overlap). Lines are cut against the polygon (concave shapes give several segments per
//! line), flown serpentine, and extended by a turnaround distance on both ends. With no angle
//! given, every bearing 0–179° is tried and the one with the shortest total flight path wins.
//!
//! Camera convention: image width is across track (landscape, the usual mapping setup).
use super::item::{cmd, MissionItem};
use super::MissionError;
use serde::{Deserialize, Serialize};

const EARTH_R: f64 = 6_378_137.0;
const MAX_LINES: usize = 1000;

#[derive(Debug, Clone, Deserialize)]
pub struct Camera {
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub image_width_px: u32,
    pub image_height_px: u32,
    pub focal_length_mm: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct SurveyParams {
    /// Polygon vertices as `[lon, lat]` (GeoJSON order), not closed.
    pub polygon: Vec<[f64; 2]>,
    pub altitude_m: f64,
    pub frame: u8,
    pub camera: Camera,
    pub front_overlap_pct: f64,
    pub side_overlap_pct: f64,
    /// Line bearing in degrees (0 = north, clockwise). `None` = optimise.
    pub bearing_deg: Option<f64>,
    pub turnaround_m: f64,
    /// Emit DO_SET_CAM_TRIGG_DIST on/off around each line.
    pub trigger: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct SurveyStats {
    pub bearing_deg: f64,
    pub line_spacing_m: f64,
    pub trigger_distance_m: f64,
    pub gsd_cm: f64,
    pub footprint_w_m: f64,
    pub footprint_h_m: f64,
    pub area_m2: f64,
    pub lines: usize,
    pub distance_m: f64,
    pub photos: usize,
}

#[derive(Debug, Clone, Serialize)]
pub struct SurveyResult {
    pub items: Vec<MissionItem>,
    /// Flight segments `[[lon,lat],[lon,lat]]` (including turnarounds) for the map preview.
    pub lines: Vec<[[f64; 2]; 2]>,
    pub stats: SurveyStats,
}

type P = (f64, f64);

/// Local tangent-plane projection around a reference point (accurate for survey-sized areas).
struct Proj {
    lat0: f64,
    lon0: f64,
    k: f64,
}

impl Proj {
    fn new(lat0: f64, lon0: f64) -> Self {
        Self { lat0, lon0, k: lat0.to_radians().cos() }
    }
    fn fwd(&self, lon: f64, lat: f64) -> P {
        ((lon - self.lon0).to_radians() * EARTH_R * self.k, (lat - self.lat0).to_radians() * EARTH_R)
    }
    fn inv(&self, p: P) -> [f64; 2] {
        [self.lon0 + (p.0 / (EARTH_R * self.k)).to_degrees(), self.lat0 + (p.1 / EARTH_R).to_degrees()]
    }
}

fn rot(p: P, a: f64) -> P {
    let (s, c) = a.sin_cos();
    (p.0 * c - p.1 * s, p.0 * s + p.1 * c)
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn area(poly: &[P]) -> f64 {
    let n = poly.len();
    (0..n).map(|i| poly[i].0 * poly[(i + 1) % n].1 - poly[(i + 1) % n].0 * poly[i].1).sum::<f64>().abs() / 2.0
}

/// Serpentine segments for lines along math angle `a` (radians from +x/east), in local metres.
fn segments(poly: &[P], a: f64, spacing: f64, turnaround: f64) -> Result<Vec<(P, P)>, MissionError> {
    // Rotate so the lines are horizontal.
    let r: Vec<P> = poly.iter().map(|&p| rot(p, -a)).collect();
    let (ymin, ymax) = r.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.1), hi.max(p.1)));
    let height = ymax - ymin;
    let n = ((height / spacing).ceil() as usize).max(1);
    if n > MAX_LINES {
        return Err(MissionError::Survey(format!("{n} lines needed; increase altitude or reduce side overlap")));
    }
    // Centre the set of lines in the polygon's extent.
    let first = ymin + (height - (n - 1) as f64 * spacing) / 2.0;

    let mut out = Vec::new();
    let mut flip = false;
    for i in 0..n {
        let y = first + i as f64 * spacing;
        let mut xs: Vec<f64> = Vec::new();
        for k in 0..r.len() {
            let (p, q) = (r[k], r[(k + 1) % r.len()]);
            if (p.1 <= y && y < q.1) || (q.1 <= y && y < p.1) {
                xs.push(p.0 + (y - p.1) * (q.0 - p.0) / (q.1 - p.1));
            }
        }
        xs.sort_by(f64::total_cmp);
        let mut segs: Vec<(P, P)> = xs.chunks_exact(2).map(|c| ((c[0] - turnaround, y), (c[1] + turnaround, y))).collect();
        if segs.is_empty() {
            continue;
        }
        if flip {
            segs.reverse();
            for s in &mut segs {
                *s = (s.1, s.0);
            }
        }
        flip = !flip;
        out.extend(segs.into_iter().map(|(s, e)| (rot(s, a), rot(e, a))));
    }
    Ok(out)
}

fn path_length(segs: &[(P, P)]) -> f64 {
    let lines: f64 = segs.iter().map(|s| dist(s.0, s.1)).sum();
    let transitions: f64 = segs.windows(2).map(|w| dist(w[0].1, w[1].0)).sum();
    lines + transitions
}

pub fn generate(p: &SurveyParams) -> Result<SurveyResult, MissionError> {
    let bad = |m: &str| Err(MissionError::Survey(m.into()));
    if p.polygon.len() < 3 {
        return bad("draw a polygon with at least 3 points");
    }
    if !(p.altitude_m > 0.0) {
        return bad("altitude must be positive");
    }
    if !(0.0..=95.0).contains(&p.front_overlap_pct) || !(0.0..=95.0).contains(&p.side_overlap_pct) {
        return bad("overlap must be between 0 and 95 %");
    }
    let c = &p.camera;
    if !(c.sensor_width_mm > 0.0 && c.sensor_height_mm > 0.0 && c.focal_length_mm > 0.0 && c.image_width_px > 0) {
        return bad("camera sensor size, focal length and image width must be positive");
    }

    let footprint_w = p.altitude_m * c.sensor_width_mm / c.focal_length_mm;
    let footprint_h = p.altitude_m * c.sensor_height_mm / c.focal_length_mm;
    let spacing = footprint_w * (1.0 - p.side_overlap_pct / 100.0);
    let trigger = footprint_h * (1.0 - p.front_overlap_pct / 100.0);
    let gsd_cm = p.altitude_m * c.sensor_width_mm / (c.focal_length_mm * c.image_width_px as f64) * 100.0;

    let n = p.polygon.len() as f64;
    let (lon0, lat0) = p.polygon.iter().fold((0.0, 0.0), |(a, b), v| (a + v[0] / n, b + v[1] / n));
    let proj = Proj::new(lat0, lon0);
    let poly: Vec<P> = p.polygon.iter().map(|v| proj.fwd(v[0], v[1])).collect();
    let turn = p.turnaround_m.max(0.0);

    // bearing (0 = north, clockwise) → math angle (0 = east, counter-clockwise)
    let to_math = |b: f64| (90.0 - b).to_radians();
    let (bearing, segs) = match p.bearing_deg {
        Some(b) => (b.rem_euclid(180.0), segments(&poly, to_math(b), spacing, turn)?),
        None => {
            let mut best: Option<(f64, f64, Vec<(P, P)>)> = None;
            for b in 0..180 {
                let s = segments(&poly, to_math(b as f64), spacing, turn)?;
                let len = path_length(&s);
                if best.as_ref().is_none_or(|(l, _, _)| len < *l - 1e-6) {
                    best = Some((len, b as f64, s));
                }
            }
            let (_, b, s) = best.expect("at least one bearing evaluated");
            (b, s)
        }
    };
    if segs.is_empty() {
        return bad("polygon is too small for this line spacing");
    }

    let mut items = Vec::with_capacity(segs.len() * 4);
    let mut lines = Vec::with_capacity(segs.len());
    let wp = |q: P| {
        let ll = proj.inv(q);
        MissionItem::waypoint(ll[1], ll[0], p.altitude_m as f32, p.frame)
    };
    let trig = |d: f64| {
        let mut it = MissionItem::new(cmd::DO_SET_CAM_TRIGG_DIST);
        it.params[0] = d as f32;
        it.params[2] = if d > 0.0 { 1.0 } else { 0.0 }; // trigger once immediately
        it
    };
    for &(s, e) in &segs {
        items.push(wp(s));
        if p.trigger {
            items.push(trig(trigger));
        }
        items.push(wp(e));
        if p.trigger {
            items.push(trig(0.0));
        }
        lines.push([proj.inv(s), proj.inv(e)]);
    }

    let photos = if trigger > 0.0 { segs.iter().map(|s| (dist(s.0, s.1) / trigger).floor() as usize + 1).sum() } else { 0 };
    Ok(SurveyResult {
        items,
        lines,
        stats: SurveyStats {
            bearing_deg: bearing,
            line_spacing_m: spacing,
            trigger_distance_m: trigger,
            gsd_cm,
            footprint_w_m: footprint_w,
            footprint_h_m: footprint_h,
            area_m2: area(&poly),
            lines: segs.len(),
            distance_m: path_length(&segs),
            photos,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const LAT: f64 = 23.8103;
    const LON: f64 = 90.4125;

    /// Rectangle `w` m east-west × `h` m north-south, south-west corner at (LAT, LON).
    fn rect(w: f64, h: f64) -> Vec<[f64; 2]> {
        let dlon = (w / (EARTH_R * LAT.to_radians().cos())).to_degrees();
        let dlat = (h / EARTH_R).to_degrees();
        vec![[LON, LAT], [LON + dlon, LAT], [LON + dlon, LAT + dlat], [LON, LAT + dlat]]
    }

    fn params(poly: Vec<[f64; 2]>) -> SurveyParams {
        SurveyParams {
            polygon: poly,
            altitude_m: 100.0,
            frame: 3,
            camera: Camera { sensor_width_mm: 23.5, sensor_height_mm: 15.6, image_width_px: 6000, image_height_px: 4000, focal_length_mm: 16.0 },
            front_overlap_pct: 80.0,
            side_overlap_pct: 70.0,
            bearing_deg: None,
            turnaround_m: 20.0,
            trigger: true,
        }
    }

    #[test]
    fn camera_math() {
        let r = generate(&params(rect(300.0, 200.0))).unwrap();
        let s = &r.stats;
        assert!((s.footprint_w_m - 146.875).abs() < 1e-6);
        assert!((s.line_spacing_m - 44.0625).abs() < 1e-6);
        assert!((s.trigger_distance_m - 19.5).abs() < 1e-6);
        assert!((s.gsd_cm - 2.4479).abs() < 1e-3);
        assert!((s.area_m2 - 60_000.0).abs() < 60.0, "area {}", s.area_m2);
    }

    #[test]
    fn optimiser_flies_along_long_side() {
        let r = generate(&params(rect(300.0, 200.0))).unwrap();
        assert_eq!(r.stats.bearing_deg, 90.0, "east-west lines");
        assert_eq!(r.stats.lines, 5); // ceil(200 / 44.06)
        // each line: start WP, trigger on, end WP, trigger off
        assert_eq!(r.items.len(), 20);
        assert_eq!(r.items[1].command, cmd::DO_SET_CAM_TRIGG_DIST);
        assert_eq!(r.items[3].params[0], 0.0);
    }

    #[test]
    fn serpentine_and_turnaround() {
        let mut p = params(rect(300.0, 200.0));
        p.bearing_deg = Some(90.0);
        p.trigger = false;
        let r = generate(&p).unwrap();
        let proj = Proj::new(LAT, LON);
        let xy: Vec<P> = r.items.iter().map(|i| proj.fwd(i.lon, i.lat)).collect();
        // line 1 west→east, line 2 east→west
        assert!(xy[1].0 > xy[0].0 && xy[3].0 < xy[2].0);
        // extended 20 m past both edges
        assert!((xy[0].0 + 20.0).abs() < 0.5 && (xy[1].0 - 320.0).abs() < 0.5, "{:?}", &xy[..2]);
        // all lines inside the rectangle's north-south extent
        assert!(xy.iter().all(|q| q.1 > 0.0 && q.1 < 200.0));
    }

    #[test]
    fn concave_polygon_splits_lines() {
        // U shape opening north: 300 wide, 200 tall, notch 100 wide × 150 deep in the middle.
        let base = rect(300.0, 200.0);
        let (w, s, e, n) = (base[0][0], base[0][1], base[1][0], base[2][1]);
        let x = |f: f64| w + (e - w) * f;
        let y = |f: f64| s + (n - s) * f;
        let poly = vec![[w, s], [e, s], [e, n], [x(2.0 / 3.0), n], [x(2.0 / 3.0), y(0.25)], [x(1.0 / 3.0), y(0.25)], [x(1.0 / 3.0), n], [w, n]];
        let mut p = params(poly);
        p.bearing_deg = Some(90.0);
        p.turnaround_m = 0.0;
        let r = generate(&p).unwrap();
        assert!(r.stats.lines > 5, "upper lines are split in two: {}", r.stats.lines);
    }

    #[test]
    fn rejects_bad_input() {
        assert!(generate(&params(vec![[0.0, 0.0], [1.0, 1.0]])).is_err());
        let mut p = params(rect(100.0, 100.0));
        p.side_overlap_pct = 99.0;
        assert!(generate(&p).is_err());
    }
}
