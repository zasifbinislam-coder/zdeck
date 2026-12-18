//! Compass calibration.
//!
//! ArduPilot: MAV_CMD_DO_START_MAG_CAL → MAG_CAL_PROGRESS (per compass, ~5 Hz) →
//!   MAG_CAL_REPORT (per compass). If not autosaved, MAV_CMD_DO_ACCEPT_MAG_CAL. Reboot afterwards.
//! PX4: PREFLIGHT_CALIBRATION(param2=1) → `[cal]` STATUSTEXT (progress %, sides).
//!
//! Independently of the autopilot, raw magnetometer samples are collected for the live sphere
//! plot, with our own sphere fit (center/radius/RMS) and a coverage metric. These are for operator
//! feedback; the autopilot's own fit is authoritative.
use super::accel::{AccelPose, CalPhase};
use super::statustext::Px4Cal;
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct CompassProgress {
    pub id: u8,
    pub pct: u8,
    pub status: String,
    pub attempt: u8,
    pub done: bool,
    pub ok: bool,
    /// RMS fit residual in mGauss (ArduPilot's "fitness"; lower is better, default limit 16).
    pub fitness: Option<f32>,
    pub offsets: Option<[f32; 3]>,
    pub autosaved: bool,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct SphereFit {
    pub center: [f64; 3],
    pub radius: f64,
    /// RMS of (|p - center| - radius).
    pub rms: f64,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct MagState {
    pub phase: CalPhase,
    pub compasses: Vec<CompassProgress>,
    /// PX4 overall progress.
    pub px4_pct: Option<u8>,
    pub px4_current: Option<AccelPose>,
    pub px4_completed: Vec<AccelPose>,
    pub needs_accept: bool,
    pub reboot_required: bool,
    pub message: String,
    pub samples: usize,
    pub fit: Option<SphereFit>,
    /// 0..1 fraction of the sphere's directions that have samples.
    pub coverage: f32,
}

impl MagState {
    pub fn start(&mut self) {
        *self = Self {
            phase: CalPhase::Starting,
            message: "Starting compass calibration…".into(),
            ..Default::default()
        };
    }

    pub fn accepted(&mut self) {
        if self.phase == CalPhase::Starting {
            self.phase = CalPhase::Running;
            self.message = "Rotate the vehicle slowly through every orientation.".into();
        }
    }

    fn compass(&mut self, id: u8) -> &mut CompassProgress {
        if let Some(i) = self.compasses.iter().position(|c| c.id == id) {
            return &mut self.compasses[i];
        }
        self.compasses.push(CompassProgress {
            id,
            pct: 0,
            status: String::new(),
            attempt: 0,
            done: false,
            ok: false,
            fitness: None,
            offsets: None,
            autosaved: false,
        });
        self.compasses.sort_by_key(|c| c.id);
        let i = self.compasses.iter().position(|c| c.id == id).expect("just inserted");
        &mut self.compasses[i]
    }

    pub fn on_ap_progress(&mut self, id: u8, status: &str, attempt: u8, pct: u8) {
        if !self.phase.active() {
            return;
        }
        self.accepted();
        let c = self.compass(id);
        if !c.done {
            c.pct = pct;
            c.status = status.to_string();
            c.attempt = attempt;
        }
    }

    pub fn on_ap_report(&mut self, id: u8, ok: bool, status: &str, fitness: f32, offsets: [f32; 3], autosaved: bool) {
        if !self.phase.active() {
            return;
        }
        let c = self.compass(id);
        c.done = true;
        c.ok = ok;
        c.pct = if ok { 100 } else { c.pct };
        c.status = status.to_string();
        c.fitness = Some(fitness);
        c.offsets = Some(offsets);
        c.autosaved = autosaved;

        if self.compasses.iter().all(|c| c.done) {
            if self.compasses.iter().all(|c| c.ok) {
                self.phase = CalPhase::Success;
                self.needs_accept = self.compasses.iter().any(|c| !c.autosaved);
                self.reboot_required = true;
                self.message = if self.needs_accept {
                    "Calibration complete. Review the fit, then Accept to save.".into()
                } else {
                    "Calibration saved. Reboot the vehicle to apply.".into()
                };
            } else {
                self.phase = CalPhase::Failed;
                let bad: Vec<String> = self.compasses.iter().filter(|c| !c.ok).map(|c| format!("#{} {}", c.id + 1, c.status)).collect();
                self.message = format!("Compass calibration failed ({}). Move away from metal and retry.", bad.join(", "));
            }
        }
    }

    pub fn accepted_by_user(&mut self) {
        self.needs_accept = false;
        self.message = "Calibration saved. Reboot the vehicle to apply.".into();
    }

    pub fn on_px4(&mut self, ev: &Px4Cal) {
        match ev {
            Px4Cal::Started(_) => self.accepted(),
            Px4Cal::Progress(p) => self.px4_pct = Some((*p).min(100)),
            Px4Cal::Pending(remaining) => {
                self.px4_completed = AccelPose::ALL.into_iter().filter(|p| !remaining.contains(p)).collect();
            }
            Px4Cal::Measuring(p) => {
                self.px4_current = Some(*p);
                self.message = format!("Rotate around this orientation: {}", p.instruction().to_lowercase());
            }
            Px4Cal::SideDone(p) => {
                if !self.px4_completed.contains(p) {
                    self.px4_completed.push(*p);
                }
                self.px4_current = None;
                self.message = "Side done. Place the vehicle in a remaining orientation.".into();
            }
            Px4Cal::Done => {
                self.phase = CalPhase::Success;
                self.px4_pct = Some(100);
                self.message = "Compass calibration successful.".into();
            }
            Px4Cal::Failed(why) => self.fail(why),
            Px4Cal::Cancelled => self.fail("cancelled"),
        }
    }

    pub fn fail(&mut self, why: &str) {
        self.phase = CalPhase::Failed;
        self.message = format!("Compass calibration failed: {why}");
    }
}

/// Raw magnetometer samples (mGauss) with decimation, sphere fit and coverage.
#[derive(Debug, Default)]
pub struct MagSamples {
    pts: Vec<[f32; 3]>,
    fit: Option<SphereFit>,
    since_fit: usize,
}

pub const MAX_SAMPLES: usize = 4000;
const COVERAGE_BANDS: usize = 6; // equal-area bands in z
const COVERAGE_SECTORS: usize = 12;

impl MagSamples {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn len(&self) -> usize {
        self.pts.len()
    }

    pub fn is_empty(&self) -> bool {
        self.pts.is_empty()
    }

    pub fn since(&self, from: usize) -> &[[f32; 3]] {
        &self.pts[from.min(self.pts.len())..]
    }

    /// Adds a sample unless it's (nearly) a repeat of the last one. Returns true if kept.
    pub fn add(&mut self, p: [f32; 3]) -> bool {
        if self.pts.len() >= MAX_SAMPLES || p.iter().all(|v| *v == 0.0) {
            return false;
        }
        if let Some(last) = self.pts.last() {
            let mag = norm(p).max(1.0);
            if dist(*last, p) < 0.015 * mag {
                return false;
            }
        }
        self.pts.push(p);
        self.since_fit += 1;
        if self.pts.len() >= 30 && (self.fit.is_none() || self.since_fit >= 10) {
            self.fit = fit_sphere(&self.pts);
            self.since_fit = 0;
        }
        true
    }

    pub fn fit(&self) -> Option<SphereFit> {
        self.fit
    }

    pub fn coverage(&self) -> f32 {
        let Some(fit) = self.fit else { return 0.0 };
        let mut bins = [false; COVERAGE_BANDS * COVERAGE_SECTORS];
        for p in &self.pts {
            let d = [p[0] as f64 - fit.center[0], p[1] as f64 - fit.center[1], p[2] as f64 - fit.center[2]];
            let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if n < 1e-9 {
                continue;
            }
            let z = d[2] / n;
            let band = (((z + 1.0) / 2.0) * COVERAGE_BANDS as f64).floor().clamp(0.0, (COVERAGE_BANDS - 1) as f64) as usize;
            let lon = d[1].atan2(d[0]);
            let sector = (((lon + std::f64::consts::PI) / std::f64::consts::TAU) * COVERAGE_SECTORS as f64)
                .floor()
                .clamp(0.0, (COVERAGE_SECTORS - 1) as f64) as usize;
            bins[band * COVERAGE_SECTORS + sector] = true;
        }
        bins.iter().filter(|b| **b).count() as f32 / bins.len() as f32
    }
}

fn norm(p: [f32; 3]) -> f32 {
    (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt()
}

fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    norm([a[0] - b[0], a[1] - b[1], a[2] - b[2]])
}

/// Algebraic least-squares sphere fit: |p|² = A·x + B·y + C·z + D,
/// center = (A,B,C)/2, r² = D + |center|².
pub fn fit_sphere(pts: &[[f32; 3]]) -> Option<SphereFit> {
    if pts.len() < 10 {
        return None;
    }
    let mut m = [[0f64; 5]; 4]; // augmented normal equations
    for p in pts {
        let a = [p[0] as f64, p[1] as f64, p[2] as f64, 1.0];
        let b = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
        for i in 0..4 {
            for j in 0..4 {
                m[i][j] += a[i] * a[j];
            }
            m[i][4] += a[i] * b;
        }
    }
    let u = solve4(m)?;
    let c = [u[0] / 2.0, u[1] / 2.0, u[2] / 2.0];
    let r2 = u[3] + c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    if !(r2 > 0.0) {
        return None;
    }
    let radius = r2.sqrt();
    let sq: f64 = pts
        .iter()
        .map(|p| {
            let d = ((p[0] as f64 - c[0]).powi(2) + (p[1] as f64 - c[1]).powi(2) + (p[2] as f64 - c[2]).powi(2)).sqrt();
            (d - radius).powi(2)
        })
        .sum();
    Some(SphereFit { center: c, radius, rms: (sq / pts.len() as f64).sqrt() })
}

/// Gaussian elimination with partial pivoting on a 4×5 augmented matrix.
fn solve4(mut m: [[f64; 5]; 4]) -> Option<[f64; 4]> {
    let scale = (0..4).map(|i| m[i][i].abs()).fold(0.0, f64::max).max(1.0);
    for col in 0..4 {
        let piv = (col..4).max_by(|&a, &b| m[a][col].abs().total_cmp(&m[b][col].abs()))?;
        if m[piv][col].abs() < 1e-10 * scale {
            return None; // degenerate: samples don't span 3D (e.g. vehicle not rotated)
        }
        m.swap(col, piv);
        for row in 0..4 {
            if row != col {
                let f = m[row][col] / m[col][col];
                for k in col..5 {
                    m[row][k] -= f * m[col][k];
                }
            }
        }
    }
    Some([m[0][4] / m[0][0], m[1][4] / m[1][1], m[2][4] / m[2][2], m[3][4] / m[3][3]])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sphere_points(c: [f32; 3], r: f32, n: usize) -> Vec<[f32; 3]> {
        // Fibonacci sphere: evenly spread directions.
        let golden = std::f32::consts::PI * (3.0 - 5f32.sqrt());
        (0..n)
            .map(|i| {
                let z = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
                let rr = (1.0 - z * z).sqrt();
                let t = golden * i as f32;
                [c[0] + r * rr * t.cos(), c[1] + r * rr * t.sin(), c[2] + r * z]
            })
            .collect()
    }

    #[test]
    fn fits_offset_sphere() {
        let pts = sphere_points([120.0, -45.0, 30.0], 480.0, 500);
        let f = fit_sphere(&pts).unwrap();
        assert!((f.center[0] - 120.0).abs() < 0.5 && (f.center[1] + 45.0).abs() < 0.5 && (f.center[2] - 30.0).abs() < 0.5);
        assert!((f.radius - 480.0).abs() < 0.5);
        assert!(f.rms < 0.5);
    }

    #[test]
    fn coverage_grows_with_rotation() {
        let mut s = MagSamples::default();
        for p in sphere_points([0.0, 0.0, 0.0], 400.0, 60).into_iter().filter(|p| p[2] > 200.0) {
            s.add(p);
        }
        let partial = s.coverage();
        for p in sphere_points([0.0, 0.0, 0.0], 400.0, 600) {
            s.add(p);
        }
        assert!(s.coverage() > 0.95, "full rotation covers sphere: {}", s.coverage());
        assert!(partial < 0.5);
    }

    #[test]
    fn degenerate_is_none() {
        let flat: Vec<[f32; 3]> = (0..50).map(|i| [i as f32, (i * 2) as f32, 0.0]).collect();
        assert!(fit_sphere(&flat).is_none());
    }

    #[test]
    fn ardupilot_two_compasses() {
        let mut m = MagState::default();
        m.start();
        m.on_ap_progress(0, "RUNNING_STEP_ONE", 1, 40);
        m.on_ap_progress(1, "RUNNING_STEP_ONE", 1, 35);
        m.on_ap_report(0, true, "SUCCESS", 7.5, [10.0, -3.0, 40.0], false);
        assert_eq!(m.phase, CalPhase::Running);
        m.on_ap_report(1, true, "SUCCESS", 9.0, [1.0, 2.0, 3.0], false);
        assert_eq!(m.phase, CalPhase::Success);
        assert!(m.needs_accept && m.reboot_required);
    }
}
