//! Vehicle health score: turns raw sensor statistics into a 0–100 score and plain advice.
//!
//! | Item | Source | Good / Check / Bad |
//! |---|---|---|
//! | Vibration | VIBRATION (m/s², worst axis) + accel clipping | < 15 / < 30 / ≥ 30; any new clipping is at least "check" |
//! | Compass interference | field magnitude vs. current (or throttle), regressed against the motors-off baseline (RAW_IMU / HIGHRES_IMU) | < 30 % / < 60 % / ≥ 60 % at full load |
//! | Battery | internal resistance from voltage vs. current while flying | < 15 / < 30 / ≥ 30 mΩ per cell |
//! | Position estimate | EKF_STATUS_REPORT variances (ArduPilot) / ESTIMATOR_STATUS test ratios (PX4) | < 0.5 / < 0.8 / ≥ 0.8 |
//! | GPS | GPS_RAW_INT sats + HDOP | ≥ 8 & ≤ 1.5 / ≥ 6 & ≤ 2.5 / worse |
//! | Link | RADIO_STATUS RSSI | ≥ 60 / ≥ 30 / < 30 % |
//!
//! The magnitude of the earth's field doesn't change when the vehicle tilts, so a change of
//! |B| with motor current is interference (the same idea as ArduPilot's compassmot, scalar
//! only, so it underestimates purely directional interference).
//! The score is a weighted average over the items that have data; items needing flight data
//! say so instead of guessing.
use serde::Serialize;
use std::collections::VecDeque;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum HealthState {
    Good,
    Check,
    Bad,
    /// Not enough data yet (e.g. needs a short hover).
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct HealthItem {
    pub id: &'static str,
    pub name: &'static str,
    pub state: HealthState,
    /// Measured value, formatted ("12.4 m/s²", "8 mΩ/cell").
    pub value: String,
    /// What to do about it (or how to get a measurement).
    pub advice: String,
    /// The number behind `value` (m/s², %, mΩ/cell, ratio, sats, %), for trends.
    pub metric: Option<f32>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct HealthReport {
    /// 0–100 over the items with data; None when nothing is known yet.
    pub score: Option<u8>,
    pub grade: String,
    pub items: Vec<HealthItem>,
}

const MAX_SAMPLES: usize = 240;

#[derive(Default)]
pub struct HealthMonitor {
    vib: Option<[f32; 3]>,
    vib_peak: f32,
    clip_at_arm: Option<u32>,
    clip_now: u32,
    /// |B| with motors off (mG).
    baseline: VecDeque<f32>,
    /// (load, |B|) while armed; load = current A when available, else throttle %.
    interference: VecDeque<(f32, f32)>,
    load_is_current: bool,
    /// (current A, voltage V) while armed.
    vi: VecDeque<(f32, f32)>,
    ekf: Option<(f32, bool)>,
    gps: Option<(u8, Option<u8>, Option<f32>)>,
    rssi: Option<u8>,
    armed: bool,
    throttle: f32,
    current: Option<f32>,
}

fn push<T>(q: &mut VecDeque<T>, v: T) {
    if q.len() >= MAX_SAMPLES {
        q.pop_front();
    }
    q.push_back(v);
}

/// Least-squares slope and x-spread of (x, y) pairs.
fn slope(pts: impl Iterator<Item = (f32, f32)> + Clone) -> Option<(f32, f32, f32)> {
    let n = pts.clone().count() as f32;
    if n < 2.0 {
        return None;
    }
    let (sx, sy) = pts.clone().fold((0.0, 0.0), |(a, b), (x, y)| (a + x, b + y));
    let (mx, my) = (sx / n, sy / n);
    let (sxx, sxy) = pts.clone().fold((0.0, 0.0), |(a, b), (x, y)| (a + (x - mx).powi(2), b + (x - mx) * (y - my)));
    let (lo, hi) = pts.fold((f32::MAX, f32::MIN), |(lo, hi), (x, _)| (lo.min(x), hi.max(x)));
    (sxx > 1e-6).then(|| (sxy / sxx, my - sxy / sxx * mx, hi - lo))
}

impl HealthMonitor {
    pub fn on_armed(&mut self, armed: bool) {
        if armed && !self.armed {
            self.clip_at_arm = Some(self.clip_now);
            self.vib_peak = 0.0;
            self.vi.clear();
            self.interference.clear();
        }
        self.armed = armed;
    }

    pub fn on_vibration(&mut self, xyz: [f32; 3], clipping_total: u32) {
        self.vib = Some(xyz);
        self.clip_now = clipping_total;
        if self.armed {
            let m = xyz.iter().cloned().fold(0.0, f32::max);
            self.vib_peak = self.vib_peak.max(m);
        }
    }

    pub fn on_load(&mut self, throttle_pct: f32, current_a: Option<f32>) {
        self.throttle = throttle_pct;
        self.current = current_a.filter(|c| *c >= 0.0);
    }

    pub fn on_battery(&mut self, voltage: Option<f32>, current_a: Option<f32>) {
        self.current = current_a.filter(|c| *c >= 0.0).or(self.current);
        if let (true, Some(v), Some(i)) = (self.armed, voltage, current_a) {
            if v > 2.5 && i >= 0.0 {
                push(&mut self.vi, (i, v));
            }
        }
    }

    /// Magnetometer field vector in milligauss.
    pub fn on_mag(&mut self, mg: [f32; 3]) {
        let b = (mg[0].powi(2) + mg[1].powi(2) + mg[2].powi(2)).sqrt();
        if !(50.0..2000.0).contains(&b) {
            return; // no compass / garbage
        }
        if !self.armed {
            push(&mut self.baseline, b);
            return;
        }
        let (load, is_current) = match self.current {
            Some(c) => (c, true),
            None => (self.throttle, false),
        };
        if self.load_is_current != is_current {
            self.interference.clear();
            self.load_is_current = is_current;
        }
        push(&mut self.interference, (load, b));
    }

    /// Worst normalised estimator variance / test ratio. `px4` selects the wording.
    pub fn on_ekf(&mut self, worst: f32, px4: bool) {
        self.ekf = Some((worst, px4));
    }

    pub fn on_gps(&mut self, fix: u8, sats: Option<u8>, hdop: Option<f32>) {
        self.gps = Some((fix, sats, hdop));
    }

    pub fn on_rssi(&mut self, pct: u8) {
        self.rssi = Some(pct);
    }

    pub fn report(&self) -> HealthReport {
        let mut items = vec![self.vibration(), self.compass(), self.battery(), self.estimator(), self.gps_item()];
        if let Some(r) = self.rssi {
            let state = if r >= 60 { HealthState::Good } else if r >= 30 { HealthState::Check } else { HealthState::Bad };
            let advice = match state {
                HealthState::Good => "Strong telemetry signal.",
                _ => "Weak telemetry: point the ground antenna up, keep line of sight, check the radio antennas.",
            };
            items.push(HealthItem { id: "link", name: "Telemetry link", state, value: format!("{r}%"), advice: advice.into(), metric: Some(r as f32) });
        }
        let weight = |id: &str| match id {
            "vibration" | "compass" | "ekf" => 20.0,
            "battery" | "gps" => 15.0,
            _ => 10.0,
        };
        let (mut sum, mut total) = (0.0f32, 0.0f32);
        for it in &items {
            let f = match it.state {
                HealthState::Good => 1.0,
                HealthState::Check => 0.6,
                HealthState::Bad => 0.1,
                HealthState::Unknown => continue,
            };
            sum += weight(it.id) * f;
            total += weight(it.id);
        }
        let score = (total > 0.0).then(|| (sum / total * 100.0).round() as u8);
        let any_bad = items.iter().any(|i| i.state == HealthState::Bad);
        let grade = match score {
            None => "Not enough data yet".to_string(),
            Some(_) if any_bad => "Fix the red items before flying".to_string(),
            Some(s) if s >= 90 => "Excellent".to_string(),
            Some(s) if s >= 75 => "Good".to_string(),
            Some(_) => "Check before flying".to_string(),
        };
        items.sort_by_key(|i| match i.state {
            HealthState::Bad => 0,
            HealthState::Check => 1,
            HealthState::Good => 2,
            HealthState::Unknown => 3,
        });
        HealthReport { score, grade, items }
    }

    fn vibration(&self) -> HealthItem {
        let name = "Vibration";
        let Some(v) = self.vib else {
            return HealthItem { id: "vibration", name, state: HealthState::Unknown, value: "—".into(), advice: "The autopilot isn't reporting vibration.".into(), metric: None };
        };
        let now = v.iter().cloned().fold(0.0, f32::max);
        let level = if self.armed || self.vib_peak > 0.0 { now.max(self.vib_peak) } else { now };
        let new_clips = self.clip_at_arm.map_or(0, |c| self.clip_now.saturating_sub(c));
        let mut state = if level < 15.0 { HealthState::Good } else if level < 30.0 { HealthState::Check } else { HealthState::Bad };
        if new_clips > 100 {
            state = HealthState::Bad;
        } else if new_clips > 0 && state == HealthState::Good {
            state = HealthState::Check;
        }
        let measured_in_flight = self.vib_peak > 0.0;
        let advice = match state {
            HealthState::Good if measured_in_flight => "Smooth. Props and mounting look fine.".into(),
            HealthState::Good => "Looks fine on the ground; it's measured properly once you hover.".into(),
            _ if new_clips > 0 => format!(
                "The accelerometer saturated {new_clips} times. Check every prop for chips and balance, tighten motor screws, and soft-mount the flight controller."
            ),
            _ => "High vibration: balance or replace props, check motor bearings and screws, soft-mount the flight controller.".into(),
        };
        HealthItem { id: "vibration", name, state, value: format!("{level:.1} m/s²{}", if new_clips > 0 { format!(", {new_clips} clips") } else { String::new() }), advice, metric: Some(level) }
    }

    fn compass(&self) -> HealthItem {
        let name = "Compass interference";
        let unknown = |advice: &str| HealthItem { id: "compass", name, state: HealthState::Unknown, value: "—".into(), advice: advice.into(), metric: None };
        if self.baseline.len() < 5 {
            return unknown("Needs compass data with motors off (connect while disarmed).");
        }
        let mut base: Vec<f32> = self.baseline.iter().copied().collect();
        base.sort_by(|a, b| a.total_cmp(b));
        let b0 = base[base.len() / 2];
        // Motors-off samples anchor load = 0 so a steady hover is enough to see the trend.
        let pts = self.interference.iter().copied().chain(std::iter::repeat_n((0.0, b0), 10));
        let (min_spread, full_load) = if self.load_is_current { (5.0, 0.0) } else { (20.0, 100.0) };
        let Some((k, _, spread)) = slope(pts).filter(|_| self.interference.len() >= 20) else {
            return unknown("Measured during a short hover. Fly for ~30 seconds, then look again.");
        };
        if spread < min_spread {
            return unknown("Measured during a short hover. Fly for ~30 seconds, then look again.");
        }
        // Full load: throttle 100 %, or the highest current seen (we don't know the max current).
        let load = if self.load_is_current { self.interference.iter().map(|p| p.0).fold(full_load, f32::max) } else { full_load };
        let pct = (k * load).abs() / b0 * 100.0;
        let state = if pct < 30.0 { HealthState::Good } else if pct < 60.0 { HealthState::Check } else { HealthState::Bad };
        let advice = match state {
            HealthState::Good => "Motors barely disturb the compass.".into(),
            _ => "Power wires disturb the compass. Mount the GPS/compass higher (on a mast), twist battery and ESC wires, and use an external compass rather than the internal one.".into(),
        };
        let basis = if self.load_is_current { format!("at {load:.0} A") } else { "at full throttle".into() };
        HealthItem { id: "compass", name, state, value: format!("{pct:.0}% {basis}"), advice, metric: Some(pct) }
    }

    fn battery(&self) -> HealthItem {
        let name = "Battery";
        let unknown = HealthItem {
            id: "battery",
            name,
            state: HealthState::Unknown,
            value: "—".into(),
            advice: "Battery health is measured in flight (needs a current sensor). Hover and climb a little, then look again.".into(),
            metric: None,
        };
        if self.vi.len() < 20 {
            return unknown;
        }
        let Some((k, v0, spread)) = slope(self.vi.iter().copied()) else { return unknown };
        if spread < 5.0 || k > 0.0 {
            return unknown;
        }
        let cells = (v0 / 3.85).round().clamp(1.0, 14.0);
        let mohm_cell = -k * 1000.0 / cells;
        if mohm_cell < 0.5 {
            // No sag at all isn't physical (seen in SITL): the monitor doesn't report load voltage.
            return HealthItem {
                advice: "No voltage sag measured — this battery monitor doesn't seem to report voltage under load (simulator?).".into(),
                ..unknown
            };
        }
        let state = if mohm_cell < 15.0 { HealthState::Good } else if mohm_cell < 30.0 { HealthState::Check } else { HealthState::Bad };
        let advice = match state {
            HealthState::Good => "Battery holds voltage well under load.".into(),
            HealthState::Check => "Voltage sags under load: this pack is ageing or the connector is warm. Fine for short, gentle flights.".into(),
            _ => "Strong voltage sag: replace this battery, and check the connector and wiring for heat.".into(),
        };
        HealthItem { id: "battery", name, state, value: format!("{mohm_cell:.0} mΩ/cell ({cells:.0}S)"), advice, metric: Some(mohm_cell) }
    }

    fn estimator(&self) -> HealthItem {
        let name = "Position estimate";
        let Some((w, px4)) = self.ekf else {
            return HealthItem { id: "ekf", name, state: HealthState::Unknown, value: "—".into(), advice: "The autopilot isn't reporting estimator status.".into(), metric: None };
        };
        let state = if w < 0.5 { HealthState::Good } else if w < 0.8 { HealthState::Check } else { HealthState::Bad };
        let advice = match state {
            HealthState::Good => "GPS, compass and IMU agree.".into(),
            _ => format!(
                "The {} sees sensors disagreeing. Wait for better GPS, recalibrate the compass away from metal, and check vibration.",
                if px4 { "estimator" } else { "EKF" }
            ),
        };
        HealthItem { id: "ekf", name, state, value: format!("{w:.2}"), advice, metric: Some(w) }
    }

    fn gps_item(&self) -> HealthItem {
        let name = "GPS";
        let Some((fix, sats, hdop)) = self.gps else {
            return HealthItem { id: "gps", name, state: HealthState::Unknown, value: "—".into(), advice: "No GPS data yet.".into(), metric: None };
        };
        let (s, h) = (sats.unwrap_or(0), hdop.unwrap_or(99.0));
        let state = if fix >= 3 && s >= 8 && h <= 1.5 {
            HealthState::Good
        } else if fix >= 3 && s >= 6 && h <= 2.5 {
            HealthState::Check
        } else {
            HealthState::Bad
        };
        let advice = match state {
            HealthState::Good => "Strong satellite lock.".into(),
            _ => "Weak GPS: fly in the open, away from buildings and trees; keep cameras/VTX away from the GPS (they can jam it).".into(),
        };
        HealthItem { id: "gps", name, state, value: format!("{s} sats, HDOP {}", hdop.map_or("–".into(), |h| format!("{h:.1}"))), advice, metric: Some(s as f32) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(r: &HealthReport, id: &str) -> HealthItem {
        r.items.iter().find(|i| i.id == id).unwrap().clone()
    }

    #[test]
    fn empty_is_unknown() {
        let r = HealthMonitor::default().report();
        assert_eq!(r.score, None);
        assert!(r.items.iter().all(|i| i.state == HealthState::Unknown));
    }

    #[test]
    fn vibration_and_clipping() {
        let mut h = HealthMonitor::default();
        h.on_vibration([3.0, 4.0, 8.0], 10);
        h.on_armed(true);
        h.on_vibration([12.0, 22.0, 9.0], 10);
        assert_eq!(item(&h.report(), "vibration").state, HealthState::Check);
        h.on_vibration([5.0, 5.0, 5.0], 15); // peak stays, and clipping appeared
        let v = item(&h.report(), "vibration");
        assert_eq!(v.state, HealthState::Check);
        assert!(v.value.contains("5 clips"), "{v:?}");
        h.on_vibration([5.0, 5.0, 5.0], 200);
        assert_eq!(item(&h.report(), "vibration").state, HealthState::Bad);
    }

    #[test]
    fn battery_resistance_from_sag() {
        let mut h = HealthMonitor::default();
        h.on_armed(true);
        // 4S at 16.4 V, 40 mΩ pack → 10 mΩ/cell
        for i in 0..40 {
            let a = 5.0 + (i % 20) as f32;
            h.on_battery(Some(16.4 - 0.040 * a), Some(a));
        }
        let b = item(&h.report(), "battery");
        assert_eq!(b.state, HealthState::Good);
        assert_eq!(b.value, "10 mΩ/cell (4S)");
        // 160 mΩ pack → 40 mΩ/cell
        let mut h = HealthMonitor::default();
        h.on_armed(true);
        for i in 0..40 {
            let a = 5.0 + (i % 20) as f32;
            h.on_battery(Some(16.4 - 0.160 * a), Some(a));
        }
        assert_eq!(item(&h.report(), "battery").state, HealthState::Bad);
    }

    #[test]
    fn steady_current_is_not_enough_for_battery() {
        let mut h = HealthMonitor::default();
        h.on_armed(true);
        for _ in 0..40 {
            h.on_battery(Some(15.8), Some(12.0));
        }
        assert_eq!(item(&h.report(), "battery").state, HealthState::Unknown);
    }

    #[test]
    fn compass_interference_from_current() {
        let mut h = HealthMonitor::default();
        for _ in 0..10 {
            h.on_mag([300.0, 0.0, 400.0]); // |B| = 500 mG motors off
        }
        h.on_armed(true);
        // +4 mG per amp; hover around 10–20 A, max 20 A → 80 mG = 16 %
        for i in 0..40 {
            let a = 10.0 + (i % 11) as f32;
            h.on_load(40.0, Some(a));
            h.on_mag([0.0, 0.0, 500.0 + 4.0 * a]);
        }
        let c = item(&h.report(), "compass");
        assert_eq!(c.state, HealthState::Good, "{c:?}");
        assert_eq!(c.value, "16% at 20 A");
        // strong interference: 20 mG/A → 80 %
        let mut h2 = HealthMonitor::default();
        for _ in 0..10 {
            h2.on_mag([0.0, 0.0, 500.0]);
        }
        h2.on_armed(true);
        for i in 0..40 {
            let a = 10.0 + (i % 11) as f32;
            h2.on_load(40.0, Some(a));
            h2.on_mag([0.0, 0.0, 500.0 - 20.0 * a]);
        }
        assert_eq!(item(&h2.report(), "compass").state, HealthState::Bad);
    }

    #[test]
    fn score_weights_and_grade() {
        let mut h = HealthMonitor::default();
        h.on_gps(3, Some(15), Some(0.7));
        h.on_ekf(0.2, false);
        h.on_vibration([4.0, 5.0, 6.0], 0);
        let r = h.report();
        assert_eq!((r.score, r.grade.as_str()), (Some(100), "Excellent"));
        h.on_ekf(0.9, false);
        let r = h.report();
        assert_eq!(r.items[0].id, "ekf");
        assert_eq!(r.grade, "Fix the red items before flying");
        // (15 + 20·0.1 + 20) / 55
        assert_eq!(r.score, Some(67));
    }
}
