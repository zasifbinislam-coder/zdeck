//! After-landing flight analysis from live telemetry (no log download needed).
//!
//! Collected while armed, mostly from *hover* samples (above 3 m, |climb| < 0.5 m/s,
//! ground speed < 2 m/s, roll/pitch < 6°), so manoeuvres don't skew the averages:
//!
//! * **Motor balance** (SERVO_OUTPUT_RAW): each motor's mean output relative to the average
//!   thrust part (mean − PWM min). The deviation vector is matched against patterns:
//!   front/back (nose- or tail-heavy), left/right, spin direction (yaw imbalance — a twisted
//!   motor) and single motors (weak motor/prop/ESC). Geometry comes from the frame (ArduPilot
//!   quad X) or PX4's CA_ROTORn_PX/PY/KM; without geometry only single-motor findings are made.
//! * **Saturation**: share of flight time with any motor ≥ 95 % of its range.
//! * **Hover throttle** (VFR_HUD): > 65 % = underpowered/overweight.
//! * **Wobble** (ATTITUDE roll/pitch *angle*, high-passed RMS in hover; needs ≥ 10 Hz attitude).
//!   Not the body rates: at telemetry rate those are dominated by aliased gyro noise (SITL
//!   showed ±2.4 rad/s rates flipping sign every sample while the angle moved ±2°).
//! * **ESC** (ESC_TELEMETRY_1_TO_4): hottest ESC.
//! * **Battery**: lowest cell voltage under load (cells estimated at arming).
//! * **Events**: autopilot messages during the flight (EKF, GPS glitch, thrust loss, failsafe…).
//!
//! Findings are advice, phrased as "likely" — wind, payload swings and tuning all move these
//! numbers. Thresholds are conservative so a healthy drone gets "all good".
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Level {
    Good,
    Info,
    Warn,
    Bad,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Finding {
    pub id: String,
    pub level: Level,
    pub title: String,
    pub detail: String,
    pub advice: String,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FlightAnalysis {
    /// Worst first.
    pub findings: Vec<Finding>,
    /// (motor number, mean hover PWM).
    pub motors: Vec<(u8, f32)>,
    /// Same order as `motors`: % above/below the average thrust.
    pub motor_dev_pct: Vec<f32>,
    pub hover_throttle: Option<f32>,
    pub hover_s: f32,
}

/// A motor's position (x forward, y right, any unit) and spin (+1 CCW, −1 CW, 0 unknown).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MotorGeom {
    pub x: f32,
    pub y: f32,
    pub spin: i8,
}

/// Which servo output drives which motor, plus PWM range and (optional) geometry.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MotorMap {
    /// (servo output index 0-based, motor number 1-based)
    pub outputs: Vec<(usize, u8)>,
    pub pwm_min: f32,
    pub pwm_max: f32,
    /// Indexed by motor number − 1; empty when unknown.
    pub geometry: Vec<MotorGeom>,
}

/// ArduPilot quad X: 1 front-right CCW, 2 rear-left CCW, 3 front-left CW, 4 rear-right CW.
/// (PX4's default quad X uses the same numbering.)
pub fn quad_x() -> Vec<MotorGeom> {
    vec![
        MotorGeom { x: 1.0, y: 1.0, spin: 1 },
        MotorGeom { x: -1.0, y: -1.0, spin: 1 },
        MotorGeom { x: 1.0, y: -1.0, spin: -1 },
        MotorGeom { x: -1.0, y: 1.0, spin: -1 },
    ]
}

/// Builds the motor map from parameters (`get` looks a parameter up by name).
/// ArduPilot: SERVOn_FUNCTION 33–40 = motor 1–8, MOT_PWM_MIN/MAX, quad-X geometry when
/// FRAME_CLASS = 1 and FRAME_TYPE = 1. PX4: PWM_MAIN_FUNCn 101–108 = motor 1–8, geometry from
/// CA_ROTORi_PX / PY / KM (KM > 0 = counter-clockwise).
pub fn motor_map(px4: bool, get: &dyn Fn(&str) -> Option<f64>) -> Option<MotorMap> {
    let mut outputs = Vec::new();
    for ch in 1..=8usize {
        let f = if px4 { get(&format!("PWM_MAIN_FUNC{ch}")) } else { get(&format!("SERVO{ch}_FUNCTION")) };
        let Some(f) = f else { continue };
        let motor = if px4 { f as i32 - 100 } else { f as i32 - 32 };
        if (1..=8).contains(&motor) {
            outputs.push((ch - 1, motor as u8));
        }
    }
    if outputs.len() < 3 {
        return None; // not a multirotor (or params not loaded)
    }
    outputs.sort_by_key(|o| o.1);
    let (lo, hi) = if px4 {
        (get("PWM_MAIN_MIN1").unwrap_or(1000.0), get("PWM_MAIN_MAX1").unwrap_or(2000.0))
    } else {
        let min = get("MOT_PWM_MIN").filter(|v| *v > 0.0).unwrap_or(1000.0);
        let max = get("MOT_PWM_MAX").filter(|v| *v > 0.0).unwrap_or(2000.0);
        (min, max)
    };
    let n = outputs.iter().map(|o| o.1).max().unwrap_or(0) as usize;
    let geometry = if px4 {
        (0..n)
            .map(|i| {
                let x = get(&format!("CA_ROTOR{i}_PX"))?;
                let y = get(&format!("CA_ROTOR{i}_PY"))?;
                let km = get(&format!("CA_ROTOR{i}_KM")).unwrap_or(0.0);
                Some(MotorGeom { x: x as f32, y: y as f32, spin: if km > 0.0 { 1 } else if km < 0.0 { -1 } else { 0 } })
            })
            .collect::<Option<Vec<_>>>()
            .unwrap_or_default()
    } else if get("FRAME_CLASS") == Some(1.0) && get("FRAME_TYPE") == Some(1.0) && n == 4 {
        quad_x()
    } else {
        Vec::new()
    };
    Some(MotorMap { outputs, pwm_min: lo as f32, pwm_max: hi as f32, geometry })
}

#[derive(Default)]
pub struct FlightAnalyzer {
    pub map: Option<MotorMap>,
    sum: Vec<f64>,
    n_hover: u32,
    servo_samples: u32,
    saturated: u32,
    throttle: Vec<f32>,
    /// High-pass state of roll/pitch angle (degrees).
    rate_ema: [Option<f32>; 2],
    rate_sq: [f64; 2],
    rate_n: u32,
    att_hz_est: (u32, f64, f64), // count, first t, last t
    max_esc_temp: Option<(u8, f32)>,
    cells: Option<f32>,
    min_cell: Option<f32>,
    events: Vec<(String, u32)>,
    hover: bool,
}

pub struct Sample {
    pub alt_rel: f32,
    pub climb: f32,
    pub groundspeed: f32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
}

impl Sample {
    fn is_hover(&self) -> bool {
        self.alt_rel > 3.0 && self.climb.abs() < 0.5 && self.groundspeed < 2.0 && self.roll_deg.abs() < 6.0 && self.pitch_deg.abs() < 6.0
    }
}

/// Least-squares fit of `d` onto pattern `p` (both length n); returns (coef, explained share).
fn fit(d: &[f32], p: &[f32]) -> Option<(f32, f32)> {
    let n = p.len() as f32;
    let m = p.iter().sum::<f32>() / n;
    let p: Vec<f32> = p.iter().map(|v| v - m).collect();
    let pp: f32 = p.iter().map(|v| v * v).sum();
    let dd: f32 = d.iter().map(|v| v * v).sum();
    if pp < 1e-6 || dd < 1e-9 {
        return None;
    }
    let c = d.iter().zip(&p).map(|(a, b)| a * b).sum::<f32>() / pp;
    let resid: f32 = d.iter().zip(&p).map(|(a, b)| (a - c * b).powi(2)).sum();
    Some((c, 1.0 - resid / dd))
}

impl FlightAnalyzer {
    pub fn reset(&mut self, battery_v: Option<f32>) {
        let map = self.map.take();
        *self = Self { map, ..Default::default() };
        // 16.8 V → 4S, 14.8 → 4S, 25.2 → 6S, 11.1 → 3S
        self.cells = battery_v.filter(|v| *v > 3.0).map(|v| (v / 3.9).round().max(1.0));
    }

    pub fn on_state(&mut self, s: &Sample, throttle_pct: f32) {
        self.hover = s.is_hover();
        if self.hover {
            self.throttle.push(throttle_pct);
        }
    }

    pub fn on_servo(&mut self, raw: &[u16]) {
        let Some(map) = &self.map else { return };
        if map.outputs.is_empty() {
            return;
        }
        if self.sum.len() != map.outputs.len() {
            self.sum = vec![0.0; map.outputs.len()];
        }
        self.servo_samples += 1;
        let span = (map.pwm_max - map.pwm_min).max(100.0);
        let sat = map.outputs.iter().any(|(ch, _)| raw.get(*ch).is_some_and(|v| (*v as f32 - map.pwm_min) / span >= 0.95));
        if sat {
            self.saturated += 1;
        }
        if self.hover {
            for (i, (ch, _)) in map.outputs.iter().enumerate() {
                self.sum[i] += raw.get(*ch).copied().unwrap_or(0) as f64;
            }
            self.n_hover += 1;
        }
    }

    /// Attitude angles in radians, `t` seconds (any epoch).
    pub fn on_attitude(&mut self, roll: f32, pitch: f32, t: f64) {
        let (n, t0, _) = self.att_hz_est;
        self.att_hz_est = (n + 1, if n == 0 { t } else { t0 }, t);
        if !self.hover {
            self.rate_ema = [None; 2]; // restart the filter at the next hover segment
            return;
        }
        for (k, a) in [roll.to_degrees(), pitch.to_degrees()].into_iter().enumerate() {
            // High-pass: remove slow corrections and trims (≈1 s EMA at 30 Hz), keep the shaking.
            let e = self.rate_ema[k].get_or_insert(a);
            *e += 0.05 * (a - *e);
            self.rate_sq[k] += ((a - *e) as f64).powi(2);
        }
        self.rate_n += 1;
    }

    pub fn on_esc_temps(&mut self, first_motor: u8, temps_c: &[f32]) {
        for (i, t) in temps_c.iter().enumerate() {
            if *t > 0.0 && self.max_esc_temp.is_none_or(|(_, m)| *t > m) {
                self.max_esc_temp = Some((first_motor + i as u8, *t));
            }
        }
    }

    pub fn on_voltage(&mut self, v: f32) {
        if let Some(c) = self.cells {
            let cell = v / c;
            if cell > 2.0 {
                self.min_cell = Some(self.min_cell.map_or(cell, |m| m.min(cell)));
            }
        }
    }

    pub fn on_statustext(&mut self, text: &str) {
        let l = text.to_ascii_lowercase();
        let kind = if l.contains("thrust loss") {
            "thrust_loss"
        } else if l.contains("yaw imbalance") {
            "yaw_imbalance"
        } else if l.contains("gps glitch") {
            "gps_glitch"
        } else if l.contains("ekf") && (l.contains("variance") || l.contains("lane switch") || l.contains("failsafe")) {
            "ekf"
        } else if l.contains("failsafe") {
            "failsafe"
        } else if l.contains("vibration compensation") {
            "vibe_comp"
        } else if l.contains("crash") {
            "crash"
        } else {
            return;
        };
        match self.events.iter_mut().find(|(k, _)| k == kind) {
            Some(e) => e.1 += 1,
            None => self.events.push((kind.to_string(), 1)),
        }
    }

    pub fn finish(&self, hover_hz: f32) -> FlightAnalysis {
        let mut out = FlightAnalysis { hover_s: self.n_hover as f32 / hover_hz.max(0.1), ..Default::default() };
        let mut f = Vec::new();
        let mut add = |id: &str, level, title: String, detail: String, advice: &str| {
            f.push(Finding { id: id.into(), level, title, detail, advice: advice.into() })
        };

        // ---- motors ----
        if let (Some(map), true) = (&self.map, self.n_hover >= 20) {
            let means: Vec<f32> = self.sum.iter().map(|s| (*s / self.n_hover as f64) as f32).collect();
            let avg = means.iter().sum::<f32>() / means.len().max(1) as f32;
            let thrust = (avg - map.pwm_min).max(50.0);
            let dev: Vec<f32> = means.iter().map(|m| (m - avg) / thrust * 100.0).collect();
            out.motors = map.outputs.iter().zip(&means).map(|((_, m), v)| (*m, *v)).collect();
            out.motor_dev_pct = dev.clone();
            let worst = dev.iter().cloned().fold(0.0f32, |a, b| a.max(b.abs()));
            let level = if worst < 5.0 { Level::Good } else if worst < 10.0 { Level::Warn } else { Level::Bad };
            if level == Level::Good {
                add("motors", Level::Good, format!("Motors balanced (within ±{worst:.0}%)"), "All motors share the load evenly in hover.".into(), "");
            } else {
                let motor_no: Vec<u8> = map.outputs.iter().map(|(_, m)| *m).collect();
                let (title, advice) = diagnose(&dev, &motor_no, &map.geometry);
                let detail = motor_no.iter().zip(&dev).map(|(m, d)| format!("M{m} {d:+.0}%")).collect::<Vec<_>>().join(" · ");
                add("motors", level, title, detail, &advice);
            }
        }
        if self.servo_samples >= 20 {
            let pct = self.saturated as f32 / self.servo_samples as f32 * 100.0;
            if pct >= 2.0 {
                add(
                    "saturation",
                    if pct >= 10.0 { Level::Bad } else { Level::Warn },
                    format!("Motors at full power {pct:.0}% of the time"),
                    "At least one motor hit 95% of its range.".into(),
                    "The drone is near its limit: lighten the payload, use a fresher battery, or fly gentler. In gusty wind it may not be able to hold position.",
                );
            }
        }

        // ---- hover throttle ----
        if self.throttle.len() >= 20 {
            let mut t = self.throttle.clone();
            t.sort_by(|a, b| a.total_cmp(b));
            let h = t[t.len() / 2];
            out.hover_throttle = Some(h);
            if h > 65.0 {
                add("hover", Level::Bad, format!("Hover needs {h:.0}% throttle"), "Little power is left for wind or manoeuvres.".into(), "The drone is overweight or underpowered: remove payload, or use bigger props / stronger motors / a higher-voltage battery.");
            } else if h > 55.0 {
                add("hover", Level::Warn, format!("Hover needs {h:.0}% throttle"), "Power margin is on the low side.".into(), "Fine for calm days; avoid heavy payloads and strong wind.");
            } else if h < 15.0 {
                add("hover", Level::Info, format!("Hover at only {h:.0}% throttle"), "The drone is very overpowered.".into(), "Not a problem, but control can feel twitchy; a hover-throttle learn or tune helps.");
            } else {
                add("hover", Level::Good, format!("Hover at {h:.0}% throttle"), "Healthy power margin.".into(), "");
            }
        }

        // ---- wobble (needs enough attitude rate) ----
        let (n, t0, t1) = self.att_hz_est;
        let att_hz = if t1 > t0 { (n as f64 - 1.0) / (t1 - t0) } else { 0.0 };
        if self.rate_n >= 60 && att_hz >= 10.0 {
            let rms = |k: usize| (self.rate_sq[k] / self.rate_n as f64).sqrt() as f32;
            let (r, p) = (rms(0), rms(1));
            let w = r.max(p);
            let axis = if r >= p { "roll" } else { "pitch" };
            if w > 2.5 {
                add("wobble", Level::Warn, format!("Possible wobble on {axis} (±{w:.1}°)"), "The attitude rocks back and forth while hovering.".into(), "If you saw it shake or oscillate: run AutoTune, or lower the rate P/D gains a little. Check props are tight first. Gusty wind also causes this.");
            } else {
                add("wobble", Level::Good, "Steady in hover".into(), format!("Attitude within ±{w:.1}°."), "");
            }
        }

        // ---- ESC / battery / events ----
        if let Some((m, t)) = self.max_esc_temp {
            if t >= 90.0 {
                add("esc", Level::Bad, format!("ESC {m} reached {t:.0} °C"), "Very hot.".into(), "Improve ESC cooling, check that motor for binding, and don't fly heavier than now.");
            } else if t >= 70.0 {
                add("esc", Level::Warn, format!("ESC {m} reached {t:.0} °C"), "Warm.".into(), "Keep an eye on it on hot days; make sure the ESC gets airflow.");
            }
        }
        if let Some(c) = self.min_cell {
            if c < 3.0 {
                add("cells", Level::Bad, format!("Battery dropped to {c:.2} V per cell"), "Below 3.0 V/cell under load.".into(), "Land earlier: deep discharge damages LiPo/Li-ion packs. Raise the low-battery failsafe voltage.");
            } else if c < 3.3 {
                add("cells", Level::Warn, format!("Battery dropped to {c:.2} V per cell"), "Below 3.3 V/cell under load.".into(), "Land a little earlier to make the pack last longer.");
            }
        }
        for (k, count) in &self.events {
            let (level, title, advice) = match k.as_str() {
                "thrust_loss" => (Level::Bad, "Autopilot reported thrust loss", "A motor ran out of headroom. Check for a weak motor/ESC and reduce weight."),
                "yaw_imbalance" => (Level::Warn, "Autopilot reported a yaw imbalance", "A motor is probably twisted on its arm. Straighten it, and check the props are on the correct motors."),
                "gps_glitch" => (Level::Warn, "GPS glitches during the flight", "Fly away from buildings; move cameras/video transmitters away from the GPS."),
                "ekf" => (Level::Warn, "Position estimate problems during the flight", "Usually GPS, compass interference or vibration — see the Health page."),
                "failsafe" => (Level::Bad, "A failsafe triggered", "Check the messages list for which one (battery, radio, GCS) and why."),
                "vibe_comp" => (Level::Warn, "Autopilot had to compensate for vibration", "Balance props and soft-mount the flight controller."),
                _ => (Level::Bad, "Crash detected", "Inspect the frame, props and motors before the next flight."),
            };
            add(k, level, title.into(), format!("{count}× during this flight"), advice);
        }

        let rank = |l: Level| match l {
            Level::Bad => 0,
            Level::Warn => 1,
            Level::Info => 2,
            Level::Good => 3,
        };
        f.sort_by_key(|x| rank(x.level));
        out.findings = f;
        out
    }
}

/// Explains a motor deviation pattern (in %).
fn diagnose(dev: &[f32], motors: &[u8], geom: &[MotorGeom]) -> (String, String) {
    let n = dev.len();
    let geo: Option<Vec<MotorGeom>> = motors.iter().map(|m| geom.get(*m as usize - 1).copied()).collect();
    let mut best: Option<(f32, f32, String, String)> = None; // explained, coef, title, advice
    let mut consider = |p: Vec<f32>, make: &dyn Fn(f32) -> (String, String)| {
        if let Some((c, e)) = fit(dev, &p) {
            if best.as_ref().is_none_or(|b| e > b.0) {
                let (t, a) = make(c);
                best = Some((e, c, t, a));
            }
        }
    };
    if let Some(g) = geo {
        consider(g.iter().map(|m| m.x.signum()).collect(), &|c| {
            if c > 0.0 {
                ("Nose-heavy: front motors work harder".into(), "Move the battery or payload slightly backwards so the weight sits at the centre.".into())
            } else {
                ("Tail-heavy: rear motors work harder".into(), "Move the battery or payload slightly forwards so the weight sits at the centre.".into())
            }
        });
        consider(g.iter().map(|m| m.y.signum()).collect(), &|c| {
            if c > 0.0 {
                ("Right side heavy: right motors work harder".into(), "Shift the battery or payload a little to the left.".into())
            } else {
                ("Left side heavy: left motors work harder".into(), "Shift the battery or payload a little to the right.".into())
            }
        });
        if g.iter().all(|m| m.spin != 0) {
            consider(g.iter().map(|m| m.spin as f32).collect(), &|c| {
                let dir = if c > 0.0 { "counter-clockwise" } else { "clockwise" };
                (
                    format!("Yaw imbalance: the {dir} motors work harder"),
                    "Usually a motor is slightly twisted on its arm — look along each arm and straighten the motors. Also check every prop is on the right motor and the right way up.".into(),
                )
            });
        }
    }
    for i in 0..n {
        let m = motors[i];
        consider((0..n).map(|j| if j == i { 1.0 } else { 0.0 }).collect(), &|c| {
            if c > 0.0 {
                (format!("Motor {m} works harder than the others"), format!("Check motor {m}: prop for chips or cracks, the motor spins freely without grinding, and its ESC. Swap its prop with another to see if the problem follows the prop."))
            } else {
                (format!("Motor {m} works less than the others"), format!("Unusual: motor {m} may have a larger or higher-pitch prop than the rest — make sure all props match."))
            }
        });
    }
    match best {
        Some((e, _, t, a)) if e >= 0.6 => (t, a),
        _ => ("Motors are unevenly loaded".into(), "Check that the weight is centred, all props match and are undamaged, and no motor is twisted.".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map4() -> MotorMap {
        MotorMap { outputs: (0..4).map(|i| (i, i as u8 + 1)).collect(), pwm_min: 1000.0, pwm_max: 2000.0, geometry: quad_x() }
    }
    const HOVER: Sample = Sample { alt_rel: 10.0, climb: 0.0, groundspeed: 0.5, roll_deg: 1.0, pitch_deg: 1.0 };

    fn fly(pwm: [u16; 4]) -> FlightAnalysis {
        let mut a = FlightAnalyzer { map: Some(map4()), ..Default::default() };
        a.reset(Some(16.4));
        for _ in 0..100 {
            a.on_state(&HOVER, 40.0);
            a.on_servo(&pwm);
        }
        a.finish(4.0)
    }

    fn motors(a: &FlightAnalysis) -> &Finding {
        a.findings.iter().find(|f| f.id == "motors").unwrap()
    }

    #[test]
    fn motor_map_from_params() {
        use std::collections::HashMap;
        let ap: HashMap<&str, f64> = [
            ("SERVO1_FUNCTION", 33.0), ("SERVO2_FUNCTION", 34.0), ("SERVO3_FUNCTION", 35.0), ("SERVO4_FUNCTION", 36.0),
            ("SERVO5_FUNCTION", 0.0), ("FRAME_CLASS", 1.0), ("FRAME_TYPE", 1.0), ("MOT_PWM_MIN", 0.0), ("MOT_PWM_MAX", 1950.0),
        ].into_iter().collect();
        let m = motor_map(false, &|n| ap.get(n).copied()).unwrap();
        assert_eq!(m.outputs, vec![(0, 1), (1, 2), (2, 3), (3, 4)]);
        assert_eq!((m.pwm_min, m.pwm_max, m.geometry.len()), (1000.0, 1950.0, 4));
        // motors on outputs 5–8 in shuffled order, hexa frame → no geometry
        let hexa: HashMap<&str, f64> = [("SERVO5_FUNCTION", 34.0), ("SERVO6_FUNCTION", 33.0), ("SERVO7_FUNCTION", 35.0), ("FRAME_CLASS", 2.0)].into_iter().collect();
        let h = motor_map(false, &|n| hexa.get(n).copied()).unwrap();
        assert_eq!(h.outputs, vec![(5, 1), (4, 2), (6, 3)]);
        assert!(h.geometry.is_empty());
        let px4: HashMap<String, f64> = (1..=4)
            .map(|c| (format!("PWM_MAIN_FUNC{c}"), 100.0 + c as f64))
            .chain([(0, 0.15, 0.15, 0.05), (1, -0.15, -0.15, 0.05), (2, 0.15, -0.15, -0.05), (3, -0.15, 0.15, -0.05)].into_iter().flat_map(|(i, x, y, k)| {
                [(format!("CA_ROTOR{i}_PX"), x), (format!("CA_ROTOR{i}_PY"), y), (format!("CA_ROTOR{i}_KM"), k)]
            }))
            .collect();
        let p = motor_map(true, &|n| px4.get(n).copied()).unwrap();
        assert_eq!(p.geometry[2], MotorGeom { x: 0.15, y: -0.15, spin: -1 });
        assert!(motor_map(false, &|_| None).is_none());
    }

    #[test]
    fn balanced_is_good() {
        let a = fly([1500, 1510, 1495, 1505]);
        assert_eq!(motors(&a).level, Level::Good);
        assert_eq!(a.hover_throttle, Some(40.0));
        assert!((a.hover_s - 25.0).abs() < 1e-3);
    }

    #[test]
    fn nose_heavy() {
        // front motors 1 and 3 high
        let a = fly([1560, 1440, 1560, 1440]);
        let m = motors(&a);
        assert_eq!(m.level, Level::Bad);
        assert!(m.title.starts_with("Nose-heavy"), "{m:?}");
    }

    #[test]
    fn right_heavy_and_yaw() {
        assert!(motors(&fly([1540, 1460, 1460, 1540])).title.starts_with("Right side heavy"));
        let y = fly([1540, 1540, 1460, 1460]);
        assert!(motors(&y).title.contains("counter-clockwise"), "{:?}", motors(&y));
    }

    #[test]
    fn single_weak_motor() {
        let a = fly([1500, 1500, 1580, 1500]);
        let m = motors(&a);
        assert_eq!(m.title, "Motor 3 works harder than the others");
        assert!(m.detail.contains("M3 +"), "{m:?}");
    }

    #[test]
    fn no_geometry_still_finds_single_motor() {
        let mut a = FlightAnalyzer { map: Some(MotorMap { geometry: vec![], ..map4() }), ..Default::default() };
        a.reset(None);
        for _ in 0..50 {
            a.on_state(&HOVER, 40.0);
            a.on_servo(&[1500, 1440, 1500, 1500]);
        }
        assert_eq!(motors(&a.finish(4.0)).title, "Motor 2 works less than the others");
    }

    #[test]
    fn manoeuvres_are_not_hover() {
        let mut a = FlightAnalyzer { map: Some(map4()), ..Default::default() };
        a.reset(None);
        let fast = Sample { groundspeed: 9.0, ..HOVER };
        for _ in 0..100 {
            a.on_state(&fast, 70.0);
            a.on_servo(&[1700, 1400, 1700, 1400]);
        }
        let r = a.finish(4.0);
        assert!(r.findings.iter().all(|f| f.id != "motors" && f.id != "hover"), "{r:?}");
    }

    #[test]
    fn saturation_hover_throttle_cells_events() {
        let mut a = FlightAnalyzer { map: Some(map4()), ..Default::default() };
        a.reset(Some(16.8)); // 4S
        for i in 0..100 {
            a.on_state(&HOVER, 70.0);
            a.on_servo(&if i % 5 == 0 { [1980, 1800, 1800, 1800] } else { [1800; 4] });
        }
        a.on_voltage(11.6); // 2.9 V/cell
        a.on_statustext("Potential Thrust Loss (3)");
        a.on_statustext("Potential Thrust Loss (3)");
        a.on_esc_temps(1, &[45.0, 95.0, 50.0, 0.0]);
        let r = a.finish(4.0);
        let get = |id: &str| r.findings.iter().find(|f| f.id == id).cloned().unwrap();
        assert_eq!(get("saturation").level, Level::Bad); // 20 %
        assert_eq!(get("hover").level, Level::Bad);
        assert_eq!(get("cells").level, Level::Bad);
        assert_eq!(get("thrust_loss").detail, "2× during this flight");
        assert_eq!(get("esc").title, "ESC 2 reached 95 °C");
        assert_eq!(r.findings[0].level, Level::Bad);
    }

    #[test]
    fn wobble_needs_fast_attitude() {
        let mut a = FlightAnalyzer::default();
        a.reset(None);
        a.on_state(&HOVER, 40.0);
        // ±5° rocking at 3 Hz, sampled at 30 Hz = a real oscillation
        for i in 0..300 {
            let ang = (5.0f32).to_radians() * (i as f32 * 2.0 * std::f32::consts::PI * 3.0 / 30.0).sin();
            a.on_attitude(ang, 0.0, i as f64 / 30.0);
        }
        let w = a.finish(4.0).findings.into_iter().find(|f| f.id == "wobble").unwrap();
        assert_eq!(w.level, Level::Warn, "{w:?}");
        // SITL-like noise: ±1.9° alternating every sample → steady
        let mut n = FlightAnalyzer::default();
        n.reset(None);
        n.on_state(&HOVER, 40.0);
        for i in 0..300 {
            n.on_attitude(if i % 2 == 0 { 0.02 } else { -0.02 }, 0.0, i as f64 / 30.0);
        }
        assert_eq!(n.finish(4.0).findings.into_iter().find(|f| f.id == "wobble").unwrap().level, Level::Good);
        // same samples at 4 Hz → not enough to judge
        let mut b = FlightAnalyzer::default();
        b.reset(None);
        b.on_state(&HOVER, 40.0);
        for i in 0..300 {
            b.on_attitude(if i % 2 == 0 { 0.1 } else { -0.1 }, 0.0, i as f64 / 4.0);
        }
        assert!(b.finish(4.0).findings.iter().all(|f| f.id != "wobble"));
    }
}
