//! Turns the live telemetry stream into one summary per flight (arm → disarm).
//! Pure: fed with snapshots and a wall-clock time, so it is fully testable.
use crate::core::telemetry::energy::haversine_m;
use crate::core::telemetry::{FlightAnalysis, FlightTelemetry};
use serde::{Deserialize, Serialize};

/// Health result of one item at the end of a flight.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HealthSample {
    pub id: String,
    pub state: String,
    pub value: String,
    pub metric: Option<f32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightSummary {
    /// Unix seconds.
    pub start: f64,
    pub duration_s: f32,
    pub max_alt_m: f32,
    pub max_dist_m: f32,
    pub distance_m: f32,
    pub start_pct: Option<f32>,
    pub end_pct: Option<f32>,
    pub used_mah: Option<f32>,
    pub min_voltage: Option<f32>,
    pub burn_pct_min: Option<f32>,
    pub health_score: Option<u8>,
    pub health: Vec<HealthSample>,
    pub home: Option<(f64, f64)>,
    /// Ended by losing the connection rather than a disarm.
    pub incomplete: bool,
    /// After-landing report (absent for flights cut short by a lost link, and older records).
    #[serde(default)]
    pub analysis: Option<FlightAnalysis>,
}

#[derive(Default)]
struct Acc {
    start: f64,
    start_pct: Option<f32>,
    start_mah: Option<f32>,
    max_alt: f32,
    max_dist: f32,
    distance: f32,
    last_pos: Option<(f64, f64)>,
    min_v: Option<f32>,
    last: Option<FlightTelemetry>,
    last_t: f64,
    analysis_seq: u32,
}

/// Flights shorter than this that never left the ground are bench tests, not flights.
const MIN_DURATION_S: f32 = 15.0;
const MIN_ALT_M: f32 = 2.0;
/// GPS jitter on the ground shouldn't add up to distance.
const MIN_STEP_M: f64 = 2.0;

#[derive(Default)]
pub struct Recorder {
    acc: Option<Acc>,
}

impl Recorder {
    pub fn active(&self) -> bool {
        self.acc.is_some()
    }

    /// Feed every new snapshot. Returns a summary when a flight ends.
    pub fn on_telemetry(&mut self, t: &FlightTelemetry, now: f64) -> Option<FlightSummary> {
        if !t.alive {
            return None; // stale: wait (a short link drop shouldn't split a flight)
        }
        match (&mut self.acc, t.armed) {
            (None, true) => {
                self.acc = Some(Acc {
                    start: now,
                    start_pct: t.battery.remaining.map(f32::from),
                    start_mah: t.battery.consumed_mah,
                    analysis_seq: t.analysis_seq,
                    ..Default::default()
                });
                self.update(t, now);
                None
            }
            (Some(_), true) => {
                self.update(t, now);
                None
            }
            (Some(_), false) => self.finish(Some(t), now, false),
            (None, false) => None,
        }
    }

    /// The connection is gone while armed: close the flight with what we have.
    pub fn abort(&mut self, now: f64) -> Option<FlightSummary> {
        let end = self.acc.as_ref().map(|a| a.last_t).unwrap_or(now);
        self.finish(None, end, true)
    }

    fn update(&mut self, t: &FlightTelemetry, now: f64) {
        let Some(a) = self.acc.as_mut() else { return };
        a.max_alt = a.max_alt.max(t.alt_rel);
        if t.lat != 0.0 || t.lon != 0.0 {
            let p = (t.lat, t.lon);
            match a.last_pos {
                Some(q) => {
                    let d = haversine_m(q, p);
                    if d >= MIN_STEP_M {
                        a.distance += d as f32;
                        a.last_pos = Some(p);
                    }
                }
                None => a.last_pos = Some(p),
            }
        }
        if let Some(d) = t.energy.dist_home_m {
            a.max_dist = a.max_dist.max(d);
        }
        if let Some(v) = t.battery.voltage.filter(|v| *v > 1.0) {
            a.min_v = Some(a.min_v.map_or(v, |m| m.min(v)));
        }
        a.last = Some(t.clone());
        a.last_t = now;
    }

    fn finish(&mut self, end: Option<&FlightTelemetry>, now: f64, incomplete: bool) -> Option<FlightSummary> {
        let a = self.acc.take()?;
        let duration = (now - a.start).max(0.0) as f32;
        if duration < MIN_DURATION_S && a.max_alt < MIN_ALT_M {
            return None;
        }
        // Battery at the end comes from the disarm snapshot; health from the last armed one
        // (the monitor resets on the next arm, not on disarm, but be explicit).
        let last = a.last.as_ref();
        let end_pct = end.or(last).and_then(|t| t.battery.remaining).map(f32::from);
        let end_mah = end.or(last).and_then(|t| t.battery.consumed_mah);
        let health = last.map(|t| &t.health);
        Some(FlightSummary {
            start: a.start,
            duration_s: duration,
            max_alt_m: a.max_alt,
            max_dist_m: a.max_dist,
            distance_m: a.distance,
            start_pct: a.start_pct,
            end_pct,
            used_mah: match (a.start_mah, end_mah) {
                (Some(s), Some(e)) if e >= s => Some(e - s),
                _ => None,
            },
            min_voltage: a.min_v,
            burn_pct_min: last.and_then(|t| t.energy.burn_pct_min),
            health_score: health.and_then(|h| h.score),
            health: health
                .map(|h| {
                    h.items
                        .iter()
                        .map(|i| HealthSample {
                            id: i.id.to_string(),
                            state: serde_json::to_value(i.state).ok().and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default(),
                            value: i.value.clone(),
                            metric: i.metric,
                        })
                        .collect()
                })
                .unwrap_or_default(),
            home: last.and_then(|t| t.energy.home),
            incomplete,
            // Only a report produced by *this* disarm (the snapshot also carries older ones).
            analysis: end.filter(|t| t.analysis_seq != a.analysis_seq).and_then(|t| t.analysis.clone()),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(armed: bool, alt: f32, lat: f64, pct: u8, mah: f32) -> FlightTelemetry {
        let mut f = FlightTelemetry { alive: true, armed, alt_rel: alt, lat, lon: 90.0, ..Default::default() };
        f.battery.remaining = Some(pct);
        f.battery.consumed_mah = Some(mah);
        f.battery.voltage = Some(16.0 - alt / 100.0);
        f
    }

    #[test]
    fn records_a_flight() {
        let mut r = Recorder::default();
        assert!(r.on_telemetry(&t(false, 0.0, 23.0, 95, 0.0), 0.0).is_none());
        assert!(r.on_telemetry(&t(true, 0.0, 23.0, 95, 0.0), 10.0).is_none());
        // 100 m north in 10 steps, climbing to 30 m
        for i in 1..=10 {
            r.on_telemetry(&t(true, 3.0 * i as f32, 23.0 + i as f64 * 10.0 / 111_195.0, 90, 100.0 * i as f32), 10.0 + i as f64 * 10.0);
        }
        let s = r.on_telemetry(&t(false, 0.0, 23.0, 60, 1500.0), 200.0).unwrap();
        assert_eq!(s.duration_s, 190.0);
        assert_eq!(s.max_alt_m, 30.0);
        assert!((s.distance_m - 100.0).abs() < 1.0, "{s:?}");
        assert_eq!((s.start_pct, s.end_pct, s.used_mah), (Some(95.0), Some(60.0), Some(1500.0)));
        assert!((s.min_voltage.unwrap() - 15.7).abs() < 1e-4);
        assert!(!s.incomplete && !r.active());
        assert!(s.analysis.is_none());
    }

    #[test]
    fn takes_only_the_fresh_analysis() {
        use crate::core::telemetry::FlightAnalysis;
        let mut r = Recorder::default();
        let mut a = t(true, 10.0, 23.0, 90, 0.0);
        a.analysis = Some(FlightAnalysis { hover_s: 1.0, ..Default::default() }); // previous flight's
        a.analysis_seq = 4;
        r.on_telemetry(&a, 0.0);
        let mut end = t(false, 0.0, 23.0, 70, 500.0);
        end.analysis = Some(FlightAnalysis { hover_s: 99.0, ..Default::default() });
        end.analysis_seq = 5;
        assert_eq!(r.on_telemetry(&end, 60.0).unwrap().analysis.unwrap().hover_s, 99.0);
        // a disarm without a new report (seq unchanged) stores none
        r.on_telemetry(&a, 100.0);
        let mut stale = t(false, 0.0, 23.0, 70, 500.0);
        stale.analysis = a.analysis.clone();
        stale.analysis_seq = 4;
        assert!(r.on_telemetry(&stale, 200.0).unwrap().analysis.is_none());
    }

    #[test]
    fn bench_arm_is_ignored_and_stale_doesnt_split() {
        let mut r = Recorder::default();
        r.on_telemetry(&t(true, 0.0, 23.0, 95, 0.0), 0.0);
        assert!(r.on_telemetry(&t(false, 0.0, 23.0, 95, 0.0), 5.0).is_none());
        r.on_telemetry(&t(true, 10.0, 23.0, 95, 0.0), 10.0);
        let mut stale = t(false, 0.0, 23.0, 95, 0.0);
        stale.alive = false;
        assert!(r.on_telemetry(&stale, 20.0).is_none());
        assert!(r.active());
        let s = r.abort(40.0).unwrap();
        assert!(s.incomplete);
        // ends at the last live sample (t = 10), i.e. right where it started; kept because it flew (10 m)
        assert_eq!((s.duration_s, s.max_alt_m), (0.0, 10.0));
    }
}
