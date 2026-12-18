//! Radio (RC) calibration: live RC_CHANNELS + min/max/trim recorder.
//!
//! Wizard: Idle → Recording (move every stick/switch to both extremes) → Centering (sticks
//! centered, throttle low) → Done (review) → save as RCn_MIN / RCn_MAX / RCn_TRIM.
//! Both ArduPilot and PX4 use those parameter names.
use crate::core::mavlink::Autopilot;
use serde::{Deserialize, Serialize};

pub const MAX_CHANNELS: usize = 16;
/// A channel must travel at least this far (µs) during recording to be saved.
pub const MIN_TRAVEL: u16 = 300;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub struct RcRange {
    pub min: u16,
    pub max: u16,
    pub trim: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RcCalStep {
    #[default]
    Idle,
    Recording,
    Centering,
    Done,
}

/// Which channel carries each primary axis (1-based). From RCMAP_* (AP) / RC_MAP_* (PX4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct RcMap {
    pub roll: u8,
    pub pitch: u8,
    pub throttle: u8,
    pub yaw: u8,
}

impl Default for RcMap {
    fn default() -> Self {
        Self { roll: 1, pitch: 2, throttle: 3, yaw: 4 }
    }
}

impl RcMap {
    pub fn from_params(ap: Autopilot, get: &dyn Fn(&str) -> Option<f64>) -> Self {
        let names = match ap {
            Autopilot::Px4 => ["RC_MAP_ROLL", "RC_MAP_PITCH", "RC_MAP_THROTTLE", "RC_MAP_YAW"],
            _ => ["RCMAP_ROLL", "RCMAP_PITCH", "RCMAP_THROTTLE", "RCMAP_YAW"],
        };
        let d = Self::default();
        let ch = |n: &str, dflt: u8| get(n).map(|v| v as u8).filter(|c| (1..=MAX_CHANNELS as u8).contains(c)).unwrap_or(dflt);
        Self { roll: ch(names[0], d.roll), pitch: ch(names[1], d.pitch), throttle: ch(names[2], d.throttle), yaw: ch(names[3], d.yaw) }
    }

    fn primaries(&self) -> [(u8, &'static str); 4] {
        [(self.roll, "Roll"), (self.pitch, "Pitch"), (self.throttle, "Throttle"), (self.yaw, "Yaw")]
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct RcState {
    /// Current PWM per channel (index 0 = channel 1); 0 = not present.
    pub channels: Vec<u16>,
    pub count: u8,
    /// 0..254, 255 = unknown.
    pub rssi: u8,
    /// RC_CHANNELS received within the last second.
    pub receiving: bool,
    pub step: RcCalStep,
    pub ranges: Vec<RcRange>,
}

impl RcState {
    pub fn on_channels(&mut self, raw: &[u16], count: u8, rssi: u8) {
        self.count = count.min(MAX_CHANNELS as u8);
        self.rssi = rssi;
        self.receiving = true;
        self.channels = raw
            .iter()
            .take(MAX_CHANNELS)
            .enumerate()
            .map(|(i, &v)| if i < self.count as usize && v != u16::MAX { v } else { 0 })
            .collect();
        if self.step == RcCalStep::Recording {
            for (r, &v) in self.ranges.iter_mut().zip(&self.channels) {
                if v == 0 {
                    continue;
                }
                if r.min == 0 || v < r.min {
                    r.min = v;
                }
                if v > r.max {
                    r.max = v;
                }
            }
        }
    }

    pub fn start(&mut self) {
        self.step = RcCalStep::Recording;
        self.ranges = self.channels.iter().map(|&v| RcRange { min: v, max: v, trim: v }).collect();
        self.ranges.resize(MAX_CHANNELS, RcRange::default());
    }

    pub fn next(&mut self) {
        if self.step == RcCalStep::Recording {
            self.step = RcCalStep::Centering;
        }
    }

    /// Sticks centered, throttle low: capture trims. Throttle trim = its minimum.
    pub fn finish(&mut self, map: RcMap) {
        if self.step != RcCalStep::Centering {
            return;
        }
        for (i, r) in self.ranges.iter_mut().enumerate() {
            let cur = self.channels.get(i).copied().unwrap_or(0);
            r.trim = if i + 1 == map.throttle as usize { r.min } else { cur.clamp(r.min, r.max.max(r.min)) };
        }
        self.step = RcCalStep::Done;
    }

    pub fn cancel(&mut self) {
        self.step = RcCalStep::Idle;
        self.ranges.clear();
    }

    /// Parameter writes for every channel that moved enough. Errors if a primary axis didn't move
    /// or values are implausible — never save a half-done calibration.
    pub fn param_writes(&self, map: RcMap) -> Result<Vec<(String, u16)>, String> {
        if self.step != RcCalStep::Done {
            return Err("finish the RC calibration first".into());
        }
        let moved = |ch: u8| self.ranges.get(ch as usize - 1).is_some_and(|r| r.max.saturating_sub(r.min) >= MIN_TRAVEL);
        let missing: Vec<&str> = map.primaries().iter().filter(|(ch, _)| !moved(*ch)).map(|(_, n)| *n).collect();
        if !missing.is_empty() {
            return Err(format!("{} not moved through full range — repeat the calibration", missing.join(", ")));
        }
        let mut out = Vec::new();
        for (i, r) in self.ranges.iter().enumerate() {
            let ch = i as u8 + 1;
            if !moved(ch) {
                continue;
            }
            if r.min < 800 || r.max > 2200 {
                return Err(format!("channel {ch} range {}..{} is implausible", r.min, r.max));
            }
            out.push((format!("RC{ch}_MIN"), r.min));
            out.push((format!("RC{ch}_MAX"), r.max));
            out.push((format!("RC{ch}_TRIM"), r.trim));
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(s: &mut RcState, v: [u16; 5]) {
        let mut raw = [u16::MAX; 18];
        raw[..5].copy_from_slice(&v);
        s.on_channels(&raw, 5, 255);
    }

    #[test]
    fn full_wizard() {
        let mut s = RcState::default();
        feed(&mut s, [1500, 1500, 1000, 1500, 1000]);
        s.start();
        feed(&mut s, [1000, 2000, 1000, 1010, 1000]);
        feed(&mut s, [2000, 1000, 2000, 1990, 2000]);
        s.next();
        feed(&mut s, [1502, 1498, 1005, 1501, 1500]);
        let map = RcMap::default();
        s.finish(map);
        assert_eq!(s.ranges[0], RcRange { min: 1000, max: 2000, trim: 1502 });
        assert_eq!(s.ranges[2].trim, 1000, "throttle trim = min");
        let w = s.param_writes(map).unwrap();
        assert_eq!(w.len(), 15); // 5 moved channels × 3
        assert!(w.contains(&("RC5_MAX".to_string(), 2000)));
    }

    #[test]
    fn rejects_unmoved_primary() {
        let mut s = RcState::default();
        feed(&mut s, [1500, 1500, 1000, 1500, 1000]);
        s.start();
        feed(&mut s, [1000, 2000, 2000, 1500, 1000]); // yaw never moved
        s.next();
        s.finish(RcMap::default());
        assert!(s.param_writes(RcMap::default()).unwrap_err().contains("Yaw"));
    }

    #[test]
    fn map_from_params() {
        let m = RcMap::from_params(Autopilot::ArduPilot, &|n| (n == "RCMAP_THROTTLE").then_some(1.0));
        assert_eq!((m.throttle, m.roll), (1, 1));
    }
}
