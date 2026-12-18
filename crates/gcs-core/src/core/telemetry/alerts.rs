//! Alert engine: turns telemetry transitions into operator alerts (shown + spoken).
//! Pure state machine (time is passed in) so every rule is unit-tested.
//!
//! Rules
//! * arming / disarming, flight-mode changes (not on first observation)
//! * battery low / critical with 5 % hysteresis (no flapping), each level announced once
//! * GPS lost: fix < 3D for `gps_loss_grace_s` after a 3D fix was seen; GPS restored
//! * failsafe: STATUSTEXT mentioning "failsafe", or system_status → CRITICAL/EMERGENCY
//! * pre-arm failures, telemetry link lost / restored, other ERROR+ STATUSTEXT (shown, not spoken)
//! Repeats of the same alert kind are suppressed for a cooldown.
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize)]
pub enum AlertKind {
    Armed,
    Disarmed,
    Mode,
    LowBattery,
    CriticalBattery,
    GpsLost,
    GpsRestored,
    Failsafe,
    LinkLost,
    LinkRestored,
    PreArm,
    Message,
    Command,
    /// Battery vs. distance home (energy model).
    Energy,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum Severity {
    Info,
    Warning,
    Critical,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Alert {
    pub kind: AlertKind,
    pub severity: Severity,
    /// Shown in the UI.
    pub text: String,
    /// Spoken; empty = silent.
    pub speech: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AlertConfig {
    pub low_battery_pct: u8,
    pub critical_battery_pct: u8,
    pub gps_loss_grace_s: f32,
}

impl Default for AlertConfig {
    fn default() -> Self {
        Self { low_battery_pct: 25, critical_battery_pct: 15, gps_loss_grace_s: 2.0 }
    }
}

const COOLDOWN: Duration = Duration::from_secs(10);
const HYSTERESIS: u8 = 5;

#[derive(Default)]
pub struct AlertEngine {
    pub cfg: AlertConfig,
    armed: Option<bool>,
    mode: Option<String>,
    critical_state: bool,
    batt_level: u8,
    gps_good_seen: bool,
    gps_bad_since: Option<Instant>,
    gps_lost: bool,
    link: Option<bool>,
    last_fired: HashMap<AlertKind, Instant>,
}

/// Mode names → something a voice engine pronounces well.
pub fn speakable_mode(name: &str) -> String {
    let s = match name {
        "RTL" => "Return to launch",
        "Smart_RTL" => "Smart return to launch",
        "Auto RTL" => "Auto return to launch",
        "QRTL" => "Q return to launch",
        "AltHold" => "Altitude hold",
        "PosHold" => "Position hold",
        "FBWA" => "Fly by wire A",
        "FBWB" => "Fly by wire B",
        "Guided_NoGPS" => "Guided, no GPS",
        "Avoid_ADSB" => "Avoid ADSB",
        _ => return name.replace('_', " "),
    };
    s.to_string()
}

impl AlertEngine {
    pub fn new(cfg: AlertConfig) -> Self {
        Self { cfg, ..Default::default() }
    }

    fn fire(&mut self, now: Instant, kind: AlertKind, severity: Severity, text: String, speech: String, cooldown: bool) -> Option<Alert> {
        if cooldown {
            if let Some(t) = self.last_fired.get(&kind) {
                if now.duration_since(*t) < COOLDOWN {
                    return None;
                }
            }
        }
        self.last_fired.insert(kind, now);
        Some(Alert { kind, severity, text, speech })
    }

    pub fn on_heartbeat(&mut self, now: Instant, armed: bool, mode: &str, critical: bool) -> Vec<Alert> {
        let mut out = Vec::new();
        if let Some(prev) = self.armed {
            if prev != armed {
                let (k, t) = if armed { (AlertKind::Armed, "Armed") } else { (AlertKind::Disarmed, "Disarmed") };
                out.extend(self.fire(now, k, Severity::Info, t.into(), t.into(), false));
            }
        }
        self.armed = Some(armed);

        if self.mode.as_deref().is_some_and(|m| m != mode) {
            out.extend(self.fire(now, AlertKind::Mode, Severity::Info, format!("Mode: {mode}"), format!("Mode: {}", speakable_mode(mode)), false));
        }
        self.mode = Some(mode.to_string());

        if critical && !self.critical_state && armed {
            out.extend(self.fire(now, AlertKind::Failsafe, Severity::Critical, "Failsafe triggered".into(), "Failsafe triggered".into(), true));
        }
        self.critical_state = critical;
        out
    }

    pub fn on_battery(&mut self, now: Instant, remaining: Option<u8>) -> Vec<Alert> {
        let Some(pct) = remaining else { return Vec::new() };
        let (low, crit) = (self.cfg.low_battery_pct, self.cfg.critical_battery_pct);
        // A level is entered at its threshold and left only HYSTERESIS above it (voltage sag recovery).
        let level = match self.batt_level {
            _ if pct <= crit => 2,
            2 if pct <= crit + HYSTERESIS => 2,
            _ if pct <= low => 1,
            l if l >= 1 && pct <= low + HYSTERESIS => 1,
            _ => 0,
        };
        let mut out = Vec::new();
        if level > self.batt_level {
            out.extend(if level == 2 {
                self.fire(now, AlertKind::CriticalBattery, Severity::Critical, format!("Critical battery {pct}%"), format!("Critical battery, {pct} percent. Land now."), false)
            } else {
                self.fire(now, AlertKind::LowBattery, Severity::Warning, format!("Low battery {pct}%"), format!("Low battery warning, {pct} percent"), false)
            });
        }
        self.batt_level = level;
        out
    }

    /// `fix`: GPS_FIX_TYPE (3 = 3D).
    pub fn on_gps(&mut self, now: Instant, fix: u8) -> Vec<Alert> {
        let mut out = Vec::new();
        if fix >= 3 {
            self.gps_good_seen = true;
            self.gps_bad_since = None;
            if self.gps_lost {
                self.gps_lost = false;
                out.extend(self.fire(now, AlertKind::GpsRestored, Severity::Info, "GPS restored".into(), "GPS restored".into(), false));
            }
        } else if self.gps_good_seen {
            self.gps_bad_since.get_or_insert(now);
        }
        out.extend(self.tick(now));
        out
    }

    pub fn tick(&mut self, now: Instant) -> Vec<Alert> {
        let grace = Duration::from_secs_f32(self.cfg.gps_loss_grace_s.max(0.0));
        match self.gps_bad_since {
            Some(t) if !self.gps_lost && now.duration_since(t) >= grace => {
                self.gps_lost = true;
                self.fire(now, AlertKind::GpsLost, Severity::Critical, "GPS lost".into(), "GPS lost".into(), false).into_iter().collect()
            }
            _ => Vec::new(),
        }
    }

    pub fn on_link(&mut self, now: Instant, alive: bool) -> Vec<Alert> {
        let prev = self.link.replace(alive);
        match (prev, alive) {
            (Some(true), false) => self.fire(now, AlertKind::LinkLost, Severity::Critical, "Telemetry lost".into(), "Telemetry lost".into(), true).into_iter().collect(),
            (Some(false), true) => {
                // A fresh vehicle state will follow; don't announce stale mode/arm diffs.
                self.armed = None;
                self.mode = None;
                self.fire(now, AlertKind::LinkRestored, Severity::Info, "Telemetry restored".into(), "Telemetry restored".into(), true).into_iter().collect()
            }
            _ => Vec::new(),
        }
    }

    /// `severity`: MAV_SEVERITY (0 = emergency … 7 = debug).
    pub fn on_statustext(&mut self, now: Instant, severity: u8, text: &str) -> Vec<Alert> {
        let lower = text.to_ascii_lowercase();
        if lower.contains("failsafe") && !["clear", "resolved", "off", "disabled"].iter().any(|w| lower.contains(w)) {
            let what = lower.replace("failsafe", "").replace(':', " ").split_whitespace().collect::<Vec<_>>().join(" ");
            let speech = if what.is_empty() { "Failsafe triggered".to_string() } else { format!("Failsafe triggered: {what}") };
            return self.fire(now, AlertKind::Failsafe, Severity::Critical, text.into(), speech, true).into_iter().collect();
        }
        if lower.starts_with("prearm") || lower.starts_with("arm:") || lower.starts_with("preflight fail") {
            // Shown every time, spoken at most once per cooldown.
            let speak = self.last_fired.get(&AlertKind::PreArm).is_none_or(|t| now.duration_since(*t) >= COOLDOWN);
            self.last_fired.insert(AlertKind::PreArm, now);
            let speech = if speak { "Pre-arm check failed".into() } else { String::new() };
            return vec![Alert { kind: AlertKind::PreArm, severity: Severity::Warning, text: text.into(), speech }];
        }
        if severity <= 3 {
            let sev = if severity <= 2 { Severity::Critical } else { Severity::Warning };
            return vec![Alert { kind: AlertKind::Message, severity: sev, text: text.into(), speech: String::new() }];
        }
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kinds(v: &[Alert]) -> Vec<AlertKind> {
        v.iter().map(|a| a.kind).collect()
    }

    #[test]
    fn arm_and_mode_changes_not_on_first_sight() {
        let mut e = AlertEngine::default();
        let t = Instant::now();
        assert!(e.on_heartbeat(t, false, "Stabilize", false).is_empty());
        assert_eq!(kinds(&e.on_heartbeat(t, true, "Stabilize", false)), vec![AlertKind::Armed]);
        let a = e.on_heartbeat(t, true, "RTL", false);
        assert_eq!(a[0].speech, "Mode: Return to launch");
        assert_eq!(kinds(&e.on_heartbeat(t, false, "RTL", false)), vec![AlertKind::Disarmed]);
    }

    #[test]
    fn battery_levels_with_hysteresis() {
        let mut e = AlertEngine::default(); // low 25, critical 15
        let t = Instant::now();
        assert!(e.on_battery(t, Some(60)).is_empty());
        assert_eq!(kinds(&e.on_battery(t, Some(25))), vec![AlertKind::LowBattery]);
        assert!(e.on_battery(t, Some(27)).is_empty(), "within hysteresis: no re-arm");
        assert!(e.on_battery(t, Some(24)).is_empty(), "already announced");
        assert_eq!(kinds(&e.on_battery(t, Some(15))), vec![AlertKind::CriticalBattery]);
        assert!(e.on_battery(t, Some(18)).is_empty(), "sag recovery doesn't re-announce");
        assert!(e.on_battery(t, Some(14)).is_empty());
        assert!(e.on_battery(t, Some(90)).is_empty(), "new battery resets");
        assert_eq!(kinds(&e.on_battery(t, Some(20))), vec![AlertKind::LowBattery]);
    }

    #[test]
    fn gps_loss_needs_grace_and_prior_fix() {
        let mut e = AlertEngine::default();
        let t0 = Instant::now();
        assert!(e.on_gps(t0, 1).is_empty(), "never had a fix: indoors at boot is normal");
        e.on_gps(t0, 3);
        assert!(e.on_gps(t0, 1).is_empty());
        assert!(e.tick(t0 + Duration::from_millis(1500)).is_empty());
        assert_eq!(kinds(&e.tick(t0 + Duration::from_millis(2100))), vec![AlertKind::GpsLost]);
        assert!(e.tick(t0 + Duration::from_secs(5)).is_empty(), "once");
        assert_eq!(kinds(&e.on_gps(t0 + Duration::from_secs(6), 3)), vec![AlertKind::GpsRestored]);
    }

    #[test]
    fn failsafe_text_and_cooldown() {
        let mut e = AlertEngine::default();
        let t = Instant::now();
        let a = e.on_statustext(t, 2, "Radio Failsafe");
        assert_eq!(a[0].kind, AlertKind::Failsafe);
        assert_eq!(a[0].speech, "Failsafe triggered: radio");
        assert!(e.on_statustext(t + Duration::from_secs(1), 2, "Radio Failsafe").is_empty());
        assert!(e.on_statustext(t, 6, "Radio Failsafe Cleared").is_empty());
        // MAV_STATE_CRITICAL while armed, within cooldown → suppressed
        e.on_heartbeat(t, true, "Loiter", false);
        assert!(e.on_heartbeat(t + Duration::from_secs(2), true, "Loiter", true).is_empty());
    }

    #[test]
    fn prearm_spoken_once_per_cooldown() {
        let mut e = AlertEngine::default();
        let t = Instant::now();
        assert_eq!(e.on_statustext(t, 2, "PreArm: Compass not calibrated")[0].speech, "Pre-arm check failed");
        let again = e.on_statustext(t + Duration::from_secs(3), 2, "PreArm: Compass not calibrated");
        assert_eq!(again.len(), 1, "still shown");
        assert!(again[0].speech.is_empty(), "not spoken again");
    }

    #[test]
    fn link_loss_and_restore() {
        let mut e = AlertEngine::default();
        let t = Instant::now();
        assert!(e.on_link(t, true).is_empty());
        assert_eq!(kinds(&e.on_link(t, false)), vec![AlertKind::LinkLost]);
        assert_eq!(kinds(&e.on_link(t + Duration::from_secs(11), true)), vec![AlertKind::LinkRestored]);
    }
}
