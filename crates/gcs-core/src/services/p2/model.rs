//! JIYI P2 facts: parameter names, value tables and formulas.
//!
//! Everything here was recovered from the vendor tool (`gcs.exe` v1.2.0) by reverse
//! engineering; the P2 firmware is ArduCopter 3.x with a few custom parameters. Kept free of
//! I/O so it can be unit-tested against the numbers found in the binary.
use serde::Serialize;

// ---- parameter names ------------------------------------------------------------------------

/// Custom: airframe family. ArduCopter's `FRAME_CONFIG` value (1 quad, 3 hexa, 4 Y6, 5 octo).
pub const P_SHAPE: &str = "SHAPE";
/// Frame orientation (0 plus, 1 X, 2 V, 10 Y6B).
pub const P_FRAME: &str = "FRAME";
/// Custom: hardware/firmware model. Only a P2 has this parameter.
pub const P_VERSION: &str = "JIYIVERSION";
/// Custom: firmware build number.
pub const P_FWVERSION: &str = "FWVERSION";
pub const P_RC_TYPE: &str = "RC_TYPE";
pub const P_BATT_ENABLE: &str = "FS_BATT_ENABLE";
/// Second (critical) low-voltage level.
pub const P_BATT_VOLTAGE: &str = "FS_BATT_VOLTAGE";
/// First low-voltage level (warning).
pub const P_BATT_WARNING: &str = "FS_BATT_WARNING";
pub const P_BATT_MULT: &str = "BATT_VOLT_MULT";
pub const P_ROLL_D: &str = "RATE_RLL_D";
pub const P_PITCH_D: &str = "RATE_PIT_D";
pub const P_YAW_P: &str = "RATE_YAW_P";
pub const P_FF_ENABLE: &str = "ATC_RATE_FF_ENAB";
pub const P_CH8_OPT: &str = "CH8_OPT";
pub const P_RTL_ALT: &str = "RTL_ALT";

/// Every parameter the P2 setup screens read.
pub const SETUP_PARAMS: [&str; 14] = [
    P_SHAPE, P_FRAME, P_VERSION, P_RC_TYPE, P_BATT_ENABLE, P_BATT_VOLTAGE, P_BATT_WARNING, P_BATT_MULT,
    P_ROLL_D, P_PITCH_D, P_YAW_P, P_FF_ENABLE, P_CH8_OPT, P_RTL_ALT,
];

// ---- model ----------------------------------------------------------------------------------

/// `JIYIVERSION` of the P2 Pro: the vendor tool only enables the 8-motor frames for it.
pub const PRO_VERSION: i32 = 20;

pub fn model_name(version: Option<i32>) -> &'static str {
    match version {
        Some(PRO_VERSION) => "JIYI P2 Pro",
        _ => "JIYI P2",
    }
}

// ---- frames ---------------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct FrameDef {
    pub id: &'static str,
    pub label: &'static str,
    pub motors: u8,
    /// Value of `SHAPE`.
    pub shape: i32,
    /// Value of `FRAME`.
    pub frame: i32,
    /// Only selectable on a P2 Pro.
    pub pro_only: bool,
}

const fn f(id: &'static str, label: &'static str, motors: u8, shape: i32, frame: i32, pro_only: bool) -> FrameDef {
    FrameDef { id, label, motors, shape, frame, pro_only }
}

/// The nine airframes of the vendor tool, with the (SHAPE, FRAME) pair each one writes.
pub const FRAMES: [FrameDef; 9] = [
    f("x4", "Quad X", 4, 1, 1, false),
    f("plus4", "Quad +", 4, 1, 0, false),
    f("x6", "Hexa X", 6, 3, 1, false),
    f("plus6", "Hexa +", 6, 3, 0, false),
    f("y6a", "Y6 A", 6, 4, 0, false),
    f("y6b", "Y6 B", 6, 4, 10, false),
    f("x8", "Octo X", 8, 5, 1, true),
    f("plus8", "Octo +", 8, 5, 0, true),
    f("v8", "Octo V", 8, 5, 2, true),
];

pub fn frame_by_id(id: &str) -> Option<&'static FrameDef> {
    FRAMES.iter().find(|d| d.id == id)
}

pub fn frame_from_params(shape: i32, frame: i32) -> Option<&'static FrameDef> {
    FRAMES.iter().find(|d| d.shape == shape && d.frame == frame)
}

// ---- receiver type --------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, serde::Deserialize)]
pub enum RcType {
    Pwm,
    Ppm,
    Sbus,
}

impl RcType {
    pub fn value(self) -> i32 {
        match self {
            Self::Pwm => 1,
            Self::Ppm => 2,
            Self::Sbus => 3,
        }
    }
    pub fn from_value(v: i32) -> Option<Self> {
        Some(match v {
            1 => Self::Pwm,
            2 => Self::Ppm,
            3 => Self::Sbus,
            _ => return None,
        })
    }
}

// ---- fly feeling ----------------------------------------------------------------------------

/// "Soft" / "Sport" / "by remote". Stored in `ATC_RATE_FF_ENAB` and `CH8_OPT`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, serde::Deserialize)]
pub enum FlyFeeling {
    Soft,
    Sport,
    /// A switch on channel 7 chooses (PPM / S.BUS receivers only).
    ByRemote,
}

/// `CH8_OPT` value that hands the choice to the transmitter.
pub const CH8_OPT_BY_REMOTE: i32 = 25;

impl FlyFeeling {
    /// Parameter writes that select this feeling, in the order the vendor tool sends them.
    pub fn writes(self) -> Vec<(&'static str, i32)> {
        match self {
            Self::Soft => vec![(P_CH8_OPT, 0), (P_FF_ENABLE, 0)],
            Self::Sport => vec![(P_CH8_OPT, 0), (P_FF_ENABLE, 1)],
            Self::ByRemote => vec![(P_CH8_OPT, CH8_OPT_BY_REMOTE)],
        }
    }

    pub fn from_params(ch8_opt: Option<i32>, ff_enable: Option<i32>) -> Option<Self> {
        if ch8_opt == Some(CH8_OPT_BY_REMOTE) {
            return Some(Self::ByRemote);
        }
        match ff_enable? {
            1 => Some(Self::Sport),
            _ => Some(Self::Soft),
        }
    }
}

// ---- stability gain (1..=10) ----------------------------------------------------------------

pub const GAIN_MIN: f32 = 1.0;
pub const GAIN_MAX: f32 = 10.0;
pub const GAIN_DEFAULT: f32 = 5.0;

pub fn clamp_gain(g: f32) -> f32 {
    g.clamp(GAIN_MIN, GAIN_MAX)
}

/// Roll / pitch: one slider writes P, I and D. P = I = 0.15 * sqrt(gain/5), limited to
/// 0.04..=0.19; D = gain * 0.001.
pub fn roll_pitch_gains(gain: f32) -> (f32, f32, f32) {
    let g = clamp_gain(gain);
    let p = ((g / 5.0).sqrt() * 0.15).clamp(0.04, 0.19);
    (p, p, g * 0.005 / 5.0)
}

/// Yaw: `RATE_YAW_P` = gain * 0.06.
pub fn yaw_p(gain: f32) -> f32 {
    clamp_gain(gain) * 0.3 / 5.0
}

/// The slider position the vehicle's current roll/pitch `D` corresponds to.
pub fn gain_from_rate_d(d: f32) -> f32 {
    d * 5.0 / 0.005
}

pub fn gain_from_yaw_p(p: f32) -> f32 {
    p * 5.0 / 0.3
}

// ---- battery --------------------------------------------------------------------------------

/// New `BATT_VOLT_MULT` so the displayed voltage matches a meter. `displayed` is what the
/// vehicle currently reports, `current` the multiplier in effect. Both voltages must be sane
/// (> 1 V): a dead or disconnected pack must not poison the calibration.
pub fn calibrated_volt_mult(measured: f32, displayed: f32, current: f32) -> Option<f32> {
    let ok = |v: f32| v.is_finite() && v.abs() > 1.0;
    (ok(measured) && ok(displayed) && current.is_finite() && current > 0.0).then(|| measured / displayed * current)
}

// ---- return height --------------------------------------------------------------------------

pub fn rtl_alt_to_param(meters: f32) -> f32 {
    meters * 100.0
}

pub fn rtl_alt_from_param(cm: f32) -> f32 {
    cm / 100.0
}

// ---- flight-controller self test ------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum CheckKind {
    Rc,
    Accel,
    Baro,
    Compass,
    Gps,
}

/// Which sensor a pre-arm message from the P2 is about.
pub fn classify_prearm(text: &str) -> Option<CheckKind> {
    let t = text.to_ascii_lowercase();
    let has = |words: &[&str]| words.iter().any(|w| t.contains(w));
    if has(&["rc not calibrated", "thr below fs", "radio"]) {
        Some(CheckKind::Rc)
    } else if has(&["ins not", "accel"]) {
        Some(CheckKind::Accel)
    } else if has(&["baro"]) {
        Some(CheckKind::Baro)
    } else if has(&["compass", "mag field"]) {
        Some(CheckKind::Compass)
    } else if has(&["gps", "3d fix", "no fix", "bad velocity", "hdop"]) {
        Some(CheckKind::Gps)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_table_matches_the_vendor_tool() {
        // (SHAPE, FRAME) pairs found in gcs.exe's frame slots
        let pairs: Vec<(i32, i32)> = FRAMES.iter().map(|d| (d.shape, d.frame)).collect();
        for p in [(1, 0), (3, 0), (5, 0), (5, 1), (1, 1), (3, 1), (5, 2), (4, 0), (4, 10)] {
            assert!(pairs.contains(&p), "{p:?}");
        }
        assert_eq!(pairs.len(), 9);
        // unique, and each reads back as itself
        for d in FRAMES {
            assert_eq!(frame_from_params(d.shape, d.frame), Some(&d));
            assert_eq!(frame_by_id(d.id), Some(&d));
        }
        assert_eq!(frame_from_params(2, 7), None);
        // only the 8-motor frames are Pro-only
        assert!(FRAMES.iter().all(|d| d.pro_only == (d.motors == 8)));
    }

    #[test]
    fn rc_type_values() {
        assert_eq!([RcType::Pwm, RcType::Ppm, RcType::Sbus].map(RcType::value), [1, 2, 3]);
        assert_eq!(RcType::from_value(3), Some(RcType::Sbus));
        assert_eq!(RcType::from_value(0), None);
    }

    #[test]
    fn fly_feeling_round_trips() {
        for ff in [FlyFeeling::Soft, FlyFeeling::Sport, FlyFeeling::ByRemote] {
            let w = ff.writes();
            let get = |n: &str| w.iter().rev().find(|(k, _)| *k == n).map(|(_, v)| *v);
            // after the writes, the other parameter keeps whatever it had (soft)
            let back = FlyFeeling::from_params(get(P_CH8_OPT), get(P_FF_ENABLE).or(Some(0)));
            assert_eq!(back, Some(ff));
        }
        assert_eq!(FlyFeeling::Soft.writes(), vec![(P_CH8_OPT, 0), (P_FF_ENABLE, 0)]);
        assert_eq!(FlyFeeling::from_params(None, None), None);
        // remote selection wins even if the sport flag is left on
        assert_eq!(FlyFeeling::from_params(Some(25), Some(1)), Some(FlyFeeling::ByRemote));
    }

    #[test]
    fn gain_five_is_the_firmware_default() {
        let (p, i, d) = roll_pitch_gains(5.0);
        assert!((p - 0.15).abs() < 1e-6 && (i - 0.15).abs() < 1e-6);
        assert!((d - 0.005).abs() < 1e-7);
        assert!((yaw_p(5.0) - 0.3).abs() < 1e-6);
        assert!((gain_from_rate_d(0.005) - 5.0).abs() < 1e-4);
        assert!((gain_from_yaw_p(0.3) - 5.0).abs() < 1e-4);
    }

    #[test]
    fn gain_is_limited_and_monotonic() {
        let lo = roll_pitch_gains(1.0);
        let hi = roll_pitch_gains(10.0);
        assert!(lo.0 >= 0.04 && hi.0 <= 0.19, "{lo:?} {hi:?}");
        assert!(hi.0 > lo.0 && hi.2 > lo.2);
        // out-of-range input is clamped, not extrapolated
        assert_eq!(roll_pitch_gains(99.0), roll_pitch_gains(10.0));
        assert_eq!(roll_pitch_gains(-3.0), roll_pitch_gains(1.0));
        let mut prev = 0.0;
        for g in 1..=10 {
            let (p, _, _) = roll_pitch_gains(g as f32);
            assert!(p >= prev);
            prev = p;
        }
        // 10 would be 0.212 unclamped, so the cap is what holds it at 0.19
        assert!((roll_pitch_gains(10.0).0 - 0.19).abs() < 1e-6);
    }

    #[test]
    fn battery_calibration() {
        // meter reads 12.0 V, vehicle shows 11.0 V with multiplier 10.1
        let m = calibrated_volt_mult(12.0, 11.0, 10.1).unwrap();
        assert!((m - 11.0).abs() < 0.2, "{m}");
        assert_eq!(calibrated_volt_mult(0.5, 11.0, 10.1), None, "meter reads nothing");
        assert_eq!(calibrated_volt_mult(12.0, 0.0, 10.1), None, "vehicle shows nothing");
        assert_eq!(calibrated_volt_mult(f32::NAN, 11.0, 10.1), None);
        assert_eq!(calibrated_volt_mult(12.0, 11.0, 0.0), None);
    }

    #[test]
    fn return_height_is_metres_in_the_ui_and_centimetres_on_the_vehicle() {
        assert_eq!(rtl_alt_to_param(20.0), 2000.0);
        assert_eq!(rtl_alt_from_param(2000.0), 20.0);
    }

    #[test]
    fn prearm_messages_are_classified() {
        use CheckKind::*;
        for (t, k) in [
            ("PreArm: RC not calibrated", Rc),
            ("PreArm: Thr below FS", Rc),
            ("PreArm: INS not calibrated", Accel),
            ("PreArm: INS not healthy", Accel),
            ("PreArm: Baro not healthy", Baro),
            ("PreArm: Compass not healthy", Compass),
            ("PreArm: Compass offsets too high", Compass),
            ("PreArm: check mag field", Compass),
            ("PreArm: GPS Glitch", Gps),
            ("PreArm: Need 3D Fix", Gps),
            ("PreArm: Bad Velocity", Gps),
            ("PreArm: High GPS HDOP", Gps),
        ] {
            assert_eq!(classify_prearm(t), Some(k), "{t}");
        }
        assert_eq!(classify_prearm("Calibration successful"), None);
    }

    #[test]
    fn setup_param_names_are_valid_mavlink_ids() {
        for n in SETUP_PARAMS {
            assert!(n.len() <= 16 && n.bytes().all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_'), "{n}");
        }
    }

    #[test]
    fn model_names() {
        assert_eq!(model_name(Some(20)), "JIYI P2 Pro");
        assert_eq!(model_name(Some(10)), "JIYI P2");
        assert_eq!(model_name(None), "JIYI P2");
    }
}
