//! P2 setup screens on top of the generic parameter client: what the settings are now, and the
//! parameter writes each screen performs. No blocking: reads and writes go through the
//! parameter service (retries, acknowledgements, store updates) and the screens poll
//! [`settings`] for the result.
use super::model::*;
use crate::services::param::{ParamClient, ParamStore, ParamValue};
use serde::Serialize;

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct P2Settings {
    /// `JIYIVERSION` exists: this really is a P2.
    pub detected: bool,
    pub version: Option<i32>,
    pub model: String,
    /// `FrameDef::id` of the current airframe, if it is one the P2 offers.
    pub frame: Option<String>,
    pub rc_type: Option<RcType>,
    /// true = land automatically at the critical level, false = only alarm.
    pub battery_landing: Option<bool>,
    pub battery_first_alarm: Option<f32>,
    pub battery_alarm: Option<f32>,
    pub battery_mult: Option<f32>,
    /// Stability sliders, 1..=10.
    pub gain_roll: Option<f32>,
    pub gain_pitch: Option<f32>,
    pub gain_yaw: Option<f32>,
    pub fly_feeling: Option<FlyFeeling>,
    pub return_height_m: Option<f32>,
}

/// Firmware text for the garage: the P2 does not answer `AUTOPILOT_VERSION`, so its identity is
/// read from its own parameters ("JIYI P2 · hw 10 · fw 1"). None until `JIYIVERSION` is known.
pub fn firmware_label(store: &ParamStore) -> Option<String> {
    let version = int(store, P_VERSION)?;
    let mut s = format!("{} · hw {version}", model_name(Some(version)));
    if let Some(fw) = int(store, P_FWVERSION) {
        s.push_str(&format!(" · fw {fw}"));
    }
    Some(s)
}

fn int(s: &ParamStore, name: &str) -> Option<i32> {
    s.value_f64(name).map(|v| v.round() as i32)
}
fn flt(s: &ParamStore, name: &str) -> Option<f32> {
    s.value_f64(name).map(|v| v as f32)
}

/// Current settings, from the values the parameter store holds.
pub fn settings(store: &ParamStore) -> P2Settings {
    let version = int(store, P_VERSION);
    let frame = match (int(store, P_SHAPE), int(store, P_FRAME)) {
        (Some(s), Some(f)) => frame_from_params(s, f).map(|d| d.id.to_string()),
        _ => None,
    };
    P2Settings {
        detected: version.is_some(),
        version,
        model: model_name(version).to_string(),
        frame,
        rc_type: int(store, P_RC_TYPE).and_then(RcType::from_value),
        battery_landing: int(store, P_BATT_ENABLE).map(|v| v != 0),
        battery_first_alarm: flt(store, P_BATT_WARNING),
        battery_alarm: flt(store, P_BATT_VOLTAGE),
        battery_mult: flt(store, P_BATT_MULT),
        gain_roll: flt(store, P_ROLL_D).map(gain_from_rate_d),
        gain_pitch: flt(store, P_PITCH_D).map(gain_from_rate_d),
        gain_yaw: flt(store, P_YAW_P).map(gain_from_yaw_p),
        fly_feeling: FlyFeeling::from_params(int(store, P_CH8_OPT), int(store, P_FF_ENABLE)),
        return_height_m: flt(store, P_RTL_ALT).map(rtl_alt_from_param),
    }
}

/// Asks the vehicle for every setup parameter (the answers land in the store).
pub fn refresh(client: &dyn ParamClient) {
    for n in SETUP_PARAMS {
        let _ = client.read(n);
    }
}

/// One write, typed to match what the vehicle reports for that parameter. A parameter the
/// vehicle has not been heard to own is refused: guessing its type could corrupt it.
fn put(client: &dyn ParamClient, name: &str, v: f64) -> Result<(), String> {
    let t = client.store().get(name).map(|p| p.ptype).ok_or_else(|| format!("{name} has not been read from the vehicle yet"))?;
    let value = ParamValue::from_f64(v, t).map_err(|e| format!("{name}: {e}"))?;
    client.write(name, value).map_err(|e| format!("{name}: {e}"))
}

fn require_finite(what: &str, v: f32) -> Result<f32, String> {
    v.is_finite().then_some(v).ok_or_else(|| format!("{what} is not a number"))
}

pub fn write_frame(client: &dyn ParamClient, id: &str) -> Result<(), String> {
    let def = frame_by_id(id).ok_or_else(|| format!("unknown frame '{id}'"))?;
    let version = int(&client.store(), P_VERSION);
    if def.pro_only && version != Some(PRO_VERSION) {
        return Err(format!("{} needs a P2 Pro", def.label));
    }
    put(client, P_SHAPE, def.shape as f64)?;
    put(client, P_FRAME, def.frame as f64)
}

pub fn write_rc_type(client: &dyn ParamClient, t: RcType) -> Result<(), String> {
    put(client, P_RC_TYPE, t.value() as f64)
}

/// `first` and `critical` are volts; the first alarm must be above the critical one.
pub fn write_battery(client: &dyn ParamClient, landing: bool, first: f32, critical: f32) -> Result<(), String> {
    let (first, critical) = (require_finite("first alarm", first)?, require_finite("alarm voltage", critical)?);
    if !(0.0..=60.0).contains(&critical) || !(0.0..=60.0).contains(&first) {
        return Err("alarm voltages must be between 0 and 60 V".into());
    }
    if first < critical {
        return Err("the first alarm must be at or above the alarm voltage".into());
    }
    put(client, P_BATT_VOLTAGE, critical as f64)?;
    put(client, P_BATT_WARNING, first as f64)?;
    put(client, P_BATT_ENABLE, landing as i32 as f64)
}

/// Makes the vehicle's displayed voltage match a meter. Returns the new multiplier.
pub fn calibrate_battery(client: &dyn ParamClient, measured: f32, displayed: f32) -> Result<f32, String> {
    let current = flt(&client.store(), P_BATT_MULT).ok_or("the voltage multiplier has not been read yet")?;
    let new = calibrated_volt_mult(measured, displayed, current).ok_or("both the measured and the displayed voltage must be above 1 V")?;
    put(client, P_BATT_MULT, new as f64)?;
    Ok(new)
}

pub fn write_gains(client: &dyn ParamClient, roll: f32, pitch: f32, yaw: f32) -> Result<(), String> {
    for (what, g) in [("roll", roll), ("pitch", pitch), ("yaw", yaw)] {
        require_finite(what, g)?;
    }
    let (rp, ri, rd) = roll_pitch_gains(roll);
    let (pp, pi, pd) = roll_pitch_gains(pitch);
    for (n, v) in [
        ("RATE_RLL_P", rp), ("RATE_RLL_I", ri), (P_ROLL_D, rd),
        ("RATE_PIT_P", pp), ("RATE_PIT_I", pi), (P_PITCH_D, pd),
        (P_YAW_P, yaw_p(yaw)),
    ] {
        put(client, n, v as f64)?;
    }
    Ok(())
}

/// Gain parameters beyond the three `settings()` reads (roll/pitch P and I are written too).
pub const GAIN_WRITE_PARAMS: [&str; 7] = ["RATE_RLL_P", "RATE_RLL_I", P_ROLL_D, "RATE_PIT_P", "RATE_PIT_I", P_PITCH_D, P_YAW_P];

pub fn write_fly_feeling(client: &dyn ParamClient, f: FlyFeeling) -> Result<(), String> {
    for (n, v) in f.writes() {
        put(client, n, v as f64)?;
    }
    Ok(())
}

pub fn write_return_height(client: &dyn ParamClient, meters: f32) -> Result<(), String> {
    let m = require_finite("return height", meters)?;
    if !(2.0..=300.0).contains(&m) {
        return Err("return height must be between 2 and 300 m".into());
    }
    put(client, P_RTL_ALT, rtl_alt_to_param(m) as f64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::mavlink::Autopilot;
    use crate::services::param::{ParamError, ParamEvent, ParamMetaDb, ParamType};
    use std::sync::{Arc, Mutex, MutexGuard};

    /// Records writes; reads are ignored (values are put straight into the store).
    struct Fake {
        store: Mutex<ParamStore>,
        writes: Mutex<Vec<(String, ParamValue)>>,
    }

    impl Fake {
        fn new(params: &[(&str, f64, ParamType)]) -> Self {
            let mut s = ParamStore::new(Autopilot::ArduPilot);
            for (n, v, t) in params {
                s.upsert(n.to_string(), ParamValue::from_f64(*v, *t).unwrap(), *t, None);
            }
            Self { store: Mutex::new(s), writes: Mutex::new(Vec::new()) }
        }
        fn p2(version: i32) -> Self {
            use ParamType::*;
            Self::new(&[
                (P_VERSION, version as f64, I32), (P_SHAPE, 1.0, I32), (P_FRAME, 1.0, I32), (P_RC_TYPE, 2.0, I32),
                (P_BATT_ENABLE, 1.0, I8), (P_BATT_VOLTAGE, 10.5, F32), (P_BATT_WARNING, 11.1, F32), (P_BATT_MULT, 10.1, F32),
                (P_ROLL_D, 0.005, F32), (P_PITCH_D, 0.005, F32), (P_YAW_P, 0.3, F32),
                ("RATE_RLL_P", 0.15, F32), ("RATE_RLL_I", 0.15, F32), ("RATE_PIT_P", 0.15, F32), ("RATE_PIT_I", 0.15, F32),
                (P_FF_ENABLE, 0.0, I8), (P_CH8_OPT, 0.0, I8), (P_RTL_ALT, 2000.0, F32),
            ])
        }
        fn written(&self) -> Vec<(String, f64)> {
            self.writes.lock().unwrap().iter().map(|(n, v)| (n.clone(), v.as_f64())).collect()
        }
    }

    impl ParamClient for Fake {
        fn request_all(&self) {}
        fn read(&self, _: &str) -> Result<(), ParamError> {
            Ok(())
        }
        fn write(&self, n: &str, v: ParamValue) -> Result<(), ParamError> {
            self.writes.lock().unwrap().push((n.to_string(), v));
            Ok(())
        }
        fn commit(&self) {}
        fn store(&self) -> MutexGuard<'_, ParamStore> {
            self.store.lock().unwrap()
        }
        fn set_meta(&self, _: Arc<ParamMetaDb>) {}
        fn try_event(&self) -> Option<ParamEvent> {
            None
        }
    }

    #[test]
    fn firmware_label_names_the_model_and_build() {
        assert_eq!(firmware_label(&Fake::p2(10).store()).as_deref(), Some("JIYI P2 · hw 10"));
        assert_eq!(firmware_label(&Fake::p2(20).store()).as_deref(), Some("JIYI P2 Pro · hw 20"));
        let with_fw = Fake::new(&[(P_VERSION, 10.0, ParamType::I32), (P_FWVERSION, 1.0, ParamType::I32)]);
        assert_eq!(firmware_label(&with_fw.store()).as_deref(), Some("JIYI P2 · hw 10 · fw 1"));
        assert_eq!(firmware_label(&Fake::new(&[]).store()), None);
    }

    #[test]
    fn settings_reflect_the_store() {
        let c = Fake::p2(20);
        let s = settings(&c.store());
        assert!(s.detected);
        assert_eq!(s.model, "JIYI P2 Pro");
        assert_eq!(s.frame.as_deref(), Some("x4"));
        assert_eq!(s.rc_type, Some(RcType::Ppm));
        assert_eq!(s.battery_landing, Some(true));
        assert_eq!(s.battery_alarm, Some(10.5));
        assert!((s.gain_roll.unwrap() - 5.0).abs() < 1e-3);
        assert!((s.gain_yaw.unwrap() - 5.0).abs() < 1e-3);
        assert_eq!(s.fly_feeling, Some(FlyFeeling::Soft));
        assert_eq!(s.return_height_m, Some(20.0));
    }

    #[test]
    fn a_normal_ardupilot_is_not_detected_as_p2() {
        // an ordinary copter: has RTL_ALT, FRAME, gains... but no JIYIVERSION
        use ParamType::*;
        let c = Fake::new(&[("FRAME_CLASS", 1.0, I8), (P_RTL_ALT, 1500.0, F32), (P_RC_TYPE, 1.0, I8), ("RATE_RLL_P", 0.1, F32)]);
        let s = settings(&c.store());
        assert!(!s.detected, "only JIYIVERSION proves a P2");
        assert_eq!(s.version, None);
        assert_eq!(s.frame, None);
    }

    #[test]
    fn empty_store_gives_empty_settings() {
        let c = Fake::new(&[]);
        let s = settings(&c.store());
        assert_eq!(s, P2Settings { model: "JIYI P2".into(), ..Default::default() });
    }

    #[test]
    fn frame_write_sends_shape_then_frame() {
        let c = Fake::p2(10);
        write_frame(&c, "y6b").unwrap();
        assert_eq!(c.written(), vec![(P_SHAPE.to_string(), 4.0), (P_FRAME.to_string(), 10.0)]);
    }

    #[test]
    fn octo_frames_are_refused_without_a_pro_and_nothing_is_written() {
        let c = Fake::p2(10);
        let e = write_frame(&c, "x8").unwrap_err();
        assert!(e.contains("P2 Pro"), "{e}");
        assert!(c.written().is_empty());
        let pro = Fake::p2(20);
        write_frame(&pro, "v8").unwrap();
        assert_eq!(pro.written(), vec![(P_SHAPE.to_string(), 5.0), (P_FRAME.to_string(), 2.0)]);
        assert!(write_frame(&pro, "nope").is_err());
    }

    #[test]
    fn writes_need_the_parameter_to_have_been_read() {
        let c = Fake::new(&[]);
        let e = write_rc_type(&c, RcType::Sbus).unwrap_err();
        assert!(e.contains("not been read"), "{e}");
        assert!(c.written().is_empty());
    }

    #[test]
    fn gains_write_all_seven_parameters() {
        let c = Fake::p2(10);
        write_gains(&c, 5.0, 7.0, 3.0).unwrap();
        let w = c.written();
        let names: Vec<&str> = w.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, GAIN_WRITE_PARAMS);
        let get = |n: &str| w.iter().find(|(k, _)| k == n).unwrap().1;
        assert!((get("RATE_RLL_P") - 0.15).abs() < 1e-6);
        assert!((get("RATE_PIT_D") - 0.007).abs() < 1e-6);
        assert!((get(P_YAW_P) - 0.18).abs() < 1e-6);
        assert!(write_gains(&c, f32::NAN, 5.0, 5.0).is_err());
    }

    #[test]
    fn battery_rules() {
        let c = Fake::p2(10);
        assert!(write_battery(&c, true, 10.0, 11.0).is_err(), "first alarm below critical");
        assert!(write_battery(&c, true, 99.0, 11.0).is_err());
        assert!(c.written().is_empty());
        write_battery(&c, false, 11.1, 10.5).unwrap();
        assert_eq!(c.written(), vec![(P_BATT_VOLTAGE.into(), 10.5f32 as f64), (P_BATT_WARNING.into(), 11.1f32 as f64), (P_BATT_ENABLE.into(), 0.0)]);
    }

    #[test]
    fn battery_calibration_writes_the_new_multiplier() {
        let c = Fake::p2(10);
        let m = calibrate_battery(&c, 12.0, 11.0).unwrap();
        assert!((m - 12.0 / 11.0 * 10.1).abs() < 1e-3);
        assert_eq!(c.written().len(), 1);
        assert!(calibrate_battery(&c, 0.2, 11.0).is_err());
        assert_eq!(c.written().len(), 1, "a bad reading writes nothing");
    }

    #[test]
    fn fly_feeling_and_height() {
        let c = Fake::p2(10);
        write_fly_feeling(&c, FlyFeeling::Sport).unwrap();
        write_return_height(&c, 35.0).unwrap();
        assert_eq!(c.written(), vec![(P_CH8_OPT.into(), 0.0), (P_FF_ENABLE.into(), 1.0), (P_RTL_ALT.into(), 3500.0)]);
        assert!(write_return_height(&c, 0.5).is_err());
        assert!(write_return_height(&c, 5000.0).is_err());
    }
}
