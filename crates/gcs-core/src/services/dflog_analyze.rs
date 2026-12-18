//! "Auto Analysis" for DataFlash logs: the checks ArduPilot's LogAnalyzer (the tool Mission
//! Planner shells out to) runs, rebuilt on [`DfLog`]. Thresholds follow that tool where it has
//! one (vibration 30 / 60 m/s/s, Vcc 4.5-5.5 V) and are marked `heuristic` otherwise.
use super::dflog::{err_subsys, DfLog};
use serde::Serialize;

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Status {
    Good,
    Warn,
    Fail,
    Info,
    /// The log has no data for this check (message type not logged).
    Na,
}

#[derive(Debug, Clone, Serialize)]
pub struct Check {
    pub name: String,
    pub status: Status,
    pub detail: String,
    pub heuristic: bool,
}

fn chk(name: &str, status: Status, detail: impl Into<String>) -> Check {
    Check { name: name.into(), status, detail: detail.into(), heuristic: false }
}
fn heur(mut c: Check) -> Check {
    c.heuristic = true;
    c
}
fn na(name: &str, why: &str) -> Check {
    chk(name, Status::Na, why)
}

/// Time spans (seconds) during which the vehicle was armed, from the Armed/Disarmed events;
/// the whole log when it never armed (bench log) so the checks still have data.
fn armed_spans(log: &DfLog) -> Vec<(f64, f64)> {
    let mut spans = Vec::new();
    let mut start: Option<f64> = None;
    for r in log.iter("EV") {
        let (Some(id), Some(t)) = (r.named("Id"), r.num(0)) else { continue };
        let t = t * 1e-6;
        match id as u8 {
            10 | 15 => start = start.or(Some(t)),
            11 => {
                if let Some(s) = start.take() {
                    spans.push((s, t));
                }
            }
            _ => {}
        }
    }
    if let Some(s) = start {
        spans.push((s, f64::INFINITY));
    }
    if spans.is_empty() {
        spans.push((f64::NEG_INFINITY, f64::INFINITY));
    }
    spans
}

fn within(spans: &[(f64, f64)], t: f64) -> bool {
    spans.iter().any(|&(a, b)| t >= a && t <= b)
}

fn percentile(v: &mut [f64], p: f64) -> f64 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    v[((v.len() - 1) as f64 * p).round() as usize]
}

pub fn analyze(log: &DfLog) -> Vec<Check> {
    let spans = armed_spans(log);
    let flown: f64 = spans.iter().map(|&(a, b)| if a.is_finite() && b.is_finite() { b - a } else { 0.0 }).sum();
    let mut out = Vec::new();

    // ---- file health
    out.push(if log.skipped_bytes == 0 {
        chk("Log file", Status::Good, format!("{} messages, no damaged data", log.overview().messages))
    } else {
        chk("Log file", Status::Warn, format!("{} bytes were damaged or cut off and skipped; the rest is fine", log.skipped_bytes))
    });
    if flown > 0.0 {
        out.push(chk("Armed time", Status::Info, format!("{:.0} s armed", flown)));
    }

    // ---- vibration (LogAnalyzer: warn 30, fail 60 m/s/s)
    let mut vmax = None::<f64>;
    for f in ["VibeX", "VibeY", "VibeZ"] {
        for (_, v) in log.raw_series("VIBE", f, None).into_iter().filter(|(t, _)| within(&spans, *t)) {
            vmax = Some(vmax.map_or(v, |m| m.max(v)));
        }
    }
    out.push(match vmax {
        None => na("Vibration", "no VIBE messages logged"),
        Some(m) if m >= 60.0 => chk("Vibration", Status::Fail, format!("peak {m:.0} m/s/s (over 60): the flight controller cannot hold position reliably; balance props, soften the mounting")),
        Some(m) if m >= 30.0 => chk("Vibration", Status::Warn, format!("peak {m:.0} m/s/s (30-60 is marginal)")),
        Some(m) => chk("Vibration", Status::Good, format!("peak {m:.1} m/s/s")),
    });

    // ---- accelerometer clipping: Clip is a running counter, so the last value is the total
    let mut clips = 0.0f64;
    let mut have_clip = false;
    for f in ["Clip", "Clip0", "Clip1", "Clip2"] {
        let s = log.raw_series("VIBE", f, None);
        if let Some(&(_, v)) = s.last() {
            have_clip = true;
            clips = clips.max(v);
        }
    }
    out.push(if !have_clip {
        na("Accelerometer clipping", "no Clip counters logged")
    } else if clips == 0.0 {
        chk("Accelerometer clipping", Status::Good, "none")
    } else {
        chk("Accelerometer clipping", Status::Warn, format!("{clips:.0} clipped samples: the accelerometer saturated (hard vibration or a hard landing)"))
    });

    // ---- GPS: only judge after the first 3D fix, a cold start is normal
    out.push(gps_check(log, &spans));

    // ---- compass: field strength should stay steady (heuristic)
    out.push(compass_check(log, &spans));

    // ---- power board voltage (LogAnalyzer: 4.5-5.5 V)
    let vcc: Vec<f64> = log.raw_series("POWR", "Vcc", None).into_iter().map(|p| p.1).filter(|v| *v > 0.5).collect();
    out.push(if vcc.is_empty() {
        na("Board voltage", "no POWR messages logged")
    } else {
        let (lo, hi) = vcc.iter().fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)));
        if lo < 4.5 || hi > 5.5 {
            chk("Board voltage", Status::Fail, format!("5 V rail went {lo:.2}-{hi:.2} V (allowed 4.5-5.5): brownout risk, check the power module and wiring"))
        } else if hi - lo > 0.3 {
            chk("Board voltage", Status::Warn, format!("5 V rail varied {lo:.2}-{hi:.2} V"))
        } else {
            chk("Board voltage", Status::Good, format!("{lo:.2}-{hi:.2} V"))
        }
    });

    // ---- battery
    out.push(battery_check(log, &spans));

    // ---- attitude tracking: the vehicle should follow what the controller asked for (heuristic)
    out.push(heur(attitude_check(log, &spans)));

    // ---- errors and failsafes the autopilot logged
    out.push(error_check(log));

    // ---- EKF health
    out.push(ekf_check(log, &spans));
    out
}

fn gps_check(log: &DfLog, spans: &[(f64, f64)]) -> Check {
    let Some(t) = log.type_by_name("GPS") else { return na("GPS", "no GPS messages logged") };
    let inst = t.instance_field();
    let (st, ns, hd) = (t.field_index("Status"), t.field_index("NSats"), t.field_index("HDop"));
    let (mut sats, mut hdop, mut lost, mut fix_seen, mut n) = (Vec::new(), Vec::new(), 0usize, false, 0usize);
    for r in log.iter("GPS") {
        if inst.and_then(|i| r.num(i)).is_some_and(|i| i != 0.0) {
            continue;
        }
        let tm = r.num(0).unwrap_or(0.0) * 1e-6;
        let status = st.and_then(|i| r.num(i)).unwrap_or(3.0);
        if status >= 3.0 {
            fix_seen = true;
        }
        if !fix_seen || !within(spans, tm) {
            continue;
        }
        n += 1;
        if status < 3.0 {
            lost += 1;
        }
        if let Some(v) = ns.and_then(|i| r.num(i)) {
            sats.push(v);
        }
        if let Some(v) = hd.and_then(|i| r.num(i)) {
            hdop.push(v);
        }
    }
    if !fix_seen {
        return chk("GPS", Status::Warn, "the GPS never got a 3D fix");
    }
    if n == 0 {
        return na("GPS", "no GPS data while armed");
    }
    let min_sats = sats.iter().cloned().fold(f64::MAX, f64::min);
    let max_hdop = hdop.iter().cloned().fold(0.0, f64::max);
    let detail = format!("{} sats at worst, HDOP up to {:.1}, {lost} samples without 3D fix", if sats.is_empty() { 0.0 } else { min_sats }, max_hdop);
    if (!sats.is_empty() && min_sats < 6.0) || max_hdop > 3.0 || lost * 20 > n {
        chk("GPS", Status::Fail, detail)
    } else if (!sats.is_empty() && min_sats < 8.0) || max_hdop > 2.0 || lost > 0 {
        chk("GPS", Status::Warn, detail)
    } else {
        chk("GPS", Status::Good, detail)
    }
}

fn compass_check(log: &DfLog, spans: &[(f64, f64)]) -> Check {
    let insts = log.instances("MAG");
    if insts.is_empty() && log.count("MAG") == 0 {
        return na("Compass", "no MAG messages logged");
    }
    let mut worst: Option<(u8, f64)> = None;
    for inst in if insts.is_empty() { vec![0] } else { insts } {
        let (x, y, z) = (log.raw_series("MAG", "MagX", Some(inst)), log.raw_series("MAG", "MagY", Some(inst)), log.raw_series("MAG", "MagZ", Some(inst)));
        let mut mags: Vec<f64> = x
            .iter()
            .zip(&y)
            .zip(&z)
            .filter(|((a, _), _)| within(spans, a.0))
            .map(|(((_, a), (_, b)), (_, c))| (a * a + b * b + c * c).sqrt())
            .filter(|m| *m > 0.0)
            .collect();
        if mags.len() < 10 {
            continue;
        }
        let med = percentile(&mut mags.clone(), 0.5);
        let spread = (percentile(&mut mags, 0.95) - percentile(&mut mags.clone(), 0.05)) / med;
        if worst.is_none_or(|w| spread > w.1) {
            worst = Some((inst, spread));
        }
    }
    match worst {
        None => na("Compass", "too little compass data while armed"),
        Some((i, s)) if s > 0.6 => heur(chk("Compass", Status::Fail, format!("field strength of compass {i} varied {:.0}% in flight: interference (motors, power wires) or a bad calibration", s * 100.0))),
        Some((i, s)) if s > 0.35 => heur(chk("Compass", Status::Warn, format!("field strength of compass {i} varied {:.0}% in flight", s * 100.0))),
        Some((_, s)) => heur(chk("Compass", Status::Good, format!("field strength steady (varied {:.0}%)", s * 100.0))),
    }
}

fn battery_check(log: &DfLog, spans: &[(f64, f64)]) -> Check {
    let volt: Vec<(f64, f64)> = log.raw_series("BAT", "Volt", Some(0)).into_iter().filter(|(t, v)| within(spans, *t) && *v > 0.5).collect();
    if volt.is_empty() {
        return na("Battery", "no BAT messages logged");
    }
    let (lo, hi) = volt.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p.1), h.max(p.1)));
    let amps = log.raw_series("BAT", "Curr", Some(0)).into_iter().map(|p| p.1).fold(0.0, f64::max);
    let used = log.raw_series("BAT", "CurrTot", Some(0)).last().map(|p| p.1).unwrap_or(0.0);
    chk("Battery", Status::Info, format!("{hi:.1} V at start, {lo:.1} V lowest, peak {amps:.0} A, {:.0} mAh used", used * if used < 100.0 { 1000.0 } else { 1.0 }))
}

fn attitude_check(log: &DfLog, spans: &[(f64, f64)]) -> Check {
    if log.count("ATT") == 0 {
        return na("Attitude tracking", "no ATT messages logged");
    }
    let mut worst = (0.0f64, "roll");
    for (des, act, label) in [("DesRoll", "Roll", "roll"), ("DesPitch", "Pitch", "pitch")] {
        let (d, a) = (log.raw_series("ATT", des, None), log.raw_series("ATT", act, None));
        let mut errs: Vec<f64> = d.iter().zip(&a).filter(|(x, _)| within(spans, x.0)).map(|(x, y)| (x.1 - y.1).abs()).collect();
        if errs.len() < 10 {
            continue;
        }
        let p = percentile(&mut errs, 0.995);
        if p > worst.0 {
            worst = (p, label);
        }
    }
    if worst.0 > 25.0 {
        chk("Attitude tracking", Status::Fail, format!("{} was off by {:.0}° from what the controller asked: tuning, a damaged motor/prop or too heavy", worst.1, worst.0))
    } else if worst.0 > 10.0 {
        chk("Attitude tracking", Status::Warn, format!("{} was off by up to {:.0}° from the target", worst.1, worst.0))
    } else {
        chk("Attitude tracking", Status::Good, format!("followed the target within {:.1}°", worst.0))
    }
}

fn error_check(log: &DfLog) -> Check {
    let mut by: std::collections::BTreeMap<u8, usize> = Default::default();
    let mut crash = false;
    for r in log.iter("ERR") {
        let (Some(sub), Some(code)) = (r.named("Subsys"), r.named("ECode")) else { continue };
        if code == 0.0 {
            continue; // "resolved" entry
        }
        *by.entry(sub as u8).or_default() += 1;
        if sub as u8 == 12 {
            crash = true;
        }
    }
    if by.is_empty() {
        return if log.count("ERR") == 0 && log.type_by_name("ERR").is_none() { na("Errors and failsafes", "no ERR messages logged") } else { chk("Errors and failsafes", Status::Good, "none logged") };
    }
    let list = by.iter().map(|(s, n)| format!("{} ×{n}", err_subsys(*s))).collect::<Vec<_>>().join(", ");
    if crash {
        chk("Errors and failsafes", Status::Fail, format!("crash or loss of control detected. {list}"))
    } else {
        chk("Errors and failsafes", Status::Warn, list)
    }
}

fn ekf_check(log: &DfLog, spans: &[(f64, f64)]) -> Check {
    // XKF4/NKF4: SV/SP/SH/SM are normalised innovation test ratios (velocity, position, height, mag): over 1 is a rejected sensor.
    let name = ["XKF4", "NKF4"].into_iter().find(|n| log.count(n) > 0);
    let Some(name) = name else { return na("EKF", "no XKF4/NKF4 messages logged") };
    let mut worst = (0.0f64, "");
    for f in ["SV", "SP", "SH", "SM"] {
        let raw = log.raw_series(name, f, Some(0));
        let v = raw.iter().filter(|(t, _)| within(spans, *t)).map(|p| p.1).fold(0.0, f64::max);
        if v > worst.0 {
            worst = (v, f);
        }
    }
    let label = |f: &str| match f {
        "SV" => "velocity",
        "SP" => "position",
        "SH" => "height",
        _ => "compass",
    };
    if worst.0 >= 1.0 {
        chk("EKF", Status::Fail, format!("{} innovations reached {:.1} (over 1.0 means the filter rejected that sensor)", label(worst.1), worst.0))
    } else if worst.0 >= 0.8 {
        chk("EKF", Status::Warn, format!("{} innovations reached {:.2}", label(worst.1), worst.0))
    } else {
        chk("EKF", Status::Good, format!("innovations stayed under {:.2}", worst.0.max(0.01)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::services::dflog::tests::{pad, sample, W};

    #[test]
    fn analysis_of_a_minimal_log_reports_what_it_can() {
        let log = DfLog::parse(sample()).unwrap();
        let c = analyze(&log);
        let get = |n: &str| c.iter().find(|x| x.name == n).unwrap();
        assert_eq!(get("Log file").status, Status::Good);
        assert_eq!(get("Vibration").status, Status::Na);
        assert_eq!(get("GPS").status, Status::Na);
        assert_eq!(get("EKF").status, Status::Na);
    }

    fn vibe_log(peak: f32, clip: u32, with_err: Option<(u8, u8)>) -> DfLog {
        let mut w = W(Vec::new());
        w.fmt(129, "VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip");
        w.fmt(130, "ERR", "QBB", "TimeUS,Subsys,ECode");
        for k in 0..50u64 {
            w.head(129);
            w.0.extend((k * 100_000).to_le_bytes());
            w.0.push(0);
            w.0.extend((if k == 25 { peak } else { 5.0 }).to_le_bytes());
            w.0.extend(5.0f32.to_le_bytes());
            w.0.extend(5.0f32.to_le_bytes());
            w.0.extend((if k > 40 { clip } else { 0 }).to_le_bytes());
        }
        if let Some((s, c)) = with_err {
            w.head(130);
            w.0.extend(1_000_000u64.to_le_bytes());
            w.0.extend([s, c]);
        }
        let _ = pad("", 0);
        DfLog::parse(w.0).unwrap()
    }

    #[test]
    fn vibration_and_clipping_thresholds() {
        let get = |log: &DfLog, n: &str| analyze(log).into_iter().find(|x| x.name == n).unwrap().status;
        assert_eq!(get(&vibe_log(10.0, 0, None), "Vibration"), Status::Good);
        assert_eq!(get(&vibe_log(45.0, 0, None), "Vibration"), Status::Warn);
        assert_eq!(get(&vibe_log(75.0, 0, None), "Vibration"), Status::Fail);
        assert_eq!(get(&vibe_log(10.0, 0, None), "Accelerometer clipping"), Status::Good);
        assert_eq!(get(&vibe_log(10.0, 7, None), "Accelerometer clipping"), Status::Warn);
    }

    #[test]
    fn crash_error_fails_and_resolved_entries_do_not_count() {
        let get = |log: &DfLog| analyze(log).into_iter().find(|x| x.name == "Errors and failsafes").unwrap();
        assert_eq!(get(&vibe_log(5.0, 0, Some((12, 1)))).status, Status::Fail);
        assert_eq!(get(&vibe_log(5.0, 0, Some((17, 2)))).status, Status::Warn);
        assert_eq!(get(&vibe_log(5.0, 0, Some((17, 0)))).status, Status::Good);
    }
}
