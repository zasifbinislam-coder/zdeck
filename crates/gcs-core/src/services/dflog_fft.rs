//! Vibration spectrum of a DataFlash log, and a harmonic-notch starting point from it.
//!
//! Sources, best first (the same ones Mission Planner's FFT window reads):
//! * `ISBH`/`ISBD`: the batch sampler (`INS_LOG_BAT_MASK`), raw gyro/accel at the full sample rate;
//! * `GYR*`/`ACC*`: raw logging (`INS_RAW_LOG_OPT`);
//! * `IMU`: the normal log rate, which only sees vibration below half that rate (usually ~25 Hz),
//!   so it cannot show motor noise. It is listed last and flagged `limited`.
//!
//! The spectrum is Welch's method (Hann window, 50 % overlap, averaged power) in dB. The notch
//! advice follows ArduPilot's "Notch filtering" guide: throttle-referenced mode, centre
//! frequency at the strongest peak, bandwidth half of it, 40 dB attenuation, fundamental plus
//! the first harmonic.
use super::dflog::DfLog;
use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct FftSource {
    pub id: String,
    pub label: String,
    pub sample_rate: f64,
    pub samples: usize,
    /// The log rate is too low to see motor vibration through this source.
    pub limited: bool,
}

#[derive(Debug, Clone, Serialize)]
pub struct Peak {
    pub freq: f64,
    pub db: f64,
}

#[derive(Debug, Clone, Serialize)]
pub struct Spectrum {
    pub source: String,
    pub sample_rate: f64,
    pub window: usize,
    pub segments: usize,
    pub freqs: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub z: Vec<f64>,
    pub peaks: Vec<Peak>,
}

#[derive(Debug, Clone, Serialize)]
pub struct NotchAdvice {
    pub params: Vec<(String, f64)>,
    pub notes: Vec<String>,
}

/// Raw samples of one source: three axes and the sample rate.
struct Samples {
    rate: f64,
    axes: [Vec<f64>; 3],
}

fn batch_samples(log: &DfLog, kind: u8, instance: u8) -> Option<Samples> {
    let (mut rate, mut mul) = (0.0, 1.0);
    let mut cur: Option<(u8, u8)> = None;
    let mut axes: [Vec<f64>; 3] = Default::default();
    let hty = log.type_by_name("ISBH")?;
    let dty = log.type_by_name("ISBD")?;
    let (hn, ht, hi, hm, hr) = (hty.field_index("N")?, hty.field_index("type")?, hty.field_index("instance")?, hty.field_index("mul")?, hty.field_index("smp_rate").or_else(|| hty.field_index("smp_rt"))?);
    let (dn, dx, dy, dz) = (dty.field_index("N")?, dty.field_index("x")?, dty.field_index("y")?, dty.field_index("z")?);
    // headers and data share one sequence in file order: merge by position
    let mut msgs: Vec<(u32, bool, usize)> = Vec::new();
    for (i, (o, _)) in log.iter_at("ISBH").enumerate() {
        msgs.push((o, true, i));
    }
    for (i, (o, _)) in log.iter_at("ISBD").enumerate() {
        msgs.push((o, false, i));
    }
    msgs.sort_by_key(|m| m.0);
    let heads: Vec<_> = log.iter_at("ISBH").collect();
    let datas: Vec<_> = log.iter_at("ISBD").collect();
    let mut cur_n = u16::MAX as f64 + 1.0;
    for (_, is_head, i) in msgs {
        if is_head {
            let r = &heads[i].1;
            let (Some(n), Some(t), Some(ins)) = (r.num(hn), r.num(ht), r.num(hi)) else { continue };
            cur = Some((t as u8, ins as u8));
            cur_n = n;
            rate = r.num(hr).unwrap_or(0.0);
            mul = r.num(hm).filter(|m| *m != 0.0).unwrap_or(1.0);
        } else if cur == Some((kind, instance)) {
            let r = &datas[i].1;
            if r.num(dn) != Some(cur_n) {
                continue;
            }
            for (k, f) in [dx, dy, dz].into_iter().enumerate() {
                if let Some(a) = r.array_i16(f) {
                    axes[k].extend(a.iter().map(|&v| v as f64 / mul));
                }
            }
        }
    }
    (rate > 0.0 && axes[0].len() > 64).then_some(Samples { rate, axes })
}

/// Samples of an ordinary message with three fields (IMU: GyrX..; GYR1: GyrX..), rate from its timestamps.
fn message_samples(log: &DfLog, msg: &str, fields: [&str; 3], instance: Option<u8>) -> Option<Samples> {
    let cols: Vec<Vec<(f64, f64)>> = fields.iter().map(|f| log.raw_series(msg, f, instance)).collect();
    let n = cols.iter().map(|c| c.len()).min()?;
    if n < 64 {
        return None;
    }
    let dt = (cols[0][n - 1].0 - cols[0][0].0) / (n - 1) as f64;
    (dt > 0.0).then(|| Samples { rate: 1.0 / dt, axes: [0, 1, 2].map(|k| cols[k][..n].iter().map(|p| p.1).collect()) })
}

fn find_samples(log: &DfLog, id: &str) -> Option<Samples> {
    let (kind, idx) = id.split_at(3.min(id.len()));
    let n: u8 = idx.parse().unwrap_or(0);
    match kind {
        "BGY" => batch_samples(log, 1, n),
        "BAC" => batch_samples(log, 0, n),
        "GYR" => message_samples(log, &format!("GYR{}", n + 1), ["GyrX", "GyrY", "GyrZ"], None),
        "ACC" => message_samples(log, &format!("ACC{}", n + 1), ["AccX", "AccY", "AccZ"], None),
        "IGY" => message_samples(log, "IMU", ["GyrX", "GyrY", "GyrZ"], Some(n)),
        "IAC" => message_samples(log, "IMU", ["AccX", "AccY", "AccZ"], Some(n)),
        _ => None,
    }
}

pub fn sources(log: &DfLog) -> Vec<FftSource> {
    let mut out = Vec::new();
    let mut push = |id: String, label: String, s: Option<Samples>, limited: bool| {
        if let Some(s) = s {
            out.push(FftSource { id, label, sample_rate: s.rate, samples: s.axes[0].len(), limited });
        }
    };
    for n in 0..3u8 {
        push(format!("BGY{n}"), format!("Gyro {n} (batch sampler)"), batch_samples(log, 1, n), false);
        push(format!("BAC{n}"), format!("Accel {n} (batch sampler)"), batch_samples(log, 0, n), false);
    }
    for n in 0..3u8 {
        push(format!("GYR{n}"), format!("Gyro {n} (raw log)"), message_samples(log, &format!("GYR{}", n + 1), ["GyrX", "GyrY", "GyrZ"], None), false);
        push(format!("ACC{n}"), format!("Accel {n} (raw log)"), message_samples(log, &format!("ACC{}", n + 1), ["AccX", "AccY", "AccZ"], None), false);
    }
    for n in 0..3u8 {
        let g = message_samples(log, "IMU", ["GyrX", "GyrY", "GyrZ"], Some(n));
        let limited = g.as_ref().is_some_and(|s| s.rate < 400.0);
        push(format!("IGY{n}"), format!("Gyro {n} (normal log rate)"), g, limited);
        let a = message_samples(log, "IMU", ["AccX", "AccY", "AccZ"], Some(n));
        let limited = a.as_ref().is_some_and(|s| s.rate < 400.0);
        push(format!("IAC{n}"), format!("Accel {n} (normal log rate)"), a, limited);
    }
    out
}

/// In-place radix-2 FFT. `re.len()` must be a power of two.
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * std::f64::consts::PI / len as f64;
        let (wr, wi) = (ang.cos(), ang.sin());
        for start in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0, 0.0);
            for k in 0..len / 2 {
                let (a, b) = (start + k, start + k + len / 2);
                let (tr, ti) = (re[b] * cr - im[b] * ci, re[b] * ci + im[b] * cr);
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                let nr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = nr;
            }
        }
        len <<= 1;
    }
}

/// Welch power spectrum of one axis: amplitude per bin in the signal's own units.
fn welch(data: &[f64], n: usize) -> (Vec<f64>, usize) {
    let hop = n / 2;
    let win: Vec<f64> = (0..n).map(|i| 0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()).collect();
    let wsum: f64 = win.iter().sum();
    let mut acc = vec![0.0; n / 2];
    let mut segs = 0;
    let mut start = 0;
    while start + n <= data.len() {
        let seg = &data[start..start + n];
        let mean = seg.iter().sum::<f64>() / n as f64;
        let mut re: Vec<f64> = seg.iter().zip(&win).map(|(v, w)| (v - mean) * w).collect();
        let mut im = vec![0.0; n];
        fft(&mut re, &mut im);
        for k in 0..n / 2 {
            let amp = 2.0 * (re[k] * re[k] + im[k] * im[k]).sqrt() / wsum;
            acc[k] += amp * amp;
        }
        segs += 1;
        start += hop;
    }
    if segs > 0 {
        acc.iter_mut().for_each(|a| *a = (*a / segs as f64).sqrt());
    }
    (acc, segs)
}

fn db(a: f64) -> f64 {
    20.0 * a.max(1e-12).log10()
}

/// Strongest peaks above `min_hz`: local maxima standing at least 6 dB above the median level.
pub fn find_peaks(freqs: &[f64], power_db: &[f64], min_hz: f64, max: usize) -> Vec<Peak> {
    if power_db.len() < 5 {
        return vec![];
    }
    let mut sorted: Vec<f64> = power_db.iter().cloned().filter(|v| v.is_finite()).collect();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median = sorted[sorted.len() / 2];
    let mut peaks = Vec::new();
    for i in 2..power_db.len() - 2 {
        let v = power_db[i];
        if freqs[i] < min_hz || v < median + 6.0 {
            continue;
        }
        if v >= power_db[i - 1] && v > power_db[i + 1] && v >= power_db[i - 2] && v > power_db[i + 2] {
            // parabolic interpolation for a frequency between bins
            let (a, b, c) = (power_db[i - 1], v, power_db[i + 1]);
            let d = a - 2.0 * b + c;
            let off = if d.abs() > 1e-9 { 0.5 * (a - c) / d } else { 0.0 };
            peaks.push(Peak { freq: freqs[i] + off * (freqs[1] - freqs[0]), db: v });
        }
    }
    peaks.sort_by(|a, b| b.db.partial_cmp(&a.db).unwrap_or(std::cmp::Ordering::Equal));
    // a wide peak makes neighbours; keep peaks at least 8 Hz apart
    let mut out: Vec<Peak> = Vec::new();
    for p in peaks {
        if out.iter().all(|q| (q.freq - p.freq).abs() > 8.0) {
            out.push(p);
        }
        if out.len() >= max {
            break;
        }
    }
    out
}

pub fn spectrum(log: &DfLog, id: &str, window: usize) -> Result<Spectrum, String> {
    let window = window.clamp(64, 16384).next_power_of_two();
    let s = find_samples(log, id).ok_or("that sensor has no data in this log")?;
    if s.axes[0].len() < window * 2 {
        return Err(format!("only {} samples: too short for a {window}-point window; pick a smaller window", s.axes[0].len()));
    }
    let mut out = [vec![], vec![], vec![]];
    let mut segments = 0;
    for k in 0..3 {
        let (amp, n) = welch(&s.axes[k], window);
        segments = n;
        out[k] = amp;
    }
    let df = s.rate / window as f64;
    let freqs: Vec<f64> = (0..window / 2).map(|k| k as f64 * df).collect();
    let [x, y, z] = out;
    // peaks on the combined power of all three axes
    let comb: Vec<f64> = (0..x.len()).map(|k| db((x[k] * x[k] + y[k] * y[k] + z[k] * z[k]).sqrt())).collect();
    let peaks = find_peaks(&freqs, &comb, 20.0, 5);
    let drop_dc = |v: &Vec<f64>| v.iter().map(|a| db(*a)).collect::<Vec<_>>();
    Ok(Spectrum { source: id.into(), sample_rate: s.rate, window, segments, freqs, x: drop_dc(&x), y: drop_dc(&y), z: drop_dc(&z), peaks })
}

/// Harmonic-notch starting values from the strongest peak (ArduPilot "Notch filtering" guide).
pub fn notch_advice(sp: &Spectrum, hover_thrust: Option<f64>) -> Option<NotchAdvice> {
    let nyq = sp.sample_rate / 2.0;
    let top = sp.peaks.iter().find(|p| p.freq >= 40.0 && p.freq < nyq * 0.9)?;
    let f = top.freq.round();
    let hover = hover_thrust.filter(|h| *h > 0.05 && *h < 0.95).unwrap_or(0.3);
    let mut notes = vec![
        format!("Strongest vibration is at {f:.0} Hz ({:.0} dB). This assumes the log is from a hover or steady flight, not a take-off or a dive.", top.db),
        "Throttle-referenced mode: the notch follows the motor speed as the throttle changes, centred on the frequency measured at the reference throttle.".into(),
        "Fly again with these set and open a fresh log: a good notch lowers that peak by 10 dB or more.".into(),
    ];
    if hover_thrust.is_none() {
        notes.push("The log has no MOT_THST_HOVER, so a typical 0.3 was used for INS_HNTCH_REF: set it to your hover throttle.".into());
    }
    if sp.peaks.iter().any(|p| (p.freq - 2.0 * f).abs() < 12.0) {
        notes.push("A second peak sits at twice that frequency: the harmonic bitmask below covers it.".into());
    }
    Some(NotchAdvice {
        params: vec![
            ("INS_HNTCH_ENABLE".into(), 1.0),
            ("INS_HNTCH_MODE".into(), 1.0),
            ("INS_HNTCH_REF".into(), (hover * 1000.0).round() / 1000.0),
            ("INS_HNTCH_FREQ".into(), f),
            ("INS_HNTCH_BW".into(), (f / 2.0).round()),
            ("INS_HNTCH_ATT".into(), 40.0),
            ("INS_HNTCH_HMNCS".into(), 3.0),
        ],
        notes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::services::dflog::tests::W;

    #[test]
    fn fft_finds_a_pure_tone() {
        let rate = 1000.0;
        let data: Vec<f64> = (0..4096).map(|i| (2.0 * std::f64::consts::PI * 125.0 * i as f64 / rate).sin() * 3.0).collect();
        let (amp, segs) = welch(&data, 512);
        assert!(segs >= 7);
        let k = amp.iter().enumerate().max_by(|a, b| a.1.partial_cmp(b.1).unwrap()).unwrap().0;
        let f = k as f64 * rate / 512.0;
        assert!((f - 125.0).abs() < 2.0, "{f}");
        // amplitude of a sine of 3 comes out near 3 (Hann scalloping loses up to ~1.4 dB)
        assert!(amp[k] > 2.4 && amp[k] < 3.2, "{}", amp[k]);
    }

    #[test]
    fn peaks_are_interpolated_and_spaced() {
        let freqs: Vec<f64> = (0..256).map(|k| k as f64 * 2.0).collect();
        let mut db: Vec<f64> = vec![-60.0; 256];
        // a strong peak at bin 80 (160 Hz), a weaker one at bin 160 (320 Hz), and a shoulder next to the first
        for (c, h) in [(80usize, 0.0), (160, -10.0)] {
            db[c] = h;
            db[c - 1] = h - 10.0;
            db[c + 1] = h - 12.0;
        }
        db[83] = -20.0; // 6 Hz from the main peak: part of its skirt, not a separate peak
        db[82] = -30.0;
        db[84] = -40.0;
        let p = find_peaks(&freqs, &db, 20.0, 5);
        assert_eq!(p.len(), 2, "{p:?}");
        assert!((p[0].freq - 160.0).abs() < 2.0 && (p[1].freq - 320.0).abs() < 2.0, "{p:?}");
        assert!(p[0].db > p[1].db);
        // below min_hz is ignored
        assert!(find_peaks(&freqs, &db, 200.0, 5).iter().all(|q| q.freq >= 200.0));
    }

    /// A log with batch-sampler messages containing a known 150 Hz tone on the gyro.
    fn batch_log() -> DfLog {
        let mut w = W(Vec::new());
        w.fmt(129, "ISBH", "QHBBHfI", "TimeUS,N,type,instance,mul,smp_rate,smp_cnt");
        w.fmt(130, "ISBD", "QHaaa", "TimeUS,N,x,y,z");
        let rate = 1600.0f64;
        let mut n = 0u16;
        let mut t = 0usize;
        for _ in 0..80 {
            // one header, then 8 data messages of 32 samples (as the vehicle sends them)
            w.head(129);
            w.0.extend((t as u64).to_le_bytes());
            w.0.extend(n.to_le_bytes());
            w.0.extend([1u8, 0u8]);
            w.0.extend(1000u16.to_le_bytes());
            w.0.extend((rate as f32).to_le_bytes());
            w.0.extend(256u32.to_le_bytes());
            for _ in 0..8 {
                w.head(130);
                w.0.extend((t as u64).to_le_bytes());
                w.0.extend(n.to_le_bytes());
                for axis in 0..3 {
                    for k in 0..32 {
                        let tt = (t + k) as f64 / rate;
                        let v = if axis == 0 { (2.0 * std::f64::consts::PI * 150.0 * tt).sin() * 2.0 } else { 0.05 * (tt * 37.0).sin() };
                        w.0.extend(((v * 1000.0) as i16).to_le_bytes());
                    }
                }
                t += 32;
            }
            n = n.wrapping_add(1);
        }
        DfLog::parse(w.0).unwrap()
    }

    #[test]
    fn batch_sampler_log_gives_a_spectrum_and_notch_advice() {
        let log = batch_log();
        let src = sources(&log);
        let g = src.iter().find(|s| s.id == "BGY0").expect("batch gyro listed");
        assert!((g.sample_rate - 1600.0).abs() < 1e-3 && g.samples == 80 * 8 * 32 && !g.limited);
        let sp = spectrum(&log, "BGY0", 1024).unwrap();
        assert!((sp.peaks[0].freq - 150.0).abs() < 3.0, "{:?}", sp.peaks);
        let adv = notch_advice(&sp, Some(0.27)).unwrap();
        let get = |k: &str| adv.params.iter().find(|p| p.0 == k).unwrap().1;
        assert!((get("INS_HNTCH_FREQ") - 150.0).abs() <= 3.0);
        assert_eq!(get("INS_HNTCH_BW"), (get("INS_HNTCH_FREQ") / 2.0).round());
        assert_eq!(get("INS_HNTCH_REF"), 0.27);
        assert_eq!(get("INS_HNTCH_ENABLE"), 1.0);
    }

    #[test]
    fn too_short_or_missing_data_is_explained() {
        let log = batch_log();
        assert!(spectrum(&log, "BGY0", 16384).unwrap_err().contains("too short"));
        assert!(spectrum(&log, "BGY2", 1024).unwrap_err().contains("no data"));
    }

    #[test]
    fn low_rate_imu_is_flagged_limited() {
        let mut w = W(Vec::new());
        w.fmt(129, "IMU", "QBffffff", "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ");
        for k in 0..2000u64 {
            w.head(129);
            w.0.extend((k * 10_000).to_le_bytes()); // 100 Hz
            w.0.push(0);
            for _ in 0..6 {
                w.0.extend((k as f32 * 0.01).sin().to_le_bytes());
            }
        }
        let log = DfLog::parse(w.0).unwrap();
        let src = sources(&log);
        let g = src.iter().find(|s| s.id == "IGY0").unwrap();
        assert!(g.limited && (g.sample_rate - 100.0).abs() < 1.0, "{g:?}");
        assert!(src.iter().all(|s| !s.id.starts_with("BGY")));
    }
}
