//! SiK telemetry radio configuration (3DR / RFD900 / HolyBro / generic SiK firmware) with AT commands.
//!
//! A SiK radio talks AT commands only after the escape sequence: one second of silence, `+++`,
//! one more second of silence, then it answers `OK`. After that:
//!
//! * `ATI` firmware version, `ATI5` all parameters (`S3: NETID=25`), `ATSn=v` set, `AT&W` save,
//!   `ATZ` reboot (leaves command mode), `AT&F` factory reset.
//! * The same commands prefixed `RT` instead of `AT` are relayed to the radio at the other end.
//!
//! Radios at both ends must agree on NETID, air speed, ECC, channels and frequencies or they
//! lose each other, so changes are applied to the remote end first, then to the local one.
use serde::{Deserialize, Serialize};
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct SikParam {
    /// The S-register number (`S3`).
    pub id: u8,
    pub name: String,
    pub value: i64,
    /// What the user needs to know to choose a value.
    pub help: &'static str,
    pub min: Option<i64>,
    pub max: Option<i64>,
    /// Allowed values when the choice is a fixed list.
    pub choices: Option<&'static [i64]>,
    pub read_only: bool,
}

#[derive(Debug, Clone, Serialize, Default)]
pub struct SikRead {
    pub version: String,
    pub params: Vec<SikParam>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct SikChange {
    pub id: u8,
    pub value: i64,
}

#[derive(Debug, Clone, Copy)]
pub struct Timing {
    /// Silence the radio needs around `+++`.
    pub guard: Duration,
    /// How long to wait for the first byte of an answer.
    pub first_byte: Duration,
    /// Silence that means "the answer is complete".
    pub quiet: Duration,
}

impl Timing {
    pub const REAL: Timing = Timing { guard: Duration::from_millis(1100), first_byte: Duration::from_millis(1500), quiet: Duration::from_millis(350) };
}

struct Meta {
    id: u8,
    help: &'static str,
    min: Option<i64>,
    max: Option<i64>,
    choices: Option<&'static [i64]>,
    read_only: bool,
}

const fn m(id: u8, help: &'static str, min: Option<i64>, max: Option<i64>, choices: Option<&'static [i64]>, read_only: bool) -> Meta {
    Meta { id, help, min, max, choices, read_only }
}

const BAUDS: &[i64] = &[1, 2, 4, 9, 19, 38, 57, 115, 230, 460, 500, 921, 1000];
const AIR: &[i64] = &[2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250];

const META: &[Meta] = &[
    m(0, "Firmware parameter layout. Do not change.", None, None, None, true),
    m(1, "Serial speed to the flight controller or computer, in thousands of baud (57 = 57600). Must match the port's baud rate.", None, None, Some(BAUDS), false),
    m(2, "Radio link speed in kbit/s. Lower is longer range. Both radios must match.", None, None, Some(AIR), false),
    m(3, "Network ID. Both radios must match; use a different number for each pair flying nearby.", Some(0), Some(499), None, false),
    m(4, "Transmit power in dBm. Check what is legal where you fly.", Some(0), Some(30), None, false),
    m(5, "Error correction (1 = on). Halves the data rate but recovers lost packets. Both radios must match.", Some(0), Some(1), None, false),
    m(6, "MAVLink framing: 0 = none, 1 = frame-aware, 2 = low latency. Use 1 for MAVLink.", Some(0), Some(2), None, false),
    m(7, "Resend packets that were not delivered (1 = on). Usually off for MAVLink.", Some(0), Some(1), None, false),
    m(8, "Lowest frequency in kHz. Must be legal in your country. Both radios must match.", Some(100_000), Some(1_000_000), None, false),
    m(9, "Highest frequency in kHz. Must be legal in your country. Both radios must match.", Some(100_000), Some(1_000_000), None, false),
    m(10, "Number of hopping channels. Both radios must match.", Some(1), Some(50), None, false),
    m(11, "Share of time the radio may transmit, in percent.", Some(0), Some(100), None, false),
    m(12, "Listen-before-talk threshold. 0 = off, otherwise 25 to 220.", Some(0), Some(220), None, false),
    m(13, "Manchester coding (1 = on). Slower, more robust. Both radios must match.", Some(0), Some(1), None, false),
    m(14, "Hardware flow control (1 = on). Only if the cable has RTS/CTS wired.", Some(0), Some(1), None, false),
    m(15, "Maximum transmit window in ms (20 to 400). Lower means less latency.", Some(20), Some(400), None, false),
];

pub fn validate(id: u8, value: i64) -> Result<(), String> {
    let meta = META.iter().find(|m| m.id == id).ok_or_else(|| format!("S{id} is not a setting this tool knows"))?;
    if meta.read_only {
        return Err(format!("S{id} cannot be changed"));
    }
    if let Some(c) = meta.choices {
        if !c.contains(&value) {
            return Err(format!("S{id}: {value} is not one of {c:?}"));
        }
    }
    if let Some(lo) = meta.min {
        if value < lo {
            return Err(format!("S{id}: {value} is below the minimum {lo}"));
        }
    }
    if let Some(hi) = meta.max {
        if value > hi {
            return Err(format!("S{id}: {value} is above the maximum {hi}"));
        }
    }
    Ok(())
}

/// Parses `ATI5` output (`S3: NETID=25`), ignoring the echoed command and any noise.
pub fn parse_params(text: &str) -> Vec<SikParam> {
    let mut out: Vec<SikParam> = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        let Some(rest) = line.strip_prefix('S') else { continue };
        let Some((id, rest)) = rest.split_once(':') else { continue };
        let Ok(id) = id.trim().parse::<u8>() else { continue };
        let Some((name, value)) = rest.split_once('=') else { continue };
        let Ok(value) = value.trim().parse::<i64>() else { continue };
        let meta = META.iter().find(|m| m.id == id);
        if out.iter().any(|p| p.id == id) {
            continue;
        }
        out.push(SikParam {
            id,
            name: name.trim().to_string(),
            value,
            help: meta.map_or("", |m| m.help),
            min: meta.and_then(|m| m.min),
            max: meta.and_then(|m| m.max),
            choices: meta.and_then(|m| m.choices),
            read_only: meta.is_some_and(|m| m.read_only) || meta.is_none(),
        });
    }
    out.sort_by_key(|p| p.id);
    out
}

pub struct Radio<R: Read, W: Write> {
    r: R,
    w: W,
    t: Timing,
}

fn timed_out(e: &io::Error) -> bool {
    matches!(e.kind(), io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock)
}

impl<R: Read, W: Write> Radio<R, W> {
    pub fn new(r: R, w: W, t: Timing) -> Self {
        Self { r, w, t }
    }

    fn drain(&mut self) {
        let mut b = [0u8; 256];
        let end = Instant::now() + Duration::from_millis(300);
        while Instant::now() < end {
            match self.r.read(&mut b) {
                Ok(0) => break,
                Ok(_) => {}
                Err(_) => break,
            }
        }
    }

    /// Everything the radio sends until it has been quiet for `quiet`; errors if nothing arrives.
    fn collect(&mut self) -> io::Result<String> {
        let mut out = Vec::new();
        let mut b = [0u8; 256];
        let start = Instant::now();
        let mut last = Instant::now();
        loop {
            match self.r.read(&mut b) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::BrokenPipe, "the port closed")),
                Ok(n) => {
                    out.extend_from_slice(&b[..n]);
                    last = Instant::now();
                }
                Err(e) if timed_out(&e) => {}
                Err(e) => return Err(e),
            }
            let now = Instant::now();
            if out.is_empty() && now.duration_since(start) > self.t.first_byte {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "no answer from the radio"));
            }
            if !out.is_empty() && now.duration_since(last) > self.t.quiet {
                break;
            }
        }
        Ok(String::from_utf8_lossy(&out).into_owned())
    }

    fn send(&mut self, cmd: &str) -> io::Result<String> {
        self.w.write_all(cmd.as_bytes())?;
        self.w.write_all(b"\r\n")?;
        self.w.flush()?;
        self.collect()
    }

    /// Escape into command mode. Telemetry flowing past is expected, so an answer is any text with `OK`.
    pub fn enter(&mut self) -> Result<(), String> {
        for _ in 0..3 {
            self.drain();
            std::thread::sleep(self.t.guard);
            self.w.write_all(b"+++").and_then(|_| self.w.flush()).map_err(|e| e.to_string())?;
            std::thread::sleep(self.t.guard);
            match self.collect() {
                Ok(t) if t.contains("OK") => return Ok(()),
                Ok(_) | Err(_) => {}
            }
            // Already in command mode (a previous run did not leave it)? It answers ATI.
            if self.send("ATI").map(|t| t.contains("SiK") || t.contains("RFD")).unwrap_or(false) {
                return Ok(());
            }
        }
        Err("no radio answered. Check the port and baud rate, disconnect the vehicle link, and make sure the radio is not connected to a flight controller that is sending data".into())
    }

    pub fn read(&mut self, remote: bool) -> Result<SikRead, String> {
        let p = if remote { "RT" } else { "AT" };
        let unreachable = |e: io::Error| if remote { format!("the remote radio did not answer ({e}): is it powered and in range?") } else { e.to_string() };
        let version = self.send(&format!("{p}I")).map_err(unreachable)?;
        let version = version.lines().map(str::trim).find(|l| !l.is_empty() && !l.ends_with("I") && *l != "OK").unwrap_or("").to_string();
        let text = self.send(&format!("{p}I5")).map_err(unreachable)?;
        let params = parse_params(&text);
        if params.is_empty() {
            return Err(if remote { "the remote radio sent no settings: is it powered and in range?".into() } else { "the radio sent no settings".into() });
        }
        Ok(SikRead { version, params })
    }

    fn set(&mut self, remote: bool, id: u8, value: i64) -> Result<(), String> {
        let p = if remote { "RT" } else { "AT" };
        let t = self.send(&format!("{p}S{id}={value}")).map_err(|e| e.to_string())?;
        if t.contains("OK") { Ok(()) } else { Err(format!("the radio refused S{id}={value}: {}", t.trim())) }
    }

    fn save(&mut self, remote: bool) -> Result<(), String> {
        let p = if remote { "RT" } else { "AT" };
        let t = self.send(&format!("{p}&W")).map_err(|e| e.to_string())?;
        if t.contains("OK") { Ok(()) } else { Err(format!("the radio could not save: {}", t.trim())) }
    }

    /// Writes the changes, saves them and restarts the radio so they take effect.
    pub fn apply(&mut self, remote: bool, changes: &[SikChange]) -> Result<(), String> {
        for c in changes {
            validate(c.id, c.value)?;
        }
        for c in changes {
            self.set(remote, c.id, c.value)?;
        }
        self.save(remote)?;
        let p = if remote { "RT" } else { "AT" };
        // Restart; the radio answers nothing once it resets, so a missing reply is fine.
        let _ = self.w.write_all(format!("{p}Z\r\n").as_bytes());
        let _ = self.w.flush();
        Ok(())
    }

    pub fn factory_reset(&mut self, remote: bool) -> Result<(), String> {
        let p = if remote { "RT" } else { "AT" };
        let t = self.send(&format!("{p}&F")).map_err(|e| e.to_string())?;
        if !t.contains("OK") {
            return Err("the radio refused the factory reset".into());
        }
        self.save(remote)?;
        let _ = self.w.write_all(format!("{p}Z\r\n").as_bytes());
        Ok(())
    }

    /// Leaves command mode without rebooting (resume telemetry).
    pub fn exit(&mut self) {
        let _ = self.w.write_all(b"ATO\r\n");
        let _ = self.w.flush();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    const FAST: Timing = Timing { guard: Duration::from_millis(15), first_byte: Duration::from_millis(120), quiet: Duration::from_millis(25) };

    /// A radio that obeys the escape-sequence timing and keeps two parameter sets (local and remote).
    struct Sim {
        cmd_mode: bool,
        last_write: Instant,
        line: Vec<u8>,
        out: Vec<u8>,
        local: Vec<(u8, &'static str, i64)>,
        remote: Vec<(u8, &'static str, i64)>,
        remote_alive: bool,
        saved: Vec<String>,
        rebooted: Vec<String>,
        guard: Duration,
        noisy: bool,
    }
    fn regs(net: i64) -> Vec<(u8, &'static str, i64)> {
        vec![(0, "FORMAT", 33), (1, "SERIAL_SPEED", 57), (2, "AIR_SPEED", 64), (3, "NETID", net), (4, "TXPOWER", 20), (5, "ECC", 0), (6, "MAVLINK", 1), (7, "OP_RESEND", 0), (8, "MIN_FREQ", 915000), (9, "MAX_FREQ", 928000), (10, "NUM_CHANNELS", 50), (11, "DUTY_CYCLE", 100), (12, "LBT_RSSI", 0), (13, "MANCHESTER", 0), (14, "RTSCTS", 0), (15, "MAX_WINDOW", 131)]
    }
    type Shared = Arc<Mutex<Sim>>;
    fn sim(noisy: bool) -> Shared {
        Arc::new(Mutex::new(Sim { cmd_mode: false, last_write: Instant::now() - Duration::from_secs(5), line: vec![], out: vec![], local: regs(25), remote: regs(25), remote_alive: true, saved: vec![], rebooted: vec![], guard: FAST.guard, noisy }))
    }
    struct Port(Shared);
    impl Write for Port {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            let mut s = self.0.lock().unwrap();
            let quiet_before = s.last_write.elapsed() >= s.guard;
            s.last_write = Instant::now();
            if b == b"+++" {
                if quiet_before {
                    s.cmd_mode = true;
                    s.out.extend_from_slice(b"OK\r\n");
                }
                return Ok(b.len());
            }
            for &c in b {
                if c == b'\n' || c == b'\r' {
                    if !s.line.is_empty() {
                        let l = String::from_utf8_lossy(&std::mem::take(&mut s.line)).into_owned();
                        s.handle(&l);
                    }
                } else {
                    s.line.push(c);
                }
            }
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    impl Read for Port {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            std::thread::sleep(Duration::from_millis(2));
            let mut s = self.0.lock().unwrap();
            if s.out.is_empty() {
                if s.noisy && !s.cmd_mode {
                    buf[0] = 0xFD; // telemetry traffic while not in command mode
                    return Ok(1);
                }
                return Err(io::Error::new(io::ErrorKind::TimedOut, "t"));
            }
            let n = s.out.len().min(buf.len());
            buf[..n].copy_from_slice(&s.out[..n]);
            s.out.drain(..n);
            Ok(n)
        }
    }
    impl Sim {
        fn handle(&mut self, l: &str) {
            if !self.cmd_mode {
                return;
            }
            let (remote, cmd) = if let Some(c) = l.strip_prefix("RT") { (true, c) } else if let Some(c) = l.strip_prefix("AT") { (false, c) } else { return };
            if remote && !self.remote_alive {
                return; // no answer from an unreachable radio
            }
            let set = if remote { &mut self.remote } else { &mut self.local };
            let reply = match cmd {
                "I" => "SiK 1.9 on HM-TRP\r\n".to_string(),
                "I5" => format!("{l}\r\n{}", set.iter().map(|(i, n, v)| format!("S{i}: {n}={v}\r\n")).collect::<String>()),
                "&W" => { self.saved.push(l.into()); "OK\r\n".into() }
                "&F" => { *set = regs(25); "OK\r\n".into() }
                "Z" => { self.rebooted.push(l.into()); if !remote { self.cmd_mode = false; } String::new() }
                "O" => { self.cmd_mode = false; String::new() }
                _ if cmd.starts_with('S') => {
                    let (id, v) = cmd[1..].split_once('=').unwrap_or(("x", "x"));
                    match (id.parse::<u8>(), v.parse::<i64>()) {
                        (Ok(id), Ok(v)) if set.iter().any(|r| r.0 == id) => { set.iter_mut().find(|r| r.0 == id).unwrap().2 = v; "OK\r\n".into() }
                        _ => "ERROR\r\n".into(),
                    }
                }
                _ => "ERROR\r\n".into(),
            };
            self.out.extend_from_slice(reply.as_bytes());
        }
    }
    fn radio(s: &Shared) -> Radio<Port, Port> {
        Radio::new(Port(s.clone()), Port(s.clone()), FAST)
    }

    #[test]
    fn parses_ati5_and_keeps_known_help() {
        let p = parse_params("ATI5\r\nS0: FORMAT=26\r\nS3: NETID=25\r\nS15: MAX_WINDOW=131\r\nS99: ODD=1\r\nnoise\r\nS3: NETID=7\r\n");
        assert_eq!(p.len(), 4);
        assert_eq!(p[1].name, "NETID");
        assert_eq!(p[1].value, 25, "first occurrence wins");
        assert!(p[0].read_only && !p[1].read_only && p[3].read_only, "unknown settings are read-only");
        assert!(p[1].help.contains("Network"));
    }

    #[test]
    fn validation_catches_bad_values() {
        assert!(validate(3, 25).is_ok());
        assert!(validate(3, 500).unwrap_err().contains("above"));
        assert!(validate(2, 50).unwrap_err().contains("not one of"));
        assert!(validate(0, 1).unwrap_err().contains("cannot"));
        assert!(validate(77, 1).unwrap_err().contains("not a setting"));
        assert!(validate(1, 57).is_ok());
    }

    #[test]
    fn enters_command_mode_and_reads_both_radios() {
        let s = sim(false);
        let mut r = radio(&s);
        r.enter().unwrap();
        let local = r.read(false).unwrap();
        assert_eq!(local.version, "SiK 1.9 on HM-TRP");
        assert_eq!(local.params.len(), 16);
        s.lock().unwrap().remote[3].2 = 30;
        let remote = r.read(true).unwrap();
        assert_eq!(remote.params.iter().find(|p| p.name == "NETID").unwrap().value, 30);
    }

    #[test]
    fn escape_works_through_telemetry_noise_and_fails_clearly_without_a_radio() {
        let s = sim(true);
        radio(&s).enter().unwrap();
        // a port with nothing on it
        struct Dead;
        impl Read for Dead { fn read(&mut self, _: &mut [u8]) -> io::Result<usize> { std::thread::sleep(Duration::from_millis(2)); Err(io::Error::new(io::ErrorKind::TimedOut, "t")) } }
        impl Write for Dead { fn write(&mut self, b: &[u8]) -> io::Result<usize> { Ok(b.len()) } fn flush(&mut self) -> io::Result<()> { Ok(()) } }
        let e = Radio::new(Dead, Dead, FAST).enter().unwrap_err();
        assert!(e.contains("no radio answered"), "{e}");
    }

    #[test]
    fn apply_sets_saves_and_reboots() {
        let s = sim(false);
        let mut r = radio(&s);
        r.enter().unwrap();
        r.apply(false, &[SikChange { id: 3, value: 99 }, SikChange { id: 5, value: 1 }]).unwrap();
        let g = s.lock().unwrap();
        assert_eq!(g.local[3].2, 99);
        assert_eq!(g.local[5].2, 1);
        assert_eq!(g.saved, ["AT&W"]);
        assert_eq!(g.rebooted, ["ATZ"]);
        assert_eq!(g.remote[3].2, 25, "remote untouched");
    }

    #[test]
    fn remote_changes_use_the_rt_prefix() {
        let s = sim(false);
        let mut r = radio(&s);
        r.enter().unwrap();
        r.apply(true, &[SikChange { id: 3, value: 7 }]).unwrap();
        let g = s.lock().unwrap();
        assert_eq!(g.remote[3].2, 7);
        assert_eq!(g.local[3].2, 25);
        assert_eq!(g.saved, ["RT&W"]);
        assert!(g.cmd_mode, "a remote reboot must not drop the local radio out of command mode");
    }

    #[test]
    fn bad_value_is_rejected_before_anything_is_written() {
        let s = sim(false);
        let mut r = radio(&s);
        r.enter().unwrap();
        let e = r.apply(false, &[SikChange { id: 3, value: 25 }, SikChange { id: 2, value: 50 }]).unwrap_err();
        assert!(e.contains("not one of"));
        assert!(s.lock().unwrap().saved.is_empty());
    }

    #[test]
    fn unreachable_remote_radio_is_explained() {
        let s = sim(false);
        s.lock().unwrap().remote_alive = false;
        let mut r = radio(&s);
        r.enter().unwrap();
        let e = r.read(true).unwrap_err();
        assert!(e.contains("remote radio"), "{e}");
    }

    #[test]
    fn factory_reset_restores_defaults() {
        let s = sim(false);
        s.lock().unwrap().local[3].2 = 77;
        let mut r = radio(&s);
        r.enter().unwrap();
        r.factory_reset(false).unwrap();
        assert_eq!(s.lock().unwrap().local[3].2, 25);
    }
}
