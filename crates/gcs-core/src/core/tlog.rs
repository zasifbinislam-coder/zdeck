//! MAVLink telemetry logs (`.tlog`): record a session, replay it later through the normal UI.
//!
//! Format (the same one QGroundControl and Mission Planner write): for every message an 8-byte
//! big-endian timestamp in microseconds since the Unix epoch, followed by the raw MAVLink frame.
//!
//! * [`TlogRecorder`] subscribes to the message router, so it sees exactly what the services see.
//! * [`TlogReader`] is a paced `Read`: it hands out the recorded frames at their original rhythm
//!   (scaled by `speed`). Wrapped in a `StreamConnection` it behaves like a vehicle on a link,
//!   so the whole app (HUD, map, health, analysis) can replay a flight with no special cases.
//!   Long pauses in the log are shortened to [`MAX_GAP`] so the link's silence timeout never fires.
use crate::core::mavlink::{MavHeader, MavMessage, MessageRouter, Subscription};
use mavlink::MavlinkVersion;
use serde::Serialize;
use std::fs::{self, File};
use std::io::{self, BufReader, BufWriter, ErrorKind, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Longest wait between two replayed frames (after dividing by the speed).
pub const MAX_GAP: Duration = Duration::from_secs(2);
/// Files smaller than this carry no flight data (the vehicle never answered); they are cleaned up.
const MIN_USEFUL_BYTES: u64 = 4096;
const FLUSH_EVERY: Duration = Duration::from_secs(1);

fn now_us() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_micros() as u64).unwrap_or(0)
}

struct Out {
    w: BufWriter<File>,
    last_flush: Instant,
    frames: u64,
}

/// Writes every message the router sees to a `.tlog` file until dropped.
pub struct TlogRecorder {
    out: Arc<Mutex<Out>>,
    path: PathBuf,
    _sub: Subscription,
}

impl TlogRecorder {
    pub fn start(router: &MessageRouter, path: impl Into<PathBuf>) -> io::Result<Self> {
        let path = path.into();
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir)?;
        }
        let out = Arc::new(Mutex::new(Out { w: BufWriter::new(File::create(&path)?), last_flush: Instant::now(), frames: 0 }));
        let o = out.clone();
        let sub = router.subscribe(Arc::new(move |h: &MavHeader, m: &MavMessage| {
            let mut frame = Vec::with_capacity(280);
            if mavlink::write_versioned_msg(&mut frame, MavlinkVersion::V2, *h, m).is_err() {
                return;
            }
            let mut g = o.lock().unwrap_or_else(|e| e.into_inner());
            // A full disk must not take the link thread down: drop the frame and carry on.
            if g.w.write_all(&now_us().to_be_bytes()).and_then(|_| g.w.write_all(&frame)).is_ok() {
                g.frames += 1;
            }
            if g.last_flush.elapsed() >= FLUSH_EVERY {
                let _ = g.w.flush();
                g.last_flush = Instant::now();
            }
        }));
        Ok(Self { out, path, _sub: sub })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn frames(&self) -> u64 {
        self.out.lock().unwrap_or_else(|e| e.into_inner()).frames
    }
}

impl Drop for TlogRecorder {
    fn drop(&mut self) {
        let mut g = self.out.lock().unwrap_or_else(|e| e.into_inner());
        let _ = g.w.flush();
        drop(g);
        // A session that never heard the vehicle leaves an empty file behind: remove it.
        if fs::metadata(&self.path).is_ok_and(|m| m.len() < MIN_USEFUL_BYTES) {
            let _ = fs::remove_file(&self.path);
        }
    }
}

/// Reads a `.tlog` and releases its frames at the recorded pace.
pub struct TlogReader {
    file: BufReader<File>,
    /// Replay speed multiplier; 0 (or less) = as fast as possible.
    speed: f64,
    /// Log time of the previously released frame (µs).
    prev_ts: Option<u64>,
    /// Wall-clock moment the next frame is due.
    due: Instant,
    /// Frame waiting for its due time, then bytes being handed out.
    cur: Vec<u8>,
    pos: usize,
    waiting: bool,
}

impl TlogReader {
    pub fn open(path: impl AsRef<Path>, speed: f32) -> io::Result<Self> {
        let f = File::open(path.as_ref()).map_err(|e| io::Error::new(e.kind(), format!("{}: {e}", path.as_ref().display())))?;
        Ok(Self::new(f, speed))
    }

    fn new(f: File, speed: f32) -> Self {
        Self { file: BufReader::new(f), speed: speed as f64, prev_ts: None, due: Instant::now(), cur: Vec::new(), pos: 0, waiting: false }
    }

    /// Loads the next record into `cur` and sets when it is due. `Ok(false)` at the end of the log.
    fn load_next(&mut self) -> io::Result<bool> {
        let mut ts = [0u8; 8];
        match self.file.read_exact(&mut ts) {
            Ok(()) => {}
            Err(e) if e.kind() == ErrorKind::UnexpectedEof => return Ok(false),
            Err(e) => return Err(e),
        }
        let ts = u64::from_be_bytes(ts);
        let mut head = [0u8; 1];
        self.file.read_exact(&mut head)?;
        let mut frame = vec![head[0]];
        match head[0] {
            0xFD => {
                let mut h = [0u8; 9];
                self.file.read_exact(&mut h)?;
                let signed = h[1] & 1 != 0;
                let len = h[0] as usize + 2 + if signed { 13 } else { 0 };
                frame.extend_from_slice(&h);
                let at = frame.len();
                frame.resize(at + len, 0);
                self.file.read_exact(&mut frame[at..])?;
            }
            0xFE => {
                let mut h = [0u8; 5];
                self.file.read_exact(&mut h)?;
                let len = h[0] as usize + 2;
                frame.extend_from_slice(&h);
                let at = frame.len();
                frame.resize(at + len, 0);
                self.file.read_exact(&mut frame[at..])?;
            }
            b => return Err(io::Error::new(ErrorKind::InvalidData, format!("not a tlog: unexpected byte {b:#04x} where a MAVLink frame should start"))),
        }
        let gap = match self.prev_ts {
            Some(p) if self.speed > 0.0 => Duration::from_micros((ts.saturating_sub(p) as f64 / self.speed) as u64).min(MAX_GAP),
            _ => Duration::ZERO,
        };
        self.prev_ts = Some(ts);
        self.due = Instant::now() + gap;
        self.cur = frame;
        self.pos = 0;
        self.waiting = true;
        Ok(true)
    }
}

impl Read for TlogReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if self.pos >= self.cur.len() && !self.load_next()? {
            // End of the log: the link sees a lost connection (and may start the replay again).
            return Err(io::Error::new(ErrorKind::BrokenPipe, "end of log"));
        }
        if self.waiting {
            let now = Instant::now();
            if now < self.due {
                // Sleep in short slices so a stopping link is never held up for long.
                std::thread::sleep((self.due - now).min(Duration::from_millis(50)));
                if Instant::now() < self.due {
                    return Err(io::Error::new(ErrorKind::TimedOut, "waiting for next frame"));
                }
            }
            self.waiting = false;
        }
        let n = buf.len().min(self.cur.len() - self.pos);
        buf[..n].copy_from_slice(&self.cur[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct TlogInfo {
    pub name: String,
    pub size: u64,
    /// Unix seconds of the last write.
    pub modified: u64,
}

/// Recordings in `dir`, newest first.
pub fn list(dir: &Path) -> Vec<TlogInfo> {
    let mut v: Vec<TlogInfo> = fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            if !name.ends_with(".tlog") {
                return None;
            }
            let m = e.metadata().ok()?;
            let modified = m.modified().ok()?.duration_since(UNIX_EPOCH).ok()?.as_secs();
            Some(TlogInfo { name, size: m.len(), modified })
        })
        .collect();
    v.sort_by(|a, b| b.modified.cmp(&a.modified).then(b.name.cmp(&a.name)));
    v
}

/// Keeps the `keep` newest recordings and deletes the rest (and any that are empty).
pub fn prune(dir: &Path, keep: usize) {
    for (i, t) in list(dir).iter().enumerate() {
        if i >= keep || t.size < MIN_USEFUL_BYTES {
            let _ = fs::remove_file(dir.join(&t.name));
        }
    }
}

/// A file name inside `dir` for a recording, or an error if `name` tries to leave the folder.
pub fn resolve(dir: &Path, name: &str) -> Result<PathBuf, String> {
    let ok = !name.is_empty() && name.ends_with(".tlog") && !name.contains(['/', '\\']) && name != ".." && !name.starts_with('.');
    if ok {
        Ok(dir.join(name))
    } else {
        Err("not a recording name".into())
    }
}

/// Name for a new recording: `flight-<unix seconds>.tlog`.
pub fn new_name() -> String {
    format!("flight-{}.tlog", now_us() / 1_000_000)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::transport::stream::StreamConnection;
    use mavlink::ardupilotmega::{ATTITUDE_DATA, HEARTBEAT_DATA};
    use mavlink::MavConnection;

    const VEH: MavHeader = MavHeader { system_id: 1, component_id: 1, sequence: 0 };

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("gcs-tlog-test-{}-{name}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(&d).unwrap();
        d
    }

    /// Writes a tlog by hand: frames `gap_ms` apart.
    fn write_log(path: &Path, n: usize, gap_ms: u64) {
        let mut f = File::create(path).unwrap();
        for i in 0..n {
            let msg = if i % 2 == 0 {
                MavMessage::HEARTBEAT(HEARTBEAT_DATA::default())
            } else {
                MavMessage::ATTITUDE(ATTITUDE_DATA { roll: i as f32, ..Default::default() })
            };
            let mut frame = Vec::new();
            mavlink::write_versioned_msg(&mut frame, MavlinkVersion::V2, VEH, &msg).unwrap();
            f.write_all(&(1_700_000_000_000_000u64 + i as u64 * gap_ms * 1000).to_be_bytes()).unwrap();
            f.write_all(&frame).unwrap();
        }
    }

    fn conn(path: &Path, speed: f32) -> StreamConnection<TlogReader, io::Sink> {
        StreamConnection::new(TlogReader::open(path, speed).unwrap(), io::sink(), Duration::from_millis(300))
    }

    fn recv_all(c: &StreamConnection<TlogReader, io::Sink>) -> Vec<MavMessage> {
        let mut out = Vec::new();
        loop {
            match MavConnection::<MavMessage>::recv(c) {
                Ok((_, m)) => out.push(m),
                Err(mavlink::error::MessageReadError::Io(e)) if e.kind() == ErrorKind::TimedOut => continue,
                Err(_) => return out,
            }
        }
    }

    #[test]
    fn replay_returns_every_frame_in_order() {
        let d = tmp("order");
        let p = d.join("a.tlog");
        write_log(&p, 20, 0);
        let got = recv_all(&conn(&p, 0.0));
        assert_eq!(got.len(), 20);
        assert!(matches!(got[0], MavMessage::HEARTBEAT(_)));
        assert!(matches!(&got[3], MavMessage::ATTITUDE(a) if a.roll == 3.0));
    }

    #[test]
    fn replay_keeps_the_recorded_rhythm_and_speed_scales_it() {
        let d = tmp("pace");
        let p = d.join("a.tlog");
        write_log(&p, 11, 100); // 10 gaps of 100 ms = 1 s
        let t = Instant::now();
        assert_eq!(recv_all(&conn(&p, 1.0)).len(), 11);
        let slow = t.elapsed();
        assert!(slow >= Duration::from_millis(950), "1x replay took only {slow:?}");
        let t = Instant::now();
        assert_eq!(recv_all(&conn(&p, 4.0)).len(), 11);
        let fast = t.elapsed();
        assert!(fast < slow / 2, "4x replay ({fast:?}) not faster than 1x ({slow:?})");
    }

    #[test]
    fn long_pauses_in_the_log_are_shortened() {
        let d = tmp("gap");
        let p = d.join("a.tlog");
        let mut f = File::create(&p).unwrap();
        for (i, ts) in [1_000_000u64, 61_000_000].iter().enumerate() {
            let mut frame = Vec::new();
            mavlink::write_versioned_msg(&mut frame, MavlinkVersion::V2, VEH, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default())).unwrap();
            f.write_all(&ts.to_be_bytes()).unwrap();
            f.write_all(&frame).unwrap();
            let _ = i;
        }
        drop(f);
        let t = Instant::now();
        assert_eq!(recv_all(&conn(&p, 1.0)).len(), 2);
        assert!(t.elapsed() < MAX_GAP + Duration::from_secs(1), "a 60 s pause was replayed in full");
    }

    #[test]
    fn recorder_output_replays_through_the_reader() {
        let d = tmp("rec");
        let p = d.join("flight.tlog");
        let router = MessageRouter::new();
        let rec = TlogRecorder::start(&router, &p).unwrap();
        let sink = router.sink();
        for i in 0..300 {
            sink(&VEH, &MavMessage::ATTITUDE(ATTITUDE_DATA { yaw: i as f32, ..Default::default() }));
        }
        assert_eq!(rec.frames(), 300);
        drop(rec);
        let got = recv_all(&conn(&p, 0.0));
        assert_eq!(got.len(), 300);
        assert!(matches!(&got[299], MavMessage::ATTITUDE(a) if a.yaw == 299.0));
    }

    #[test]
    fn tiny_recordings_are_removed_and_old_ones_pruned() {
        let d = tmp("prune");
        let router = MessageRouter::new();
        let p = d.join("empty.tlog");
        drop(TlogRecorder::start(&router, &p).unwrap());
        assert!(!p.exists(), "an empty recording should not be kept");
        for i in 0..5 {
            let f = d.join(format!("old-{i}.tlog"));
            fs::write(&f, vec![0u8; 5000]).unwrap();
            let t = SystemTime::now() - Duration::from_secs(100 - i);
            File::options().write(true).open(&f).unwrap().set_modified(t).unwrap();
        }
        prune(&d, 2);
        let left: Vec<String> = list(&d).into_iter().map(|t| t.name).collect();
        assert_eq!(left, vec!["old-4.tlog", "old-3.tlog"]);
    }

    #[test]
    fn garbage_is_reported_not_replayed() {
        let d = tmp("bad");
        let p = d.join("bad.tlog");
        fs::write(&p, [0u8; 64]).unwrap();
        let mut r = TlogReader::open(&p, 1.0).unwrap();
        let e = r.read(&mut [0u8; 16]).unwrap_err();
        assert_eq!(e.kind(), ErrorKind::InvalidData);
    }

    #[test]
    fn names_cannot_escape_the_folder() {
        let d = Path::new("/x");
        assert!(resolve(d, "flight-1.tlog").is_ok());
        for bad in ["../a.tlog", "a/b.tlog", "..", "", "a.txt", ".hidden.tlog", "a\\b.tlog"] {
            assert!(resolve(d, bad).is_err(), "{bad}");
        }
    }
}
