//! The flashing pipeline, run on a dedicated `gcs-flasher` thread:
//!
//!   find bootloader port (watch re-enumeration) → sync → identify → board-ID safety check →
//!   erase → program → verify CRC → boot.
//!
//! Progress is published as a versioned `FlashState` the UI polls. Nothing is written to the
//! board before the board ID and size checks pass.
use super::firmware::{Firmware, FirmwareSummary};
use super::protocol::{BoardInfo, Bootloader};
use super::watcher::{PortLister, PortWatcher};
use super::FlashError;
use serde::Serialize;
use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize)]
pub enum FlashStage {
    #[default]
    Idle,
    Rebooting,
    WaitingForBootloader,
    Identifying,
    Erasing,
    Writing,
    Verifying,
    Booting,
    Done,
    Failed,
    Cancelled,
}

impl FlashStage {
    /// Share of the overall progress bar.
    fn span(self) -> (f32, f32) {
        match self {
            Self::Idle => (0.0, 0.0),
            Self::Rebooting => (0.0, 0.03),
            Self::WaitingForBootloader => (0.03, 0.06),
            Self::Identifying => (0.06, 0.08),
            Self::Erasing => (0.08, 0.25),
            Self::Writing => (0.25, 0.92),
            Self::Verifying => (0.92, 0.98),
            Self::Booting => (0.98, 1.0),
            Self::Done => (1.0, 1.0),
            Self::Failed | Self::Cancelled => (0.0, 0.0),
        }
    }

    pub fn active(self) -> bool {
        !matches!(self, Self::Idle | Self::Done | Self::Failed | Self::Cancelled)
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct FlashState {
    pub version: u64,
    pub stage: FlashStage,
    /// 0..1 within the current stage.
    pub stage_progress: f32,
    /// 0..1 overall.
    pub overall: f32,
    pub message: String,
    pub port: Option<String>,
    pub board: Option<BoardInfo>,
    pub firmware: Option<FirmwareSummary>,
    pub bytes_written: usize,
    pub bytes_total: usize,
    /// True once erase started: a failure after this leaves the board without firmware.
    pub erased: bool,
    pub error: Option<String>,
    pub log: Vec<String>,
}

pub enum PortSource {
    /// A known bootloader port.
    Direct(String),
    /// Watch for a new / re-enumerated port.
    Watch { before: Vec<String>, previous: Option<String> },
}

pub struct FlashJob {
    pub firmware: Firmware,
    pub source: PortSource,
    /// How long to look for the bootloader.
    pub timeout: Duration,
    /// The vehicle was just told to reboot into the bootloader.
    pub rebooting: bool,
}

pub trait BlPort: Read + Write + Send {}
impl<T: Read + Write + Send> BlPort for T {}

pub trait PortOpener: Send + Sync {
    fn open(&self, name: &str) -> io::Result<Box<dyn BlPort>>;
}

pub struct SystemOpener;

impl PortOpener for SystemOpener {
    fn open(&self, name: &str) -> io::Result<Box<dyn BlPort>> {
        if let Some(p) = crate::core::transport::platform::provider().filter(|p| p.handles(name)) {
            let (r, w) = p.open(name, 115_200)?;
            return Ok(Box::new(Duplex { r, w }));
        }
        // USB CDC ignores the baud rate; 115200 matches what the uploaders use.
        let p = serialport::new(name, 115_200).timeout(Duration::from_millis(20)).open()?;
        Ok(Box::new(p))
    }
}

/// A provider's read and write halves as one bootloader port.
struct Duplex {
    r: crate::core::transport::platform::ReadHalf,
    w: crate::core::transport::platform::WriteHalf,
}

impl Read for Duplex {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.r.read(buf)
    }
}

impl Write for Duplex {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.w.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.w.flush()
    }
}

const POLL: Duration = Duration::from_millis(200);
const ERASE_TIMEOUT: Duration = Duration::from_secs(30);

pub struct FlashHandle {
    state: Arc<Mutex<FlashState>>,
    cancel: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl FlashHandle {
    pub fn start(job: FlashJob, lister: Arc<dyn PortLister>, opener: Arc<dyn PortOpener>) -> io::Result<Self> {
        let state = Arc::new(Mutex::new(FlashState {
            firmware: Some(job.firmware.summary.clone()),
            bytes_total: job.firmware.image.len(),
            ..Default::default()
        }));
        let cancel = Arc::new(AtomicBool::new(false));
        let rep = Reporter { state: state.clone() };
        let c = cancel.clone();
        let thread = thread::Builder::new().name("gcs-flasher".into()).spawn(move || {
            let result = run(&job, &*lister, &*opener, &rep, &c);
            rep.finish(result);
        })?;
        Ok(Self { state, cancel, thread: Some(thread) })
    }

    pub fn snapshot(&self) -> FlashState {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }

    pub fn version(&self) -> u64 {
        self.state.lock().unwrap_or_else(|e| e.into_inner()).version
    }

    pub fn active(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

struct Reporter {
    state: Arc<Mutex<FlashState>>,
}

impl Reporter {
    fn with(&self, f: impl FnOnce(&mut FlashState)) {
        let mut s = self.state.lock().unwrap_or_else(|e| e.into_inner());
        f(&mut s);
        let (lo, hi) = s.stage.span();
        if s.stage.active() || s.stage == FlashStage::Done {
            s.overall = lo + (hi - lo) * s.stage_progress.clamp(0.0, 1.0);
        }
        s.version = s.version.wrapping_add(1);
    }

    fn stage(&self, stage: FlashStage, msg: impl Into<String>) {
        let msg = msg.into();
        log::info!("flasher: {stage:?}: {msg}");
        self.with(|s| {
            s.stage = stage;
            s.stage_progress = 0.0;
            s.log.push(msg.clone());
            s.message = msg;
        });
    }

    fn progress(&self, p: f32) {
        self.with(|s| s.stage_progress = p);
    }

    fn log(&self, msg: impl Into<String>) {
        let msg = msg.into();
        self.with(|s| s.log.push(msg));
    }

    fn finish(&self, result: Result<BoardInfo, FlashError>) {
        self.with(|s| match result {
            Ok(_) => {
                s.stage = FlashStage::Done;
                s.stage_progress = 1.0;
                s.message = "Firmware flashed and verified. The board is starting the new firmware.".into();
                s.log.push(s.message.clone());
            }
            Err(FlashError::Cancelled) => {
                s.stage = FlashStage::Cancelled;
                s.message = if s.erased {
                    "Cancelled. The board has no valid firmware and is still in the bootloader; flash again to recover.".into()
                } else {
                    "Cancelled. Nothing was written to the board.".into()
                };
                s.log.push(s.message.clone());
            }
            Err(e) => {
                s.stage = FlashStage::Failed;
                let hint = if s.erased {
                    " The board was erased: unplug and replug it, then flash again (the bootloader is intact)."
                } else {
                    " Nothing was written to the board."
                };
                s.error = Some(e.to_string());
                s.message = format!("{e}.{hint}");
                s.log.push(s.message.clone());
            }
        });
    }
}

fn check_cancel(cancel: &AtomicBool) -> Result<(), FlashError> {
    if cancel.load(Ordering::Relaxed) {
        Err(FlashError::Cancelled)
    } else {
        Ok(())
    }
}

/// Opens `name` and tries to sync with a bootloader on it.
fn try_bootloader(opener: &dyn PortOpener, name: &str) -> Option<Bootloader<Box<dyn BlPort>>> {
    let port = opener.open(name).ok()?;
    let mut bl = Bootloader::new(port);
    for _ in 0..3 {
        if bl.sync().is_ok() {
            return Some(bl);
        }
    }
    None
}

fn find_bootloader(
    job: &FlashJob,
    lister: &dyn PortLister,
    opener: &dyn PortOpener,
    rep: &Reporter,
    cancel: &AtomicBool,
) -> Result<(String, Bootloader<Box<dyn BlPort>>), FlashError> {
    let start = Instant::now();
    let mut watcher = match &job.source {
        PortSource::Watch { before, previous } => Some(PortWatcher::new(before, previous.clone())),
        PortSource::Direct(_) => None,
    };
    loop {
        check_cancel(cancel)?;
        let elapsed = start.elapsed();
        let candidates = match (&job.source, watcher.as_mut()) {
            (PortSource::Direct(name), _) => vec![name.clone()],
            (_, Some(w)) => {
                let c = w.poll(&lister.list(), elapsed);
                if w.previous_gone() && rep_stage(rep) == FlashStage::Rebooting {
                    rep.stage(FlashStage::WaitingForBootloader, "Board disconnected; waiting for the bootloader port…");
                }
                c
            }
            _ => unreachable!(),
        };
        for name in candidates {
            if let Some(bl) = try_bootloader(opener, &name) {
                return Ok((name, bl));
            }
        }
        if elapsed >= job.timeout {
            return Err(FlashError::NoBootloader(job.timeout.as_secs()));
        }
        rep.progress(elapsed.as_secs_f32() / job.timeout.as_secs_f32());
        thread::sleep(POLL);
    }
}

fn rep_stage(rep: &Reporter) -> FlashStage {
    rep.state.lock().unwrap_or_else(|e| e.into_inner()).stage
}

fn run(
    job: &FlashJob,
    lister: &dyn PortLister,
    opener: &dyn PortOpener,
    rep: &Reporter,
    cancel: &AtomicBool,
) -> Result<BoardInfo, FlashError> {
    let fw = &job.firmware;
    if job.rebooting {
        rep.stage(FlashStage::Rebooting, "Rebooting the flight controller into its bootloader…");
    } else {
        rep.stage(FlashStage::WaitingForBootloader, "Waiting for the bootloader. Plug in the board now (or replug it).");
    }

    let (port, mut bl) = find_bootloader(job, lister, opener, rep, cancel)?;
    rep.with(|s| s.port = Some(port.clone()));

    rep.stage(FlashStage::Identifying, format!("Bootloader found on {port}. Reading board information…"));
    let info = bl.identify()?;
    rep.with(|s| s.board = Some(info));
    rep.log(format!(
        "Board ID {} rev {}, bootloader protocol v{}, flash {} KiB",
        info.board_id,
        info.board_rev,
        info.bl_rev,
        info.flash_size / 1024
    ));

    // ---- Safety gate: nothing is written before these pass. ----
    if info.board_id != fw.board_id() {
        return Err(FlashError::BoardMismatch { firmware: fw.board_id(), board: info.board_id });
    }
    if fw.image.len() > info.flash_size as usize {
        return Err(FlashError::TooLarge { image: fw.image.len(), flash: info.flash_size as usize });
    }
    check_cancel(cancel)?;

    rep.stage(FlashStage::Erasing, "Erasing flash… (do not unplug)");
    rep.with(|s| s.erased = true);
    // Rough duration model for the progress bar: ~6 s per MiB, never shows complete before the ACK.
    let estimate = (info.flash_size as f32 / (1 << 20) as f32 * 6.0).max(3.0);
    bl.erase(ERASE_TIMEOUT, |t| rep.progress((t.as_secs_f32() / estimate).min(0.95)))?;

    rep.stage(FlashStage::Writing, format!("Writing {} KiB…", fw.image.len() / 1024));
    let total = fw.image.len();
    let mut last = Instant::now();
    bl.program(
        &fw.image,
        |done| {
            if done == total || last.elapsed() >= Duration::from_millis(50) {
                last = Instant::now();
                rep.with(|s| {
                    s.bytes_written = done;
                    s.stage_progress = done as f32 / total as f32;
                });
            }
        },
        cancel,
    )?;

    rep.stage(FlashStage::Verifying, "Verifying CRC…");
    let expected = fw.expected_crc(info.flash_size);
    let got = bl.get_crc()?;
    if got != expected {
        return Err(FlashError::VerifyFailed { expected, got });
    }
    rep.log(format!("CRC OK (0x{got:08x})"));

    rep.stage(FlashStage::Booting, "Starting the new firmware…");
    bl.reboot();
    Ok(info)
}

#[cfg(test)]
mod tests {
    use super::super::firmware::tests::make_apj;
    use super::super::protocol::proto::*;
    use super::super::watcher::PortInfo;
    use super::*;
    use crate::services::flasher::crc::crc32_update;
    use std::collections::VecDeque;

    /// Simulated STM32 bootloader speaking the real protocol.
    struct FakeBl {
        board_id: u32,
        flash: Vec<u8>,
        inbuf: Vec<u8>,
        out: VecDeque<u8>,
        addr: usize,
        commands: Vec<u8>,
        corrupt: bool,
        booted: bool,
    }

    impl FakeBl {
        fn ok(&mut self) {
            self.out.extend([INSYNC, OK]);
        }
        fn process(&mut self) {
            loop {
                let Some(&cmd) = self.inbuf.first() else { break };
                let need = match cmd {
                    GET_SYNC | CHIP_ERASE | GET_CRC | REBOOT => 2,
                    GET_DEVICE => 3,
                    PROG_MULTI if self.inbuf.len() >= 2 => self.inbuf[1] as usize + 3,
                    PROG_MULTI => break,
                    _ => {
                        self.inbuf.remove(0); // noise
                        continue;
                    }
                };
                if self.inbuf.len() < need {
                    break;
                }
                let pkt: Vec<u8> = self.inbuf.drain(..need).collect();
                self.commands.push(cmd);
                match cmd {
                    GET_DEVICE => {
                        let v: u32 = match pkt[1] {
                            INFO_BL_REV => 5,
                            INFO_BOARD_ID => self.board_id,
                            INFO_BOARD_REV => 0,
                            INFO_FLASH_SIZE => self.flash.len() as u32,
                            _ => 0,
                        };
                        self.out.extend(v.to_le_bytes());
                    }
                    CHIP_ERASE => {
                        self.flash.iter_mut().for_each(|b| *b = 0xFF);
                        self.addr = 0;
                    }
                    PROG_MULTI => {
                        let data = &pkt[2..pkt.len() - 1];
                        self.flash[self.addr..self.addr + data.len()].copy_from_slice(data);
                        self.addr += data.len();
                    }
                    GET_CRC => {
                        let mut crc = crc32_update(0, &self.flash);
                        if self.corrupt {
                            crc ^= 1;
                        }
                        self.out.extend(crc.to_le_bytes());
                    }
                    REBOOT => self.booted = true,
                    _ => {}
                }
                self.ok();
            }
        }
    }

    #[derive(Clone)]
    struct FakePort(Arc<Mutex<FakeBl>>);

    impl Write for FakePort {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            let mut f = self.0.lock().unwrap();
            f.inbuf.extend_from_slice(b);
            f.process();
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl Read for FakePort {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let mut f = self.0.lock().unwrap();
            if f.out.is_empty() {
                return Err(io::Error::new(io::ErrorKind::TimedOut, "timeout"));
            }
            let n = buf.len().min(f.out.len());
            for b in buf.iter_mut().take(n) {
                *b = f.out.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    /// Returns successive port lists (last one repeats).
    struct FakeLister(Mutex<VecDeque<Vec<&'static str>>>);
    impl PortLister for FakeLister {
        fn list(&self) -> Vec<PortInfo> {
            let mut q = self.0.lock().unwrap();
            let cur = if q.len() > 1 { q.pop_front().unwrap() } else { q[0].clone() };
            cur.into_iter().map(|n| PortInfo { name: n.into(), vid: None, pid: None, product: None }).collect()
        }
    }

    /// Only "bl" has a bootloader; "fc" exists but never answers.
    struct FakeOpener(FakePort);
    impl PortOpener for FakeOpener {
        fn open(&self, name: &str) -> io::Result<Box<dyn BlPort>> {
            match name {
                "bl" => Ok(Box::new(self.0.clone())),
                "fc" => Ok(Box::new(Silent)),
                _ => Err(io::Error::new(io::ErrorKind::NotFound, "no such port")),
            }
        }
    }

    /// A port that accepts writes and never replies (firmware not in bootloader).
    struct Silent;
    impl Read for Silent {
        fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
            Err(io::Error::new(io::ErrorKind::TimedOut, "timeout"))
        }
    }
    impl Write for Silent {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn fake(board_id: u32, flash_size: usize) -> FakePort {
        FakePort(Arc::new(Mutex::new(FakeBl {
            board_id,
            flash: vec![0xAA; flash_size],
            inbuf: Vec::new(),
            out: VecDeque::new(),
            addr: 0,
            commands: Vec::new(),
            corrupt: false,
            booted: false,
        })))
    }

    fn image(n: usize) -> Vec<u8> {
        (0..n).map(|i| (i * 7 + 3) as u8).collect()
    }

    fn job(board_id: u32, img: &[u8]) -> FlashJob {
        FlashJob {
            firmware: Firmware::parse(&make_apj(board_id, img, None)).unwrap(),
            source: PortSource::Watch { before: vec!["fc".into()], previous: Some("fc".into()) },
            timeout: Duration::from_secs(3),
            rebooting: true,
        }
    }

    fn reboot_sequence() -> FakeLister {
        // fc present → gone (rebooting) → bootloader appears as a new port
        FakeLister(Mutex::new(VecDeque::from(vec![vec!["fc"], vec![], vec!["bl"]])))
    }

    fn rep() -> Reporter {
        Reporter { state: Arc::new(Mutex::new(FlashState::default())) }
    }

    #[test]
    fn full_flash_after_reboot() {
        let port = fake(140, 64 * 1024);
        let img = image(10_001); // not a multiple of 4 or of the chunk size
        let r = rep();
        let info = run(&job(140, &img), &reboot_sequence(), &FakeOpener(port.clone()), &r, &AtomicBool::new(false)).unwrap();
        assert_eq!(info.board_id, 140);
        let f = port.0.lock().unwrap();
        assert_eq!(&f.flash[..img.len()], &img[..]);
        assert!(f.flash[img.len()..].iter().all(|&b| b == 0xFF), "rest erased");
        assert!(f.booted);
        let s = r.state.lock().unwrap();
        assert_eq!(s.port.as_deref(), Some("bl"));
        assert!(s.log.iter().any(|l| l.contains("CRC OK")));
    }

    #[test]
    fn board_mismatch_writes_nothing() {
        let port = fake(9, 64 * 1024);
        let e = run(&job(140, &image(1000)), &reboot_sequence(), &FakeOpener(port.clone()), &rep(), &AtomicBool::new(false)).unwrap_err();
        assert!(matches!(e, FlashError::BoardMismatch { firmware: 140, board: 9 }), "{e}");
        let f = port.0.lock().unwrap();
        assert!(!f.commands.contains(&CHIP_ERASE) && !f.commands.contains(&PROG_MULTI));
        assert!(f.flash.iter().all(|&b| b == 0xAA), "flash untouched");
    }

    #[test]
    fn too_large_is_rejected_before_erase() {
        let port = fake(140, 4096);
        let e = run(&job(140, &image(8192)), &reboot_sequence(), &FakeOpener(port.clone()), &rep(), &AtomicBool::new(false)).unwrap_err();
        assert!(matches!(e, FlashError::TooLarge { .. }));
        assert!(!port.0.lock().unwrap().commands.contains(&CHIP_ERASE));
    }

    #[test]
    fn crc_mismatch_fails_and_does_not_boot() {
        let port = fake(140, 16 * 1024);
        port.0.lock().unwrap().corrupt = true;
        let e = run(&job(140, &image(5000)), &reboot_sequence(), &FakeOpener(port.clone()), &rep(), &AtomicBool::new(false)).unwrap_err();
        assert!(matches!(e, FlashError::VerifyFailed { .. }));
        assert!(!port.0.lock().unwrap().booted);
    }

    #[test]
    fn no_bootloader_times_out() {
        let lister = FakeLister(Mutex::new(VecDeque::from(vec![vec!["fc"]])));
        let mut j = job(140, &image(100));
        j.timeout = Duration::from_millis(600);
        let e = run(&j, &lister, &FakeOpener(fake(140, 4096)), &rep(), &AtomicBool::new(false)).unwrap_err();
        assert!(matches!(e, FlashError::NoBootloader(_)));
    }

    #[test]
    fn cancel_while_waiting() {
        let lister = FakeLister(Mutex::new(VecDeque::from(vec![vec!["fc"]])));
        let e = run(&job(140, &image(100)), &lister, &FakeOpener(fake(140, 4096)), &rep(), &AtomicBool::new(true)).unwrap_err();
        assert!(matches!(e, FlashError::Cancelled));
    }

    #[test]
    fn handle_runs_on_thread_and_reports_done() {
        let port = fake(140, 32 * 1024);
        let h = FlashHandle::start(job(140, &image(3000)), Arc::new(reboot_sequence()), Arc::new(FakeOpener(port))).unwrap();
        let end = Instant::now() + Duration::from_secs(5);
        while h.active() && Instant::now() < end {
            thread::sleep(Duration::from_millis(20));
        }
        let s = h.snapshot();
        assert_eq!(s.stage, FlashStage::Done, "{s:?}");
        assert_eq!(s.overall, 1.0);
        assert_eq!(s.bytes_written, s.bytes_total);
    }
}
