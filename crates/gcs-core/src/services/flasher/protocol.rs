//! PX4/ArduPilot serial bootloader protocol (same as `px_uploader.py` / `uploader.py`).
//!
//! Every command ends with EOC (0x20); every reply ends with INSYNC (0x12) + status (OK 0x10).
//! Generic over `Read + Write` so tests can drive a simulated bootloader.
use super::FlashError;
use serde::Serialize;
use std::io::{ErrorKind, Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

pub mod proto {
    pub const INSYNC: u8 = 0x12;
    pub const EOC: u8 = 0x20;
    pub const OK: u8 = 0x10;
    pub const FAILED: u8 = 0x11;
    pub const INVALID: u8 = 0x13;
    pub const BAD_SILICON_REV: u8 = 0x14;

    pub const GET_SYNC: u8 = 0x21;
    pub const GET_DEVICE: u8 = 0x22;
    pub const CHIP_ERASE: u8 = 0x23;
    pub const PROG_MULTI: u8 = 0x27;
    pub const GET_CRC: u8 = 0x29;
    pub const REBOOT: u8 = 0x30;

    pub const INFO_BL_REV: u8 = 1;
    pub const INFO_BOARD_ID: u8 = 2;
    pub const INFO_BOARD_REV: u8 = 3;
    pub const INFO_FLASH_SIZE: u8 = 4;

    /// Max bytes per PROG_MULTI; must be a multiple of 4.
    pub const PROG_MULTI_MAX: usize = 252;
}
use proto::*;

/// Bootloader protocol revisions we support (GET_CRC needs ≥ 3; ArduPilot/PX4 ship 5).
pub const BL_REV_SUPPORTED: std::ops::RangeInclusive<u32> = 3..=5;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct BoardInfo {
    pub bl_rev: u32,
    pub board_id: u32,
    pub board_rev: u32,
    pub flash_size: u32,
}

pub struct Bootloader<P> {
    port: P,
}

impl<P: Read + Write> Bootloader<P> {
    pub fn new(port: P) -> Self {
        Self { port }
    }

    fn send(&mut self, bytes: &[u8]) -> Result<(), FlashError> {
        self.port.write_all(bytes)?;
        self.port.flush()?;
        Ok(())
    }

    /// Non-blocking-ish read: a port timeout counts as "nothing yet".
    fn read_some(&mut self, buf: &mut [u8]) -> Result<usize, FlashError> {
        match self.port.read(buf) {
            Ok(n) => Ok(n),
            Err(e) if matches!(e.kind(), ErrorKind::TimedOut | ErrorKind::WouldBlock | ErrorKind::Interrupted) => Ok(0),
            Err(e) => Err(e.into()),
        }
    }

    fn recv(&mut self, n: usize, timeout: Duration, what: &'static str) -> Result<Vec<u8>, FlashError> {
        let deadline = Instant::now() + timeout;
        let mut out = Vec::with_capacity(n);
        let mut buf = [0u8; 64];
        while out.len() < n {
            let want = (n - out.len()).min(buf.len());
            let k = self.read_some(&mut buf[..want])?;
            if k == 0 {
                if Instant::now() >= deadline {
                    return Err(FlashError::Timeout(what));
                }
                thread::sleep(Duration::from_millis(1));
            }
            out.extend_from_slice(&buf[..k]);
        }
        Ok(out)
    }

    /// Discard stale input (e.g. MAVLink bytes, or a half reply from a previous attempt).
    fn drain(&mut self) -> Result<(), FlashError> {
        let mut buf = [0u8; 256];
        let deadline = Instant::now() + Duration::from_millis(50);
        while Instant::now() < deadline {
            if self.read_some(&mut buf)? == 0 {
                break;
            }
        }
        Ok(())
    }

    fn check(insync: u8, status: u8) -> Result<(), FlashError> {
        if insync != INSYNC {
            return Err(FlashError::BadResponse(format!("expected INSYNC, got 0x{insync:02x}")));
        }
        match status {
            OK => Ok(()),
            FAILED => Err(FlashError::BadResponse("bootloader reports FAILED".into())),
            INVALID => Err(FlashError::BadResponse("bootloader reports INVALID OPERATION".into())),
            BAD_SILICON_REV => Err(FlashError::Unsupported("chip has a known silicon errata (bad silicon revision)".into())),
            s => Err(FlashError::BadResponse(format!("unexpected status 0x{s:02x}"))),
        }
    }

    fn get_sync(&mut self, timeout: Duration, what: &'static str) -> Result<(), FlashError> {
        let c = self.recv(2, timeout, what)?;
        Self::check(c[0], c[1])
    }

    /// PROTO_GET_SYNC → INSYNC OK.
    pub fn sync(&mut self) -> Result<(), FlashError> {
        self.drain()?;
        self.send(&[GET_SYNC, EOC])?;
        self.get_sync(Duration::from_millis(500), "sync")
    }

    /// PROTO_GET_DEVICE(param) → u32 LE.
    pub fn get_info(&mut self, param: u8) -> Result<u32, FlashError> {
        self.send(&[GET_DEVICE, param, EOC])?;
        let v = self.recv(4, Duration::from_millis(500), "device info")?;
        self.get_sync(Duration::from_millis(500), "device info")?;
        Ok(u32::from_le_bytes([v[0], v[1], v[2], v[3]]))
    }

    pub fn identify(&mut self) -> Result<BoardInfo, FlashError> {
        self.sync()?;
        let bl_rev = self.get_info(INFO_BL_REV)?;
        if !BL_REV_SUPPORTED.contains(&bl_rev) {
            return Err(FlashError::Unsupported(format!("bootloader protocol revision {bl_rev} (supported: 3–5)")));
        }
        Ok(BoardInfo {
            bl_rev,
            board_id: self.get_info(INFO_BOARD_ID)?,
            board_rev: self.get_info(INFO_BOARD_REV)?,
            flash_size: self.get_info(INFO_FLASH_SIZE)?,
        })
    }

    /// PROTO_CHIP_ERASE. Erasing 2 MB takes ~10–20 s; `tick` gets elapsed time while waiting.
    pub fn erase(&mut self, timeout: Duration, mut tick: impl FnMut(Duration)) -> Result<(), FlashError> {
        self.send(&[CHIP_ERASE, EOC])?;
        let start = Instant::now();
        let mut got = Vec::with_capacity(2);
        let mut buf = [0u8; 2];
        loop {
            let k = self.read_some(&mut buf[..2 - got.len()])?;
            got.extend_from_slice(&buf[..k]);
            if got.len() == 2 {
                return Self::check(got[0], got[1]);
            }
            let elapsed = start.elapsed();
            if elapsed >= timeout {
                return Err(FlashError::Timeout("erase"));
            }
            tick(elapsed);
            if k == 0 {
                thread::sleep(Duration::from_millis(5));
            }
        }
    }

    /// PROTO_PROG_MULTI in chunks. `image.len()` must be a multiple of 4.
    pub fn program(&mut self, image: &[u8], mut progress: impl FnMut(usize), cancel: &AtomicBool) -> Result<(), FlashError> {
        debug_assert_eq!(image.len() % 4, 0);
        let mut done = 0;
        let mut pkt = Vec::with_capacity(PROG_MULTI_MAX + 3);
        for chunk in image.chunks(PROG_MULTI_MAX) {
            if cancel.load(Ordering::Relaxed) {
                return Err(FlashError::Cancelled);
            }
            pkt.clear();
            pkt.push(PROG_MULTI);
            pkt.push(chunk.len() as u8);
            pkt.extend_from_slice(chunk);
            pkt.push(EOC);
            self.send(&pkt)?;
            self.get_sync(Duration::from_secs(1), "write")?;
            done += chunk.len();
            progress(done);
        }
        Ok(())
    }

    /// PROTO_GET_CRC: the bootloader CRCs the whole application flash (can take a few seconds).
    pub fn get_crc(&mut self) -> Result<u32, FlashError> {
        self.send(&[GET_CRC, EOC])?;
        let v = self.recv(4, Duration::from_secs(10), "CRC")?;
        self.get_sync(Duration::from_secs(1), "CRC")?;
        Ok(u32::from_le_bytes([v[0], v[1], v[2], v[3]]))
    }

    /// PROTO_BOOT: start the application. The board usually resets before/while replying.
    pub fn reboot(&mut self) {
        if self.send(&[REBOOT, EOC]).is_ok() {
            let _ = self.get_sync(Duration::from_millis(500), "reboot");
        }
    }
}
