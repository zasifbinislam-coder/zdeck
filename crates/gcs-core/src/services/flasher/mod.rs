//! Firmware flasher for PX4/ArduPilot serial bootloaders.
//!
//! * `firmware` — `.apj` / `.px4` package parser (board ID, base64+zlib image)
//! * `crc`      — the bootloader's CRC32 variant
//! * `protocol` — sync / identify / erase / program / CRC / boot
//! * `watcher`  — USB re-enumeration watcher (finds the bootloader port after reboot / replug)
//! * `pipeline` — the end-to-end job on its own thread, with progress state
pub mod crc;
pub mod firmware;
pub mod pipeline;
pub mod protocol;
pub mod watcher;

pub use firmware::{Firmware, FirmwareSummary};
pub use pipeline::{FlashHandle, FlashJob, FlashStage, FlashState, PortOpener, PortSource, SystemOpener};
pub use protocol::BoardInfo;
pub use watcher::{PortInfo, PortLister, SystemPorts};

#[derive(Debug, thiserror::Error)]
pub enum FlashError {
    #[error("{0}")]
    Firmware(String),
    #[error("not supported: {0}")]
    Unsupported(String),
    #[error("serial I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("bootloader did not respond ({0})")]
    Timeout(&'static str),
    #[error("unexpected bootloader response: {0}")]
    BadResponse(String),
    #[error("no bootloader found within {0} s — check the USB cable, or replug the board")]
    NoBootloader(u64),
    #[error("WRONG BOARD: firmware is for board ID {firmware}, but the connected board reports ID {board}")]
    BoardMismatch { firmware: u32, board: u32 },
    #[error("firmware ({image} bytes) does not fit the board's flash ({flash} bytes)")]
    TooLarge { image: usize, flash: usize },
    #[error("verification failed: CRC expected 0x{expected:08x}, board reports 0x{got:08x}")]
    VerifyFailed { expected: u32, got: u32 },
    #[error("cancelled")]
    Cancelled,
}
