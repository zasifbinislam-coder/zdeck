//! Byte-stream ports that the OS exposes outside the `serialport` crate.
//!
//! On Android an app can't open `/dev/tty*`: USB serial goes through the USB host API, Bluetooth
//! Classic (SPP) through RFCOMM sockets and BLE through GATT, all in Kotlin. The shell installs a
//! [`PortProvider`] once at startup; its ports then appear in [`super::serial::list_ports`],
//! open through [`super::serial::open`], and take part in auto-baud and one-tap discovery
//! exactly like desktop serial ports.
use super::serial::PortInfo;
use std::io::{self, Read, Write};
use std::sync::OnceLock;

pub type ReadHalf = Box<dyn Read + Send>;
pub type WriteHalf = Box<dyn Write + Send>;

pub trait PortProvider: Send + Sync {
    /// Ports available right now, already classified (kind + human label).
    fn list(&self) -> Vec<PortInfo>;
    /// True if `name` belongs to this provider (e.g. a `usb:` / `bt:` / `ble:` prefix).
    fn handles(&self, name: &str) -> bool;
    /// Opens the port. The reader must time out (`ErrorKind::TimedOut`) within ~250 ms when no
    /// data arrives, and fail with `BrokenPipe` once the port is gone.
    fn open(&self, name: &str, baud: u32) -> io::Result<(ReadHalf, WriteHalf)>;
}

static PROVIDER: OnceLock<Box<dyn PortProvider>> = OnceLock::new();

/// Installs the platform's port provider. Only the first call has an effect.
pub fn install(p: Box<dyn PortProvider>) {
    if PROVIDER.set(p).is_err() {
        log::warn!("port provider already installed");
    }
}

pub fn provider() -> Option<&'static dyn PortProvider> {
    PROVIDER.get().map(|b| b.as_ref())
}

/// The provider's own description of `name`, if it owns that port.
pub fn port_info(name: &str) -> Option<PortInfo> {
    let p = provider()?;
    if !p.handles(name) {
        return None;
    }
    p.list().into_iter().find(|i| i.name == name)
}
