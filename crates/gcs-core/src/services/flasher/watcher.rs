//! Serial port watcher for bootloader re-enumeration.
//!
//! After `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN(3)` the USB device disappears and comes back as the
//! bootloader, often with a different VID/PID and/or port name. A port counts as a candidate when
//! it is new, or when it vanished and came back. If the previous port never visibly vanished
//! (re-enumeration faster than our poll), it becomes a candidate after a grace period.
use serde::Serialize;
use std::collections::HashSet;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct PortInfo {
    pub name: String,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
    pub product: Option<String>,
}

pub trait PortLister: Send + Sync {
    fn list(&self) -> Vec<PortInfo>;
}

/// The OS's serial ports.
pub struct SystemPorts;

impl PortLister for SystemPorts {
    fn list(&self) -> Vec<PortInfo> {
        // Android: the OS has no /dev/tty*; USB serial devices come from the platform provider.
        // Only `usb:` ports can carry a bootloader (never Bluetooth). The provider reports the
        // product string as the label, which is enough to rank "...-BL" bootloaders first.
        if let Some(p) = crate::core::transport::platform::provider() {
            return p
                .list()
                .into_iter()
                .filter(|i| i.name.starts_with("usb:"))
                .map(|i| PortInfo { name: i.name, vid: None, pid: None, product: Some(i.label) })
                .collect();
        }
        let ports = serialport::available_ports().unwrap_or_default();
        let infos = ports
            .into_iter()
            .map(|p| match p.port_type {
                serialport::SerialPortType::UsbPort(u) => {
                    PortInfo { name: p.port_name, vid: Some(u.vid), pid: Some(u.pid), product: u.product }
                }
                _ => PortInfo { name: p.port_name, vid: None, pid: None, product: None },
            })
            .collect();
        dedupe_macos(infos)
    }
}

/// macOS lists every device twice; `/dev/tty.*` blocks on carrier detect, use `/dev/cu.*`.
pub fn dedupe_macos(ports: Vec<PortInfo>) -> Vec<PortInfo> {
    let cu: HashSet<String> = ports.iter().filter_map(|p| p.name.strip_prefix("/dev/cu.").map(str::to_string)).collect();
    ports.into_iter().filter(|p| p.name.strip_prefix("/dev/tty.").is_none_or(|rest| !cu.contains(rest))).collect()
}

/// USB IDs used by common flight-controller bootloaders (for ordering candidates, not filtering).
pub fn looks_like_bootloader(p: &PortInfo) -> bool {
    matches!(
        (p.vid, p.pid),
        (Some(0x26AC), _)              // 3D Robotics / PX4 bootloader
            | (Some(0x1209), Some(0x5741)) // ArduPilot ChibiOS bootloader (pid.codes)
            | (Some(0x2DAE), _)        // CubePilot
            | (Some(0x3162), _)        // Holybro
            | (Some(0x0483), Some(0x5740)) // STM32 virtual COM port
    ) || p.product.as_deref().is_some_and(|s| {
        // e.g. "CubeOrange-BL", "PX4 BL FMU v5.x"
        let s = s.to_ascii_lowercase();
        s.contains("bootloader") || s.ends_with("-bl") || s.contains(" bl ") || s.ends_with(" bl")
    })
}

pub struct PortWatcher {
    known: HashSet<String>,
    previous: Option<String>,
    previous_gone: bool,
}

/// After this long, a previous port that never visibly disappeared is tried anyway.
pub const PREVIOUS_GRACE: Duration = Duration::from_secs(2);

impl PortWatcher {
    /// `before`: ports present when the operation started. `previous`: the vehicle's port (reboot mode).
    pub fn new(before: &[String], previous: Option<String>) -> Self {
        Self { known: before.iter().cloned().collect(), previous, previous_gone: false }
    }

    /// Candidate port names, most likely bootloader first.
    pub fn poll(&mut self, now: &[PortInfo], elapsed: Duration) -> Vec<String> {
        let present: HashSet<&str> = now.iter().map(|p| p.name.as_str()).collect();
        // Anything that vanished is no longer "known": if it comes back, it's a candidate.
        self.known.retain(|n| present.contains(n.as_str()));
        if let Some(prev) = &self.previous {
            if !present.contains(prev.as_str()) {
                self.previous_gone = true;
            }
        }
        let mut cands: Vec<&PortInfo> = now
            .iter()
            .filter(|p| {
                let is_prev = self.previous.as_deref() == Some(p.name.as_str());
                !self.known.contains(&p.name) || (is_prev && (self.previous_gone || elapsed >= PREVIOUS_GRACE))
            })
            .collect();
        cands.sort_by_key(|p| !looks_like_bootloader(p));
        cands.into_iter().map(|p| p.name.clone()).collect()
    }

    pub fn previous_gone(&self) -> bool {
        self.previous_gone
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn port(name: &str, vid: Option<u16>, pid: Option<u16>) -> PortInfo {
        PortInfo { name: name.into(), vid, pid, product: None }
    }

    #[test]
    fn reboot_reenumerates_with_new_name() {
        let mut w = PortWatcher::new(&["/dev/cu.usbmodem1".into(), "/dev/cu.Bluetooth".into()], Some("/dev/cu.usbmodem1".into()));
        let t = Duration::from_millis(300);
        assert!(w.poll(&[port("/dev/cu.usbmodem1", None, None), port("/dev/cu.Bluetooth", None, None)], t).is_empty());
        assert!(w.poll(&[port("/dev/cu.Bluetooth", None, None)], t).is_empty());
        assert!(w.previous_gone());
        let c = w.poll(&[port("/dev/cu.Bluetooth", None, None), port("/dev/cu.usbmodem2", Some(0x1209), Some(0x5741))], t);
        assert_eq!(c, vec!["/dev/cu.usbmodem2"]);
    }

    #[test]
    fn same_name_comes_back() {
        let mut w = PortWatcher::new(&["COM5".into()], Some("COM5".into()));
        let t = Duration::from_millis(100);
        w.poll(&[], t);
        assert_eq!(w.poll(&[port("COM5", None, None)], t), vec!["COM5"]);
    }

    #[test]
    fn fast_reenumeration_grace() {
        let mut w = PortWatcher::new(&["COM5".into(), "COM1".into()], Some("COM5".into()));
        let ports = [port("COM5", None, None), port("COM1", None, None)];
        assert!(w.poll(&ports, Duration::from_millis(500)).is_empty());
        assert_eq!(w.poll(&ports, Duration::from_secs(3)), vec!["COM5"]);
    }

    #[test]
    fn plug_in_mode_prefers_bootloader_ids() {
        let mut w = PortWatcher::new(&["/dev/ttyS0".into()], None);
        let c = w.poll(
            &[port("/dev/ttyS0", None, None), port("/dev/ttyACM1", Some(0x10C4), None), port("/dev/ttyACM0", Some(0x2DAE), Some(0x1016))],
            Duration::ZERO,
        );
        assert_eq!(c, vec!["/dev/ttyACM0", "/dev/ttyACM1"]);
    }

    #[test]
    fn macos_dedupe() {
        let d = dedupe_macos(vec![port("/dev/tty.usbmodem1", None, None), port("/dev/cu.usbmodem1", None, None)]);
        assert_eq!(d, vec![port("/dev/cu.usbmodem1", None, None)]);
    }
}
