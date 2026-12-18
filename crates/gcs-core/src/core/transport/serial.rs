//! Serial ports: USB flight controllers, SiK telemetry radios and Bluetooth Classic (SPP)
//! modules such as HC-05/HC-06. A paired SPP device shows up as an ordinary serial port
//! (`/dev/cu.HC-05-SPPDev`, `COM7`, `/dev/rfcomm0`), so it uses this same path.
use super::stream::StreamConnection;
use mavlink::ardupilotmega::MavMessage;
use mavlink::{MavConnection, MavHeader};
use serde::Serialize;
use serialport::SerialPortType;
use super::platform;
use std::io;
use std::time::{Duration, Instant};

/// Halves are boxed trait objects so desktop serial ports and platform ports (Android USB /
/// Bluetooth, see `platform.rs`) share one connection type.
pub type SerialConn = StreamConnection<platform::ReadHalf, platform::WriteHalf>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum PortKind {
    /// Flight controller on USB (known autopilot USB IDs).
    Autopilot,
    /// USB-serial adapter: SiK radio, FTDI/CP210x cable…
    Radio,
    Bluetooth,
    Other,
}

#[derive(Debug, Clone, Serialize)]
pub struct PortInfo {
    pub name: String,
    pub kind: PortKind,
    /// Human label: "CubeOrange", "HC-05 (Bluetooth)", "SiK radio"…
    pub label: String,
}

/// USB vendor IDs of autopilot boards (ArduPilot/pid.codes, 3DR/PX4, CubePilot, Holybro, STM32 DFU/CDC, NXP).
const AUTOPILOT_VIDS: &[u16] = &[0x1209, 0x26AC, 0x2DAE, 0x3162, 0x0483, 0x1FC9, 0x3185];
/// USB-UART bridges used by telemetry radios (FTDI, Silabs CP210x, CH340, Prolific).
const RADIO_VIDS: &[u16] = &[0x0403, 0x10C4, 0x1A86, 0x067B];

fn looks_bluetooth(name: &str) -> bool {
    let n = name.to_ascii_lowercase();
    if n.starts_with("bt:") || n.starts_with("ble:") {
        return true; // Android platform ports
    }
    ["bluetooth", "rfcomm", "spp", "hc-0", "hc0", "jdy-", "bt-", "-bt"].iter().any(|k| n.contains(k))
}

/// Ports that are never a vehicle (macOS system services).
fn is_noise(name: &str) -> bool {
    let n = name.to_ascii_lowercase();
    n.contains("bluetooth-incoming-port") || n.contains("debug-console") || n.contains("wlan-debug") || n.ends_with("/cu.mals")
}

/// What the OS tells us about a port (decoupled from `serialport`'s feature-gated structs).
#[derive(Debug, Clone)]
pub enum PortHint {
    Usb { vid: u16, product: Option<String> },
    Bluetooth,
    Unknown,
}

impl From<&SerialPortType> for PortHint {
    fn from(t: &SerialPortType) -> Self {
        match t {
            SerialPortType::UsbPort(u) => Self::Usb { vid: u.vid, product: u.product.clone().or_else(|| u.manufacturer.clone()) },
            SerialPortType::BluetoothPort => Self::Bluetooth,
            _ => Self::Unknown,
        }
    }
}

pub fn classify(name: &str, hint: &PortHint) -> PortInfo {
    if matches!(hint, PortHint::Unknown) {
        if let Some(info) = platform::port_info(name) {
            return info;
        }
    }
    let short = name.rsplit('/').next().unwrap_or(name).trim_start_matches("cu.").trim_start_matches("tty.").to_string();
    let (kind, label) = match hint {
        PortHint::Usb { vid, product } => {
            let product = product.clone().unwrap_or_else(|| short.clone());
            if AUTOPILOT_VIDS.contains(vid) {
                (PortKind::Autopilot, product)
            } else if RADIO_VIDS.contains(vid) {
                (PortKind::Radio, format!("{product} (telemetry radio?)"))
            } else {
                (PortKind::Other, product)
            }
        }
        PortHint::Bluetooth => (PortKind::Bluetooth, format!("{short} (Bluetooth)")),
        PortHint::Unknown if looks_bluetooth(name) => (PortKind::Bluetooth, format!("{short} (Bluetooth)")),
        PortHint::Unknown => (PortKind::Other, short),
    };
    PortInfo { name: name.to_string(), kind, label }
}

/// Available ports, best candidates first (autopilot USB, radios, Bluetooth, others).
/// On macOS the `/dev/tty.*` twin of every `/dev/cu.*` port is dropped (cu is the one to open).
pub fn list_ports() -> Vec<PortInfo> {
    let ports = serialport::available_ports().unwrap_or_default();
    let names: Vec<String> = ports.iter().map(|p| p.port_name.clone()).collect();
    let mut out: Vec<PortInfo> = ports
        .iter()
        .filter(|p| !is_noise(&p.port_name))
        .filter(|p| !(p.port_name.starts_with("/dev/tty.") && names.contains(&p.port_name.replacen("/dev/tty.", "/dev/cu.", 1))))
        .map(|p| classify(&p.port_name, &PortHint::from(&p.port_type)))
        .collect();
    if let Some(p) = platform::provider() {
        out.extend(p.list());
    }
    out.sort_by_key(|p| match p.kind {
        PortKind::Autopilot => 0,
        PortKind::Radio => 1,
        PortKind::Bluetooth => 2,
        PortKind::Other => 3,
    });
    out
}

/// Baud rates to try, most likely first for that kind of port.
pub fn bauds_for(kind: PortKind) -> &'static [u32] {
    match kind {
        // USB CDC ignores the baud rate: the first try works.
        PortKind::Autopilot => &[115_200],
        PortKind::Radio => &[57_600, 115_200, 921_600, 230_400, 460_800, 38_400],
        // HC-05/06 ship at 9600 (data mode) / 38400; people usually reconfigure to 57600 or 115200.
        PortKind::Bluetooth => &[57_600, 115_200, 9_600, 38_400, 19_200],
        PortKind::Other => &[115_200, 57_600, 921_600, 230_400, 460_800, 38_400, 9_600],
    }
}

pub fn open(port: &str, baud: u32) -> io::Result<SerialConn> {
    let (r, w) = open_raw(port, baud)?;
    Ok(StreamConnection::new(r, w, Duration::from_millis(500)))
}

/// The port as plain byte streams (no MAVLink framing): radio AT commands, bootloader chatter.
/// Reads time out (`TimedOut`) within about 100-250 ms when nothing arrives.
pub fn open_raw(port: &str, baud: u32) -> io::Result<(platform::ReadHalf, platform::WriteHalf)> {
    if let Some(p) = platform::provider().filter(|p| p.handles(port)) {
        return p.open(port, baud);
    }
    let mut p = serialport::new(port, baud).timeout(Duration::from_millis(100)).open().map_err(to_io)?;
    // Some USB CDC stacks only start sending once DTR is asserted (QGC does the same).
    let _ = p.write_data_terminal_ready(true);
    let w = p.try_clone().map_err(to_io)?;
    Ok((Box::new(p), Box::new(w)))
}

fn to_io(e: serialport::Error) -> io::Error {
    let kind = match e.kind() {
        serialport::ErrorKind::NoDevice => io::ErrorKind::NotFound,
        serialport::ErrorKind::Io(k) => k,
        _ => io::ErrorKind::Other,
    };
    io::Error::new(kind, e.to_string())
}

/// Waits until any valid MAVLink frame arrives (CRC-checked, so random bytes don't count).
/// Returns the header of that frame.
pub fn wait_for_frame(conn: &dyn MavConnection<MavMessage>, within: Duration) -> Option<MavHeader> {
    let end = Instant::now() + within;
    while Instant::now() < end {
        if let Ok((h, _)) = conn.recv() {
            return Some(h);
        }
    }
    None
}

/// Finds the baud rate a port talks MAVLink at. `open` is injectable for tests.
/// Returns the baud and the already-open connection (so the caller doesn't reopen the port).
/// If the port never opened, the error says why (permission, busy, gone) instead of a
/// misleading "no MAVLink".
pub fn auto_baud<C, F>(bauds: &[u32], per_baud: Duration, mut open: F, cancelled: &dyn Fn() -> bool) -> io::Result<(u32, C)>
where
    C: MavConnection<MavMessage>,
    F: FnMut(u32) -> io::Result<C>,
{
    let mut opened = false;
    let mut last_err = None;
    for &b in bauds {
        if cancelled() {
            return Err(io::Error::new(io::ErrorKind::Interrupted, "cancelled"));
        }
        match open(b) {
            Ok(c) => {
                opened = true;
                if wait_for_frame(&c, per_baud).is_some() {
                    return Ok((b, c));
                }
            }
            Err(e) => {
                log::debug!("auto-baud {b}: {e}");
                let gone = e.kind() == io::ErrorKind::NotFound;
                last_err = Some(e);
                if gone {
                    break; // port went away; other bauds won't help
                }
            }
        }
    }
    match (opened, last_err) {
        (false, Some(e)) => Err(io::Error::new(e.kind(), format!("can't open port: {}", friendly(&e)))),
        _ => Err(io::Error::new(io::ErrorKind::TimedOut, "no MAVLink at any baud rate")),
    }
}

fn friendly(e: &io::Error) -> String {
    match e.kind() {
        io::ErrorKind::PermissionDenied if cfg!(target_os = "linux") => {
            "permission denied (add your user to the 'dialout' group, then log in again)".into()
        }
        io::ErrorKind::PermissionDenied => "permission denied".into(),
        io::ErrorKind::NotFound => "device not found (unplugged?)".into(),
        _ if e.to_string().to_ascii_lowercase().contains("busy") => "port is in use by another program".into(),
        _ => e.to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::transport::stream::{encode, ChannelReader};
    use mavlink::ardupilotmega::HEARTBEAT_DATA;
    use mavlink::MavlinkVersion;
    use std::sync::mpsc;

    #[test]
    fn classifies_ports() {
        assert_eq!(classify("/dev/cu.HC-05-SPPDev", &PortHint::Unknown).kind, PortKind::Bluetooth);
        assert_eq!(classify("/dev/rfcomm0", &PortHint::Unknown).kind, PortKind::Bluetooth);
        assert_eq!(classify("COM9", &PortHint::Bluetooth).kind, PortKind::Bluetooth);
        assert_eq!(classify("/dev/ttyS0", &PortHint::Unknown).kind, PortKind::Other);
        let usb = |vid| PortHint::Usb { vid, product: Some("CubeOrange".into()) };
        let cube = classify("/dev/cu.usbmodem1101", &usb(0x2DAE));
        assert_eq!((cube.kind, cube.label.as_str()), (PortKind::Autopilot, "CubeOrange"));
        assert_eq!(classify("/dev/cu.usbserial-A1", &usb(0x0403)).kind, PortKind::Radio);
        assert!(is_noise("/dev/cu.Bluetooth-Incoming-Port"));
    }

    /// A fake port that only produces MAVLink at 57600; at other bauds it yields garbage.
    #[test]
    fn auto_baud_finds_the_right_rate() {
        let open = |baud: u32| -> io::Result<StreamConnection<ChannelReader, Vec<u8>>> {
            let (tx, rx) = mpsc::channel();
            let bytes = if baud == 57_600 {
                encode(MavlinkVersion::V2, MavHeader { system_id: 1, component_id: 1, sequence: 0 }, &MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()))
            } else {
                vec![0xFD, 0x12, 0x88, 0xFE, 0x00, 0x7F, 0xFD, 0xFD, 0x01]
            };
            tx.send(bytes).unwrap();
            std::mem::forget(tx); // keep the stream "open"
            Ok(StreamConnection::new(ChannelReader::new(rx, Duration::from_millis(10)), Vec::new(), Duration::from_millis(50)))
        };
        let found = auto_baud(&[115_200, 9_600, 57_600, 38_400], Duration::from_millis(150), open, &|| false);
        assert_eq!(found.ok().map(|(b, _)| b), Some(57_600));
    }

    #[test]
    fn auto_baud_stops_when_port_disappears() {
        let mut tries = 0;
        let r = auto_baud::<StreamConnection<ChannelReader, Vec<u8>>, _>(
            &[1, 2, 3],
            Duration::from_millis(10),
            |_| {
                tries += 1;
                Err(io::Error::new(io::ErrorKind::NotFound, "gone"))
            },
            &|| false,
        );
        assert_eq!(r.err().unwrap().to_string(), "can't open port: device not found (unplugged?)");
        assert_eq!(tries, 1);
    }
}
