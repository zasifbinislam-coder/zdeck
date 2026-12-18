//! Transports. UDP/TCP use the `mavlink` crate's sockets; serial (USB, Bluetooth Classic SPP)
//! and BLE use our own byte-stream connection (`stream.rs`) with auto-baud and MAVLink 1/2
//! detection.
#[cfg(feature = "ble")]
pub mod ble;
pub mod discovery;
pub mod platform;
pub mod serial;
pub mod stream;

use mavlink::ardupilotmega::MavMessage;
use mavlink::{MavConnection, MavlinkVersion};
use std::io;
use std::sync::Arc;
use std::time::Duration;

pub type Conn = Arc<Box<dyn MavConnection<MavMessage> + Sync + Send>>;

#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum TransportConfig {
    /// `baud: None` => auto-baud (Phase 2: probe 115200/57600/921600/... for a valid MAVLink frame).
    Serial { port: String, baud: Option<u32> },
    /// Listen on a local UDP port (SITL / telemetry bridges / mavlink-router). Default 0.0.0.0:14550.
    Udp { bind: String },
    /// TCP client.
    Tcp { addr: String },
    /// Bluetooth Low Energy UART bridge. `id` comes from a BLE scan; `name` is for display.
    Ble { id: String, #[serde(default)] name: Option<String> },
    /// Replays a recorded `.tlog` as if a vehicle were on the link (`speed` 1 = real time, 0 = as fast as possible).
    Tlog { path: String, #[serde(default = "default_speed")] speed: f32 },
}

fn default_speed() -> f32 {
    1.0
}

impl TransportConfig {
    pub fn udp_default() -> Self {
        Self::Udp { bind: "0.0.0.0:14550".into() }
    }

    pub const DEFAULT_BAUDS: &'static [u32] = &[115_200, 57_600, 921_600, 230_400, 460_800, 38_400];

    /// Connection string understood by `mavlink::connect`.
    pub fn connection_string(&self, baud: u32) -> String {
        match self {
            Self::Serial { port, baud: b } => format!("serial:{}:{}", port, b.unwrap_or(baud)),
            Self::Udp { bind } => format!("udpin:{bind}"),
            Self::Tcp { addr } => format!("tcpout:{addr}"),
            Self::Ble { id, .. } => format!("ble:{id}"),
            Self::Tlog { path, .. } => format!("tlog:{path}"),
        }
    }

    pub fn is_serial(&self) -> bool {
        matches!(self, Self::Serial { .. })
    }

    /// Links that can't carry full-rate telemetry: BLE, slow serial (HC-05 at 9600–38400),
    /// and Bluetooth Classic ports whose UART side is usually ≤57600.
    pub fn is_low_bandwidth(&self) -> bool {
        match self {
            Self::Ble { .. } => true,
            Self::Serial { port, baud } => {
                baud.is_some_and(|b| b < 57_600)
                    || serial::classify(port, &serial::PortHint::Unknown).kind == serial::PortKind::Bluetooth
            }
            _ => false,
        }
    }

    /// Short human description ("Bluetooth HC-05", "USB /dev/cu.usbmodem1", "UDP 0.0.0.0:14550").
    pub fn describe(&self) -> String {
        match self {
            Self::Serial { port, baud } => {
                let info = serial::classify(port, &serial::PortHint::Unknown);
                let b = baud.map(|b| format!(" @ {b}")).unwrap_or_default();
                if info.kind == serial::PortKind::Bluetooth {
                    format!("Bluetooth {}{b}", info.label.trim_end_matches(" (Bluetooth)"))
                } else {
                    format!("Serial {port}{b}")
                }
            }
            Self::Udp { bind } => format!("UDP {bind}"),
            Self::Tcp { addr } => format!("TCP {addr}"),
            Self::Ble { id, name } => format!("Bluetooth LE {}", name.as_deref().unwrap_or(id)),
            Self::Tlog { path, speed } => {
                let file = std::path::Path::new(path).file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_else(|| path.clone());
                format!("Replay {file} ({speed}x)")
            }
        }
    }

    /// Opens the transport. Serial with `baud: None` probes baud rates until MAVLink is heard;
    /// the returned config then carries the baud that worked.
    pub fn open(&self, cancelled: &dyn Fn() -> bool) -> io::Result<(Conn, TransportConfig)> {
        self.open_with_flags(cancelled).map(|(c, t, _)| (c, t))
    }

    /// Like [`open`](Self::open), plus the flags the transport learns while reading (is the peer
    /// a JIYI P2?). Transports that cannot tell return flags that never set.
    pub fn open_with_flags(&self, cancelled: &dyn Fn() -> bool) -> io::Result<(Conn, TransportConfig, Arc<stream::LinkFlags>)> {
        fn wrap<R: io::Read + Send + 'static, W: io::Write + Send + 'static>(c: stream::StreamConnection<R, W>, t: TransportConfig) -> (Conn, TransportConfig, Arc<stream::LinkFlags>) {
            let flags = c.flags();
            (Arc::new(Box::new(c)), t, flags)
        }
        match self {
            Self::Serial { port, baud: Some(b) } => Ok(wrap(serial::open(port, *b)?, self.clone())),
            Self::Serial { port, baud: None } => {
                let kind = serial::list_ports().into_iter().find(|p| &p.name == port).map(|p| p.kind).unwrap_or(serial::PortKind::Other);
                let (b, c) = serial::auto_baud(serial::bauds_for(kind), Duration::from_millis(1500), |b| serial::open(port, b), cancelled)
                    .map_err(|e| io::Error::new(e.kind(), format!("{port}: {e}")))?;
                log::info!("{port}: MAVLink at {b} baud");
                Ok(wrap(c, Self::Serial { port: port.clone(), baud: Some(b) }))
            }
            // Platform BLE (Android): the id is a provider port name such as `ble:AA:BB:…`.
            Self::Ble { id, .. } if platform::provider().is_some_and(|p| p.handles(id)) => Ok(wrap(serial::open(id, 115_200)?, self.clone())),
            #[cfg(feature = "ble")]
            Self::Ble { id, .. } => Ok(wrap(ble::open(id)?, self.clone())),
            Self::Tlog { path, speed } => {
                let reader = crate::core::tlog::TlogReader::open(path, *speed)?;
                Ok(wrap(stream::StreamConnection::new(reader, io::sink(), Duration::from_millis(250)), self.clone()))
            }
            #[cfg(not(feature = "ble"))]
            Self::Ble { .. } => Err(io::Error::new(io::ErrorKind::Unsupported, "Bluetooth LE is not available in this build")),
            _ => {
                let mut c = mavlink::connect::<MavMessage>(&self.connection_string(115_200))?;
                c.set_protocol_version(MavlinkVersion::V2);
                Ok((Arc::new(c), self.clone(), Arc::new(stream::LinkFlags::default())))
            }
        }
    }
}

/// Exponential backoff for reconnects.
#[derive(Debug, Clone)]
pub struct Backoff {
    initial: Duration,
    max: Duration,
    current: Duration,
}

impl Backoff {
    pub fn new(initial: Duration, max: Duration) -> Self {
        Self { initial, max, current: initial }
    }
    pub fn next_delay(&mut self) -> Duration {
        let d = self.current;
        self.current = (self.current * 2).min(self.max);
        d
    }
    pub fn reset(&mut self) {
        self.current = self.initial;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn backoff_doubles_and_caps() {
        let mut b = Backoff::new(Duration::from_millis(500), Duration::from_secs(2));
        assert_eq!(b.next_delay(), Duration::from_millis(500));
        assert_eq!(b.next_delay(), Duration::from_secs(1));
        assert_eq!(b.next_delay(), Duration::from_secs(2));
        assert_eq!(b.next_delay(), Duration::from_secs(2));
        b.reset();
        assert_eq!(b.next_delay(), Duration::from_millis(500));
    }
    #[test]
    fn conn_strings() {
        let s = TransportConfig::Serial { port: "/dev/ttyACM0".into(), baud: Some(57600) };
        assert_eq!(s.connection_string(115200), "serial:/dev/ttyACM0:57600");
        assert_eq!(TransportConfig::udp_default().connection_string(0), "udpin:0.0.0.0:14550");
    }
    #[test]
    fn bandwidth_classes() {
        let ser = |port: &str, baud| TransportConfig::Serial { port: port.into(), baud };
        assert!(TransportConfig::Ble { id: "x".into(), name: None }.is_low_bandwidth());
        assert!(ser("/dev/cu.HC-05-SPPDev", None).is_low_bandwidth());
        assert!(ser("/dev/ttyUSB0", Some(9600)).is_low_bandwidth());
        assert!(!ser("/dev/ttyUSB0", Some(57600)).is_low_bandwidth());
        assert!(!TransportConfig::udp_default().is_low_bandwidth());
        assert_eq!(ser("/dev/cu.HC-05-SPPDev", Some(57600)).describe(), "Bluetooth HC-05-SPPDev @ 57600");
        let json = r#"{"kind":"ble","id":"AA:BB"}"#;
        assert_eq!(serde_json::from_str::<TransportConfig>(json).unwrap(), TransportConfig::Ble { id: "AA:BB".into(), name: None });
    }
}
