//! Bluetooth Low Energy transport (feature `ble`).
//!
//! BLE has no standard serial profile, so we look for the "BLE-UART" GATT layouts used by
//! telemetry bridges, in this order:
//! * Nordic UART Service (ESP32 bridges, mLRS, many DIY boards)
//! * HM-10 / HC-08 / JDY-08 / CC254x: service FFE0, one characteristic FFE1 (notify + write)
//! * Microchip / ISSC transparent UART (RN4870/BM70)
//! * anything else that has a notify characteristic and a writable one in the same service.
//!
//! Notifications are pushed into a `ChannelReader`, writes are split to the negotiated MTU
//! (20 bytes when unknown) by a writer task. Everything async runs on one private tokio
//! runtime; the link thread only sees blocking `Read`/`Write`.
//!
//! Throughput is low (roughly 2–10 KB/s), so `TransportConfig::is_low_bandwidth` asks the
//! telemetry service for reduced stream rates.
use super::stream::{ChannelReader, StreamConnection};
use serde::Serialize;
use std::io::{self, ErrorKind, Write};
use std::sync::OnceLock;
use std::time::Duration;
use uuid::Uuid;

pub type BleConn = StreamConnection<ChannelReader, BleWriter>;

const fn u16_uuid(short: u16) -> Uuid {
    // Bluetooth base UUID 0000xxxx-0000-1000-8000-00805F9B34FB
    Uuid::from_u128(0x0000_0000_0000_1000_8000_0080_5F9B_34FB | ((short as u128) << 96))
}

/// (name, service, notify/TX characteristic, write/RX characteristic)
const PROFILES: &[(&str, Uuid, Uuid, Uuid)] = &[
    (
        "Nordic UART",
        Uuid::from_u128(0x6E400001_B5A3_F393_E0A9_E50E24DCCA9E),
        Uuid::from_u128(0x6E400003_B5A3_F393_E0A9_E50E24DCCA9E),
        Uuid::from_u128(0x6E400002_B5A3_F393_E0A9_E50E24DCCA9E),
    ),
    ("HM-10", u16_uuid(0xFFE0), u16_uuid(0xFFE1), u16_uuid(0xFFE1)),
    (
        "Microchip UART",
        Uuid::from_u128(0x49535343_FE7D_4AE5_8FA9_9FAFD205E455),
        Uuid::from_u128(0x49535343_1E4D_4BD9_BA61_23C647249616),
        Uuid::from_u128(0x49535343_8841_43F4_A8D4_ECBE34729BB3),
    ),
];

/// Standard GATT services that are never a data pipe (GAP, GATT, device info, battery, DFU…).
const NOT_UART: &[u16] = &[0x1800, 0x1801, 0x180A, 0x180F, 0xFE59, 0x1812];

#[derive(Debug, Clone, Serialize)]
pub struct BleDevice {
    /// Platform peripheral id (a UUID on macOS/iOS, the MAC address elsewhere). Pass back to connect.
    pub id: String,
    pub name: String,
    pub rssi: Option<i16>,
    /// Advertises a known UART service, or its name looks like a telemetry bridge.
    pub likely: bool,
}

/// Plain description of a GATT characteristic (decoupled from btleplug for testing).
#[derive(Debug, Clone)]
pub struct CharDesc {
    pub uuid: Uuid,
    pub service: Uuid,
    pub notify: bool,
    pub write: bool,
    pub write_no_rsp: bool,
}

/// Picks (notify, write) characteristic indices for the UART pipe.
pub fn pick_uart(chars: &[CharDesc]) -> Option<(usize, usize, &'static str)> {
    let find = |svc: Uuid, ch: Uuid| chars.iter().position(|c| c.service == svc && c.uuid == ch);
    for &(name, svc, tx, rx) in PROFILES {
        if let (Some(n), Some(w)) = (find(svc, tx), find(svc, rx)) {
            if chars[n].notify && (chars[w].write || chars[w].write_no_rsp) {
                return Some((n, w, name));
            }
        }
    }
    let standard = |u: &Uuid| NOT_UART.iter().any(|s| u16_uuid(*s) == *u);
    for (n, c) in chars.iter().enumerate() {
        if !c.notify || standard(&c.service) {
            continue;
        }
        // Prefer write-without-response (faster), same service as the notify characteristic.
        let same = |w: &&CharDesc| w.service == c.service;
        let w = chars
            .iter()
            .position(|w| same(&w) && w.write_no_rsp)
            .or_else(|| chars.iter().position(|w| same(&w) && w.write));
        if let Some(w) = w {
            return Some((n, w, "generic"));
        }
    }
    None
}

pub fn looks_like_telemetry(name: &str, services: &[Uuid]) -> bool {
    if services.iter().any(|s| PROFILES.iter().any(|p| p.1 == *s)) {
        return true;
    }
    let n = name.to_ascii_lowercase();
    ["mlrs", "elrs", "expresslrs", "mavlink", "mav", "hm-10", "hm10", "hc-08", "jdy", "esp32", "drone", "telem", "uart", "ble-serial"]
        .iter()
        .any(|k| n.contains(k))
}

fn runtime() -> io::Result<&'static tokio::runtime::Runtime> {
    static RT: OnceLock<tokio::runtime::Runtime> = OnceLock::new();
    if let Some(rt) = RT.get() {
        return Ok(rt);
    }
    let rt = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(2)
        .thread_name("gcs-ble")
        .enable_all()
        .build()?;
    Ok(RT.get_or_init(|| rt))
}

fn ble_err(e: impl std::fmt::Display) -> io::Error {
    io::Error::other(format!("bluetooth: {e}"))
}

mod imp {
    use super::*;
    use btleplug::api::{Central, CharPropFlags, Manager as _, Peripheral as _, ScanFilter, WriteType};
    use btleplug::platform::{Adapter, Manager, Peripheral};
    use futures::StreamExt;

    pub async fn adapter() -> io::Result<Adapter> {
        let m = Manager::new().await.map_err(ble_err)?;
        m.adapters()
            .await
            .map_err(ble_err)?
            .into_iter()
            .next()
            .ok_or_else(|| io::Error::new(ErrorKind::NotFound, "no Bluetooth adapter (is Bluetooth on, and allowed for this app?)"))
    }

    async fn describe(p: &Peripheral) -> Option<BleDevice> {
        let props = p.properties().await.ok().flatten()?;
        let name = props.local_name.or(props.advertisement_name)?;
        Some(BleDevice { id: p.id().to_string(), likely: looks_like_telemetry(&name, &props.services), name, rssi: props.rssi })
    }

    pub async fn scan(dur: Duration) -> io::Result<Vec<BleDevice>> {
        let a = adapter().await?;
        a.start_scan(ScanFilter::default()).await.map_err(ble_err)?;
        tokio::time::sleep(dur).await;
        let _ = a.stop_scan().await;
        let mut out = Vec::new();
        for p in a.peripherals().await.map_err(ble_err)? {
            if let Some(d) = describe(&p).await {
                out.push(d);
            }
        }
        out.sort_by_key(|d| (!d.likely, -(d.rssi.unwrap_or(-127) as i32)));
        Ok(out)
    }

    async fn find(a: &Adapter, id: &str, within: Duration) -> io::Result<Peripheral> {
        let lookup = || async {
            a.peripherals().await.ok().and_then(|v| v.into_iter().find(|p| p.id().to_string() == id))
        };
        if let Some(p) = lookup().await {
            return Ok(p);
        }
        a.start_scan(ScanFilter::default()).await.map_err(ble_err)?;
        let end = tokio::time::Instant::now() + within;
        let found = loop {
            if let Some(p) = lookup().await {
                break Some(p);
            }
            if tokio::time::Instant::now() >= end {
                break None;
            }
            tokio::time::sleep(Duration::from_millis(250)).await;
        };
        let _ = a.stop_scan().await;
        found.ok_or_else(|| io::Error::new(ErrorKind::NotFound, "Bluetooth device not found (out of range or powered off?)"))
    }

    pub async fn open(id: &str) -> io::Result<BleConn> {
        let a = adapter().await?;
        let p = find(&a, id, Duration::from_secs(8)).await?;
        if !p.is_connected().await.unwrap_or(false) {
            tokio::time::timeout(Duration::from_secs(10), p.connect())
                .await
                .map_err(|_| io::Error::new(ErrorKind::TimedOut, "Bluetooth connect timed out"))?
                .map_err(ble_err)?;
        }
        p.discover_services().await.map_err(ble_err)?;
        let chars: Vec<_> = p.characteristics().into_iter().collect();
        let desc: Vec<CharDesc> = chars
            .iter()
            .map(|c| CharDesc {
                uuid: c.uuid,
                service: c.service_uuid,
                notify: c.properties.intersects(CharPropFlags::NOTIFY | CharPropFlags::INDICATE),
                write: c.properties.contains(CharPropFlags::WRITE),
                write_no_rsp: c.properties.contains(CharPropFlags::WRITE_WITHOUT_RESPONSE),
            })
            .collect();
        let Some((n, w, profile)) = pick_uart(&desc) else {
            let _ = p.disconnect().await;
            return Err(io::Error::new(ErrorKind::Unsupported, "this Bluetooth device has no serial (UART) service"));
        };
        let (notify, write) = (chars[n].clone(), chars[w].clone());
        let wtype = if desc[w].write_no_rsp { WriteType::WithoutResponse } else { WriteType::WithResponse };
        // ATT payload = MTU − 3. Unknown/default MTU (23) → 20 bytes, which every module accepts.
        let chunk = (p.mtu() as usize).saturating_sub(3).clamp(20, 244);
        log::info!("BLE {id}: {profile} profile, chunk {chunk} B, {wtype:?}");

        p.subscribe(&notify).await.map_err(ble_err)?;
        let mut stream = p.notifications().await.map_err(ble_err)?;
        let (rx_tx, rx_rx) = std::sync::mpsc::channel::<Vec<u8>>();
        let notify_uuid = notify.uuid;
        tokio::spawn(async move {
            while let Some(n) = stream.next().await {
                if n.uuid == notify_uuid && rx_tx.send(n.value).is_err() {
                    break; // connection dropped by the link
                }
            }
            // Stream ended: the peripheral disconnected. Dropping rx_tx makes reads fail with BrokenPipe.
        });

        let (tx_tx, mut tx_rx) = tokio::sync::mpsc::unbounded_channel::<Vec<u8>>();
        let wp = p.clone();
        tokio::spawn(async move {
            while let Some(frame) = tx_rx.recv().await {
                for part in frame.chunks(chunk) {
                    if let Err(e) = wp.write(&write, part, wtype).await {
                        log::warn!("BLE write: {e}");
                        break;
                    }
                }
            }
            // Writer dropped = link closed this connection: release the peripheral.
            let _ = wp.disconnect().await;
        });

        Ok(StreamConnection::new(ChannelReader::new(rx_rx, Duration::from_millis(100)), BleWriter { tx: tx_tx }, Duration::from_millis(500)))
    }
}

/// Write half: hands whole frames to the async writer task (which splits them to the MTU).
pub struct BleWriter {
    tx: tokio::sync::mpsc::UnboundedSender<Vec<u8>>,
}

impl Write for BleWriter {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.tx.send(buf.to_vec()).map_err(|_| io::Error::new(ErrorKind::BrokenPipe, "Bluetooth link closed"))?;
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Runs a future to completion from blocking code. Always on a fresh OS thread: callers may
/// themselves be inside a tokio runtime (Tauri commands), where `block_on` would panic.
fn block<T: Send>(f: impl std::future::Future<Output = io::Result<T>> + Send) -> io::Result<T> {
    let rt = runtime()?;
    std::thread::scope(|s| s.spawn(|| rt.block_on(f)).join()).map_err(|_| ble_err("worker panicked"))?
}

/// Scans for nearby BLE devices for `dur`, likely telemetry bridges first.
pub fn scan(dur: Duration) -> io::Result<Vec<BleDevice>> {
    block(imp::scan(dur))
}

/// Connects to the device with this id and opens its UART pipe.
pub fn open(id: &str) -> io::Result<BleConn> {
    block(imp::open(id))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c(svc: Uuid, uuid: Uuid, notify: bool, write: bool, nr: bool) -> CharDesc {
        CharDesc { uuid, service: svc, notify, write, write_no_rsp: nr }
    }

    #[test]
    fn nordic_uart_is_found() {
        let (svc, tx, rx) = (PROFILES[0].1, PROFILES[0].2, PROFILES[0].3);
        let chars = vec![c(u16_uuid(0x180F), u16_uuid(0x2A19), true, false, false), c(svc, rx, false, true, true), c(svc, tx, true, false, false)];
        assert_eq!(pick_uart(&chars), Some((2, 1, "Nordic UART")));
    }

    #[test]
    fn hm10_single_characteristic() {
        let chars = vec![c(u16_uuid(0xFFE0), u16_uuid(0xFFE1), true, false, true)];
        assert_eq!(pick_uart(&chars), Some((0, 0, "HM-10")));
    }

    #[test]
    fn generic_fallback_skips_battery_service() {
        let custom = Uuid::from_u128(0x1234);
        let chars = vec![
            c(u16_uuid(0x180F), u16_uuid(0x2A19), true, false, false), // battery level notify
            c(custom, Uuid::from_u128(1), true, false, false),
            c(custom, Uuid::from_u128(2), false, true, false),
            c(custom, Uuid::from_u128(3), false, false, true),
        ];
        assert_eq!(pick_uart(&chars), Some((1, 3, "generic")));
        assert_eq!(pick_uart(&chars[..1]), None);
    }

    #[test]
    fn short_uuid_expansion() {
        assert_eq!(u16_uuid(0xFFE0).to_string(), "0000ffe0-0000-1000-8000-00805f9b34fb");
        assert!(looks_like_telemetry("mLRS-BLE", &[]));
        assert!(looks_like_telemetry("Thing", &[PROFILES[0].1]));
        assert!(!looks_like_telemetry("JBL Flip 5", &[]));
    }
}
