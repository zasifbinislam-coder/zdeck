//! Android glue: wires the gcs-android Kotlin plugin into gcs-core and the commands.
//!
//! Never call into the plugin from the Android main thread (e.g. `setup`): plugin commands are
//! dispatched to that thread and a blocking call from it would deadlock. Tauri commands are
//! `async` here, so they run on the worker pool.
use gcs_core::core::transport::platform::{self, PortProvider, ReadHalf, WriteHalf};
use gcs_core::core::transport::serial::{classify, PortHint, PortInfo, PortKind};
use std::io;
use std::sync::OnceLock;
use tauri::{AppHandle, Manager, Wry};
use tauri_plugin_gcs_android::GcsAndroid;

static PLUGIN: OnceLock<GcsAndroid<Wry>> = OnceLock::new();

fn plugin() -> io::Result<&'static GcsAndroid<Wry>> {
    PLUGIN.get().ok_or_else(|| io::Error::other("Android plugin not initialized"))
}

/// Call from `setup` (after the plugin is registered). Does not call into Kotlin.
pub fn init(app: &AppHandle) {
    if let Some(p) = app.try_state::<GcsAndroid<Wry>>() {
        let _ = PLUGIN.set(p.inner().clone());
        platform::install(Box::new(AndroidPorts));
    }
}

/// Keeps the screen on while a vehicle is connected; released on drop.
pub struct ScreenOn;

impl ScreenOn {
    pub fn acquire() -> Option<Self> {
        match plugin().and_then(|p| p.keep_screen_on(true)) {
            Ok(()) => Some(Self),
            Err(e) => {
                log::warn!("can't keep the screen on: {e}");
                None
            }
        }
    }
}

impl Drop for ScreenOn {
    fn drop(&mut self) {
        if let Ok(p) = plugin() {
            let _ = p.keep_screen_on(false);
        }
    }
}

pub fn speak(text: &str) -> io::Result<()> {
    plugin()?.speak(text)
}

pub fn request_bluetooth() -> io::Result<bool> {
    plugin()?.request_bluetooth()
}

pub fn ble_scan(ms: u32) -> io::Result<Vec<tauri_plugin_gcs_android::PortEntry>> {
    plugin()?.ble_scan(ms)
}

pub fn video_show(url: &str, rect: [i32; 4], tcp: bool, behind: bool) -> io::Result<()> {
    plugin()?.video_show(url, rect, tcp, behind)
}

pub fn video_hide() -> io::Result<()> {
    plugin()?.video_hide()
}

pub fn video_status() -> io::Result<tauri_plugin_gcs_android::VideoStatus> {
    plugin()?.video_status()
}

/// `content://` URIs from the system file picker.
pub fn read_uri(uri: &str) -> io::Result<(Vec<u8>, Option<String>)> {
    plugin()?.read_uri(uri)
}

pub fn write_uri(uri: &str, data: &[u8]) -> io::Result<()> {
    plugin()?.write_uri(uri, data)
}

pub fn uri_name(uri: &str) -> io::Result<Option<String>> {
    plugin()?.uri_name(uri)
}

/// USB serial (`usb:`), Bluetooth Classic SPP (`bt:`) and BLE UART (`ble:`) as gcs-core ports.
struct AndroidPorts;

impl PortProvider for AndroidPorts {
    fn list(&self) -> Vec<PortInfo> {
        let list = match plugin().and_then(|p| p.list_ports()) {
            Ok(l) => l,
            Err(e) => {
                log::warn!("listing Android ports failed: {e}");
                return Vec::new();
            }
        };
        let mut out: Vec<PortInfo> = list
            .ports
            .into_iter()
            .map(|e| {
                // Unlikely Bluetooth devices (headphones…) stay selectable by hand but are
                // `Other`, which one-tap connect skips so it never tries to pair with them.
                let bt_kind = if e.likely { PortKind::Bluetooth } else { PortKind::Other };
                match e.kind.as_str() {
                    // An unknown USB-serial adapter on a phone is almost certainly the radio.
                    "usb" => {
                        let mut i = classify(&e.name, &PortHint::Usb { vid: e.vid.unwrap_or(0), product: Some(e.label) });
                        if i.kind == PortKind::Other {
                            i.kind = PortKind::Radio;
                        }
                        i
                    }
                    "ble" => PortInfo { name: e.name, kind: bt_kind, label: format!("{} (Bluetooth LE)", e.label) },
                    _ => PortInfo { name: e.name, kind: bt_kind, label: format!("{} (Bluetooth)", e.label) },
                }
            })
            .collect();
        out.sort_by_key(|p| match p.kind {
            PortKind::Autopilot => 0,
            PortKind::Radio => 1,
            PortKind::Bluetooth => 2,
            PortKind::Other => 3,
        });
        out
    }

    fn handles(&self, name: &str) -> bool {
        name.starts_with("usb:") || name.starts_with("bt:") || name.starts_with("ble:")
    }

    fn open(&self, name: &str, baud: u32) -> io::Result<(ReadHalf, WriteHalf)> {
        plugin()?.open_port(name, baud)
    }
}
