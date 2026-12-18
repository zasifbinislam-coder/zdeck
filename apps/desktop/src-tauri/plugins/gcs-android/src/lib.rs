//! Android and iOS glue for the GCS, called from Rust only (no webview commands).
//! iOS implements the same commands in Swift (`ios/`): screen-on, TTS, BLE UART ports, files,
//! HLS/MP4 video. USB serial and Bluetooth Classic do not exist on iOS.
//!
//! * screen-on while a vehicle is connected (`FLAG_KEEP_SCREEN_ON`)
//! * text-to-speech (Android `TextToSpeech`)
//! * `content://` files from the system file picker (read / write / display name)
//! * byte-stream ports: USB serial (`usb:`), Bluetooth Classic SPP (`bt:`), BLE UART (`ble:`)
//!
//! Plugin commands run on the Android main thread, so the Kotlin side never blocks there:
//! slow work goes to background threads, and received port data is pushed to Rust through a
//! [`tauri::ipc::Channel`] straight from the reader thread.
//!
//! On other platforms everything returns `Unsupported`, so callers don't need `cfg`s.
use serde::{Deserialize, Serialize};
#[cfg(not(any(target_os = "android", target_os = "ios")))]
use std::io;
use tauri::plugin::{Builder, TauriPlugin};
use tauri::{Manager, Runtime};

#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PortEntry {
    /// `usb:<device name>`, `bt:<MAC>` or `ble:<MAC>`.
    pub name: String,
    /// Product / device name as Android reports it.
    pub label: String,
    /// "usb" | "bt" | "ble"
    pub kind: String,
    /// USB vendor id (USB only).
    #[serde(default)]
    pub vid: Option<u16>,
    /// BLE: advertises a known UART service or has a telemetry-like name.
    #[serde(default)]
    pub likely: bool,
    #[serde(default)]
    pub rssi: Option<i16>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct PortList {
    pub ports: Vec<PortEntry>,
    /// False when Bluetooth permission hasn't been granted (Bluetooth ports are then missing).
    #[serde(default)]
    pub bluetooth_allowed: bool,
    /// False when the phone has no Bluetooth or it is switched off.
    #[serde(default)]
    pub bluetooth_on: bool,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct VideoStatus {
    /// "idle" | "connecting" | "playing" | "ended" | "error"
    pub state: String,
    pub error: Option<String>,
    pub width: u32,
    pub height: u32,
}

#[derive(Debug, Clone, Deserialize)]
pub struct UriFile {
    /// Base64 contents.
    pub data: String,
    /// Display name ("mission.waypoints"), when the provider knows it.
    pub name: Option<String>,
}

#[cfg(not(any(target_os = "android", target_os = "ios")))]
fn unsupported<T>() -> io::Result<T> {
    Err(io::Error::new(io::ErrorKind::Unsupported, "only available on Android"))
}

#[cfg(any(target_os = "android", target_os = "ios"))]
mod native;

#[cfg(target_os = "ios")]
tauri::ios_plugin_binding!(init_plugin_gcs_android);

/// Access to the plugin: `app.state::<GcsAndroid<R>>()`.
pub struct GcsAndroid<R: Runtime> {
    #[cfg(any(target_os = "android", target_os = "ios"))]
    handle: tauri::plugin::PluginHandle<R>,
    #[cfg(not(any(target_os = "android", target_os = "ios")))]
    _r: std::marker::PhantomData<fn() -> R>,
}

impl<R: Runtime> Clone for GcsAndroid<R> {
    fn clone(&self) -> Self {
        Self {
            #[cfg(any(target_os = "android", target_os = "ios"))]
            handle: self.handle.clone(),
            #[cfg(not(any(target_os = "android", target_os = "ios")))]
            _r: std::marker::PhantomData,
        }
    }
}

#[cfg(not(any(target_os = "android", target_os = "ios")))]
impl<R: Runtime> GcsAndroid<R> {
    pub fn keep_screen_on(&self, _on: bool) -> io::Result<()> {
        unsupported()
    }
    pub fn speak(&self, _text: &str) -> io::Result<()> {
        unsupported()
    }
    pub fn read_uri(&self, _uri: &str) -> io::Result<(Vec<u8>, Option<String>)> {
        unsupported()
    }
    pub fn write_uri(&self, _uri: &str, _data: &[u8]) -> io::Result<()> {
        unsupported()
    }
    pub fn uri_name(&self, _uri: &str) -> io::Result<Option<String>> {
        unsupported()
    }
    pub fn request_bluetooth(&self) -> io::Result<bool> {
        unsupported()
    }
    pub fn list_ports(&self) -> io::Result<PortList> {
        unsupported()
    }
    pub fn ble_scan(&self, _ms: u32) -> io::Result<Vec<PortEntry>> {
        unsupported()
    }
    pub fn open_port(&self, _name: &str, _baud: u32) -> io::Result<(Box<dyn io::Read + Send>, Box<dyn io::Write + Send>)> {
        unsupported()
    }
    pub fn video_show(&self, _url: &str, _rect: [i32; 4], _tcp: bool, _behind: bool) -> io::Result<()> {
        unsupported()
    }
    pub fn video_hide(&self) -> io::Result<()> {
        unsupported()
    }
    pub fn video_status(&self) -> io::Result<VideoStatus> {
        unsupported()
    }
}

pub fn init<R: Runtime>() -> TauriPlugin<R> {
    Builder::new("gcs-android")
        .setup(|app, _api| {
            #[cfg(target_os = "android")]
            let state = GcsAndroid { handle: _api.register_android_plugin("dev.gcs.android", "GcsPlugin")? };
            #[cfg(target_os = "ios")]
            let state = GcsAndroid { handle: _api.register_ios_plugin(init_plugin_gcs_android)? };
            #[cfg(not(any(target_os = "android", target_os = "ios")))]
            let state = GcsAndroid::<R> { _r: std::marker::PhantomData };
            app.manage(state);
            Ok(())
        })
        .build()
}
