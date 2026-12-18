use super::{GcsAndroid, PortEntry, PortList, UriFile, VideoStatus};
use base64::engine::general_purpose::STANDARD as B64;
use base64::Engine;
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::io::{self, ErrorKind, Read, Write};
use std::sync::mpsc;
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tauri::ipc::{Channel, InvokeResponseBody};
use tauri::plugin::PluginHandle;
use tauri::Runtime;

fn call<R: Runtime, T: DeserializeOwned>(h: &PluginHandle<R>, cmd: &str, args: impl Serialize) -> io::Result<T> {
    h.run_mobile_plugin(cmd, args).map_err(|e| io::Error::other(e.to_string()))
}

#[derive(Deserialize)]
struct Empty {}

#[derive(Deserialize)]
struct Granted {
    granted: bool,
}

#[derive(Deserialize)]
struct Name {
    name: Option<String>,
}

#[derive(Deserialize)]
struct Opened {
    id: i32,
}

#[derive(Deserialize)]
struct Scan {
    devices: Vec<PortEntry>,
}

/// One message from the Kotlin reader thread.
#[derive(Deserialize)]
struct PortEvent {
    #[serde(default)]
    d: Option<String>,
    #[serde(default)]
    closed: bool,
    #[serde(default)]
    error: Option<String>,
}

impl<R: Runtime> GcsAndroid<R> {
    pub fn keep_screen_on(&self, on: bool) -> io::Result<()> {
        call::<_, Empty>(&self.handle, "keepScreenOn", json!({ "on": on })).map(|_| ())
    }

    pub fn speak(&self, text: &str) -> io::Result<()> {
        call::<_, Empty>(&self.handle, "speak", json!({ "text": text })).map(|_| ())
    }

    pub fn read_uri(&self, uri: &str) -> io::Result<(Vec<u8>, Option<String>)> {
        let f: UriFile = call(&self.handle, "readUri", json!({ "uri": uri }))?;
        let bytes = B64.decode(f.data).map_err(|e| io::Error::new(ErrorKind::InvalidData, e))?;
        Ok((bytes, f.name))
    }

    pub fn write_uri(&self, uri: &str, data: &[u8]) -> io::Result<()> {
        call::<_, Empty>(&self.handle, "writeUri", json!({ "uri": uri, "data": B64.encode(data) })).map(|_| ())
    }

    pub fn uri_name(&self, uri: &str) -> io::Result<Option<String>> {
        call::<_, Name>(&self.handle, "uriName", json!({ "uri": uri })).map(|n| n.name)
    }

    /// Asks for Bluetooth permission if needed (shows the system dialog). Blocks until answered.
    pub fn request_bluetooth(&self) -> io::Result<bool> {
        call::<_, Granted>(&self.handle, "requestBluetooth", json!({})).map(|g| g.granted)
    }

    pub fn list_ports(&self) -> io::Result<PortList> {
        call(&self.handle, "listPorts", json!({}))
    }

    /// Scans for BLE devices for `ms` milliseconds (results are also cached for `list_ports`).
    pub fn ble_scan(&self, ms: u32) -> io::Result<Vec<PortEntry>> {
        call::<_, Scan>(&self.handle, "bleScan", json!({ "ms": ms })).map(|s| s.devices)
    }

    /// Plays `url` (RTSP / HLS / progressive) in a native view over the webview. `rect` is
    /// `[x, y, width, height]` in window pixels.
    pub fn video_show(&self, url: &str, rect: [i32; 4], tcp: bool, behind: bool) -> io::Result<()> {
        call::<_, Empty>(&self.handle, "videoShow", json!({ "url": url, "x": rect[0], "y": rect[1], "w": rect[2], "h": rect[3], "tcp": tcp, "behind": behind })).map(|_| ())
    }

    pub fn video_hide(&self) -> io::Result<()> {
        call::<_, Empty>(&self.handle, "videoHide", json!({})).map(|_| ())
    }

    pub fn video_status(&self) -> io::Result<VideoStatus> {
        call(&self.handle, "videoStatus", json!({}))
    }

    /// Opens a port; returns reader/writer halves for a MAVLink byte stream.
    pub fn open_port(&self, name: &str, baud: u32) -> io::Result<(Box<dyn Read + Send>, Box<dyn Write + Send>)> {
        let (tx, rx) = mpsc::channel::<Vec<u8>>();
        // Dropping the sender ends the reader with BrokenPipe once the port closes.
        let tx = Arc::new(Mutex::new(Some(tx)));
        let tx2 = tx.clone();
        let channel: Channel<serde_json::Value> = Channel::new(move |body| {
            let InvokeResponseBody::Json(s) = body else { return Ok(()) };
            let Ok(ev) = serde_json::from_str::<PortEvent>(&s) else { return Ok(()) };
            let mut guard = tx2.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(d) = ev.d {
                if let (Some(tx), Ok(bytes)) = (guard.as_ref(), B64.decode(d)) {
                    let _ = tx.send(bytes);
                }
            }
            if ev.closed {
                if let Some(e) = ev.error {
                    log::warn!("port closed: {e}");
                }
                *guard = None;
            }
            Ok(())
        });
        let opened: Opened = call(&self.handle, "portOpen", json!({ "name": name, "baud": baud, "onData": channel }))?;
        let reader = PortReader { rx, pending: Vec::new(), pos: 0 };
        let writer = PortWriter { handle: self.handle.clone(), id: opened.id, _tx: tx };
        Ok((Box::new(reader), Box::new(writer)))
    }
}

struct PortReader {
    rx: mpsc::Receiver<Vec<u8>>,
    pending: Vec<u8>,
    pos: usize,
}

impl Read for PortReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        while self.pos >= self.pending.len() {
            match self.rx.recv_timeout(Duration::from_millis(150)) {
                Ok(chunk) => {
                    self.pending = chunk;
                    self.pos = 0;
                }
                Err(mpsc::RecvTimeoutError::Timeout) => return Err(io::Error::new(ErrorKind::TimedOut, "no data")),
                Err(mpsc::RecvTimeoutError::Disconnected) => return Err(io::Error::new(ErrorKind::BrokenPipe, "port closed")),
            }
        }
        let n = buf.len().min(self.pending.len() - self.pos);
        buf[..n].copy_from_slice(&self.pending[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

struct PortWriter<R: Runtime> {
    handle: PluginHandle<R>,
    id: i32,
    /// Keeps the data sender's slot alive as long as the port is open.
    _tx: Arc<Mutex<Option<mpsc::Sender<Vec<u8>>>>>,
}

impl<R: Runtime> Write for PortWriter<R> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        // Kotlin queues the bytes on the port's writer thread and answers at once.
        call::<_, Empty>(&self.handle, "portWrite", json!({ "id": self.id, "data": B64.encode(buf) }))
            .map_err(|e| io::Error::new(ErrorKind::BrokenPipe, e.to_string()))?;
        Ok(buf.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl<R: Runtime> Drop for PortWriter<R> {
    fn drop(&mut self) {
        let _ = call::<_, Empty>(&self.handle, "portClose", json!({ "id": self.id }));
    }
}
