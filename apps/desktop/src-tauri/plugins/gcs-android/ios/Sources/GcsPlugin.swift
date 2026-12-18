import AVFoundation
import Tauri
import UIKit
import WebKit

struct OnArgs: Decodable { let on: Bool }
struct TextArgs: Decodable { let text: String }
struct MsArgs: Decodable { let ms: Int? }
struct OpenArgs: Decodable {
  let name: String
  let baud: Int?
  let onData: Channel
}
struct WriteArgs: Decodable {
  let id: Int
  let data: String
}
struct IdArgs: Decodable { let id: Int }
struct VideoArgs: Decodable {
  let url: String
  let x: Double
  let y: Double
  let w: Double
  let h: Double
  let behind: Bool?
}
struct UriArgs: Decodable { let uri: String }
struct UriWriteArgs: Decodable {
  let uri: String
  let data: String
}
struct UriFile: Encodable {
  let data: String
  let name: String
}
struct UriName: Encodable { let name: String }

struct Granted: Encodable { let granted: Bool }
struct Opened: Encodable { let id: Int }
struct Scan: Encodable { let devices: [ScanEntry] }
struct PortList: Encodable {
  let ports: [ScanEntry]
  let bluetoothAllowed: Bool
  let bluetoothOn: Bool
}

/// iOS half of the GCS plugin. Same command names and JSON as `GcsPlugin.kt`.
/// There are no USB / Bluetooth Classic ports on iOS: only BLE UART.
final class GcsPlugin: Plugin {
  private let tts = AVSpeechSynthesizer()
  private let ble = BleManager()
  weak var webView: WKWebView?

  override func load(webview: WKWebView) { webView = webview }

  @objc public func keepScreenOn(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(OnArgs.self)
    DispatchQueue.main.async {
      UIApplication.shared.isIdleTimerDisabled = a.on
      invoke.resolve()
    }
  }

  @objc public func speak(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(TextArgs.self)
    DispatchQueue.main.async {
      try? AVAudioSession.sharedInstance().setCategory(.playback, options: [.duckOthers])
      self.tts.speak(AVSpeechUtterance(string: a.text))
      invoke.resolve()
    }
  }

  @objc public func requestBluetooth(_ invoke: Invoke) {
    ble.requestAccess { invoke.resolve(Granted(granted: $0)) }
  }

  @objc public func listPorts(_ invoke: Invoke) {
    invoke.resolve(PortList(ports: ble.listCached(), bluetoothAllowed: ble.allowed, bluetoothOn: ble.isOn))
  }

  @objc public func bleScan(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(MsArgs.self)
    ble.scan(ms: a.ms ?? 4000) { invoke.resolve(Scan(devices: $0)) }
  }

  @objc public func portOpen(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(OpenArgs.self)
    ble.open(portName: a.name, channel: a.onData) { r in
      switch r {
      case .success(let id): invoke.resolve(Opened(id: id))
      case .failure(let e): invoke.reject("Bluetooth: \(e.localizedDescription)")
      }
    }
  }

  @objc public func portWrite(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(WriteArgs.self)
    guard let bytes = Data(base64Encoded: a.data) else { return invoke.reject("bad data") }
    do {
      try ble.write(id: a.id, data: bytes)
      invoke.resolve()
    } catch { invoke.reject("port closed") }
  }

  @objc public func portClose(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(IdArgs.self)
    ble.close(id: a.id)
    invoke.resolve()
  }

  // MARK: video (HLS / MP4 / progressive)

  private let video = VideoOverlay()

  @objc public func videoShow(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(VideoArgs.self)
    DispatchQueue.main.async {
      guard let web = self.webView else { return invoke.reject("web view not ready") }
      do {
        try self.video.show(url: a.url, rect: CGRect(x: a.x, y: a.y, width: a.w, height: a.h), behind: a.behind ?? false, in: web)
        invoke.resolve()
      } catch { invoke.reject(error.localizedDescription) }
    }
  }

  @objc public func videoHide(_ invoke: Invoke) {
    DispatchQueue.main.async {
      self.video.hide()
      invoke.resolve()
    }
  }

  @objc public func videoStatus(_ invoke: Invoke) {
    DispatchQueue.main.async { invoke.resolve(self.video.status) }
  }

  // MARK: files (security-scoped URLs from the document picker / save dialog)

  private func fileURL(_ s: String) -> URL { s.hasPrefix("file://") ? (URL(string: s) ?? URL(fileURLWithPath: s)) : URL(fileURLWithPath: s) }

  @objc public func readUri(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(UriArgs.self)
    let url = fileURL(a.uri)
    let scoped = url.startAccessingSecurityScopedResource()
    defer { if scoped { url.stopAccessingSecurityScopedResource() } }
    do {
      let d = try Data(contentsOf: url)
      invoke.resolve(UriFile(data: d.base64EncodedString(), name: url.lastPathComponent))
    } catch { invoke.reject("cannot read file: \(error.localizedDescription)") }
  }

  @objc public func writeUri(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(UriWriteArgs.self)
    guard let bytes = Data(base64Encoded: a.data) else { return invoke.reject("bad data") }
    let url = fileURL(a.uri)
    let scoped = url.startAccessingSecurityScopedResource()
    defer { if scoped { url.stopAccessingSecurityScopedResource() } }
    do {
      try bytes.write(to: url)
      invoke.resolve()
    } catch { invoke.reject("cannot write file: \(error.localizedDescription)") }
  }

  @objc public func uriName(_ invoke: Invoke) throws {
    let a = try invoke.parseArgs(UriArgs.self)
    invoke.resolve(UriName(name: fileURL(a.uri).lastPathComponent))
  }
}

@_cdecl("init_plugin_gcs_android")
func initPlugin() -> Plugin { GcsPlugin() }
