# iOS port (iPhone 17) — design

Status: approved by user 2026-12-17.

## Intent
Run the existing GCS (Tauri v2 + Rust gcs-core + web UI) on the user's iPhone 17, so the phone can be a GCS screen for a drone. Same app as Android, not a rewrite.

## Goals
- Tauri v2 iOS target; same Rust core and UI; portrait + landscape on iPhone 17.
- Swift plugin `gcs-ios` mirroring the Android `GcsPlugin.kt`: screen-on (idle timer), TTS (AVSpeechSynthesizer), file save/open, HLS/MP4 video (AVPlayer), BLE UART (CoreBluetooth) wired into gcs-core's `transport/platform.rs` PortProvider.
- Links on iOS: UDP/TCP, Simulator backend, BLE UART. Bluetooth connection system stays in the app (BLE path via CoreBluetooth).
- Info.plist: NSLocalNetworkUsageDescription, NSBluetoothAlwaysUsageDescription, location, ATS exception for LAN http cameras.
- Order: (1) Rust iOS targets + build for Simulator, run with SimBackend/mock_vehicle and verify on Mac; (2) signing + install on the iPhone; (3) BLE + video polish; (4) ESP8266 bridge LATER (user: "ayta aktu poro koro").

## Non-goals
- USB serial and Bluetooth Classic SPP on iOS (Apple does not allow without MFi). The Skydroid T10 is SPP (`/dev/cu.T10_981` on the Mac), so it cannot connect to the iPhone directly.
- Full SwiftUI rewrite. RTSP video (needs VLCKit/ffmpeg; later).
- Foreground-service equivalent (iOS has none; link may be throttled in background).

## Constraints
- Xcode 27.3 present; no Rust iOS targets yet; no signing identity (free Apple ID in Xcode, Developer Mode on iPhone, 7-day expiry).
- USB/SPP UI is hidden on iOS with a "not supported on iOS" note.

## Approaches considered
1. Tauri iOS + Swift plugin (chosen, user agreed): reuses all UI/core.
2. SwiftUI shell + Rust core via FFI: rewrites the UI, two codebases.
3. Full Swift rewrite: discards Mission Planner parity work.

## Later: ESP8266 bridge
T10 UART -> ESP8266 -> Wi-Fi UDP (AP mode, 192.168.4.1:14550). Arduino sketch in `tools/esp-bridge/`. Needs the T10 telemetry port/baud from the user; cannot be tested without hardware.
