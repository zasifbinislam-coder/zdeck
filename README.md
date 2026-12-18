# zdeck

A ground control station (app name **GCS**) for ArduPilot and PX4 drones. One codebase runs on
**Windows, macOS, Android and iOS**, including on RC remotes that are really Android tablets
(Herelink, SIYI, Skydroid and similar). DJI drones are not supported (closed protocol).

Built with Tauri v2, a Rust core (`gcs-core`) and a React/TypeScript UI.

> **Not flight-proven.** Almost everything is tested against simulators (ArduPilot SITL, PX4 SITL,
> a mock vehicle) and unit tests. Real hardware coverage is thin (see [Status](#status)). Do not
> rely on it for a real flight without checking it on the bench first. You use it at your own risk.

## Features

- **Easy mode**: a DJI-Fly-style flight screen (map or camera as the main picture, readiness check,
  slide-to-take-off, return home, follow-me) and a guided setup (level, compass, remote controller).
- **Advanced mode**: parameters (flat list and tree, metadata, favourites), mission and fence/rally
  planning (QGC `.plan`, KML/Shapefile import), PID tuning graph, MAVLink inspector and console,
  DataFlash log viewer with analysis and vibration FFT, firmware flashing, MAVFTP file browser,
  SiK radio setup, DroneCAN node setup and firmware update, several vehicles on one link.
- **Links**: UDP, TCP, USB serial, Bluetooth Classic (Android, desktop), BLE UART, telemetry
  recording and replay.
- **Video**: RTSP, HLS and MP4 on Android, HLS and MP4 on iOS, MJPEG everywhere.
- The protocol layer sits behind neutral traits, so a different flight-controller protocol can be
  added next to MAVLink without rewriting the UI.

Details of every part are in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Platforms

| Platform | How it is built | Notes |
|---|---|---|
| macOS | `.dmg` | Built locally; unsigned. |
| Windows | `.msi` / `.exe` | GitHub Actions workflow; not built or run yet. |
| Android | `.apk` | Works in the emulator; USB and Bluetooth need a real device. |
| iOS | Xcode / `tauri ios` | Runs in the iPhone simulator; no USB serial, no Bluetooth Classic. |

## Build and run

Prerequisites: Rust (stable), Node.js 20+. Run the commands from `apps/desktop`.

```bash
npm install
npx tauri dev          # desktop app with hot reload
npx tauri build        # installer for the current OS (dmg on macOS, msi/exe on Windows)
```

No drone? Start the built-in simulator backend (no MAVLink) and press **Simulator** in the app:

```bash
GCS_BACKEND=sim npx tauri dev
```

**Android** needs JDK 17, the Android SDK and NDK 27, and the Rust Android targets:

```bash
export JAVA_HOME=... ANDROID_HOME=... ANDROID_NDK_HOME=$ANDROID_HOME/ndk/27.3.13750724
npx tauri android build --debug --target aarch64 --apk
```

A signed **release** APK (`npx tauri android build --target aarch64 --apk`) needs a keystore:
put `storeFile`, `storePassword`, `keyAlias` and `keyPassword` in `apps/desktop/src-tauri/gen/android/keystore.properties`
(git-ignored). Without that file the release build is produced unsigned. Keep the keystore safe and backed up:
an app can only be updated by an APK signed with the same key.

**iOS** needs Xcode: `npx tauri ios dev "<simulator name>"`.

A fake ArduCopter for UI work without SITL:

```bash
cargo run -p gcs-core --example mock_vehicle   # sends to udpout:127.0.0.1:14550
```

## Tests

```bash
cargo test -p gcs-core                          # unit tests
cd apps/desktop && npm run typecheck
npm run test:tuning && npm run test:tree && npm run test:plan && npm run test:inittune && npm run test:logview
```

End-to-end harnesses against real ArduPilot/PX4 SITL live in `crates/gcs-core/examples/`
(`sitl_e2e`, `sitl_features`, `sitl_calibration`, `sitl_px4`, `sitl_multi`, `sitl_dronecan`, ...).
Each file's header explains how to start the matching SITL.

## Status

Verified in simulation: connection, flight, missions, calibration, parameters, logs, DroneCAN,
multi-vehicle, on ArduPilot and PX4 SITL, plus the Android emulator and the iPhone simulator.

**Not yet verified on real hardware:** USB and Bluetooth links on a real remote (Skydroid T10),
RTSP from a real camera, firmware flashing and ESC calibration on a real board, SiK radios,
DroneCAN bootloader updates, BLE on iOS. The Windows build has not been run.

## License

GPL-3.0, see [LICENSE](LICENSE). Some formulas and file formats are ported from Mission Planner
(GPL-3.0); the credit is kept in the module headers.
