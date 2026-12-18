# GCS Architecture (Phase 1)

## Stack: Tauri v2 + Rust core + TypeScript/WebGL UI
- **Rust `gcs-core`** — all I/O, MAVLink, params, flasher, mission. UI-agnostic crate; unit-testable and runnable headless (`examples/monitor.rs`).
- **Tauri v2** — one codebase for macOS/Windows/Linux and iOS/Android (tablet). Small binary, native serial/USB from Rust.
- **UI** — React + TS, MapLibre GL (WebGL, tile caching via Rust), PFD on `<canvas>`/WebGL.

### How it meets 60 FPS isolation
1. MAVLink never touches the UI thread: `gcs-link` OS thread owns blocking recv + parse; `gcs-heartbeat` thread sends 1 Hz.
2. The webview runs in a separate process/thread from Rust. The link thread only writes `SharedState` (mutex + version counter).
3. A Tauri-side ticker (16 ms) calls `snapshot_if_changed` and emits **one coalesced event** to the webview via a Channel — telemetry at 50+ Hz becomes ≤60 UI updates/s, and none when idle.
4. The PFD/map render in `requestAnimationFrame`, interpolating between snapshots; no per-packet JS work.

Rejected: Flutter+Rust (FFI bridge friction, weaker WebGL map ecosystem), Qt6/C++ (best raw perf but slower iteration, licensing, mobile story heavier).

## Layout
```
gcs/
├─ Cargo.toml                    workspace
├─ crates/gcs-core/src/
│  ├─ core/transport/            TransportConfig, Backoff   (serial auto-baud: Phase 2)
│  ├─ core/mavlink/              link.rs (manager), heartbeat.rs, autopilot.rs (ArduPilot/PX4 detect)
│  ├─ core/telemetry/            SharedState / VehicleState
│  │                             router.rs (fan-out of inbound messages to services)
│  └─ services/
│     ├─ param/                  Phase 2 (see below)
│     └─ {calibration,flasher,mission}/   later phases
├─ apps/desktop/
│  ├─ src-tauri/                 Tauri v2 shell: commands + throttled ui-emitter thread
│  └─ ui/                        React/TS (Vite root); params/ = parameter editor
└─ docs/
```

## Phase 1 decisions
- One dialect (`ardupilotmega` ⊇ `common`) parses both firmwares; the *detected* `Autopilot` selects param/mode tables.
- Sync `mavlink` API on dedicated threads (no async runtime in the hot path).
- Reconnect: exponential backoff 0.5 s → 10 s; backoff resets after a session that received data.
- Known limits: blocking UDP `recv` can't be interrupted on `stop()`; serial silence detection requires the crate's read timeout. Both revisited when we move to a custom byte-level transport (needed for auto-baud and the bootloader flasher anyway).

# Phase 2 — Parameter microservice

## Threads & data flow
```
gcs-link ──PARAM_VALUE──▶ router subscriber ──channel──▶ gcs-params worker ──▶ ParamStore (Mutex, version++)
                                                             ▲                          │
UI ──invoke (async pool)── param_stage / commit / read ──────┘     ui-emitter (16 ms) ──┘ params-changed ≤10/s
                                                                     webview fetches rows only when version moves
```

## Protocol (`services/param/protocol.rs`)
- **Download**: `PARAM_REQUEST_LIST`; indices tracked in a bitmap. Stream stalls >1 s → re-request up to 20 missing indices via `PARAM_REQUEST_READ(index)`. Gives up after 3 stalled rounds with no new index (`DownloadIncomplete` lists what's missing). No reply at all → `REQUEST_LIST` retried 3×.
- **Read/Write**: `PARAM_REQUEST_READ(name)` / `PARAM_SET`, acked by the matching `PARAM_VALUE`. 500 ms ack timeout, 3 retries, max 4 in flight. Echoed value ≠ requested → reported as rejected/clamped, and the edit stays pending.
- Only PARAM_VALUE from the target sysid/compid counts (gimbals and cameras have their own params).

## ArduPilot vs PX4 (`value.rs`)
| | ArduPilot | PX4 |
|---|---|---|
| `param_value` encoding | C-cast to float | bytewise (INT32 bits in the f32) |
| Types | INT8/16/32, REAL32 (informational) | INT32 / FLOAT (strict) |
| Tree grouping | name prefix (`BATT_`) | metadata `<group>`, else prefix |
| Metadata | `apm.pdef.xml` | `parameters.xml` (has defaults) |

User input is parsed against the parameter's type (`3.5` is rejected for an INT8). The encoding comes from the detected autopilot.

## Files & diff
- `.param` (`NAME,VALUE` / `NAME VALUE`) and `.params` (QGC tab format with type codes); the loader auto-detects either.
- **Loading a file never writes.** It stages the differing values as unsaved edits. Vehicle-specific values (sensor IDs, `STAT_*`, `SYSID_THISMAV`, `FORMAT_VERSION`, read-only) are skipped and reported.
- Diff: vehicle vs file, or vs a default profile built from metadata defaults; the user picks which values to stage.

## Not yet
- `PARAM_EXT_*` (64-bit / string params); PX4 `_HASH_CHECK` param cache.
- Bitmask editor; ArduPilot pdef auto-download per vehicle type.
- `MAV_CMD_PREFLIGHT_STORAGE` (both stacks persist on PARAM_SET already).

# Phase 3 — Setup & calibration (`services/calibration/`)

One `gcs-calib` worker thread (same pattern as params: router subscription → channel → state machines → versioned snapshot; UI gets `calib-state` at ≤30 Hz).
Commands go through `core/mavlink/command.rs` (`CommandTracker`): COMMAND_ACK matching, 1.5 s timeout, 2 retries with incrementing `confirmation`. Rejections are mapped to human reasons ("is the vehicle armed?").

| | ArduPilot | PX4 |
|---|---|---|
| Accel start | `PREFLIGHT_CALIBRATION` p5=1 | same |
| Accel poses | FC sends `COMMAND_LONG ACCELCAL_VEHICLE_POS(pose)` + STATUSTEXT; user presses Done → we send `ACCELCAL_VEHICLE_POS(pose)`; result via pos 16777215/16777216 | auto-detect; `[cal] … orientation detected` / `side done` / `calibration done` STATUSTEXT |
| Compass | `DO_START_MAG_CAL` (all, retry, autosave) → `MAG_CAL_PROGRESS`/`MAG_CAL_REPORT` per compass → `DO_ACCEPT_MAG_CAL` if not autosaved; reboot | `PREFLIGHT_CALIBRATION` p2=1 → `[cal] progress <n>` + sides |
| Mag samples (sphere view) | `RAW_IMU` @20 Hz via `SET_MESSAGE_INTERVAL` | `HIGHRES_IMU` @20 Hz (Gauss → mG) |
| RC limits | `RCn_MIN/MAX/TRIM`; axes from `RCMAP_*` | same names; axes from `RC_MAP_*` |
| Mode switch | `FLTMODE_CH` + `FLTMODE1..6` (Rover: `MODE_CH`/`MODEn`), fixed PWM bands | `RC_MAP_FLTMODE` + `COM_FLTMODE1..6`, channel range split in 6 |

- Our own sphere fit (algebraic least squares) + 72-bin equal-area coverage is shown live. It's operator feedback only; the autopilot's fit/fitness decides.
- RC save refuses unless roll/pitch/throttle/yaw each moved ≥300 µs and values are within 800–2200; throttle trim = its minimum.
- Setup writes (RC limits, flight modes) use `ParamService::write`, which leaves the user's unrelated staged param edits alone.

Not yet: ESC calibration, PX4 airspeed, ArduPilot "simple accel cal", compass orientation auto-detect UI, onboard large-vehicle mag cal (by GPS heading).

# Phase 4 — Firmware flasher (`services/flasher/`)

`gcs-flasher` thread runs: **find bootloader → sync → identify → board-ID gate → erase → PROG_MULTI → GET_CRC verify → BOOT**. Progress is a versioned `FlashState` (`flash-state` event, ≤20 Hz).

- **Reaching the bootloader**: *reboot* mode sends `PREFLIGHT_REBOOT_SHUTDOWN(3)` (twice), closes our serial session, and `PortWatcher` waits ≤10 s for a new or re-appearing port (bootloader VID/PIDs tried first; previous port tried after 2 s in case re-enumeration was too fast to see). *Plug* mode waits ≤30 s for the user to replug.
- **Protocol** (`protocol.rs`): GET_SYNC 0x21 / GET_DEVICE 0x22 (BL rev, board ID, board rev, flash size) / CHIP_ERASE 0x23 (≤30 s) / PROG_MULTI 0x27 in 252-byte chunks / GET_CRC 0x29 / REBOOT 0x30. Bootloader protocol v3–v5. (0x2c is GET_CHIP, not a write command.)
- **CRC**: reflected 0xEDB88320, init 0, no final XOR, over the image + 0xFF padding to the full flash size (matches the bootloader).
- **Safety**: board ID must match exactly and the image must fit, both checked **before** erase. Failure messages say whether the board was erased (the bootloader survives; reflash to recover).
- `.apj`/`.px4` only (base64+zlib, `image_size` cross-checked, 16 MB inflate cap). Raw `.bin` rejected: it has no board ID. External-flash (`extf_image`) firmware not supported yet.
- Tests drive a simulated bootloader through the real protocol: success, board mismatch (nothing written), too large, CRC mismatch (no boot), timeout, cancel.

# Phase 5 — Mission planning & map (`services/mission/`, `services/tiles.rs`, `ui/plan/`)

**Mission protocol** (`gcs-mission` thread): upload (COUNT → REQUEST_INT/REQUEST → ITEM_INT/ITEM → ACK), download (REQUEST_LIST → COUNT → REQUEST_INT → ITEM_INT → ACK), CLEAR_ALL, SET_CURRENT (confirmed by MISSION_CURRENT). 1.5 s timeout, 5 retries; on timeout the last message is resent (recovers lost requests). Items are validated (known MAV_CMD/MAV_FRAME) before anything is sent. ArduPilot's seq-0 home is added/stripped transparently, so editor indices are identical for both autopilots. The same service tracks MISSION_CURRENT / ITEM_REACHED, GLOBAL_POSITION_INT (≤10 Hz to UI) and HOME_POSITION.

**Model**: one editor item = one MAVLink item (lossless round trip). Per-waypoint speed = a DO_CHANGE_SPEED item just before it; delay = WAYPOINT param1. ROI uses DO_SET_ROI (ArduPilot) or DO_SET_ROI_LOCATION (PX4). Files: `.waypoints` (QGC WPL 110).

**Survey**: camera → footprint → spacing (side overlap) / trigger distance (front overlap) / GSD. Scanlines are clipped against the polygon (concave → multiple segments), flown serpentine, extended by the turnaround distance; with auto angle every bearing 0–179° is tried and the shortest total path wins. Camera trigger is switched on/off per line (DO_SET_CAM_TRIGG_DIST) so no photos are taken in turns.

**Map**: MapLibre GL (WebGL). Raster tiles come from `tiles://` → Rust `TileCache` (disk cache under the app cache dir; fetched on first view, offline afterwards). Layers: OSM, Esri World Imagery, Hybrid (imagery + Esri labels), Mapbox satellite (user token). Area prefetch ≤ 20 000 tiles, refused for OSM (tile usage policy). Bing/Google not included: their terms require their SDKs.

Not yet: QGC `.plan` JSON, terrain elevation lookup for AMSL↔terrain conversion, corridor scan, spline waypoints in the editor.

# Phase 6 — Flight dashboard, HUD, voice alerts

**Telemetry** (`core/telemetry/flight.rs`, `gcs-telemetry` thread): HEARTBEAT, ATTITUDE, VFR_HUD, GLOBAL_POSITION_INT, GPS_RAW_INT, SYS_STATUS, BATTERY_STATUS, RADIO_STATUS, NAV_CONTROLLER_OUTPUT → one `FlightTelemetry` snapshot. On vehicle detection it requests rates with SET_MESSAGE_INTERVAL (ATTITUDE 30 Hz, VFR/position 10 Hz, GPS/nav 5 Hz, battery 2 Hz). Flight time = time armed this session. Arm/disarm (COMPONENT_ARM_DISARM) and mode (DO_SET_MODE; PX4 main/sub split, armed bit kept) are ACK-tracked; rejections become alerts. The position stream rate is owned here (the mission page no longer changes it).

**60 FPS path**: Rust → `telemetry` event ≤30 Hz → module-level store (no React state) → HUD canvas `requestAnimationFrame` loop eases displayed values toward the latest sample (55 ms time constant, angle-aware), so motion is continuous at display refresh. Info bar widgets re-render ≤4 Hz. FPS counter in the HUD corner.

**HUD**: attitude (pitch ladder ±22° window, bank scale with 10/20/30/45/60 ticks + fixed roll pointer), speed tape (GS; AS for planes), altitude tape (relative), VSI (±10 m/s, compressed above 5), compass ribbon with waypoint bearing bug (NAV_CONTROLLER_OUTPUT.target_bearing), armed/mode/WP distance, "NO TELEMETRY" overlay when stale.

**Alerts** (`core/telemetry/alerts.rs`, pure + tested): arm/disarm, mode change ("Mode: Return to launch"), battery low/critical with 5 % hysteresis (once per level), GPS lost after 2 s grace (only after a 3D fix was seen) / restored, failsafe (STATUSTEXT or MAV_STATE critical while armed, 10 s cooldown), pre-arm failures (shown always, spoken once per 10 s), link lost/restored, other ERROR+ messages (shown only). Thresholds configurable from the UI.

**Voice**: Web Speech API when the webview has voices; otherwise OS TTS through Rust (`say` / Windows SAPI via PowerShell / `spd-say`), text passed as an argument (no shell). Critical alerts interrupt the queue. Periodic altitude/battery callouts while armed, intervals configurable (0 = off).

# Phase 7 — Bluetooth, one-tap connect, Easy / Advanced modes

## Transports (`core/transport/`)
- **`stream.rs`** — our own byte-stream `MavConnection`, used for serial and BLE (UDP/TCP still use the `mavlink` crate). Separate reader/writer locks (sends never wait for a blocking read). Every `recv` returns within a budget (500 ms) even under a continuous stream of garbage — `mavlink`'s reader loops internally on CRC errors, so a `DeadlineReader` enforces the budget. Accepts MAVLink 1 and 2; once the vehicle is heard speaking v1 we send v1 (Bluetooth modules are often set up with `SERIALn_PROTOCOL = 1`).
- **`serial.rs`** — `serialport` crate (100 ms read timeout, DTR asserted). `list_ports()` classifies ports: autopilot USB (known VIDs) → telemetry radio (FTDI/CP210x/CH340) → Bluetooth Classic SPP (OS type, or names like `HC-05`, `rfcomm`, `SPP`) → other; macOS `tty.*` twins and system ports are hidden. **Auto-baud** (`baud: None`) opens each candidate rate and waits for one CRC-valid frame; order depends on the port kind (Bluetooth: 57600, 115200, 9600, 38400, 19200). The resolved baud is stored in `VehicleState.resolved` and reused on reconnect. If the port never opened, the error says why (permission / busy / gone).
- **Bluetooth Classic (HC-05/06)** needs no special code: once paired it is a serial port.
- **`ble.rs`** (feature `ble`, btleplug) — GATT UART profiles: Nordic UART, HM-10 (FFE0/FFE1), Microchip transparent UART, else any notify + write pair outside standard services. Notifications → `ChannelReader`; writes split to MTU − 3 (20 B when unknown), write-without-response when offered. A private 2-thread tokio runtime; blocking entry points run on their own OS thread (Tauri commands are already inside tokio). Peripheral disconnect → `BrokenPipe` → normal reconnect loop.
- **Low-bandwidth profile** — BLE, serial < 57600, Bluetooth SPP ports: `TelemetryService::start_with(.., StreamProfile::Low)` requests ≈0.8 KB/s of streams (ATTITUDE 8 Hz, VFR/position 3 Hz, GPS 1 Hz…). The HUD interpolates, so motion stays smooth.
- **`discovery.rs`** — one-tap connect: UDP 14550 (1.5 s listen, CRC-checked) → serial candidates with auto-baud → BLE devices that look like telemetry bridges (never random gadgets). The probe closes; the session then starts with the resolved config. Progress → `autoconnect` events; cancellable.

Platform notes: macOS needs `NSBluetoothAlwaysUsageDescription` (`src-tauri/Info.plist`). Linux BLE uses BlueZ (D-Bus). Android/iOS build with `--no-default-features` (no BLE yet: Android needs the btleplug JNI setup, Bluetooth Classic on Android needs a Kotlin plugin; iOS has no SPP at all).

## Readiness (`core/telemetry/readiness.rs`, pure + tested)
Inputs: GPS_RAW_INT, SYS_STATUS sensor present/enabled/health bits (gyro, accel, mag, baro, RC, AHRS, ArduPilot's PREARM_CHECK bit), battery, and pre-arm STATUSTEXTs from the last 35 s (cleared on arm). Output: `NoVehicle | NotReady | Caution | Ready | Flying`, a headline, and checks with an optional fix (`accel | compass | radio` → opens that wizard step). Known pre-arm texts (ArduPilot and PX4) are translated to plain language; unknown ones are shown with the prefix stripped. Never "ready" while the autopilot reports a failing pre-arm check.

## One-tap actions (`FlightAction`, telemetry worker)
| Action | ArduPilot | PX4 |
|---|---|---|
| Takeoff (multirotor) | DO_SET_MODE Guided → ARM → NAV_TAKEOFF(alt rel.) — each step waits for its ACK | ARM → NAV_TAKEOFF(p7 = home AMSL + alt, lat/lon NaN) |
| Return home | NAV_RETURN_TO_LAUNCH | same |
| Land | NAV_LAND | NAV_LAND (lat/lon NaN = here) |
| Pause / Resume | DO_PAUSE_CONTINUE; rejected → Loiter | DO_PAUSE_CONTINUE; rejected → Hold |
| Fly here | DO_REPOSITION as COMMAND_INT (degE7, relative alt, change-mode flag) | same |
`CommandTracker` now also tracks COMMAND_INT. Any rejected step aborts the sequence and raises an alert.

## UI modes (`ui/mode.ts`)
- **Easy** (default): Fly + Setup only. `QuickConnect` (one button → discovery), `EasyFlyPage` (big map, small HUD inset, readiness banner with fix buttons, takeoff height chips + slide-to-takeoff, Return home / Pause / Resume / Fly-to-point / slide-to-land, six big stats), `EasySetup` (3-step wizard: level, compass, remote — reuses the Advanced calibration widgets).
- **Advanced**: everything from Phases 1–6; the connection bar gains Bluetooth LE (scan + device list) and "Auto baud", ports are labelled USB / Radio / BT. Switching to Advanced asks for confirmation.

Not yet: BLE on iOS, BLE MTU negotiation on platforms where btleplug reports 23 (we fall back to 20-byte writes).

# Phase 8 — Battery range ("point of no return") and Health score

Both live in the telemetry worker as pure, tested state machines; their outputs ride in the `telemetry` snapshot (`energy`, `health`).

## Energy (`core/telemetry/energy.rs`)
- **Burn rate** (%/s, EMA τ = 20 s): current × capacity when the capacity is known — from params (`BATT_CAPACITY`, `BAT1_CAPACITY`, `BAT_CAPACITY`, pushed by the shell after each complete param download) or learned in flight (consumed mAh ÷ % dropped, after ≥ 5 %). Without a current sensor: slope of the reported % after 60 s.
- **Trip home** = distance ÷ (cruise − headwind along the bearing home) + altitude ÷ descent speed + 5 s. Wind from ArduPilot `WIND`. Home from `HOME_POSITION`, else the arming position.
- **Margin** = remaining − reserve − trip cost. `< 10 %` → ReturnSoon (warning, spoken once), `≤ 0` → ReturnNow (critical, repeated every 30 s). Not raised on the ground near home.
- **Return range** (ring around home on the map): (usable ÷ burn − landing time) × (cruise − full wind speed) — conservative.
- Cruise speed defaults from `RTL_SPEED` / `WPNAV_SPEED` (cm/s) or `MPC_XY_CRUISE` (m/s); reserve, descent speed and "full battery lasts" are user settings (`energy_config`, persisted in the webview).
- **Mission estimate** (`mission_estimate` command, Plan toolbar): home → positional items → home (unless the mission ends in LAND/RTL), DO_CHANGE_SPEED and hold/loiter times respected, climbs at 2.5 m/s overlapping horizontal legs, +10 s takeoff/landing. Burn = this session's measured rate, else 100 % ÷ "full battery lasts". Verdict: ok / tight (below reserve) / too long (below half the reserve — the upload asks for confirmation).

## Health (`core/telemetry/health.rs`)
Extra streams (1 Hz normal / 0.5 Hz low-bandwidth; IMU 2 / 1 Hz), requested only from the autopilot that has them: `VIBRATION`, `WIND`, `EKF_STATUS_REPORT`, `RAW_IMU` (ArduPilot); `ESTIMATOR_STATUS`, `HIGHRES_IMU` (PX4).

| Item | Method | Good / Check / Bad |
|---|---|---|
| Vibration | worst axis, peak since arming; accel clipping since arming | < 15 / < 30 / ≥ 30 m/s²; clipping > 0 → ≥ Check, > 100 → Bad |
| Compass interference | least-squares slope of \|B\| vs. current (else throttle), anchored by the motors-off median; % of baseline at the highest current seen (or full throttle) | < 30 / < 60 / ≥ 60 % |
| Battery | V = V₀ − R·I regression over the last 240 armed samples (needs ≥ 5 A spread); cells = round(V₀ / 3.85) | < 15 / < 30 / ≥ 30 mΩ per cell |
| Position estimate | max of EKF variances / estimator test ratios | < 0.5 / < 0.8 / ≥ 0.8 |
| GPS | sats + HDOP | as readiness |
| Link | RADIO_STATUS RSSI | ≥ 60 / ≥ 30 / < 30 % |

Score = weighted mean over items with data (vibration, compass, EKF 20; battery, GPS 15; link 10; Good 1, Check 0.6, Bad 0.1). Any Bad → "Fix the red items before flying". |B| is rotation-invariant, so tilting doesn't fake interference; purely directional interference is under-reported (scalar method). Samples reset on each arming.

## UI
`Health` page in both modes (score ring, items with advice, live energy card, energy settings). Easy Fly shows the energy card and a health chip while armed; both flight pages draw the return-range ring (green / amber / red) around home.

# Phase 9 — Drone garage (`services/garage/`)

Offline, per-machine records under `<app data>/garage/`:
```
garage.json                      vehicles + batteries (pretty JSON, atomic temp+rename writes;
                                 an unreadable file is moved to garage.json.bad, never overwritten)
flights/<vehicle>.jsonl          logbook, one FlightRecord per line, append-only
params/<vehicle>/<unix>.param    parameter snapshots (ArduPilot text format, loadable anywhere)
```
- **Vehicle identity**: the telemetry worker requests `AUTOPILOT_VERSION` and `SMART_BATTERY_INFO` once per vehicle (`MAV_CMD_REQUEST_MESSAGE`). Key = `uid-<board UID>`; if the autopilot reports no UID within 5 s, `<autopilot>-<type>-sys<id>`. First sight creates a profile ("My Copter", default maintenance reminders); firmware version is kept current.
- **Recorder** (`recorder.rs`, pure): arm → disarm = one flight. Bench arms (< 15 s and never above 2 m) are dropped; a stale link doesn't end a flight; losing the session closes it as `incomplete`. Summary: duration, max altitude, farthest from home, distance flown (steps ≥ 2 m, against GPS jitter), battery % and mAh used, lowest voltage, average burn, and the health report at the end of the flight (with numeric metrics).
- **Batteries**: user-entered packs (name, mAh, cells), or smart batteries added automatically by serial and marked installed. Per flight: equivalent cycles += % used ÷ 100, and a history sample (resistance mΩ/cell from the health check, % used, lowest cell voltage) for the trend chart. The installed pack's capacity overrides `BATT_CAPACITY` in the energy model.
- **Maintenance**: reminders every N flight hours (props 2 h, motor bearings 10 h, replace props 25 h, full service 50 h); due ones show as a badge on the Garage tab. "Done" stores the vehicle's flight time.
- **Parameter snapshots**: after each complete parameter download and at every arm, saved only when different from the latest (float-tolerant diff). Each flight record links the snapshot it flew with. **Restore** (Advanced) goes through the normal param-file loader: it only *stages* the differing values; nothing is written until the user reviews and commits on the Parameters page.
- Locking: the ui-emitter holds `session` then takes `garage`; commands never hold `garage` while taking `session`.
- UI: "My Drone" (Easy) / "Garage" (Advanced): profile + stats, maintenance, batteries with resistance sparkline (good/check/bad bands at 15/30 mΩ per cell), notes, logbook with expandable rows, and parameter history with restore (Advanced only). Easy Fly has a "which battery is in" picker; a toast confirms each saved flight.

# Phase 10 — After-landing flight analysis (`core/telemetry/analysis.rs`)

Live, no log download: a `FlightAnalyzer` in the telemetry worker is reset at arming and produces a `FlightAnalysis` in the very snapshot that shows the disarm (`analysis`, `analysis_seq`). The recorder stores it in the flight record only if `analysis_seq` moved during that flight (snapshots keep carrying the previous report). Older logbook lines without it still load (`serde(default)`).

Extra streams: `SERVO_OUTPUT_RAW` 4 Hz (1 Hz low-bandwidth), `ESC_TELEMETRY_1_TO_4/5_TO_8` 1 Hz (ArduPilot).

- **Hover gate**: > 3 m, |climb| < 0.5 m/s, ground speed < 2 m/s, roll/pitch < 6°.
- **Motor map** (`motor_map`, from params after each download): ArduPilot `SERVOn_FUNCTION` 33–40, `MOT_PWM_MIN/MAX`, quad-X geometry when `FRAME_CLASS=1, FRAME_TYPE=1`; PX4 `PWM_MAIN_FUNCn` 101–108, geometry from `CA_ROTORi_PX/PY/KM`. Outputs 1–8 only (this mavlink version has no servo 9–16 fields).
- **Motor balance**: deviation of each motor's mean hover PWM from the average, as % of the thrust part (mean − PWM min). The deviation vector is least-squares matched (zero-mean patterns) against front/back, left/right, spin direction and each single motor; the best fit explaining ≥ 60 % names the cause (nose/tail/side heavy → move weight; spin group → twisted motor / props swapped; one motor → that motor/prop/ESC). Without geometry only single-motor patterns are tried. < 5 % good, < 10 % check, else bad.
- **Saturation** (any motor ≥ 95 % of range) ≥ 2 % of samples; **hover throttle** median > 55 / 65 %; **wobble**: high-passed roll/pitch rate RMS in hover > 8 °/s (only when attitude arrives at ≥ 10 Hz; warning at most — wind also shakes); **ESC temperature** ≥ 70 / 90 °C; **lowest cell voltage** < 3.3 / 3.0 V (cells = round(V at arming ÷ 3.9)); **events** from STATUSTEXT while armed: thrust loss, yaw imbalance, GPS glitch, EKF variance/lane switch, failsafe, vibration compensation, crash.
- UI: a "Flight report" dialog after each saved flight (findings worst-first with advice, motor-load diverging bars); the same report inside each logbook row.

# Phase 11 — Easy missions (`ui/easy/EasyMissionPage.tsx`, `missionTemplates.ts`)

Easy mode gets a **Missions** tab (Advanced keeps the full Plan editor). Three templates, all generated as ordinary mission items (so they open unchanged in Advanced → Plan):

| Template | Input | Items |
|---|---|---|
| Route | tap points (drag to move) | TAKEOFF → DO_CHANGE_SPEED → WAYPOINT… → end |
| Orbit | tap centre; radius 10–150 m; 1–3 laps | TAKEOFF → speed → ROI(centre) → ring of waypoints (≈ every 8 m, 8–36 per lap) → ROI reset (ArduPilot: DO_SET_ROI 0,0,0; PX4: DO_SET_ROI_NONE) → end |
| Area | tap corners; photos on/off + camera | TAKEOFF → speed → survey generator output (auto bearing, 75/65 % overlap, camera trigger per line) → end |

End action: RTL, LAND at the last point (explicit coordinates — PX4 would take 0,0 literally) or LOITER_UNLIM at the last point. Height chips 10–120 m, speed Slow/Normal/Fast = 3/6/10 m/s. The battery estimate (Phase 8) is shown live; "too long" blocks the start slider, and points beyond 500 m from home show a keep-it-in-sight warning. Start is also blocked unless the readiness check passes and the vehicle is a multirotor.

**Start** (`FlightAction::StartMission { alt }`): upload → wait for the MISSION_ACK (`uploadAndWait` watches `result_seq`) → MISSION_SET_CURRENT 0 → action.
- ArduPilot Copter: the one-tap takeoff sequence (Guided → arm → NAV_TAKEOFF), then at 85 % of the height → DO_SET_MODE Auto (armed bit kept); the mission's TAKEOFF item completes immediately. 60 s without reaching the height → alert, drone keeps holding in Guided.
- PX4: arm → MAV_CMD_MISSION_START from item 0.
- Already airborne: straight to Auto / MISSION_START.
The Fly page then draws the mission path with the current item highlighted and a "point n of m" progress bar; Pause/Resume/Return home work as before.

# Phase 12 — Terrain clearance (`services/terrain.rs`) and spectator mode (`services/spectator.rs`)

## Terrain
- Elevation: Terrarium PNG tiles (AWS Open Data Terrain Tiles, SRTM-based) at z13 (~17 m/px) through the shared `TileCache` (`TileLayer::Terrain`), so checked areas work offline; "Offline maps" also downloads them. Decoding: `R·256 + G + B/256 − 32768` (png crate).
- Checks use `elevation_max` (highest of the 4 surrounding samples), never bilinear: the data already smooths peaks (verified: Kathmandu 1311 m ✓, Dhaka 18 m ✓, Everest 8730 m vs 8849 m real). In hilly areas the report says so.
- Path model: relative altitudes above the DEM at home (cancels datum offsets); TAKEOFF vertical; linear altitude change between items; LAND = fly level to the point then descend (unchecked); RTL = at least 15 m above home, straight home; TERRAIN frame = above ground at each item. Sampled every 15 m.
- Result: `ok / warn (< 30 m) / bad (< 10 m) / collision (< 0) / unknown (no data)`, worst sample per leg (with the item it flies to), and a ≤ 400-point profile that keeps the minima. **Bare earth only** — buildings, trees and masts are not in the data; the message always says so.
- UI: Plan toolbar chip + "Terrain profile" panel (ground vs. drone path on one altitude axis, low points marked, hover readout, click a low leg to select its item). Easy Missions: chip + side view; `bad`/`collision` block the start slider.

## Spectator (LAN live view)
- Std-only HTTP server, off by default; **Share live view** in the top bar starts it on port 8765 (falls back to a random port) with a new 128-bit token per start. Every request needs `?k=<token>` (403 otherwise). GET only; nothing reaches the vehicle.
- `/` self-contained page (no CDN): canvas map from `/tiles/{satellite|osm}/…` (shared cache → offline once viewed/downloaded), track, home, heading arrow, pan/zoom/follow; attitude indicator; height, speed, battery, distance, GPS, flight time; battery-range / pre-flight banner; last 8 messages. `/events` = Server-Sent Events, 5 Hz from the ui-emitter, ping every 15 s, max 8 viewers (503).
- Shared link: LAN address (UDP-connect trick, no packet sent) + localhost, QR code (SVG via `qrcode`). Stopping drops the server; the old link stops working.
- Checked in a real browser (headless Chrome via DevTools, 390 px and 1200 px): live updates, tiles, track, no horizontal overflow.

# Phase 13 — Telemetry recording/replay (`core/tlog.rs`) and level/gyro calibration

**tlog** (the QGC / Mission Planner format: 8-byte big-endian µs timestamp + raw MAVLink frame). `TlogRecorder` subscribes to the `MessageRouter` and writes every inbound message; `MavlinkBackend::open` starts one per session when `OpenOptions.record_dir` is set (the Tauri shell uses `<app data>/tlogs`, keeps the 30 newest, deletes files under 4 KB). Replay is a transport, not a special mode: `TransportConfig::Tlog { path, speed }` wraps a paced `TlogReader` in the existing `StreamConnection`, so the link, services and the whole UI run unchanged on a recording. Gaps in the log are capped at 2 s so the link's silence timeout never fires; the end of the log is reported as a lost connection (the link then restarts the replay). Sent commands are discarded. Commands: `tlog_list`, `tlog_replay`, `tlog_delete`, `tlog_export`; UI in Logs → "Flight recordings". Names are validated (`tlog::resolve`) so a command can't leave the folder.

**Level / gyro** (`calibration/quick.rs`): one `PREFLIGHT_CALIBRATION` each — level = param5 2 (ArduPilot trim / PX4 board level), gyro = param1 1 — answered by a single COMMAND_ACK. `CalCommand::Level | Gyro`, state in `CalibSnapshot.quick`; refuses to start while another calibration runs; a vehicle that refuses (armed) gets a plain reason. UI: two cards on Advanced → Setup → Accelerometer.

# Testing against ArduPilot SITL (`crates/gcs-core/examples/sitl_e2e.rs`, `sitl_features.rs`)

`sitl_features.rs` covers what `sitl_e2e` does not: param write/read-back, fence and rally round-trips, calibration check, level and gyro calibration (and the armed refusal), the accel pose protocol (start → LEVEL → confirm → LEFT → cancel; a full 6-pose run needs SITL's `-M calibration` model), PID_TUNING (needs `GCS_PID_MASK` and an armed vehicle), a short flight, log list/download/erase, then tlog record and replay of that flight. `sitl_calibration.rs` runs the full 6-pose accelerometer calibration and a 3-compass calibration on SITL's `--model calibration` (the simulated vehicle is rotated through servo outputs 5-8, as ArduPilot's own autotest does): all pass, compass offsets come back as the simulator's true (5, 13, -18). It found a real bug: ArduPilot sends MAG_CAL_PROGRESS / MAG_CAL_REPORT only at the `SRn_EXTRA3` stream rate (0 on SITL and many bare telemetry ports), so a calibration that succeeded looked stuck at 0 %; `StartMag` now requests both messages itself.

**Always start SITL with `--speedup 1`** (the default `SIM_SPEEDUP=-1` traps on arm64 macOS).

## Testing against PX4 SITL (`crates/gcs-core/examples/sitl_px4.rs`)

PX4 v1.x built with `make px4_sitl_default` (SIH quadrotor, no external simulator, runs headless): needs `cmake`, `ninja`, a python venv with the PX4 requirements plus `lark`, and a `ccache` on `PATH` (the idlc sub-build hard-codes `ccache`; a one-line shim that execs its arguments is enough). Run it from `build/px4_sitl_default/rootfs` with `PX4_SYS_AUTOSTART=10040 PX4_SIM_MODEL=sihsim_quadx ../bin/px4 -d ../etc` and delete `eeprom`, `dataman`, `parameters*` for a clean start; GCS traffic goes to UDP 14550 by default. **15/15 checks pass**: auto-connect, PX4 detection, 1057 params in 1 s, float and bytewise INT32 param writes, readiness, level and gyro calibration, mission upload/download, takeoff, fly-to, return + land + disarm, flight-mode names, tlog record + replay. Real GCS bugs it found (both fixed, with unit tests):

| Finding | Fix |
|---|---|
| PX4 answers `PREFLIGHT_CALIBRATION` with `IN_PROGRESS` first and the real result seconds later; the tracker counts IN_PROGRESS as success, so level/gyro showed "calibrated" at once, the next command was refused ("temporarily rejected") and arming failed with "Arming denied: calibrating" | `QuickState::progress()`: IN_PROGRESS keeps the card on "in progress", only the final ACK finishes it |
| Fly-to on PX4: `DO_REPOSITION` with a relative-altitude frame was treated as AMSL, the vehicle descended to the ground and landed | for PX4 send `MAV_FRAME_GLOBAL_INT` with `home AMSL + height` (same conversion takeoff already used) |

PX4 keeps `calibration_enabled` set for a moment after the final ACK, so a command sent immediately after one calibration can be answered "temporarily rejected"; the harness retries once, as a user would.



A headless harness wired like the desktop shell flies two flights on ArduCopter 4.5.7 SITL and checks 21 things end to end (how to build/run SITL is in the file header). Final result: **21/21 pass**. Bugs it found and that are fixed:

| Found | Fix |
|---|---|
| "Ready to fly" right after boot (no GPS data / no SYS_STATUS yet) | Ready needs positive evidence: GPS data and the sensor report |
| "Ready" while the EKF had no position → arming in Guided refused ("Need Position Estimate") | readiness checks EKF_STATUS_REPORT / ESTIMATOR_STATUS flags (attitude + horizontal velocity + absolute position) and that home is set; HOME_POSITION streamed at 0.5 Hz |
| Arm refusal shown as "Takeoff rejected: failed" | "Takeoff stopped: the drone refused to arm…", with the autopilot's reason in the messages |
| Every low (20 m) flight over flat ground got a terrain warning | warn only where rising ground eats ≥ 8 m and ≥ 30 % of the planned height (or < 10 m left) |
| "Wobble 94°/s" in a smooth hover — telemetry-rate gyro rates are aliased noise | wobble measured on high-passed roll/pitch *angle* (warn > 2.5°) |
| Battery "0 mΩ/cell, Good" (no voltage sag in SITL) | < 0.5 mΩ/cell → "not measurable" |
| Burn rate lost at disarm → next estimate used the 15-min guess (11 % predicted, 32 % used) | last-flight burn kept; estimates fall back to the logbook's recent flights |
| Estimate time 103 s vs 138 s flown | waypoint slow/turn 3 s, RTL loiter 5 s, landing last 10 m at 0.5 m/s, +10 % margin → 33.5 % predicted vs 32 % used |
| The Mac slept mid-test: SITL paused, flight logged as 1574 s | **keep-awake while connected** (system + display, `keepawake`; a sleeping laptop would drop the link while a real drone keeps flying) |

## Phase 14: QGC `.plan`, ESC calibration, several vehicles on one link

* **QGroundControl `.plan`**: `plan_file::to_qgc_plan` / `from_qgc_plan` (JSON). The Plan page's open/save dialogs pick the format from the extension (`.waypoints` or `.plan`). Simple items and home only; geofence and rally in a `.plan` are ignored. Survey / structure-scan complex items are refused with a message, never silently dropped.
* **ESC calibration** (`services/calibration/esc.rs`, Advanced Setup "ESC" tab). PX4: `PREFLIGHT_CALIBRATION` param7 = 1 with the battery unplugged; the vehicle ACKs, then guides with `[cal]` STATUSTEXT. SITL's SIH simulator reports a connected battery, so only the refusal path is tested (`sitl_px4`: PX4 answers "Disconnect battery and try again" and the card shows it); the success path needs a real board. ArduPilot: it is a parameter plus a power cycle (`ESC_CALIBRATION` = 3), so the UI writes that parameter (`sitl_features` checks the write and read-back). Both need a "propellers removed" confirmation; the vehicle cannot check that.
* **Several vehicles on one link** (`core/mavlink/lock.rs`, `sitl_multi.rs`). Every service treats a link as one vehicle, so two vehicles behind one radio network or UDP hub would have mixed telemetry and sent commands to the wrong one. The link now locks onto one MAVLink system id (`LinkConfig.vehicle_id`, else the first flight controller heard) and drops every message from other systems except declared helpers (gimbals, companion computers that sent a non-FC heartbeat). Other vehicles are listed in `VehicleState.others` and the top bar shows a vehicle selector; picking one reconnects (`select_vehicle`) so no state of the old vehicle lingers. Without a preference a silent locked vehicle is replaced after 10 s only by a vehicle that first appeared *after* it went quiet (a swapped drone); a vehicle already on the link beside it (shared radio network) is never adopted automatically, because after a radio dropout that would silently send RTL / disarm / parameter writes to the wrong aircraft, and a chosen one is never replaced. `sitl_multi` runs two SITL instances behind `examples/tools/udp_hub.py` (a mavlink-router stand-in) and checks: one controlled, no traffic from the other reaches the services (an early version leaked a second of the other vehicle's messages before its first heartbeat; now dropped), parameters belong to the right vehicle, a takeoff command moves only the chosen vehicle. **Fleet view** (Advanced tab "Fleet", `ui/fleet/FleetPage.tsx`): a list of cards plus a map with one heading pin per vehicle (`MapView` `fleet` prop). The link thread keeps a small `OtherLive` record per other vehicle (`VehicleLock::note_other`: position from GLOBAL_POSITION_INT, battery from SYS_STATUS; never fed to a service) and asks each other vehicle, after a 3 s grace and at most every 20 s, to stream only the messages it is not already sending (`rates_wanted`: a vehicle that someone else streams faster is never slowed down; never system id 0, which would reach everyone; SET_MESSAGE_INTERVAL is the only thing ever sent to a vehicle we do not control). Position and battery that have not been refreshed for 10 s are dropped from the fleet list instead of being shown as current. `VehicleStatus.fleet` carries it to the UI with the decoded mode name; "Control #n" (or tapping a pin) reuses the vehicle-switch path (`switchVehicle`: confirm if the current one is armed, then reconnect). `sitl_multi` checks the position/battery and that none of it leaks into the services (8/8); checked in the Android emulator with two SITL behind the hub (pins, battery, switch both ways). **Not** done: controlling several vehicles at once, and UDP peers that are not behind a hub (the transport replies to the last sender).
* **Tuning sliders** (`ui/tuning/TuneField.tsx`, `rangeMath.ts`, checked by `npm run test:tuning`). Each slider has −/+ buttons (one grid step, quick presses are batched into one write) and Finer / Wider / Full, which halve, double or reset the slider window around the current value, so a 0..0.35 range can be narrowed to a few hundredths. Bugs found while adding it and fixed: the step came from `range/1000` (a slider over 0..1 moved 0.001 per pixel and could write float noise such as 0.30000000000000004); a parameter with a negative value and no metadata got a 0..3x range that pinned the thumb; a cancelled touch left a stale draft on screen; the slider committed on any key release; the old value flashed back until the vehicle confirmed a write (seconds on a slow link). Fixed with a decimals-aware step, symmetric fallback range, `onPointerCancel`, arrow-key-only commits and an optimistic value held up to 20 s. Touch safety: a finger that lands on a slider and then swipes up/down is a page scroll, not a value change (`touch-action: pan-y` on the slider, plus `isStrayTouch`: a touch that starts away from the thumb and is not a deliberate sideways drag, or that swipes vertically, is dropped instead of written). Mouse clicks on the track still jump the value. Sliders are locked by default (a transparent cover lets swipes scroll the page); a tap unlocks one (glow, "drag to change", focus), dragging then works anywhere on the bar, and it locks again after 6 s without touch or when it loses focus.

* **Full parameter tree** (`ui/params/ParamTreePage.tsx`, `paramTree.ts`, checked by `npm run test:tree`). A second page next to the flat "Parameters" list, like Mission Planner's tree: names are split on `_` (`ATC_RAT_RLL_P` → ATC › RAT › RLL › P), single-child chains are folded into one node (`ATC_ACCEL_R_MAX` shows under `ATC › ACCEL`), one-word names go under `(other)`. Each node shows its parameter count and a dot when it holds unwritten edits; parameters are leaves with their value. Picking a node lists its whole subtree in the same editable table (same `Row`, same staged edits, Write / Discard act on both pages; capped at 400 rows so the root never renders 1400 editors). Picking a leaf opens its node and scrolls to the row. Search or "Modified only" expands every surviving node. Checked in the emulator against ArduPilot SITL (1397 parameters).

## Phase 15: features from the Mission Planner gap analysis

Mission Planner (GPL-3.0) was the reference for what was missing; formulas and file formats were ported where noted, the rest is written fresh.

* **DataFlash log viewer** (`services/dflog.rs`, `dflog_analyze.rs`, UI `ui/logs/LogViewer.tsx`, `LogChart.tsx`, `viewMath.ts`). `DfLog::parse` reads a `.bin` in memory: FMT/FMTU/UNIT give names, formats and units; corrupt bytes are skipped and counted (`skipped_bytes`), never fatal (15 MB in ~25 ms). `series()` zooms by range and decimates with min/max buckets so a one-sample spike survives. Tabs: Graph (presets, field picker with instance chips, mode lines, pan/zoom/cursor), Analysis (LogAnalyzer-style checks: vibration 30/60 m/s², Vcc, GPS, compass, battery, attitude tracking, errors/failsafes, EKF innovations; thresholds that are our own are marked heuristic), Vibration FFT, Timeline (events/errors/modes), Parameters. Exports: KML, GPX, CSV. Android files go through `files::read` (content URIs). Checks: `cargo test -p gcs-core dflog`, `npm run test:logview`, example `dflog_check` on real logs.
* **Vibration FFT / harmonic notch** (`services/dflog_fft.rs`). Sources: batch sampler `ISBH`/`ISBD` (full-rate, preferred), raw `GYR`/`ACC`, and `IMU` (flagged *limited*: normal-rate IMU cannot see motor noise). Welch (Hann, 50 % overlap), peak finder, and notch advice (`INS_HNTCH_*`, reference = `MOT_THST_HOVER` from the log or 0.3). The advice is staged, never written. Verified on a real SITL batch log (`examples/sitl_fft.rs`: flew with `INS_LOG_BAT_MASK=1`, downloaded over MAVFTP, 999 Hz detected, peaks found). SITL's injected vibration is weak, so this proves the pipeline on real data, not that the numbers are physically meaningful.
* **Actions** (`core/ops.rs`, `core/mavlink/ack.rs`, `ui/actions/ActionsPage.tsx`). Protocol-neutral `VehicleOp` (set home / EKF origin, servo, relay, RC aux function, reboot, baro cal, battery reset, SD format, scripts, parachute, terminate, custom command). `AckWaiter` matches `COMMAND_ACK` by command id (IN_PROGRESS then final), so the UI shows the vehicle's answer. Ground-only operations are refused while armed; terminate asks twice. Checked against SITL: `examples/sitl_ops.rs` (18 checks, including HOME_POSITION moving).
* **Plan tools** (`ui/plan/planTools.ts`, `geoImport.ts`, `PlanToolsPanel.tsx`, `npm run test:plan`). Import a field from KML or Shapefile (polygon → survey area; lines/points → waypoints; WGS 84 only), set/offset every altitude, reverse the route (takeoff and RTL/land keep their places, DO-commands travel with their waypoint, jumps produce a warning), circle survey (concentric rings outside in, optional camera trigger distance). Pure modules have no UI imports so node can run the checks.
* **Hardware setup tabs** (`ui/config/sets.ts`): rangefinder, optical flow (and the EKF source settings that use it), airspeed, parachute, compass order/priority, GPS, OSD, helicopter. Parameter-driven, so a tab with nothing for the connected firmware is hidden (no Heli tab on a quad).
* **Initial tune calculator** (`ui/tuning/initialTune.ts`, `ui/config/InitialTune.tsx`, `npm run test:inittune`). Propeller size and battery → ATC/PSC/INS filter, thrust expo, battery thresholds and MOT_BAT limits (formulas from Mission Planner's initial parameters tool, hand-checked in the test). Picks parameter names by what the vehicle has (4.x vs 3.x filters, ACCEL vs ACC units, `Q_` for QuadPlane, the 4.7 PSC rename in the after-flight advice). Values are staged for review.
* **MAVFTP** (`services/ftp.rs`, `ui/files/FilesPage.tsx`, `examples/sitl_ftp.rs`). List, download, upload, delete, mkdir over `FILE_TRANSFER_PROTOCOL`. Requests are retried when a reply is lost and late duplicates are ignored (`seq`+1 and `req_opcode` must match). Downloads use burst reads (opcode 15) and re-request from the first missing byte after a gap; firmware without burst support falls back to one request per chunk. Unit tests run a fake vehicle with packet loss and gaps; SITL passes byte-exact round trips. Speed on SITL is ~35 kB/s, so a flight log is minutes, not seconds: the SD card or the Logs page is better for big logs. The session lock is not held during a transfer; deleting is refused while armed.
* **SiK radio configuration** (`services/sik.rs`, `ui/radio/RadioPage.tsx`). AT-command session over a raw serial stream (`serial::open_raw`, which also covers Android USB through the port provider): `+++` with guard times, `ATI5` parameters, `ATSn=v`, `AT&W`, `ATZ`; `RT…` reaches the far radio, which is written first so a changed NETID doesn't cut the link. Values are validated against the SiK ranges before anything is sent. **Not tested on real radio hardware**: the unit tests drive a simulated radio that follows the escape-sequence timing. Refuses a port the vehicle connection is using.
* **DroneCAN** (`services/dronecan/`, CAN page): node list with health/mode/uptime, GetNodeInfo, parameter list/edit, save-to-flash and restart for CAN peripherals, all through the autopilot's MAVCAN bridge (`MAV_CMD_CAN_FORWARD`, re-sent every 2 s because ArduPilot stops forwarding after 5 s, plus `CAN_FRAME`). `wire.rs` = CAN ids, tail bytes, multi-frame transfers with CRC; `dsdl.rs` = bit codec for NodeStatus/GetNodeInfo/param.GetSet/ExecuteOpcode/RestartNode, checked byte for byte against pydronecan. The GCS sends from node id 126 (or the highest free one). Changes are refused while armed. Checked against real ArduPilot SITL (`examples/sitl_dronecan.rs`: the autopilot's own node, multi-frame GetNodeInfo with CRC) and in the Android emulator. **Verified against a real AP_Periph SITL** (node 125 behind the autopilot's node 10): 583 parameters listed, read, written, restored, saved, and a restart (checked in the AP_Periph log: exactly one `RestartNode`, then a fresh boot, and the node answering again). AP_Periph saves every written value at once (`set_and_save_ifchanged`), so an edit survives a restart there (`sitl_dronecan` now checks it: write 4242, save, restart, read back 4242 from `eeprom-periph.bin`, restore; right after a reboot the node may still be taking a node id, so the harness retries that first read); other DroneCAN firmware may need “Save to device”. AP_Periph reboots on `RestartNode` without answering, so `restart` sends the request once and never repeats it (a retry would reboot the node again). The AP_Periph SITL needs working multicast on the host (macOS: `sudo route add -net 239.0.0.0/8 -interface lo0`). **Firmware update** (`DroneCanService::update_firmware`, CAN page "Update firmware…"): the GCS tells a node to start its bootloader (`BeginFirmwareUpdate`, naming itself as the file server and the path `firmware.bin`) and then *serves* the image: the bootloader pulls it with `uavcan.protocol.file.Read` (4 requests in flight, 256 bytes each, any order; a chunk shorter than 256 bytes, possibly empty, ends the file), which the service answers from memory. After the last chunk it waits for the node to report mode 0 again; if it does not, the update is reported as failed (the bootloader keeps waiting, so a correct file can be sent). Guards (hardened after an adversarial review): refused while armed; the `.bin` must carry a valid `app_descriptor` whose `image_size` fits the file, and its board id must match the node's hardware version when the node reports one (an `ALT_BOARD_ID` image would be refused); the node is re-queried right before the update; the flight controller's own node (`org.ardupilot:N`) is refused; the update is claimed atomically so a second one cannot start (a drop guard releases it on every exit path); reads for any file or node other than the one being served get **no answer at all** (AP_Bootloader ignores the error field and treats an empty answer as end of file, so even a NOT_FOUND reply could make it erase flash and stop); while it runs, the CAN bus cannot be switched off or moved (`set_enabled` is refused), our node id is pinned (a NodeStatus clash does not move it), and the Tauri commands that replace the session (`connect`, `select_vehicle`, `connect_sim`, `auto_connect`, `tlog_replay`, `flash_start`) refuse; the CAN page disables its Scan/Stop button; cancel also works while waiting for the node to come back; a finished update makes the node be asked about itself again (new firmware version); `no answer` is tolerated for a few seconds because a node that already rebooted cannot answer. Wire format checked byte for byte against pydronecan (`dsdl.rs` tests); 6 unit tests drive a simulated 4-deep-pipelined bootloader (sizes at chunk boundaries, refusals, lost answer, rejected image, cancel). **End to end** with `examples/tools/fake_bootloader.py` (a pydronecan node on SITL's multicast CAN bus, an independent implementation): `FW_UPDATE=<bin> NODE=77 cargo run -p gcs-core --example sitl_dronecan` delivered a 70000-byte image through ArduPilot's MAVCAN bridge, sha256 identical, 274 reads, 5 lost-and-retried, 10.5 s (~6.6 kB/s). **Not verified:** a real bootloader on real hardware (SITL has no bootloader: AP_Periph SITL ignores `BeginFirmwareUpdate` and does not answer, so the GCS reports "did not answer" after ~6 s) and the file picker / progress UI on screen. Throughput over a telemetry radio is limited by CAN_FRAME messages (about 37 per 256-byte chunk), so large images are slow there. **CAN FD:** the service takes `CANFD_FRAME` as well as `CAN_FRAME` (in and out). Each node's frame type is learned from its own NodeStatus (`NodeView.fd`, shown as "FD" on the CAN page) and requests to it go out in the same type; answers are decoded by the type they arrived in. FD framing follows libcanard: 63 data bytes plus the tail byte, lengths padded with zeros to 12/16/20/24/32/48/64 before the tail byte, padding included in the multi-frame CRC. FD never uses tail-array optimization, so the types with a trailing array (node name, parameter name, path, file data, update message) carry a length prefix there (`dsdl.rs` `tao` flag; `Read.Response` data is 9 bits long and shifts the data off byte alignment). Verified byte for byte against pydronecan (framing + array prefix, 1/2/5-frame cases) and end to end in SITL with `CAN_D1_UC_OPTION` bit 2 (EnableCanfd): the autopilot's own node and an **AP_Periph with `CAN_FDMODE 1`** both report FD, and the full `sitl_dronecan` run (583 parameters, write, save, restart, EEPROM persistence) passes against the real libcanard code; the pydronecan bootloader delivered the 70000-byte image over FD in 4.0 s with no retries (classic: 10.5 s, 5 retries). **Not done / not needed:** dynamic node id allocation. The GCS reaches the bus only through the autopilot, and ArduPilot's own DNA server always runs there (it allocated node 125 to AP_Periph in every test), so a second allocator could only fight it.

## JIYI P2 support (`services/p2/`, `core/transport/stream.rs`)

The JIYI P2 is an ArduCopter 3.x board that speaks MAVLink 1 with start byte **0xEB** instead of 0xFE. Everything P2-specific is fenced so other autopilots (APM, Pixhawk, Cube…) behave exactly as before:

- **Transport shim** (`stream.rs`): a 0xEB byte is treated as a frame only when the header is plausible (known message id with its exact v1 length) *and* the CRC verifies after the start byte is rewritten to 0xFE. Anything else is line noise and skipped. Only a verified P2 frame sets `LinkFlags::p2`; any verified standard frame clears it. While `p2` is set, replies are MAVLink 1 with 0xEB. Only serial-style transports use this path (UDP/TCP use the `mavlink` crate's connection and never flag P2).
- **`VehicleState::p2_link`** mirrors the flag for the services and UI.
- **`P2Service`**: asks for the old firmware's data streams (REQUEST_DATA_STREAM, because SET_MESSAGE_INTERVAL is ignored) and runs the pre-arm "self test" (PREFLIGHT_CALIBRATION p6=2, then sorts the PreArm STATUSTEXTs by sensor). It sends nothing unless `p2_link` is true.
- **Setup layer** (`p2/setup.rs`, `p2/model.rs`, pure + tested): airframe (`SHAPE`+`FRAME`), receiver type (`RC_TYPE`), battery protection and voltage calibration, stability gains, fly feeling, return height. Writes go through the normal `ParamClient` and refuse a parameter the board has not reported (type unknown). The P2 page (`ui/p2/P2Page.tsx`) and its nav tab appear only when the board owns `JIYIVERSION`.
- **Accelerometer calibration** (`CalibrationService::start_with_p2`): the old firmware never ACKs the start command and confirms each pose with a COMMAND_ACK ("press any key"), so on a P2 link the start is sent untracked, confirmation is an ACK, and cancel only resets the UI state. On every other link the original path runs unchanged.
- **Not covered**: the compass is calibrated from the transmitter sticks (no GCS command); firmware flashing uses the generic `.apj/.px4` flasher (the vendor's own package format is not supported); P2 over UDP/TCP bridges is not detected.

Not tested on real hardware: the wire behaviour is inferred from the vendor tool (`gcs.exe`) and checked against simulated boards (unit tests plus a receive→router→service→transmit test over the real `StreamConnection`). Two inferred details to verify on a board: the COMMAND_ACK `command` field the firmware expects during accelerometer calibration, and PREFLIGHT_CALIBRATION `param6 = 2` as the self-test trigger.


## iOS (iPhone) port

Same Tauri app and gcs-core. The `gcs-android` plugin crate has an iOS half in Swift (`plugins/gcs-android/ios`): screen-on, TTS, BLE UART (CoreBluetooth, ports named `ble:<peripheral UUID>`), files (security-scoped URLs), HLS/MP4 video (AVPlayer, `behind` = under a transparent web view). Pure logic (port names, BLE profile table) lives in the separate `ios/GcsCore` package so `swift test` runs on the Mac. iOS has no USB serial, no Bluetooth Classic (so the Skydroid T10, which is SPP, cannot connect to an iPhone directly), no RTSP yet and no foreground service. Links on iPhone: UDP/TCP, Simulator backend, BLE UART. UI: `ui/platform.ts` (`isIOS`), `ui/ios.css` (safe-area), USB/Serial/Bluetooth options hidden. Run recipe and gotchas: `docs/superpowers/plans/2026-12-17-ios-port.md`. Verified: Swift compiles for iOS, 7 Swift unit tests, app builds and launches in the iPhone 17 simulator (portrait). Not verified: BLE (no Bluetooth in the simulator), video, file open/save, landscape, real iPhone.
