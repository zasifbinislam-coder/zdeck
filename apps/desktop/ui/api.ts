// Typed bridge to the Rust side. Shapes mirror the serde output of gcs-core / src-tauri.
import { invoke } from "@tauri-apps/api/core";
import { listen, type UnlistenFn } from "@tauri-apps/api/event";

export type Autopilot = "ArduPilot" | "Px4" | "Other";
export type VehicleClass = "Copter" | "Plane" | "Rover" | "Sub" | "Other";
export type ParamType = "U8" | "I8" | "U16" | "I16" | "U32" | "I32" | "U64" | "I64" | "F32" | "F64";
export type RowStatus = "clean" | "modified" | "writing" | "failed";

export type Transport =
  | { kind: "serial"; port: string; baud: number | null }
  | { kind: "udp"; bind: string }
  | { kind: "tcp"; addr: string }
  | { kind: "ble"; id: string; name?: string | null }
  | { kind: "tlog"; path: string; speed: number };

export type PortKind = "autopilot" | "radio" | "bluetooth" | "other";
export interface PortInfo {
  name: string;
  kind: PortKind;
  label: string;
}
export interface BleDevice {
  id: string;
  name: string;
  rssi: number | null;
  likely: boolean;
}
export interface AutoConnectProgress {
  message: string;
  done: boolean;
  found: string | null;
}

export type FlightAction =
  | { kind: "takeoff"; alt: number }
  | { kind: "return_home" }
  | { kind: "land" }
  | { kind: "pause" }
  | { kind: "resume" }
  | { kind: "go_to"; lat: number; lon: number; alt: number | null }
  | { kind: "start_mission"; alt: number };

export type EnergyState = "unknown" | "ok" | "return_soon" | "return_now";
export interface Energy {
  state: EnergyState;
  burn_pct_min: number | null;
  time_left_s: number | null;
  dist_home_m: number | null;
  return_time_s: number | null;
  return_cost_pct: number | null;
  margin_pct: number | null;
  return_range_m: number | null;
  home: [number, number] | null;
  wind: [number, number] | null;
  capacity_mah: number | null;
}
export interface EnergyConfig {
  cruise_mps: number;
  descent_mps: number;
  reserve_pct: number;
  typical_flight_min: number;
}
export interface MissionEstimate {
  distance_m: number;
  time_s: number;
  battery_use_pct: number;
  end_pct: number;
  verdict: "ok" | "tight" | "too_long";
  measured_burn: boolean;
}
export type HealthState = "good" | "check" | "bad" | "unknown";
export interface HealthItem {
  id: string;
  name: string;
  state: HealthState;
  value: string;
  advice: string;
  metric: number | null;
}

// ---- Terrain ----
export type TerrainStatus = "ok" | "warn" | "bad" | "collision" | "unknown";
export interface TerrainReport {
  status: TerrainStatus;
  min_clearance_m: number | null;
  issues: { item: number; clearance_m: number; lat: number; lon: number }[];
  /** [distance m, drone AMSL m, ground AMSL m] */
  profile: [number, number, number][];
  message: string;
}

// ---- After-landing analysis ----
export type FindingLevel = "good" | "info" | "warn" | "bad";
export interface Finding {
  id: string;
  level: FindingLevel;
  title: string;
  detail: string;
  advice: string;
}
export interface FlightAnalysis {
  findings: Finding[];
  motors: [number, number][];
  motor_dev_pct: number[];
  hover_throttle: number | null;
  hover_s: number;
}

// ---- Garage ----
export interface Reminder {
  id: string;
  title: string;
  every_hours: number;
  done_at_s: number;
}
export interface GarageVehicle {
  id: string;
  name: string;
  autopilot: Autopilot;
  class: VehicleClass;
  firmware: string | null;
  first_seen: number;
  last_seen: number;
  flights: number;
  flight_time_s: number;
  battery_id: string | null;
  reminders: Reminder[];
  notes: string;
}
export interface BatterySample {
  t: number;
  mohm_cell: number | null;
  used_pct: number | null;
  min_cell_v: number | null;
}
export interface GarageBattery {
  id: string;
  name: string;
  capacity_mah: number | null;
  cells: number | null;
  serial: string | null;
  created: number;
  cycles: number;
  flights: number;
  retired: boolean;
  history: BatterySample[];
}
export interface DueReminder {
  vehicle_id: string;
  reminder_id: string;
  title: string;
  overdue_h: number;
}
export interface GarageView {
  vehicles: GarageVehicle[];
  batteries: GarageBattery[];
  due: DueReminder[];
  current: string | null;
}
export interface FlightRecord {
  id: string;
  vehicle_id: string;
  battery_id: string | null;
  start: number;
  duration_s: number;
  max_alt_m: number;
  max_dist_m: number;
  distance_m: number;
  start_pct: number | null;
  end_pct: number | null;
  used_mah: number | null;
  min_voltage: number | null;
  burn_pct_min: number | null;
  health_score: number | null;
  health: { id: string; state: HealthState; value: string; metric: number | null }[];
  home: [number, number] | null;
  incomplete: boolean;
  params: string | null;
  analysis?: FlightAnalysis | null;
}
export interface SnapshotInfo {
  path: string;
  time: number;
  count: number;
  changes: number;
}
export interface HealthReport {
  score: number | null;
  grade: string;
  items: HealthItem[];
}

export type ReadyLevel = "no_vehicle" | "not_ready" | "caution" | "ready" | "flying";
export type CheckState = "ok" | "warn" | "fail" | "unknown";
export type CalFix = "accel" | "compass" | "radio";
export interface ReadyCheck {
  id: string;
  state: CheckState;
  label: string;
  fix: CalFix | null;
}
export interface Readiness {
  level: ReadyLevel;
  headline: string;
  checks: ReadyCheck[];
}

export interface VehicleInfo {
  system_id: number;
  component_id: number;
  autopilot: Autopilot;
  vehicle_type: string;
  class: VehicleClass;
  armed: boolean;
  custom_mode: number;
}

/** Another vehicle on the link with what it last reported (fleet view). Fields are null until heard. */
export interface FleetMember {
  info: VehicleInfo | null;
  lat_deg: number | null;
  lon_deg: number | null;
  alt_rel_m: number | null;
  heading_deg: number | null;
  battery_pct: number | null;
  voltage_v: number | null;
  mode: string;
}

export interface VehicleStatus {
  connected: boolean;
  link_up: boolean;
  vehicle_alive: boolean;
  vehicle: VehicleInfo | null;
  /** Other vehicles heard on the same link. */
  others: VehicleInfo[];
  fleet: FleetMember[];
  mode: string | null;
  packets_rx: number;
  link: string | null;
  low_bandwidth: boolean;
  error: string | null;
}

export interface VideoStatus {
  state: "idle" | "connecting" | "playing" | "ended" | "error";
  error: string | null;
  width: number;
  height: number;
}

export interface CalCheck {
  id: string;
  state: "ok" | "warn" | "fail" | "unknown";
  label: string;
  detail: string;
  fix: CalFix | null;
}

export interface Aircraft {
  icao: string;
  callsign: string;
  lat: number;
  lon: number;
  alt: number;
  heading: number;
  speed: number;
  climb: number;
  age_s: number;
}

export type PayloadAction =
  | { kind: "gimbal"; pitch: number; yaw: number }
  | { kind: "photo" }
  | { kind: "interval"; seconds: number; count: number }
  | { kind: "stop_photos" }
  | { kind: "video_start" }
  | { kind: "video_stop" };

export interface InspectorRow {
  sys: number;
  comp: number;
  id: number;
  name: string;
  count: number;
  hz: number;
  age_ms: number;
}

export interface LogEntryInfo {
  id: number;
  time_utc: number;
  size: number;
}
export interface LogDownload {
  id: number;
  received: number;
  total: number;
  active: boolean;
  done: boolean;
  error: string | null;
  rate: number;
}
export interface LogSnapshot {
  entries: LogEntryInfo[];
  listing: boolean;
  listed: boolean;
  error: string | null;
  download: LogDownload | null;
}

export interface PidSample {
  t: number;
  desired: number;
  achieved: number;
  p: number;
  i: number;
  d: number;
  ff: number;
}
export interface AxisData {
  axis: string;
  samples: PidSample[];
}

export interface DownloadProgress {
  received: number;
  total: number | null;
  active: boolean;
  complete: boolean;
}

export interface ParamsSummary {
  version: number;
  count: number;
  dirty: number;
  progress: DownloadProgress;
  autopilot: Autopilot;
}

export interface ParamRow {
  name: string;
  group: string;
  value: string;
  pending: string | null;
  status: RowStatus;
  error: string | null;
  ptype: ParamType;
  display_name: string | null;
  description: string;
  long_description: string;
  units: string | null;
  min: number | null;
  max: number | null;
  values: [number, string][];
  /** Bitmask parameters: [bit index, label]. */
  bits: [number, string][];
  /** Firmware default when the metadata has one (PX4). */
  default: number | null;
  read_only: boolean;
  reboot_required: boolean;
}

export interface StageReport {
  staged: number;
  unchanged: number;
  unknown: string[];
  skipped: string[];
  invalid: [string, string][];
}

export type DiffKind = "changed" | "only_in_left" | "only_in_right";
export interface DiffEntry {
  name: string;
  kind: DiffKind;
  left: string | null;
  right: string | null;
}
export type DiffSource = { kind: "file"; path: string } | { kind: "defaults" };

export type LinkEvent =
  | { type: "Connecting"; attempt: number }
  | { type: "Connected" }
  | { type: "Disconnected"; reason: string; retry_in: { secs: number; nanos: number } }
  | ({ type: "VehicleDetected" } & VehicleInfo);

export type ParamEvent =
  | { type: "DownloadComplete"; received: number }
  | { type: "DownloadIncomplete"; received: number; total: number; missing: number[] }
  | { type: "WriteOk"; name: string }
  | { type: "WriteFailed"; name: string; reason: string }
  | { type: "ReadOk"; name: string }
  | { type: "ReadFailed"; name: string }
  | { type: "Error"; message: string };

/** One-off vehicle operations (the Actions page). Mirrors `core::ops::VehicleOp` in Rust. */
export type VehicleOp =
  | { op: "calibrate_baro" | "mission_start" | "reboot_autopilot" | "reboot_mass_storage" | "battery_reset" | "terminate_flight" | "parachute_release" | "format_sd" | "script_stop" | "script_restart" | "set_home_here" | "system_time" }
  | { op: "set_home" | "set_ekf_origin"; lat: number; lon: number; alt: number }
  | { op: "set_servo"; channel: number; pwm: number }
  | { op: "set_relay"; index: number; on: boolean }
  | { op: "repeat_servo"; channel: number; pwm: number; count: number; cycle_s: number }
  | { op: "repeat_relay"; index: number; count: number; cycle_s: number }
  | { op: "aux_function"; function: number; position: number }
  | { op: "custom"; command: number; params: number[] };

/** Log viewer (DataFlash `.bin`). */
export interface SikParam { id: number; name: string; value: number; help: string; min: number | null; max: number | null; choices: number[] | null; read_only: boolean }
export interface SikRead { version: string; params: SikParam[] }
export interface SikBoth { local: SikRead; remote: SikRead | null; remote_error: string | null }
export interface SikChange { id: number; value: number }

export interface FtpEntry { name: string; is_dir: boolean; size: number }
export interface FtpProgress { busy: boolean; op: string; path: string; done: number; total: number; error: string | null }

/** DroneCAN (CAN peripherals behind the autopilot). */
export type CanValue =
  | { type: "empty" }
  | { type: "int"; value: number }
  | { type: "real"; value: number }
  | { type: "bool"; value: boolean }
  | { type: "str"; value: string };
export type CanLimit = { type: "empty" } | { type: "int"; value: number } | { type: "real"; value: number };
export interface CanNodeParam { name: string; value: CanValue; default: CanValue; min: CanLimit; max: CanLimit }
export interface CanNodeStatus { uptime_sec: number; health: number; mode: number; sub_mode: number; vendor_code: number }
export interface CanNodeInfo {
  status: CanNodeStatus; sw_major: number; sw_minor: number; sw_flags: number; vcs_commit: number; image_crc: number;
  hw_major: number; hw_minor: number; unique_id: number[]; certificate: number[]; name: string;
}
export interface CanNode { id: number; fd: boolean; online: boolean; age_ms: number; status: CanNodeStatus; info: CanNodeInfo | null }
export interface CanUpdate { node: number; total: number; sent: number; phase: "starting" | "sending" | "finishing" | "done" | "failed"; error: string | null }
export interface CanState { enabled: boolean; bus: number; node_id: number; frames: number; nodes: CanNode[]; listing: { node: number; done: number } | null; update: CanUpdate | null }

export interface DfField { name: string; unit: string; plot: boolean }
export interface DfMsg { name: string; count: number; fields: DfField[]; instances: number[] }
export interface DfOverview {
  name: string;
  size: number;
  messages: number;
  start_s: number;
  duration_s: number;
  skipped_bytes: number;
  firmware: string;
  vehicle: string;
  types: DfMsg[];
}
export interface DfSeries { points: [number, number][]; count: number; min: number; max: number; mean: number }
export interface DfEvent { t: number; kind: "mode" | "msg" | "err" | "event"; text: string }
export interface DfCheck { name: string; status: "good" | "warn" | "fail" | "info" | "na"; detail: string; heuristic: boolean }

export interface DfFftSource { id: string; label: string; sample_rate: number; samples: number; limited: boolean }
export interface DfPeak { freq: number; db: number }
export interface DfSpectrum { source: string; sample_rate: number; window: number; segments: number; freqs: number[]; x: number[]; y: number[]; z: number[]; peaks: DfPeak[] }
export interface DfNotchAdvice { params: [string, number][]; notes: string[] }

/** A recorded session (`.tlog`) that can be replayed. */
export interface TlogInfo {
  name: string;
  size: number;
  /** Unix seconds of the last write. */
  modified: number;
}

// ---- JIYI P2 ----
export type P2RcType = "Pwm" | "Ppm" | "Sbus";
export type P2FlyFeeling = "Soft" | "Sport" | "ByRemote";
export type P2Check = "Pending" | "Ok" | "Problem";
export interface P2Frame {
  id: string;
  label: string;
  motors: number;
  shape: number;
  frame: number;
  pro_only: boolean;
}
export interface P2Settings {
  detected: boolean;
  version: number | null;
  model: string;
  frame: string | null;
  rc_type: P2RcType | null;
  battery_landing: boolean | null;
  battery_first_alarm: number | null;
  battery_alarm: number | null;
  battery_mult: number | null;
  gain_roll: number | null;
  gain_pitch: number | null;
  gain_yaw: number | null;
  fly_feeling: P2FlyFeeling | null;
  return_height_m: number | null;
}
export interface P2FcTest {
  phase: "Idle" | "Running" | "Done";
  rc: P2Check;
  accel: P2Check;
  baro: P2Check;
  compass: P2Check;
  gps: P2Check;
  problems: string[];
  passed: boolean;
}
export interface P2Info {
  settings: P2Settings;
  state: { version: number; link_is_p2: boolean; streaming: boolean; test: P2FcTest };
  frames: P2Frame[];
}

// ---- Calibration / setup ----
export type CalPhase = "Idle" | "Starting" | "Running" | "Success" | "Failed";
export type AccelPose = "Level" | "Left" | "Right" | "NoseDown" | "NoseUp" | "Back";
export const ALL_POSES: AccelPose[] = ["Level", "Left", "Right", "NoseDown", "NoseUp", "Back"];

export interface AccelState {
  phase: CalPhase;
  pose: AccelPose | null;
  completed: AccelPose[];
  needs_confirm: boolean;
  sampling: boolean;
  message: string;
}

export interface CompassProgress {
  id: number;
  pct: number;
  status: string;
  attempt: number;
  done: boolean;
  ok: boolean;
  fitness: number | null;
  offsets: [number, number, number] | null;
  autosaved: boolean;
}

export interface SphereFit {
  center: [number, number, number];
  radius: number;
  rms: number;
}

export interface MagState {
  phase: CalPhase;
  compasses: CompassProgress[];
  px4_pct: number | null;
  px4_current: AccelPose | null;
  px4_completed: AccelPose[];
  needs_accept: boolean;
  reboot_required: boolean;
  message: string;
  samples: number;
  fit: SphereFit | null;
  coverage: number;
}

export type RcCalStep = "Idle" | "Recording" | "Centering" | "Done";
export interface RcRange {
  min: number;
  max: number;
  trim: number;
}
export interface RcState {
  channels: number[];
  count: number;
  rssi: number;
  receiving: boolean;
  step: RcCalStep;
  ranges: RcRange[];
}
export interface RcMap {
  roll: number;
  pitch: number;
  throttle: number;
  yaw: number;
}

/** Level-horizon and gyro calibration: one command, one answer. */
export interface QuickCalState {
  kind: "level" | "gyro" | null;
  phase: CalPhase;
  message: string;
}

/** ESC calibration (PX4 over MAVLink; ArduPilot uses the ESC_CALIBRATION parameter). */
export interface EscCalState {
  phase: CalPhase;
  message: string;
}

export interface CalibSnapshot {
  version: number;
  accel: AccelState;
  mag: MagState;
  rc: RcState;
  quick: QuickCalState;
  esc: EscCalState;
  log: { severity: string; text: string }[];
}

export type CalCommand =
  | { type: "StartAccel" }
  | { type: "Level" }
  | { type: "Gyro" }
  | { type: "Esc" }
  | { type: "ConfirmAccel" }
  | { type: "CancelAccel" }
  | { type: "StartMag" }
  | { type: "AcceptMag" }
  | { type: "CancelMag" }
  | { type: "RcStream"; on: boolean }
  | { type: "RcStart" }
  | { type: "RcNext" }
  | { type: "RcFinish"; map: RcMap }
  | { type: "RcCancel" }
  | { type: "ClearLog" };

export interface FlightModeSlot {
  slot: number;
  pwm_min: number;
  pwm_max: number;
  param: string;
  mode: number | null;
}
export interface FlightModeConfig {
  channel: number | null;
  channel_param: string;
  channel_choices: number[];
  slots: FlightModeSlot[];
  options: [number, string][];
  note: string | null;
}
export interface SetupInfo {
  autopilot: Autopilot;
  class: VehicleClass;
  params_loaded: boolean;
  rc_map: RcMap;
  flight_modes: FlightModeConfig;
}

// ---- Firmware flasher ----
export type FlashStage =
  | "Idle"
  | "Rebooting"
  | "WaitingForBootloader"
  | "Identifying"
  | "Erasing"
  | "Writing"
  | "Verifying"
  | "Booting"
  | "Done"
  | "Failed"
  | "Cancelled";

export interface FirmwareSummary {
  board_id: number;
  board_revision: number | null;
  magic: string | null;
  summary: string | null;
  description: string | null;
  version: string | null;
  git_identity: string | null;
  build_time: number | null;
  image_size: number;
}

export interface BoardInfo {
  bl_rev: number;
  board_id: number;
  board_rev: number;
  flash_size: number;
}

export interface FlashState {
  version: number;
  stage: FlashStage;
  stage_progress: number;
  overall: number;
  message: string;
  port: string | null;
  board: BoardInfo | null;
  firmware: FirmwareSummary | null;
  bytes_written: number;
  bytes_total: number;
  erased: boolean;
  error: string | null;
  log: string[];
}

export type FlashMode = { kind: "reboot" } | { kind: "plug" };

// ---- Mission / map ----
export interface GeoPoint {
  lat: number;
  lon: number;
  alt: number;
}
export interface MissionItem {
  command: number;
  frame: number;
  params: [number, number, number, number];
  lat: number;
  lon: number;
  alt: number;
  autocontinue: boolean;
}
export interface Plan {
  home: GeoPoint | null;
  items: MissionItem[];
}
export type TransferKind = "Upload" | "Download" | "Clear" | "SetCurrent";
export interface MissionSnapshot {
  version: number;
  busy: TransferKind | null;
  done: number;
  total: number;
  last: { kind: TransferKind; ok: boolean; message: string } | null;
  result_seq: number;
  download_seq: number;
  current: number | null;
  reached: number | null;
  vehicle: { lat: number; lon: number; alt_rel: number; alt_amsl: number; heading: number } | null;
  home: GeoPoint | null;
}
export interface CameraSpec {
  sensor_width_mm: number;
  sensor_height_mm: number;
  image_width_px: number;
  image_height_px: number;
  focal_length_mm: number;
}
export interface SurveyParams {
  polygon: [number, number][];
  altitude_m: number;
  frame: number;
  camera: CameraSpec;
  front_overlap_pct: number;
  side_overlap_pct: number;
  bearing_deg: number | null;
  turnaround_m: number;
  trigger: boolean;
}
export interface SurveyResult {
  items: MissionItem[];
  lines: [[number, number], [number, number]][];
  stats: {
    bearing_deg: number;
    line_spacing_m: number;
    trigger_distance_m: number;
    gsd_cm: number;
    footprint_w_m: number;
    footprint_h_m: number;
    area_m2: number;
    lines: number;
    distance_m: number;
    photos: number;
  };
}
export type TileLayerId = "osm" | "satellite" | "labels" | "mapbox" | "terrain";
export interface PrefetchProgress {
  report: { total: number; downloaded: number; cached: number; failed: number };
  done: boolean;
  error: string | null;
}

// ---- Flight telemetry / alerts ----
export interface FlightTelemetry {
  version: number;
  alive: boolean;
  roll: number;
  pitch: number;
  heading: number;
  airspeed: number;
  groundspeed: number;
  climb: number;
  alt_rel: number;
  alt_amsl: number;
  throttle: number;
  lat: number;
  lon: number;
  gps: { fix: number; sats: number | null; hdop: number | null };
  battery: { voltage: number | null; current: number | null; remaining: number | null; consumed_mah: number | null };
  rssi: number | null;
  armed: boolean;
  mode: string;
  custom_mode: number;
  system_status: string;
  nav: { valid: boolean; wp_dist: number; target_bearing: number; nav_bearing: number; alt_error: number };
  readiness: Readiness;
  low_bandwidth: boolean;
  energy: Energy;
  health: HealthReport;
  identity: { uid: number; firmware: string; board_version: number } | null;
  smart_battery: { serial: string; name: string; capacity_mah: number | null; cycles: number | null } | null;
  analysis: FlightAnalysis | null;
  analysis_seq: number;
  flight_time_s: number;
}
export type Severity = "Info" | "Warning" | "Critical";
export interface Alert {
  kind: string;
  severity: Severity;
  text: string;
  speech: string;
}
export interface AlertConfig {
  low_battery_pct: number;
  critical_battery_pct: number;
  gps_loss_grace_s: number;
}

export const api = {
  listSerialPorts: () => invoke<string[]>("list_serial_ports"),
  listPorts: () => invoke<PortInfo[]>("list_ports"),
  bleScan: (secs?: number) => invoke<BleDevice[]>("ble_scan", { secs: secs ?? null }),
  autoConnect: () => invoke<Transport>("auto_connect"),
  autoConnectCancel: () => invoke<void>("auto_connect_cancel"),
  energyConfig: (cfg: EnergyConfig | null) => invoke<EnergyConfig>("energy_config", { cfg }),
  missionEstimate: (plan: Plan, startPct?: number) => invoke<MissionEstimate | null>("mission_estimate", { plan, startPct: startPct ?? null }),
  terrainCheck: (plan: Plan) => invoke<TerrainReport>("terrain_check", { plan }),
  garageState: () => invoke<GarageView>("garage_state"),
  garageFlights: (vehicleId: string, limit?: number) => invoke<FlightRecord[]>("garage_flights", { vehicleId, limit: limit ?? null }),
  garageUpdateVehicle: (vehicleId: string, name: string | null, notes: string | null) => invoke<void>("garage_update_vehicle", { vehicleId, name, notes }),
  garageMarkDone: (vehicleId: string, reminderId: string) => invoke<void>("garage_mark_done", { vehicleId, reminderId }),
  garageSetReminders: (vehicleId: string, reminders: Reminder[]) => invoke<void>("garage_set_reminders", { vehicleId, reminders }),
  garageAddBattery: (name: string, capacityMah: number | null, cells: number | null) => invoke<string>("garage_add_battery", { name, capacityMah, cells }),
  garageUpdateBattery: (batteryId: string, patch: { name?: string; capacityMah?: number; cells?: number; retired?: boolean }) =>
    invoke<void>("garage_update_battery", { batteryId, name: patch.name ?? null, capacityMah: patch.capacityMah ?? null, cells: patch.cells ?? null, retired: patch.retired ?? null }),
  garageSelectBattery: (vehicleId: string, batteryId: string | null) => invoke<void>("garage_select_battery", { vehicleId, batteryId }),
  garageSnapshots: (vehicleId: string) => invoke<SnapshotInfo[]>("garage_snapshots", { vehicleId }),
  vehicleAction: (action: FlightAction) => invoke<void>("vehicle_action", { action }),
  connect: (transport: Transport) => invoke<void>("connect", { transport }),
  selectVehicle: (systemId: number) => invoke<void>("select_vehicle", { systemId }),
  /** Demo mode: connect to the built-in simulated vehicle. */
  connectSim: () => invoke<void>("connect_sim"),
  disconnect: () => invoke<void>("disconnect"),
  paramRequestAll: () => invoke<void>("param_request_all"),
  paramRows: () => invoke<ParamRow[]>("param_rows"),
  paramStage: (name: string, value: string) => invoke<void>("param_stage", { name, value }),
  paramDiscard: (name: string | null) => invoke<void>("param_discard", { name }),
  paramCommit: () => invoke<void>("param_commit"),
  paramRead: (name: string) => invoke<void>("param_read", { name }),
  paramLoadFile: (path: string) => invoke<StageReport>("param_load_file", { path }),
  paramSaveFile: (path: string) => invoke<number>("param_save_file", { path }),
  paramDiff: (source: DiffSource) => invoke<DiffEntry[]>("param_diff", { source }),
  paramLoadMetadata: (path: string) => invoke<number>("param_load_metadata", { path }),
  paramWrite: (name: string, value: string) => invoke<void>("param_write", { name, value }),
  trafficList: () => invoke<Aircraft[]>("traffic_list"),
  payload: (action: PayloadAction) => invoke<void>("payload", { action }),
  consoleOpen: (open: boolean) => invoke<void>("console_open", { open }),
  consoleSend: (line: string) => invoke<void>("console_send", { line }),
  consoleRead: (from: number) => invoke<{ next: number; text: string }>("console_read", { from }),
  consoleClear: () => invoke<void>("console_clear"),
  geoDownload: (kind: "fence" | "rally") => invoke<MissionItem[]>("geo_download", { kind }),
  geoUpload: (kind: "fence" | "rally", items: MissionItem[]) => invoke<void>("geo_upload", { kind, items }),
  geoClear: (kind: "fence" | "rally") => invoke<void>("geo_clear", { kind }),
  motorTest: (motor: number, percent: number, seconds: number, count: number) => invoke<void>("motor_test", { motor, percent, seconds, count }),
  inspectorList: () => invoke<InspectorRow[]>("inspector_list"),
  inspectorMessage: (sys: number, comp: number, id: number) => invoke<Record<string, unknown> | null>("inspector_message", { sys, comp, id }),
  inspectorClear: () => invoke<void>("inspector_clear"),
  tlogList: () => invoke<TlogInfo[]>("tlog_list"),
  tlogReplay: (name: string, speed: number) => invoke<void>("tlog_replay", { name, speed }),
  tlogDelete: (name: string) => invoke<void>("tlog_delete", { name }),
  tlogExport: (name: string, path: string) => invoke<void>("tlog_export", { name, path }),
  logList: () => invoke<void>("log_list"),
  logState: () => invoke<LogSnapshot>("log_state"),
  logDownload: (id: number, path: string) => invoke<void>("log_download", { id, path }),
  logCancel: () => invoke<void>("log_cancel"),
  logErase: () => invoke<void>("log_erase"),
  vehicleOperate: (op: VehicleOp) => invoke<string>("vehicle_operate", { op }),
  ftpList: (path: string) => invoke<FtpEntry[]>("ftp_list", { path }),
  ftpDownload: (path: string, dest: string) => invoke<number>("ftp_download", { path, dest }),
  ftpUpload: (src: string, path: string) => invoke<number>("ftp_upload", { src, path }),
  ftpDelete: (path: string, isDir: boolean) => invoke<void>("ftp_delete", { path, isDir }),
  ftpMkdir: (path: string) => invoke<void>("ftp_mkdir", { path }),
  ftpProgress: () => invoke<FtpProgress>("ftp_progress"),
  ftpCancel: () => invoke<void>("ftp_cancel"),
  dronecanEnable: (enabled: boolean, bus: number) => invoke<void>("dronecan_enable", { enabled, bus }),
  dronecanState: () => invoke<CanState>("dronecan_state"),
  dronecanInfo: (node: number) => invoke<CanNodeInfo>("dronecan_info", { node }),
  dronecanParams: (node: number) => invoke<CanNodeParam[]>("dronecan_params", { node }),
  dronecanSetParam: (node: number, name: string, value: CanValue) => invoke<CanNodeParam>("dronecan_set_param", { node, name, value }),
  dronecanSave: (node: number) => invoke<void>("dronecan_save", { node }),
  dronecanRestart: (node: number) => invoke<void>("dronecan_restart", { node }),
  /** Blocks until the node runs the new firmware; progress comes from `dronecanState().update`. */
  dronecanUpdateFirmware: (node: number, src: string) => invoke<void>("dronecan_update_firmware", { node, src }),
  dronecanCancelUpdate: () => invoke<void>("dronecan_cancel_update"),
  sikRead: (port: string, baud: number, withRemote: boolean) => invoke<SikBoth>("sik_read", { port, baud, withRemote }),
  sikApply: (port: string, baud: number, local: SikChange[], remote: SikChange[]) => invoke<void>("sik_apply", { port, baud, local, remote }),
  fileReadBytes: (path: string) => invoke<number[]>("file_read_bytes", { path }),
  dflogOpen: (path: string) => invoke<DfOverview>("dflog_open", { path }),
  dflogSeries: (items: { msg: string; field: string; instance: number | null }[], range: [number, number] | null, maxPoints: number) =>
    invoke<DfSeries[]>("dflog_series", { items, range, maxPoints }),
  dflogEvents: () => invoke<DfEvent[]>("dflog_events"),
  dflogParams: () => invoke<[string, number][]>("dflog_params"),
  dflogAnalyze: () => invoke<DfCheck[]>("dflog_analyze"),
  dflogExport: (kind: "kml" | "gpx" | "csv", msg: string | null, path: string) => invoke<void>("dflog_export", { kind, msg, path }),
  dflogClose: () => invoke<void>("dflog_close"),
  dflogFftSources: () => invoke<DfFftSource[]>("dflog_fft_sources"),
  dflogFft: (source: string, window: number) => invoke<{ spectrum: DfSpectrum; advice: DfNotchAdvice | null }>("dflog_fft", { source, window }),
  tuningStream: (on: boolean) => invoke<void>("tuning_stream", { on }),
  tuningSamples: (axis: string, since: number) => invoke<AxisData>("tuning_samples", { axis, since }),
  p2SetMode: (enabled: boolean) => invoke<void>("p2_set_mode", { enabled }),
  p2Info: () => invoke<P2Info>("p2_info"),
  p2Refresh: () => invoke<void>("p2_refresh"),
  p2StartTest: () => invoke<void>("p2_command", { cmd: { type: "StartFcTest" } }),
  p2SetFrame: (id: string) => invoke<void>("p2_set_frame", { id }),
  p2SetRcType: (rcType: P2RcType) => invoke<void>("p2_set_rc_type", { rcType }),
  p2SetBattery: (landing: boolean, first: number, critical: number) => invoke<void>("p2_set_battery", { landing, first, critical }),
  p2CalibrateBattery: (measured: number, displayed: number) => invoke<number>("p2_calibrate_battery", { measured, displayed }),
  p2SetGains: (roll: number, pitch: number, yaw: number) => invoke<void>("p2_set_gains", { roll, pitch, yaw }),
  p2SetFlyFeeling: (feeling: P2FlyFeeling) => invoke<void>("p2_set_fly_feeling", { feeling }),
  p2SetReturnHeight: (meters: number) => invoke<void>("p2_set_return_height", { meters }),
  calib: (cmd: CalCommand) => invoke<void>("calib_command", { cmd }),
  calibState: () => invoke<CalibSnapshot>("calib_state"),
  calibMagPoints: (from: number) => invoke<[number, number, number][]>("calib_mag_points", { from }),
  videoShow: (url: string, x: number, y: number, w: number, h: number, tcp: boolean, behind = false) => invoke<void>("video_show", { url, x, y, w, h, tcp, behind }),
  videoHide: () => invoke<void>("video_hide"),
  videoStatus: () => invoke<VideoStatus>("video_status"),
  calibrationCheck: () => invoke<CalCheck[]>("calibration_check"),
  setupInfo: () => invoke<SetupInfo>("setup_info"),
  rcSave: () => invoke<number>("rc_save"),
  flashInspect: (path: string) => invoke<FirmwareSummary>("flash_inspect", { path }),
  flashStart: (path: string, mode: FlashMode) => invoke<void>("flash_start", { path, mode }),
  flashCancel: () => invoke<void>("flash_cancel"),
  flashState: () => invoke<FlashState | null>("flash_state"),
  missionUpload: (plan: Plan) => invoke<void>("mission_upload", { plan }),
  missionDownload: () => invoke<void>("mission_download"),
  missionClear: () => invoke<void>("mission_clear"),
  missionSetCurrent: (index: number) => invoke<void>("mission_set_current", { index }),
  missionDownloaded: () => invoke<Plan | null>("mission_downloaded"),
  missionState: () => invoke<MissionSnapshot>("mission_state"),
  missionStream: (on: boolean) => invoke<void>("mission_stream", { on }),
  surveyGenerate: (params: SurveyParams) => invoke<SurveyResult>("survey_generate", { params }),
  planSave: (path: string, plan: Plan) => invoke<void>("plan_save", { path, plan }),
  planLoad: (path: string) => invoke<Plan>("plan_load", { path }),
  tilesEstimate: (bbox: [number, number, number, number], zmin: number, zmax: number) => invoke<number>("tiles_estimate", { bbox, zmin, zmax }),
  tilesPrefetch: (layer: TileLayerId, bbox: [number, number, number, number], zmin: number, zmax: number, token: string | null) =>
    invoke<void>("tiles_prefetch", { layer, bbox, zmin, zmax, token }),
  tilesCancel: () => invoke<void>("tiles_cancel"),
  telemetryState: () => invoke<FlightTelemetry>("telemetry_state"),
  vehicleArm: (arm: boolean) => invoke<void>("vehicle_arm", { arm }),
  vehicleSetMode: (customMode: number) => invoke<void>("vehicle_set_mode", { customMode }),
  flightModes: () => invoke<[number, string][]>("flight_modes"),
  alertConfig: (cfg: AlertConfig) => invoke<void>("alert_config", { cfg }),
  speak: (text: string) => invoke<void>("speak", { text }),
};

export function on<T>(event: string, cb: (payload: T) => void): () => void {
  let un: UnlistenFn | null = null;
  let cancelled = false;
  listen<T>(event, (e) => cb(e.payload)).then((u) => (cancelled ? u() : (un = u)));
  return () => {
    cancelled = true;
    un?.();
  };
}
