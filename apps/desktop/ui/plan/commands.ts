import type { Autopilot, MissionItem } from "../api";

export const CMD = {
  WAYPOINT: 16,
  LOITER_TIME: 19,
  RTL: 20,
  LAND: 21,
  TAKEOFF: 22,
  CHANGE_SPEED: 178,
  ROI_LOCATION: 195,
  ROI: 201,
  CAM_TRIGG_DIST: 206,
  JUMP: 177,
} as const;

export const FRAME = { AMSL: 0, MISSION: 2, RELATIVE: 3, TERRAIN: 10 } as const;
export const FRAMES: { value: number; label: string }[] = [
  { value: FRAME.RELATIVE, label: "Relative (home)" },
  { value: FRAME.AMSL, label: "AMSL" },
  { value: FRAME.TERRAIN, label: "Terrain" },
];
export const frameShort = (f: number) => (f === FRAME.RELATIVE ? "Rel" : f === FRAME.AMSL ? "AMSL" : f === FRAME.TERRAIN ? "Ter" : "");

export interface ParamField {
  i: 0 | 1 | 2 | 3;
  label: string;
  unit?: string;
  /** Fixed choices (shown as a dropdown instead of a number box). */
  options?: [number, string][];
}
export type CmdGroup = "Navigate" | "Conditions" | "Do";
export interface CmdInfo {
  name: string;
  short: string;
  group: CmdGroup;
  /** Has a map position. */
  position: boolean;
  altitude: boolean;
  params: ParamField[];
  /** Initial params for a new item. */
  defaults?: [number, number, number, number];
}

const P = (i: 0 | 1 | 2 | 3, label: string, unit?: string, options?: [number, string][]): ParamField => ({ i, label, unit, options });
const ENABLE: [number, string][] = [[0, "Off"], [1, "On"]];

const INFO: Record<number, CmdInfo> = {
  // ---- Navigate (the vehicle flies somewhere / does something and waits for it to finish)
  16: { name: "Waypoint", short: "WP", group: "Navigate", position: true, altitude: true, params: [P(0, "Delay", "s")] },
  17: { name: "Loiter (unlimited)", short: "LU", group: "Navigate", position: true, altitude: true, params: [P(2, "Radius", "m")] },
  18: { name: "Loiter (turns)", short: "LN", group: "Navigate", position: true, altitude: true, params: [P(0, "Turns"), P(2, "Radius", "m")], defaults: [1, 0, 0, 0] },
  19: { name: "Loiter (time)", short: "LT", group: "Navigate", position: true, altitude: true, params: [P(0, "Time", "s"), P(2, "Radius", "m")], defaults: [30, 0, 0, 0] },
  20: { name: "Return to launch", short: "RTL", group: "Navigate", position: false, altitude: false, params: [] },
  21: { name: "Land", short: "LND", group: "Navigate", position: true, altitude: false, params: [] },
  22: { name: "Takeoff", short: "TO", group: "Navigate", position: false, altitude: true, params: [P(0, "Pitch (plane)", "°")] },
  82: { name: "Spline waypoint", short: "SP", group: "Navigate", position: true, altitude: true, params: [P(0, "Delay", "s")] },
  93: { name: "Delay (until time)", short: "DLY", group: "Navigate", position: false, altitude: false, params: [P(0, "Seconds (-1 = unused)", "s"), P(1, "Hour (UTC)"), P(2, "Minute (UTC)"), P(3, "Second (UTC)")], defaults: [10, -1, -1, -1] },
  // ---- Conditions (hold the next DO command until true)
  112: { name: "Condition: delay", short: "CDL", group: "Conditions", position: false, altitude: false, params: [P(0, "Seconds", "s")], defaults: [5, 0, 0, 0] },
  114: { name: "Condition: distance", short: "CDS", group: "Conditions", position: false, altitude: false, params: [P(0, "Distance to next WP", "m")], defaults: [20, 0, 0, 0] },
  115: {
    name: "Condition: yaw", short: "YAW", group: "Conditions", position: false, altitude: false,
    params: [P(0, "Angle", "°"), P(1, "Speed", "°/s"), P(2, "Direction", undefined, [[1, "Clockwise"], [-1, "Counter-clockwise"]]), P(3, "Relative", undefined, [[0, "Absolute"], [1, "Relative"]])],
    defaults: [0, 0, 1, 0],
  },
  // ---- Do (instant actions)
  176: { name: "Set mode", short: "MOD", group: "Do", position: false, altitude: false, params: [P(1, "Mode number (Copter: 3 Auto, 4 Guided, 5 Loiter, 6 RTL, 9 Land)")], defaults: [1, 5, 0, 0] },
  177: { name: "Jump to item", short: "JMP", group: "Do", position: false, altitude: false, params: [P(0, "Item #"), P(1, "Repeat (-1 = forever)")], defaults: [1, 1, 0, 0] },
  178: { name: "Change speed", short: "SPD", group: "Do", position: false, altitude: false, params: [P(0, "Type", undefined, [[0, "Air speed"], [1, "Ground speed"]]), P(1, "Speed", "m/s"), P(2, "Throttle (-1 = keep)", "%")], defaults: [1, 5, -1, 0] },
  179: { name: "Set home", short: "HOM", group: "Do", position: true, altitude: false, params: [P(0, "Use current position", undefined, ENABLE)], defaults: [0, 0, 0, 0] },
  181: { name: "Relay on/off", short: "RLY", group: "Do", position: false, altitude: false, params: [P(0, "Relay #"), P(1, "State", undefined, ENABLE)], defaults: [0, 1, 0, 0] },
  182: { name: "Relay repeat", short: "RLR", group: "Do", position: false, altitude: false, params: [P(0, "Relay #"), P(1, "Count"), P(2, "Interval", "s")], defaults: [0, 2, 1, 0] },
  183: { name: "Servo set", short: "SRV", group: "Do", position: false, altitude: false, params: [P(0, "Servo channel"), P(1, "PWM", "µs")], defaults: [9, 1500, 0, 0] },
  184: { name: "Servo repeat", short: "SRR", group: "Do", position: false, altitude: false, params: [P(0, "Servo channel"), P(1, "PWM", "µs"), P(2, "Count"), P(3, "Interval", "s")], defaults: [9, 1500, 2, 1] },
  189: { name: "Land start marker", short: "LS", group: "Do", position: true, altitude: false, params: [] },
  195: { name: "Region of interest", short: "ROI", group: "Do", position: true, altitude: true, params: [] },
  201: { name: "Region of interest", short: "ROI", group: "Do", position: true, altitude: true, params: [] },
  205: { name: "Gimbal control", short: "GMB", group: "Do", position: false, altitude: false, params: [P(0, "Pitch", "°"), P(1, "Roll", "°"), P(2, "Yaw", "°")] },
  206: { name: "Camera trigger distance", short: "CAM", group: "Do", position: false, altitude: false, params: [P(0, "Distance (0 = stop)", "m")] },
  207: { name: "Geofence", short: "FNC", group: "Do", position: false, altitude: false, params: [P(0, "Fence", undefined, [[0, "Disable"], [1, "Enable"], [2, "Disable floor only"]])], defaults: [1, 0, 0, 0] },
  208: { name: "Parachute", short: "CHT", group: "Do", position: false, altitude: false, params: [P(0, "Action", undefined, [[0, "Disable"], [1, "Enable"], [2, "Release"]])], defaults: [2, 0, 0, 0] },
  211: { name: "Gripper", short: "GRP", group: "Do", position: false, altitude: false, params: [P(0, "Gripper #"), P(1, "Action", undefined, [[0, "Release"], [1, "Grab"]])], defaults: [1, 0, 0, 0] },
  222: { name: "Guided limits", short: "GL", group: "Do", position: false, altitude: false, params: [P(0, "Timeout", "s"), P(1, "Min altitude", "m"), P(2, "Max altitude", "m"), P(3, "Max horizontal", "m")] },
  214: { name: "Camera trigger interval", short: "CTI", group: "Do", position: false, altitude: false, params: [P(0, "Interval", "ms")] },
};

export function cmdInfo(command: number): CmdInfo {
  return INFO[command] ?? { name: `Command ${command}`, short: String(command), group: "Do" as CmdGroup, position: false, altitude: false, params: [0, 1, 2, 3].map((i) => ({ i: i as 0, label: `Param ${i + 1}` })) };
}

/** ArduPilot uses DO_SET_ROI (201); PX4 prefers DO_SET_ROI_LOCATION (195). */
export const roiCommand = (ap: Autopilot | undefined) => (ap === "Px4" ? CMD.ROI_LOCATION : CMD.ROI);

/** Commands offered in the editor's command picker, in display order. */
export function editorCommands(ap: Autopilot | undefined): number[] {
  const px4 = ap === "Px4";
  return Object.keys(INFO)
    .map(Number)
    // ROI exists in two forms; offer the one this autopilot prefers.
    .filter((c) => (px4 ? c !== CMD.ROI : c !== CMD.ROI_LOCATION))
    .sort((a, b) => GROUP_ORDER.indexOf(INFO[a].group) - GROUP_ORDER.indexOf(INFO[b].group) || a - b);
}
const GROUP_ORDER: CmdGroup[] = ["Navigate", "Conditions", "Do"];

/** `[group, commands]` for <optgroup> pickers. */
export function groupedCommands(ap: Autopilot | undefined): [CmdGroup, number[]][] {
  const all = editorCommands(ap);
  return GROUP_ORDER.map((g) => [g, all.filter((c) => INFO[c].group === g)] as [CmdGroup, number[]]);
}

export function onMap(it: MissionItem) {
  return cmdInfo(it.command).position && (it.lat !== 0 || it.lon !== 0);
}

export function makeItem(command: number, lat = 0, lon = 0, alt = 0, frame: number = FRAME.RELATIVE): MissionItem {
  const info = cmdInfo(command);
  const it: MissionItem = {
    command,
    frame: info.position || info.altitude ? frame : FRAME.MISSION,
    params: [0, 0, 0, 0],
    lat: info.position ? lat : 0,
    lon: info.position ? lon : 0,
    alt: info.altitude ? alt : 0,
    autocontinue: true,
  };
  if (info.defaults) it.params = [...info.defaults];
  return it;
}

/** Great-circle distance in metres. */
export function haversine(a: { lat: number; lon: number }, b: { lat: number; lon: number }) {
  const R = 6371000;
  const r = Math.PI / 180;
  const dLat = (b.lat - a.lat) * r;
  const dLon = (b.lon - a.lon) * r;
  const h = Math.sin(dLat / 2) ** 2 + Math.cos(a.lat * r) * Math.cos(b.lat * r) * Math.sin(dLon / 2) ** 2;
  return 2 * R * Math.asin(Math.sqrt(h));
}

/** One-line parameter summary for the item list: "Speed 5 m/s · Type Ground speed". */
export function paramSummary(it: MissionItem): string {
  const info = cmdInfo(it.command);
  const parts: string[] = [];
  for (const f of info.params) {
    const v = it.params[f.i];
    const label = f.options?.find(([o]) => o === v)?.[1];
    // Zero is the unset value for plain numbers (not for choices, where 0 is a real option).
    if (!f.options && !v) continue;
    const short = f.label.replace(/ \(.*\)$/, "");
    parts.push(label ? `${short} ${label}` : `${short} ${v}${f.unit ? " " + f.unit : ""}`);
  }
  return parts.join(" · ");
}
