import type { Autopilot, MissionItem } from "../api";
import { CMD, FRAME, makeItem, roiCommand } from "../plan/commands";

export type EndAction = "home" | "land" | "hover";
export interface MissionOpts {
  alt: number;
  speed: number;
  end: EndAction;
}

const LOITER_UNLIM = 17;
/** PX4: clear the region of interest. ArduPilot: DO_SET_ROI at 0,0,0 does the same. */
const ROI_NONE = 197;

function start(o: MissionOpts): MissionItem[] {
  return [makeItem(CMD.TAKEOFF, 0, 0, o.alt), { ...makeItem(CMD.CHANGE_SPEED), params: [1, o.speed, -1, 0] }];
}

function finish(o: MissionOpts, last: { lat: number; lon: number }): MissionItem[] {
  if (o.end === "home") return [makeItem(CMD.RTL)];
  if (o.end === "land") return [makeItem(CMD.LAND, last.lat, last.lon, 0)]; // explicit point: PX4 would read 0,0 literally
  return [{ ...makeItem(CMD.WAYPOINT), command: LOITER_UNLIM, frame: FRAME.RELATIVE, lat: last.lat, lon: last.lon, alt: o.alt }];
}

/** Fly through the tapped points in order. */
export function routeMission(points: { lat: number; lon: number }[], o: MissionOpts): MissionItem[] {
  if (!points.length) return [];
  return [...start(o), ...points.map((p) => makeItem(CMD.WAYPOINT, p.lat, p.lon, o.alt)), ...finish(o, points[points.length - 1])];
}

/** Points on a circle (clockwise from north), about every 8 m, at least 8. */
export function circlePoints(c: { lat: number; lon: number }, radius: number): { lat: number; lon: number }[] {
  const n = Math.min(36, Math.max(8, Math.round((2 * Math.PI * radius) / 8)));
  const dLat = radius / 111_320;
  const dLon = radius / (111_320 * Math.max(0.01, Math.cos((c.lat * Math.PI) / 180)));
  return Array.from({ length: n + 1 }, (_, i) => {
    const a = (i / n) * 2 * Math.PI;
    return { lat: c.lat + dLat * Math.cos(a), lon: c.lon + dLon * Math.sin(a) };
  });
}

/** Circle a point of interest with the camera/nose pointed at it, `laps` times. */
export function orbitMission(center: { lat: number; lon: number }, radius: number, laps: number, o: MissionOpts, ap: Autopilot | undefined): MissionItem[] {
  const ring = circlePoints(center, radius);
  const pts = Array.from({ length: Math.max(1, laps) }, (_, k) => (k === 0 ? ring : ring.slice(1))).flat();
  const roi = makeItem(roiCommand(ap), center.lat, center.lon, 0);
  const clear = ap === "Px4" ? { ...makeItem(CMD.WAYPOINT), command: ROI_NONE, frame: FRAME.MISSION, lat: 0, lon: 0, alt: 0 } : { ...roi, lat: 0, lon: 0, alt: 0, frame: FRAME.MISSION };
  return [...start(o), roi, ...pts.map((p) => makeItem(CMD.WAYPOINT, p.lat, p.lon, o.alt)), clear, ...finish(o, pts[pts.length - 1])];
}

/** Wraps survey lines (from the survey generator) with takeoff, speed and the end action. */
export function areaMission(surveyItems: MissionItem[], o: MissionOpts): MissionItem[] {
  const wps = surveyItems.filter((i) => i.lat || i.lon);
  if (!wps.length) return [];
  return [...start(o), ...surveyItems, ...finish(o, wps[wps.length - 1])];
}
