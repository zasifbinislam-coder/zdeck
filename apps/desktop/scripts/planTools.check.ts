import assert from "node:assert/strict";
import { circleSurvey, destination, distance, isPositioned, reverseMission, shiftAltitudes, validateCircle, type CircleOptions, type Item } from "../ui/plan/planTools.ts";
import { areaM2, largestPolygon, parseKml, parseShp } from "../ui/plan/geoImport.ts";

const ok = (n: string) => console.log("ok", n);
const mk = (command: number, lat = 0, lon = 0, alt = 0, frame = 3): Item => ({ command, frame, params: [0, 0, 0, 0], lat, lon, alt, autocontinue: true });
const wp = (n: number) => mk(16, 23 + n * 0.001, 90 + n * 0.001, 30 + n);

// ---- altitudes
{
  const items = [mk(22, 0, 0, 10), wp(1), mk(178), wp(2), mk(21, 23.01, 90.01, 0)];
  const set = shiftAltitudes(items, "set", 60);
  assert.deepEqual(set.items.map((i) => i.alt), [60, 60, 0, 60, 60], "takeoff and positioned items change, a speed command does not");
  assert.equal(set.changed, 4);
  const off = shiftAltitudes(items, "offset", -35);
  assert.deepEqual(off.items.map((i) => i.alt), [0, 0, 0, 0, 0]);
  assert.ok(off.warnings[0].includes("held at 0"), "relative heights never go negative");
  const amsl = shiftAltitudes([{ ...wp(1), frame: 0, alt: 20 }], "offset", -30);
  assert.equal(amsl.items[0].alt, -10, "AMSL may be negative (below sea level)");
  assert.equal(shiftAltitudes(items, "offset", 0).changed, 0);
  ok("altitudes");
}
// ---- reverse
{
  const items = [mk(22, 0, 0, 10), wp(1), mk(178), wp(2), wp(3), mk(20)];
  const r = reverseMission(items);
  assert.deepEqual(r.items.map((i) => [i.command, i.lat]), [[22, 0], [16, wp(3).lat], [178, 0], [16, wp(2).lat], [16, wp(1).lat], [20, 0]]);
  // the speed command stays in front of the waypoint it preceded (wp 2), takeoff and RTL stay put
  assert.equal(r.warnings.length, 0);
  assert.deepEqual(reverseMission(r.items).items.map((i) => i.lat), items.map((i) => i.lat).map((l, k) => (k === 2 ? 0 : l)).map((l, k) => (k === 2 ? 0 : l)), "reversing twice gives back the route");
  assert.ok(reverseMission([...items, mk(177)]).warnings[0].includes("jump"));
  assert.equal(reverseMission([wp(1)]).changed, 0);
  assert.equal(reverseMission([]).items.length, 0);
  ok("reverse");
}
// ---- geometry
{
  const p = destination(23.8, 90.4, 90, 1000);
  assert.ok(Math.abs(distance({ lat: 23.8, lon: 90.4 }, p) - 1000) < 0.5);
  assert.ok(Math.abs(p.lat - 23.8) < 1e-4 && p.lon > 90.4);
  const n = destination(0, 0, 0, 111195);
  assert.ok(Math.abs(n.lat - 1) < 1e-3);
  ok("geometry");
}
// ---- circle survey
{
  const o: CircleOptions = { center: { lat: 23.8, lon: 90.4 }, radius: 100, rings: 3, spacing: 20, step: 25, altitude: 40, frame: 3, clockwise: true, triggerDist: 0, startBearing: 0 };
  const items = circleSurvey(o, mk);
  assert.ok(items.every((i) => i.command === 16 && i.alt === 40));
  const radii = new Set(items.map((i) => Math.round(distance(o.center, i) / 5) * 5));
  assert.deepEqual([...radii].sort((a, b) => a - b), [60, 80, 100]);
  // every point is where it claims: within 0.5 m of one of the ring radii
  assert.ok(items.every((i) => [60, 80, 100].some((r) => Math.abs(distance(o.center, i) - r) < 0.5)));
  // point spacing along the outer ring is at most the step
  const outer = items.filter((i) => Math.abs(distance(o.center, i) - 100) < 0.5);
  for (let k = 1; k < outer.length; k++) assert.ok(distance(outer[k - 1], outer[k]) <= 25.5, `gap ${distance(outer[k - 1], outer[k])}`);
  // outer ring closes on itself
  assert.ok(distance(outer[0], outer[outer.length - 1]) < 0.5);
  // clockwise from north goes east first, anticlockwise west
  assert.ok(items[1].lon > o.center.lon);
  assert.ok(circleSurvey({ ...o, clockwise: false, rings: 1 }, mk)[1].lon < o.center.lon);
  const cam = circleSurvey({ ...o, triggerDist: 12, rings: 1 }, mk);
  assert.deepEqual([cam[0].command, cam[0].params[0], cam[cam.length - 1].command, cam[cam.length - 1].params[0]], [206, 12, 206, 0]);
  assert.ok(validateCircle({ ...o, radius: 2 }) && validateCircle({ ...o, rings: 6, spacing: 20 }) && validateCircle({ ...o, step: 1 }));
  assert.throws(() => circleSurvey({ ...o, radius: 1 }, mk));
  assert.equal(isPositioned(mk(16, 0, 0)), false);
  ok("circle survey");
}
// ---- KML
{
  const kml = `<?xml version="1.0"?><kml><Document>
   <Placemark><name>Field &amp; pond</name><Polygon><outerBoundaryIs><LinearRing><coordinates>
     90.40,23.80,0 90.41,23.80,0 90.41,23.81,0 90.40,23.81,0 90.40,23.80,0</coordinates></LinearRing></outerBoundaryIs>
     <innerBoundaryIs><LinearRing><coordinates>90.402,23.802,0 90.403,23.802,0 90.403,23.803,0 90.402,23.802,0</coordinates></LinearRing></innerBoundaryIs></Polygon></Placemark>
   <Placemark><name>Road</name><LineString><coordinates>90.4,23.8,0 90.5,23.9,0</coordinates></LineString></Placemark>
   <Placemark><name><![CDATA[Pump]]></name><Point><coordinates>90.45,23.85,0</coordinates></Point></Placemark></Document></kml>`;
  const f = parseKml(kml);
  assert.deepEqual(f.map((x) => [x.kind, x.name, x.coords.length]), [["polygon", "Field & pond", 4], ["line", "Road", 2], ["point", "Pump", 1]]);
  assert.deepEqual(f[0].coords[0], [90.4, 23.8]);
  assert.ok(Math.abs(areaM2(f[0].coords) - 1019 * 1106) / (1019 * 1106) < 0.05, "0.01° square near Dhaka is about 1.1 km x 1.0 km");
  assert.throws(() => parseKml(`<Placemark><Point><coordinates>500000,4000000,0</coordinates></Point></Placemark>`), /WGS 84/);
  assert.equal(largestPolygon(parseKml(kml + kml))?.name, "Field & pond");
  ok("kml");
}
// ---- SHP (polygon with 4 corners + a polyline), built by hand in the real file layout
{
  const poly = [[90.4, 23.8], [90.4, 23.81], [90.41, 23.81], [90.41, 23.8], [90.4, 23.8]];
  const rec = (type: number, parts: number[], pts: number[][]) => {
    const len = 44 + parts.length * 4 + pts.length * 16;
    const b = new DataView(new ArrayBuffer(8 + len));
    b.setInt32(0, 1, false);
    b.setInt32(4, len / 2, false);
    b.setInt32(8, type, true);
    b.setInt32(8 + 36, parts.length, true);
    b.setInt32(8 + 40, pts.length, true);
    parts.forEach((p, i) => b.setInt32(8 + 44 + i * 4, p, true));
    pts.forEach((p, i) => (b.setFloat64(8 + 44 + parts.length * 4 + i * 16, p[0], true), b.setFloat64(8 + 52 + parts.length * 4 + i * 16, p[1], true)));
    return new Uint8Array(b.buffer);
  };
  const recs = [rec(5, [0], poly), rec(3, [0], [[90.4, 23.8], [90.5, 23.9]])];
  const total = 100 + recs.reduce((s, r) => s + r.length, 0);
  const file = new Uint8Array(total);
  const hv = new DataView(file.buffer);
  hv.setInt32(0, 9994, false);
  hv.setInt32(24, total / 2, false);
  hv.setInt32(28, 1000, true);
  hv.setInt32(32, 5, true);
  let o = 100;
  for (const r of recs) (file.set(r, o), (o += r.length));
  const f = parseShp(file);
  assert.deepEqual(f.map((x) => [x.kind, x.coords.length]), [["polygon", 4], ["line", 2]]);
  assert.deepEqual(f[0].coords[2], [90.41, 23.81]);
  assert.throws(() => parseShp(new Uint8Array(200)), /not a shapefile/);
  ok("shp");
}
console.log("all ok");
