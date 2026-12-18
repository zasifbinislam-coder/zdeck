/** Reads areas and tracks from KML and ESRI Shapefile (.shp) files. Coordinates are `[lon, lat]`. Dependency-free so `npm run test:plan` can run it. */

export interface Feature {
  kind: "polygon" | "line" | "point";
  name: string;
  /** Outer ring / path / single point. Polygons are not closed (no repeated first point). */
  coords: [number, number][];
}

const unclose = (c: [number, number][]) => (c.length > 1 && c[0][0] === c[c.length - 1][0] && c[0][1] === c[c.length - 1][1] ? c.slice(0, -1) : c);

function checkRange(f: Feature[]): Feature[] {
  for (const x of f) for (const [lon, lat] of x.coords) if (!(Math.abs(lon) <= 180 && Math.abs(lat) <= 90)) throw new Error("The coordinates are not longitude/latitude degrees. Re-save the file in WGS 84 (EPSG:4326).");
  return f;
}

function parseCoords(text: string): [number, number][] {
  const out: [number, number][] = [];
  for (const tok of text.trim().split(/\s+/)) {
    const p = tok.split(",").map(Number);
    if (p.length >= 2 && Number.isFinite(p[0]) && Number.isFinite(p[1])) out.push([p[0], p[1]]);
  }
  return out;
}

const decode = (s: string) => s.replace(/<!\[CDATA\[([\s\S]*?)\]\]>/g, "$1").replace(/&lt;/g, "<").replace(/&gt;/g, ">").replace(/&amp;/g, "&").trim();

export function parseKml(text: string): Feature[] {
  const out: Feature[] = [];
  const placemarks = text.match(/<Placemark[\s\S]*?<\/Placemark>/gi) ?? [text];
  for (const pm of placemarks) {
    const nm = pm.match(/<name>([\s\S]*?)<\/name>/i);
    const name = nm ? decode(nm[1]) : "";
    // outer boundaries only: holes (innerBoundaryIs) are not survey areas
    const noInner = pm.replace(/<innerBoundaryIs>[\s\S]*?<\/innerBoundaryIs>/gi, "");
    for (const m of noInner.matchAll(/<Polygon[\s\S]*?<coordinates>([\s\S]*?)<\/coordinates>/gi)) {
      const c = unclose(parseCoords(m[1]));
      if (c.length >= 3) out.push({ kind: "polygon", name, coords: c });
    }
    const noPoly = noInner.replace(/<Polygon[\s\S]*?<\/Polygon>/gi, "");
    for (const m of noPoly.matchAll(/<LineString[\s\S]*?<coordinates>([\s\S]*?)<\/coordinates>/gi)) {
      const c = parseCoords(m[1]);
      if (c.length >= 2) out.push({ kind: "line", name, coords: c });
    }
    for (const m of noPoly.matchAll(/<Point[\s\S]*?<coordinates>([\s\S]*?)<\/coordinates>/gi)) {
      const c = parseCoords(m[1]);
      if (c.length >= 1) out.push({ kind: "point", name, coords: [c[0]] });
    }
  }
  return checkRange(out);
}

/** Point (1/11/21), PolyLine (3/13/23) and Polygon (5/15/25) records; the first ring of a polygon. */
export function parseShp(buf: ArrayBuffer | Uint8Array): Feature[] {
  const bytes = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  if (bytes.byteLength < 100 || dv.getInt32(0, false) !== 9994) throw new Error("This is not a shapefile (.shp).");
  const out: Feature[] = [];
  let off = 100;
  while (off + 8 <= bytes.byteLength) {
    const len = dv.getInt32(off + 4, false) * 2;
    const rec = off + 8;
    if (len < 4 || rec + len > bytes.byteLength) break;
    const type = dv.getInt32(rec, true);
    const base = type % 10 === 1 ? 1 : type % 10 === 3 ? 3 : type % 10 === 5 ? 5 : 0;
    if (base === 1 && type <= 21) {
      out.push({ kind: "point", name: "", coords: [[dv.getFloat64(rec + 4, true), dv.getFloat64(rec + 12, true)]] });
    } else if (base === 3 || base === 5) {
      const nParts = dv.getInt32(rec + 36, true);
      const nPts = dv.getInt32(rec + 40, true);
      if (nParts >= 1 && nPts >= 1 && rec + 44 + nParts * 4 + nPts * 16 <= bytes.byteLength) {
        const pts0 = rec + 44 + nParts * 4;
        const first = dv.getInt32(rec + 44, true);
        const end = nParts > 1 ? dv.getInt32(rec + 48, true) : nPts;
        const coords: [number, number][] = [];
        for (let i = first; i < end; i++) coords.push([dv.getFloat64(pts0 + i * 16, true), dv.getFloat64(pts0 + i * 16 + 8, true)]);
        if (base === 5) {
          const ring = unclose(coords);
          if (ring.length >= 3) out.push({ kind: "polygon", name: "", coords: ring });
        } else if (coords.length >= 2) out.push({ kind: "line", name: "", coords });
      }
    }
    off = rec + len;
  }
  return checkRange(out);
}

/** Planar-ish area of a lon/lat polygon in square metres (good for field-sized areas). */
export function areaM2(ring: [number, number][]): number {
  if (ring.length < 3) return 0;
  const lat0 = (ring.reduce((s, p) => s + p[1], 0) / ring.length) * (Math.PI / 180);
  const kx = 111320 * Math.cos(lat0);
  const ky = 110540;
  let a = 0;
  for (let i = 0; i < ring.length; i++) {
    const [x1, y1] = ring[i];
    const [x2, y2] = ring[(i + 1) % ring.length];
    a += x1 * kx * (y2 * ky) - x2 * kx * (y1 * ky);
  }
  return Math.abs(a) / 2;
}

/** Features sorted so the largest area comes first, for choosing "the" survey area of a multi-polygon file. */
export function largestPolygon(f: Feature[]): Feature | null {
  const polys = f.filter((x) => x.kind === "polygon");
  return polys.sort((a, b) => areaM2(b.coords) - areaM2(a.coords))[0] ?? null;
}
