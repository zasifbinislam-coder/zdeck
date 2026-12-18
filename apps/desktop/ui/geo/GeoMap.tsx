import { useEffect, useRef } from "react";
import maplibregl, { type GeoJSONSource, type Map as MLMap, type Marker } from "maplibre-gl";
import "maplibre-gl/dist/maplibre-gl.css";
import { TILE_BASE } from "../plan/MapView";
import { circleRing, isCircle, isInclusion, type LonLat, type RallyPoint, type Shape } from "./model";

interface Props {
  shapes: Shape[];
  ret: LonLat | null;
  rally: RallyPoint[];
  /** Polygon corners clicked so far (not a shape yet). */
  draft: LonLat[];
  selected: number | null;
  /** Where to centre once (home / vehicle / first shape). */
  center: LonLat | null;
  onClick: (lon: number, lat: number) => void;
  onMovePoint: (shapeId: number, idx: number, lon: number, lat: number) => void;
  onMoveRet: (lon: number, lat: number) => void;
  onMoveRally: (id: number, lon: number, lat: number) => void;
  onSelect: (id: number | null) => void;
}

const empty = (): GeoJSON.FeatureCollection => ({ type: "FeatureCollection", features: [] });
const IN = "#22c55e";
const OUT = "#ef4444";

function dot(color: string, label: string, round = true): HTMLDivElement {
  const d = document.createElement("div");
  d.style.cssText = `width:18px;height:18px;border-radius:${round ? "50%" : "4px"};background:${color};border:2px solid #fff;box-shadow:0 1px 4px #0008;color:#fff;font:700 10px/14px system-ui;text-align:center;cursor:grab;touch-action:none`;
  d.textContent = label;
  return d;
}

/** Satellite map for fences and rally points: shapes as polygons, draggable corner/centre handles. */
export function GeoMap(props: Props) {
  const el = useRef<HTMLDivElement>(null);
  const map = useRef<MLMap | null>(null);
  const loaded = useRef(false);
  const cb = useRef(props);
  cb.current = props;
  const markers = useRef<Marker[]>([]);
  const centered = useRef(false);

  useEffect(() => {
    const m = new maplibregl.Map({
      container: el.current!,
      center: [90.4125, 23.8103],
      zoom: 15,
      attributionControl: { compact: true },
      style: {
        version: 8,
        sources: { sat: { type: "raster", tiles: [`${TILE_BASE}/satellite/{z}/{x}/{y}`], tileSize: 256, maxzoom: 20, attribution: "Imagery © Esri, Maxar, Earthstar Geographics" } },
        layers: [{ id: "sat", type: "raster", source: "sat" }],
      },
    });
    m.addControl(new maplibregl.NavigationControl({ visualizePitch: false }), "top-right");
    m.addControl(new maplibregl.ScaleControl({ unit: "metric" }), "bottom-left");
    m.doubleClickZoom.disable();
    m.on("load", () => {
      m.addSource("shapes", { type: "geojson", data: empty() });
      m.addSource("draft", { type: "geojson", data: empty() });
      m.addLayer({ id: "shape-fill", type: "fill", source: "shapes", paint: { "fill-color": ["get", "color"], "fill-opacity": ["get", "opacity"] } });
      m.addLayer({ id: "shape-line", type: "line", source: "shapes", paint: { "line-color": ["get", "color"], "line-width": 3 } });
      m.addLayer({ id: "draft-line", type: "line", source: "draft", paint: { "line-color": "#f59e0b", "line-width": 2, "line-dasharray": [2, 1] } });
      loaded.current = true;
      sync();
    });
    m.on("click", (e) => cb.current.onClick(e.lngLat.lng, e.lngLat.lat));
    map.current = m;
    return () => {
      loaded.current = false;
      markers.current.forEach((k) => k.remove());
      markers.current = [];
      m.remove();
      map.current = null;
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  function sync() {
    const m = map.current;
    if (!m || !loaded.current) return;
    const p = cb.current;
    const features: GeoJSON.Feature[] = p.shapes.map((s) => {
      const ring: LonLat[] = isCircle(s.kind) ? circleRing(s.pts[0][0], s.pts[0][1], s.radius) : [...s.pts, s.pts[0]];
      return {
        type: "Feature",
        properties: { color: isInclusion(s.kind) ? IN : OUT, opacity: s.id === p.selected ? 0.3 : isInclusion(s.kind) ? 0.08 : 0.22 },
        geometry: { type: "Polygon", coordinates: [ring] },
      };
    });
    (m.getSource("shapes") as GeoJSONSource).setData({ type: "FeatureCollection", features });
    (m.getSource("draft") as GeoJSONSource).setData(
      p.draft.length > 1
        ? { type: "FeatureCollection", features: [{ type: "Feature", properties: {}, geometry: { type: "LineString", coordinates: p.draft } }] }
        : empty(),
    );

    markers.current.forEach((k) => k.remove());
    markers.current = [];
    const add = (lonlat: LonLat, el: HTMLDivElement, onDrag?: (lon: number, lat: number) => void, onTap?: () => void) => {
      const mk = new maplibregl.Marker({ element: el, draggable: !!onDrag }).setLngLat(lonlat).addTo(m);
      if (onDrag) mk.on("dragend", () => onDrag(mk.getLngLat().lng, mk.getLngLat().lat));
      if (onTap) el.addEventListener("click", (e) => (e.stopPropagation(), onTap()));
      markers.current.push(mk);
    };
    for (const s of p.shapes) {
      const color = isInclusion(s.kind) ? IN : OUT;
      s.pts.forEach((pt, i) =>
        add(pt, dot(color, isCircle(s.kind) ? "" : String(i + 1)), (lon, lat) => p.onMovePoint(s.id, i, lon, lat), () => p.onSelect(s.id)),
      );
    }
    p.draft.forEach((pt, i) => add(pt, dot("#f59e0b", String(i + 1))));
    if (p.ret) add(p.ret, dot("#0ea5e9", "R", false), (lon, lat) => p.onMoveRet(lon, lat));
    p.rally.forEach((r, i) => add([r.lon, r.lat], dot("#a78bfa", String(i + 1), false), (lon, lat) => p.onMoveRally(r.id, lon, lat)));
  }

  useEffect(sync, [props.shapes, props.ret, props.rally, props.draft, props.selected]);

  useEffect(() => {
    const m = map.current;
    if (!m || !props.center || centered.current) return;
    centered.current = true;
    m.jumpTo({ center: props.center, zoom: 16 });
  }, [props.center]);

  return <div ref={el} className="geo-map" />;
}
