import { useEffect, useRef } from "react";
import maplibregl, { type GeoJSONSource, type IControl, type Map as MLMap, type Marker, type RasterTileSource } from "maplibre-gl";
import "maplibre-gl/dist/maplibre-gl.css";
import type { Aircraft, GeoPoint, MissionSnapshot } from "../api";
import { isThreat } from "../flight/traffic";
import { cmdInfo, CMD, onMap } from "./commands";
import type { EditItem } from "./PlanPage";

/** Tiles are served by the Rust tile cache through a custom protocol (Windows and Android map it to http). */
export const TILE_BASE = /Windows|Android/.test(navigator.userAgent) ? "http://tiles.localhost" : "tiles://localhost";

export type BaseLayer = "osm" | "satellite" | "hybrid" | "mapbox";
export type MapMode = "select" | "add" | "polygon";

export interface FleetPin {
  id: number;
  lat: number;
  lon: number;
  heading: number;
  label: string;
  /** The vehicle we control. */
  mine: boolean;
  armed: boolean;
}

interface Props {
  items: EditItem[];
  selectedId: number | null;
  home: GeoPoint | null;
  vehicle: MissionSnapshot["vehicle"];
  currentIndex: number | null;
  mode: MapMode;
  polygon: [number, number][];
  surveyLines: [[number, number], [number, number]][];
  layer: BaseLayer;
  mapboxToken: string;
  onMapClick: (lon: number, lat: number) => void;
  onMoveItem: (id: number, lon: number, lat: number) => void;
  onSelect: (id: number) => void;
  onMoveVertex: (i: number, lon: number, lat: number) => void;
  onReady?: (map: MLMap) => void;
  /** Battery return-range ring around home (energy model). */
  ring?: { lat: number; lon: number; radius_m: number; tone: "ok" | "warn" | "bad" } | null;
  /** ADS-B aircraft near the vehicle. */
  traffic?: Aircraft[];
  /** Fleet view: one pin per vehicle on the link; tapping a pin reports its system id. */
  fleet?: FleetPin[];
  onFleetSelect?: (id: number) => void;
  /**
   * Flight-screen behaviour: the map follows the drone symbol (dragging the map lets go), and a
   * locate button zooms back to the drone and follows it again.
   */
  locate?: boolean;
}

const ICON_LOCATE = `<svg viewBox="0 0 24 24" width="20" height="20" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><circle cx="12" cy="12" r="3.2"/><circle cx="12" cy="12" r="7.5"/><path d="M12 2v3M12 19v3M2 12h3M19 12h3"/></svg>`;
/** The drone as seen from above; the amber nose points where it is heading. */
const DRONE_SVG = `<svg viewBox="0 0 48 48" width="40" height="40"><path d="M24 24 10 10M24 24 38 10M24 24 10 38M24 24 38 38" stroke="#fff" stroke-width="3" stroke-linecap="round"/><g stroke="#19d1ff" stroke-width="1.6" fill="rgba(25,209,255,0.35)"><circle cx="10" cy="10" r="7"/><circle cx="38" cy="10" r="7"/><circle cx="10" cy="38" r="7"/><circle cx="38" cy="38" r="7"/></g><circle cx="24" cy="24" r="6.5" fill="#19d1ff" stroke="#fff" stroke-width="1.6"/><path d="M24 3 29 15H19Z" fill="#ffb938" stroke="#fff" stroke-width="1.2" stroke-linejoin="round"/></svg>`;

/** Map button: zoom to the drone and keep following it. Lit while following. */
class LocateControl implements IControl {
  private el = document.createElement("div");
  private btn = document.createElement("button");
  constructor(private onLocate: () => void) {}
  onAdd() {
    this.el.className = "maplibregl-ctrl maplibregl-ctrl-group";
    this.btn.type = "button";
    this.btn.className = "loc-btn on";
    this.btn.title = this.btn.ariaLabel = "Locate the drone";
    this.btn.innerHTML = ICON_LOCATE;
    this.btn.onclick = this.onLocate;
    this.el.append(this.btn);
    return this.el;
  }
  onRemove() {
    this.el.remove();
  }
  setFollow(on: boolean) {
    this.btn.classList.toggle("on", on);
  }
}

const RING_COLOR = { ok: "#22c55e", warn: "#f59e0b", bad: "#ef4444" };

/** Circle as a 96-point polygon (equirectangular offset; fine for a few km). */
function circle(lat: number, lon: number, r: number): GeoJSON.FeatureCollection {
  const pts: [number, number][] = [];
  const dLat = r / 111_320;
  const dLon = r / (111_320 * Math.max(0.01, Math.cos((lat * Math.PI) / 180)));
  for (let i = 0; i <= 96; i++) {
    const a = (i / 96) * 2 * Math.PI;
    pts.push([lon + dLon * Math.sin(a), lat + dLat * Math.cos(a)]);
  }
  return { type: "FeatureCollection", features: [{ type: "Feature", properties: {}, geometry: { type: "Polygon", coordinates: [pts] } }] };
}

const empty = (): GeoJSON.FeatureCollection => ({ type: "FeatureCollection", features: [] });

function raster(id: string, attribution: string, maxzoom: number, token?: string) {
  return {
    type: "raster" as const,
    tiles: [`${TILE_BASE}/${id}/{z}/{x}/{y}${token ? `?token=${encodeURIComponent(token)}` : ""}`],
    tileSize: 256,
    maxzoom,
    attribution,
  };
}

export function MapView(props: Props) {
  const el = useRef<HTMLDivElement>(null);
  const map = useRef<MLMap | null>(null);
  const loaded = useRef(false);
  const cb = useRef(props);
  cb.current = props;
  const markers = useRef(new Map<number, Marker>());
  const vertexMarkers = useRef<Marker[]>([]);
  const homeMarker = useRef<Marker | null>(null);
  const vehicleMarker = useRef<Marker | null>(null);
  const trafficMarkers = useRef(new Map<string, Marker>());
  const fleetMarkers = useRef(new Map<number, Marker>());
  const centeredOnVehicle = useRef(false);
  const follow = useRef(true);
  const trail = useRef<[number, number][]>([]);
  const locateCtl = useRef<LocateControl | null>(null);
  const meMarker = useRef<Marker | null>(null); // (unused now; kept null)

  // ---- create map once ----
  useEffect(() => {
    const m = new maplibregl.Map({
      container: el.current!,
      center: [90.4125, 23.8103],
      zoom: 3,
      attributionControl: { compact: true },
      style: {
        version: 8,
        sources: {
          osm: raster("osm", "© OpenStreetMap contributors", 19),
          satellite: raster("satellite", "Imagery © Esri, Maxar, Earthstar Geographics", 20),
          labels: raster("labels", "Labels © Esri", 20),
          mapbox: raster("mapbox", "© Mapbox © OpenStreetMap", 20, cb.current.mapboxToken || "none"),
        },
        layers: [
          { id: "osm", type: "raster", source: "osm" },
          { id: "satellite", type: "raster", source: "satellite", layout: { visibility: "none" } },
          { id: "mapbox", type: "raster", source: "mapbox", layout: { visibility: "none" } },
          { id: "labels", type: "raster", source: "labels", layout: { visibility: "none" } },
        ],
      },
    });
    m.addControl(new maplibregl.NavigationControl({ visualizePitch: false }), "top-right");
    if (cb.current.locate) {
      const stopFollow = () => {
        follow.current = false;
        locateCtl.current?.setFollow(false);
      };
      const note = (msg: string) => {
        const n = document.createElement("div");
        n.className = "map-note";
        n.textContent = msg;
        el.current?.appendChild(n);
        setTimeout(() => n.remove(), 4000);
      };
      const ctl = new LocateControl(() => {
        follow.current = true;
        ctl.setFollow(true);
        const v = cb.current.vehicle;
        if (v && (v.lat || v.lon)) m.flyTo({ center: [v.lon, v.lat], zoom: Math.max(m.getZoom(), 18), essential: true });
        else note("No drone position yet.");
      });
      locateCtl.current = ctl;
      m.addControl(ctl, "top-right");
      // small screens: show the credit as the (i) button; the full text would run under the Instruments handle
      m.once("load", () => m.getContainer().querySelector(".maplibregl-ctrl-attrib")?.classList.remove("maplibregl-compact-show"));
      m.on("dragstart", stopFollow); // the pilot moved the map by hand: stop following until the locate button is pressed
    }
    m.addControl(new maplibregl.ScaleControl({ unit: "metric" }), "bottom-left");
    m.doubleClickZoom.disable();
    m.on("load", () => {
      m.addSource("path", { type: "geojson", data: empty() });
      m.addSource("survey", { type: "geojson", data: empty() });
      m.addSource("polygon", { type: "geojson", data: empty() });
      m.addSource("ring", { type: "geojson", data: empty() });
      m.addLayer({ id: "ring-fill", type: "fill", source: "ring", paint: { "fill-color": "#22c55e", "fill-opacity": 0.05 } });
      m.addLayer({ id: "ring-line", type: "line", source: "ring", paint: { "line-color": "#22c55e", "line-width": 2, "line-dasharray": [3, 2] } });
      m.addLayer({ id: "polygon-fill", type: "fill", source: "polygon", paint: { "fill-color": "#f59e0b", "fill-opacity": 0.12 } });
      m.addLayer({ id: "polygon-line", type: "line", source: "polygon", paint: { "line-color": "#f59e0b", "line-width": 2, "line-dasharray": [2, 1] } });
      m.addLayer({ id: "survey-lines", type: "line", source: "survey", paint: { "line-color": "#22c55e", "line-width": 2, "line-opacity": 0.9 } });
      m.addSource("trail", { type: "geojson", data: empty() });
      m.addLayer({ id: "trail-line", type: "line", source: "trail", paint: { "line-color": "#19d1ff", "line-width": 3, "line-opacity": 0.85 } });
      m.addLayer({ id: "path-casing", type: "line", source: "path", paint: { "line-color": "#000", "line-width": 5, "line-opacity": 0.35 } });
      m.addLayer({ id: "path", type: "line", source: "path", paint: { "line-color": "#0ea5e9", "line-width": 3 } });
      loaded.current = true;
      sync();
      syncRing();
      cb.current.onReady?.(m);
    });
    m.on("click", (e) => cb.current.onMapClick(e.lngLat.lng, e.lngLat.lat));
    map.current = m;
    return () => {
      loaded.current = false;
      // Markers belong to the map being destroyed. React dev mode mounts effects twice, and a marker
      // left in a ref would stay on the dead first map (drone symbol / home never drawn on the live one).
      for (const mk of [vehicleMarker.current, homeMarker.current, meMarker.current, ...vertexMarkers.current, ...markers.current.values(), ...trafficMarkers.current.values(), ...fleetMarkers.current.values()]) mk?.remove();
      vehicleMarker.current = homeMarker.current = meMarker.current = null;
      vertexMarkers.current = [];
      trafficMarkers.current.clear();
      fleetMarkers.current.clear();
      centeredOnVehicle.current = false;
      m.remove();
      map.current = null;
      markers.current.clear();
    };
  }, []);

  // ---- base layer ----
  useEffect(() => {
    const m = map.current;
    if (!m) return;
    const apply = () => {
      const vis = (id: string, on: boolean) => m.setLayoutProperty(id, "visibility", on ? "visible" : "none");
      vis("osm", props.layer === "osm");
      vis("satellite", props.layer === "satellite" || props.layer === "hybrid");
      vis("labels", props.layer === "hybrid");
      vis("mapbox", props.layer === "mapbox");
    };
    m.isStyleLoaded() ? apply() : m.once("load", apply);
  }, [props.layer]);

  useEffect(() => {
    const src = map.current?.getSource("mapbox") as RasterTileSource | undefined;
    src?.setTiles([`${TILE_BASE}/mapbox/{z}/{x}/{y}?token=${encodeURIComponent(props.mapboxToken || "none")}`]);
  }, [props.mapboxToken]);

  useEffect(() => {
    map.current?.getCanvas().style.setProperty("cursor", props.mode === "select" ? "" : "crosshair");
  }, [props.mode]);

  // ---- data sync ----
  const sync = () => {
    const m = map.current;
    if (!m || !loaded.current) return;
    const p = cb.current;

    // flight path: home → positional items (ROI is a look-at point, not part of the path)
    const coords: [number, number][] = [];
    if (p.home && (p.home.lat || p.home.lon)) coords.push([p.home.lon, p.home.lat]);
    for (const it of p.items) {
      if (onMap(it) && it.command !== CMD.ROI && it.command !== CMD.ROI_LOCATION) coords.push([it.lon, it.lat]);
    }
    (m.getSource("path") as GeoJSONSource).setData({
      type: "Feature",
      properties: {},
      geometry: { type: "LineString", coordinates: coords.length > 1 ? coords : [] },
    });
    (m.getSource("survey") as GeoJSONSource).setData({
      type: "FeatureCollection",
      features: p.surveyLines.map((l) => ({ type: "Feature", properties: {}, geometry: { type: "LineString", coordinates: l } })),
    });
    (m.getSource("polygon") as GeoJSONSource).setData(
      p.polygon.length >= 3
        ? { type: "Feature", properties: {}, geometry: { type: "Polygon", coordinates: [[...p.polygon, p.polygon[0]]] } }
        : p.polygon.length === 2
          ? { type: "Feature", properties: {}, geometry: { type: "LineString", coordinates: p.polygon } }
          : empty(),
    );

    // waypoint markers (diffed by id)
    const seen = new Set<number>();
    p.items.forEach((it, idx) => {
      if (!onMap(it)) return;
      seen.add(it.id);
      let mk = markers.current.get(it.id);
      if (!mk) {
        const div = document.createElement("div");
        div.addEventListener("click", (e) => {
          e.stopPropagation();
          cb.current.onSelect(it.id);
        });
        mk = new maplibregl.Marker({ element: div, draggable: true }).setLngLat([it.lon, it.lat]).addTo(m);
        mk.on("dragend", () => {
          const ll = mk!.getLngLat();
          cb.current.onMoveItem(it.id, ll.lng, ll.lat);
        });
        markers.current.set(it.id, mk);
      }
      mk.setLngLat([it.lon, it.lat]);
      const div = mk.getElement();
      const kind = cmdInfo(it.command).short.toLowerCase();
      // Only touch our own classes: MapLibre keeps the marker positioned through classes of its own.
      for (const c of [...div.classList]) if (c.startsWith("k-")) div.classList.remove(c);
      div.classList.add("wp-marker", `k-${kind}`);
      div.classList.toggle("sel", it.id === p.selectedId);
      div.classList.toggle("cur", idx === p.currentIndex);
      div.textContent = it.command === CMD.WAYPOINT ? String(idx + 1) : `${idx + 1}${cmdInfo(it.command).short[0]}`;
      div.title = `${idx + 1}: ${cmdInfo(it.command).name}`;
    });
    for (const [id, mk] of markers.current) {
      if (!seen.has(id)) {
        mk.remove();
        markers.current.delete(id);
      }
    }

    // polygon vertices
    vertexMarkers.current.forEach((v) => v.remove());
    vertexMarkers.current = p.polygon.map(([lon, lat], i) => {
      const d = document.createElement("div");
      d.className = "poly-vertex";
      d.addEventListener("click", (e) => e.stopPropagation());
      const v = new maplibregl.Marker({ element: d, draggable: true }).setLngLat([lon, lat]).addTo(m);
      v.on("dragend", () => {
        const ll = v.getLngLat();
        cb.current.onMoveVertex(i, ll.lng, ll.lat);
      });
      return v;
    });

    // home
    if (p.home && (p.home.lat || p.home.lon)) {
      if (!homeMarker.current) {
        const d = document.createElement("div");
        d.className = "home-marker";
        d.textContent = "H";
        homeMarker.current = new maplibregl.Marker({ element: d }).setLngLat([p.home.lon, p.home.lat]).addTo(m);
      }
      homeMarker.current.setLngLat([p.home.lon, p.home.lat]);
    } else {
      homeMarker.current?.remove();
      homeMarker.current = null;
    }
  };

  useEffect(sync, [props.items, props.selectedId, props.home, props.currentIndex, props.polygon, props.surveyLines]);

  // ---- return-range ring ----
  const syncRing = () => {
    const m = map.current;
    if (!m || !loaded.current) return;
    const r = cb.current.ring;
    const src = m.getSource("ring") as GeoJSONSource | undefined;
    src?.setData(r && r.radius_m > 0 ? circle(r.lat, r.lon, r.radius_m) : empty());
    if (r) {
      m.setPaintProperty("ring-line", "line-color", RING_COLOR[r.tone]);
      m.setPaintProperty("ring-fill", "fill-color", RING_COLOR[r.tone]);
    }
  };
  // Re-draw only on meaningful change (10 m / tone), not every telemetry tick.
  const ringKey = props.ring ? `${props.ring.lat.toFixed(5)},${props.ring.lon.toFixed(5)},${Math.round(props.ring.radius_m / 10)},${props.ring.tone}` : "";
  useEffect(syncRing, [ringKey]);

  // ---- vehicle (updates ≤10 Hz, kept separate from the heavier sync) ----
  useEffect(() => {
    const m = map.current;
    const v = props.vehicle;
    if (!m || !v || (!v.lat && !v.lon)) return;
    if (!vehicleMarker.current) {
      const d = document.createElement("div");
      d.className = "vehicle-marker";
      d.style.zIndex = "6"; // above the home marker: a drone sitting on its launch point stays visible
      d.innerHTML = DRONE_SVG;
      vehicleMarker.current = new maplibregl.Marker({ element: d, rotationAlignment: "map" }).setLngLat([v.lon, v.lat]).addTo(m);
    }
    vehicleMarker.current.setLngLat([v.lon, v.lat]).setRotation(v.heading);
    if (props.locate) {
      // trail of where the drone has been (a point every ~2 m, last 400)
      const last = trail.current[trail.current.length - 1];
      if (!last || Math.hypot((v.lon - last[0]) * 111_320 * Math.cos((v.lat * Math.PI) / 180), (v.lat - last[1]) * 111_320) > 2) {
        trail.current.push([v.lon, v.lat]);
        if (trail.current.length > 400) trail.current.shift();
        (m.getSource("trail") as GeoJSONSource | undefined)?.setData({ type: "Feature", properties: {}, geometry: { type: "LineString", coordinates: trail.current } });
      }
    }
    if (!centeredOnVehicle.current) {
      centeredOnVehicle.current = true;
      m.jumpTo({ center: [v.lon, v.lat], zoom: 17 });
    } else if (props.locate && follow.current) {
      // instant re-centre (≤10 Hz, ~1 px per step): no competing animations; skipped while a fly-to / pinch is running
      if (!m.isMoving()) m.jumpTo({ center: [v.lon, v.lat] });
    }
  }, [props.vehicle]);

  // ---- ADS-B traffic: one rotated plane marker per ICAO address ----
  useEffect(() => {
    const m = map.current;
    if (!m) return;
    const list = props.traffic ?? [];
    const seen = new Set<string>();
    for (const a of list) {
      seen.add(a.icao);
      let mk = trafficMarkers.current.get(a.icao);
      if (!mk) {
        const d = document.createElement("div");
        d.className = "traffic-marker";
        d.innerHTML = `<svg viewBox="0 0 24 24" width="22" height="22"><path d="M12 2 L14 9 L22 13 L22 15 L14 13 L13 19 L16 21 L16 22 L12 21 L8 22 L8 21 L11 19 L10 13 L2 15 L2 13 L10 9 Z" fill="currentColor" stroke="#000" stroke-width="0.8"/></svg><span></span>`;
        mk = new maplibregl.Marker({ element: d, rotationAlignment: "map" }).setLngLat([a.lon, a.lat]).addTo(m);
        trafficMarkers.current.set(a.icao, mk);
      }
      mk.setLngLat([a.lon, a.lat]).setRotation(a.heading);
      const el = mk.getElement();
      el.classList.toggle("threat", isThreat(a, props.vehicle));
      const label = el.querySelector("span");
      if (label) label.textContent = `${a.callsign || a.icao} ${Math.round(a.alt)} m`;
      el.title = `${a.callsign || "?"} (${a.icao}) · ${Math.round(a.alt)} m · ${Math.round(a.speed * 3.6)} km/h`;
    }
    for (const [k, mk] of trafficMarkers.current) {
      if (!seen.has(k)) {
        mk.remove();
        trafficMarkers.current.delete(k);
      }
    }
  }, [props.traffic, props.vehicle]);

  // ---- Fleet view: one pin per vehicle (arrow = heading) ----
  useEffect(() => {
    const m = map.current;
    if (!m) return;
    const seen = new Set<number>();
    for (const f of props.fleet ?? []) {
      seen.add(f.id);
      let mk = fleetMarkers.current.get(f.id);
      if (!mk) {
        const d = document.createElement("div");
        d.className = "fleet-marker";
        d.innerHTML = `<svg viewBox="0 0 24 24" width="30" height="30"><path d="M12 2 L20 21 L12 17 L4 21 Z" fill="currentColor" stroke="#000" stroke-width="1"/></svg><span></span>`;
        d.addEventListener("click", (e) => {
          e.stopPropagation();
          cb.current.onFleetSelect?.(f.id);
        });
        mk = new maplibregl.Marker({ element: d, rotationAlignment: "map" }).setLngLat([f.lon, f.lat]).addTo(m);
        fleetMarkers.current.set(f.id, mk);
      }
      mk.setLngLat([f.lon, f.lat]).setRotation(f.heading);
      const el2 = mk.getElement();
      el2.classList.toggle("mine", f.mine);
      el2.classList.toggle("armed", f.armed);
      const label = el2.querySelector("span");
      if (label) label.textContent = f.label;
    }
    for (const [k, mk] of fleetMarkers.current) {
      if (!seen.has(k)) {
        mk.remove();
        fleetMarkers.current.delete(k);
      }
    }
  }, [props.fleet]);

  return <div ref={el} className="map" />;
}
