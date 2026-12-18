import { useEffect, useState } from "react";
import type { Map as MLMap } from "maplibre-gl";
import { api, on, type PrefetchProgress, type TileLayerId } from "../api";
import type { BaseLayer } from "./MapView";

/** Download the visible area for offline use. OSM forbids bulk downloads, so imagery layers only. */
export function OfflinePanel({ map, layer, token, onClose }: { map: MLMap | null; layer: BaseLayer; token: string; onClose: () => void }) {
  const [zmax, setZmax] = useState(() => Math.min(19, Math.round((map?.getZoom() ?? 14) + 3)));
  const [count, setCount] = useState<number | null>(null);
  const [prog, setProg] = useState<PrefetchProgress | null>(null);
  const zmin = Math.max(0, Math.floor(map?.getZoom() ?? 10));
  const target: TileLayerId = layer === "mapbox" ? "mapbox" : "satellite";

  const bbox = (): [number, number, number, number] | null => {
    const b = map?.getBounds();
    return b ? [b.getWest(), b.getSouth(), b.getEast(), b.getNorth()] : null;
  };

  useEffect(() => {
    const b = bbox();
    if (b) api.tilesEstimate(b, zmin, zmax).then(setCount, () => setCount(null));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [zmin, zmax, map]);

  useEffect(() => on<PrefetchProgress>("tiles-progress", setProg), []);

  const running = prog !== null && !prog.done;
  const start = () => {
    const b = bbox();
    if (!b) return;
    setProg({ report: { total: count ?? 0, downloaded: 0, cached: 0, failed: 0 }, done: false, error: null });
    const labels = layer === "hybrid";
    api.tilesPrefetch(target, b, zmin, zmax, target === "mapbox" ? token : null).catch((e) => setProg({ report: { total: 0, downloaded: 0, cached: 0, failed: 0 }, done: true, error: String(e) }));
    if (labels) api.tilesPrefetch("labels", b, zmin, zmax, null).catch(() => {});
    // Elevation for the terrain check: one zoom level, a handful of tiles.
    api.tilesPrefetch("terrain", b, 13, 13, null).catch(() => {});
  };
  const r = prog?.report;
  const pct = r && r.total ? (100 * (r.downloaded + r.cached + r.failed)) / r.total : 0;

  return (
    <div className="map-overlay offline-panel">
      <header>
        <b>Offline maps</b>
        <div className="spacer" />
        <button className="ghost" onClick={onClose}>
          ×
        </button>
      </header>
      <p className="dim small">
        Every tile you view is cached automatically. To prepare for the field, download the visible area ({target === "mapbox" ? "Mapbox" : "Esri satellite"}
        {layer === "hybrid" ? " + labels" : ""} + elevation for the terrain check). Respect the provider's terms of use.
      </p>
      <div className="form">
        <label>Zoom</label>
        <span className="row">
          {zmin} → <input type="number" min={zmin} max={19} value={zmax} onChange={(e) => setZmax(Math.max(zmin, Math.min(19, Number(e.target.value))))} style={{ width: 60 }} />
        </span>
        <label>Tiles</label>
        <span className={count !== null && count > 20000 ? "bad" : ""}>{count ?? "…"} {count !== null && count > 20000 && "(limit 20 000, zoom in)"}</span>
      </div>
      {prog && (
        <>
          <div className="fw-bar small-bar">
            <div className="bar" style={{ width: `${pct}%` }} />
            <span>{prog.error ? "failed" : prog.done ? "done" : `${Math.round(pct)}%`}</span>
          </div>
          {r && !prog.error && (
            <div className="dim small">
              {r.downloaded} downloaded · {r.cached} already cached{r.failed ? ` · ${r.failed} failed` : ""}
            </div>
          )}
          {prog.error && <div className="err">{prog.error}</div>}
        </>
      )}
      <div className="actions-row">
        {running ? (
          <button onClick={() => api.tilesCancel()}>Cancel</button>
        ) : (
          <button className="primary" disabled={!count || count > 20000 || (target === "mapbox" && !token)} onClick={start}>
            Download area
          </button>
        )}
      </div>
    </div>
  );
}
