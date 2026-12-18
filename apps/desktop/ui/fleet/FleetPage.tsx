import { useEffect, useMemo, useRef } from "react";
import type { Map as MLMap } from "maplibre-gl";
import type { FleetMember, VehicleStatus } from "../api";
import { switchVehicle } from "../components/VehicleSwitch";
import { useToast } from "../components/Toasts";
import { MapView, type FleetPin } from "../plan/MapView";
import { useTelemetry } from "../flight/telemetryStore";

/** One row of the fleet list: the controlled vehicle and the others heard on the link. */
interface Row {
  id: number;
  type: string;
  armed: boolean;
  mode: string;
  mine: boolean;
  battery: number | null;
  voltage: number | null;
  alt: number | null;
  lat: number | null;
  lon: number | null;
  heading: number;
}

const noop = () => {};

function other(m: FleetMember): Row | null {
  if (!m.info) return null;
  return { id: m.info.system_id, type: m.info.vehicle_type, armed: m.info.armed, mode: m.mode, mine: false, battery: m.battery_pct, voltage: m.voltage_v, alt: m.alt_rel_m, lat: m.lat_deg, lon: m.lon_deg, heading: m.heading_deg ?? 0 };
}

export function FleetPage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const t = useTelemetry(500);
  const mapRef = useRef<MLMap | null>(null);
  const fitted = useRef(0);
  const v = status.vehicle;

  const rows = useMemo(() => {
    const r: Row[] = [];
    if (v) {
      const has = !!t && (t.lat !== 0 || t.lon !== 0);
      r.push({
        id: v.system_id,
        type: v.vehicle_type,
        armed: v.armed,
        mode: status.mode ?? "",
        mine: true,
        battery: t?.battery.remaining ?? null,
        voltage: t?.battery.voltage ?? null,
        alt: has ? t!.alt_rel : null,
        lat: has ? t!.lat : null,
        lon: has ? t!.lon : null,
        heading: t?.heading ?? 0,
      });
    }
    for (const m of status.fleet) {
      const o = other(m);
      if (o) r.push(o);
    }
    return r.sort((a, b) => a.id - b.id);
  }, [v, status.mode, status.fleet, t]);

  const pins: FleetPin[] = rows
    .filter((r) => r.lat !== null && r.lon !== null)
    .map((r) => ({ id: r.id, lat: r.lat!, lon: r.lon!, heading: r.heading, label: `#${r.id}${r.battery !== null ? ` · ${r.battery}%` : ""}`, mine: r.mine, armed: r.armed }));

  // Frame every vehicle when the number of pins changes (not on every move: the user may be panning).
  useEffect(() => {
    const m = mapRef.current;
    if (!m || pins.length === 0 || fitted.current === pins.length) return;
    fitted.current = pins.length;
    if (pins.length === 1) m.jumpTo({ center: [pins[0].lon, pins[0].lat], zoom: 16 });
    else {
      const lons = pins.map((p) => p.lon);
      const lats = pins.map((p) => p.lat);
      m.fitBounds([[Math.min(...lons), Math.min(...lats)], [Math.max(...lons), Math.max(...lats)]], { padding: 80, maxZoom: 17, duration: 0 });
    }
  });

  if (!status.connected || !v) {
    return (
      <div className="fleet">
        <div className="empty">Connect to a link to see the vehicles on it.</div>
      </div>
    );
  }

  return (
    <div className="fleet">
      <aside className="fleet-list">
        <header>
          <b>Fleet</b> <span className="dim small">{rows.length === 1 ? "1 vehicle on this link" : `${rows.length} vehicles on this link`}</span>
        </header>
        {rows.map((r) => (
          <div key={r.id} className={`fleet-card${r.mine ? " mine" : ""}${r.armed ? " armed" : ""}`}>
            <div className="fleet-card-head">
              <b>#{r.id}</b>
              <span className="dim small">{r.type}</span>
              {r.mine && <span className="badge ok">Controlled</span>}
              {r.armed && <span className="badge warn">Armed</span>}
            </div>
            <div className="fleet-card-stats">
              <span title="Flight mode">{r.mode || "—"}</span>
              <span title="Battery">{r.battery !== null ? `${r.battery}%` : "—"}{r.voltage !== null ? ` · ${r.voltage.toFixed(1)} V` : ""}</span>
              <span title="Height above home">{r.alt !== null ? `${r.alt.toFixed(0)} m` : "—"}</span>
              <span title="Position">{r.lat !== null && r.lon !== null ? `${r.lat.toFixed(5)}, ${r.lon.toFixed(5)}` : "no position yet"}</span>
            </div>
            {!r.mine && (
              <button className="fleet-control" onClick={() => switchVehicle(status, r.id, toast)}>
                Control #{r.id}
              </button>
            )}
          </div>
        ))}
        <p className="dim small">Only the controlled vehicle receives commands. Choosing another one reconnects the link to it.</p>
      </aside>
      <div className="fleet-map">
        <MapView
          items={[]}
          selectedId={null}
          home={null}
          vehicle={null}
          currentIndex={null}
          mode="select"
          polygon={[]}
          surveyLines={[]}
          layer={(localStorage.getItem("gcs.map.layer") as "satellite") ?? "satellite"}
          mapboxToken={localStorage.getItem("gcs.map.mapboxToken") ?? ""}
          onMapClick={noop}
          onMoveItem={noop}
          onSelect={noop}
          onMoveVertex={noop}
          onReady={(m) => {
            mapRef.current = m;
            fitted.current = 0;
          }}
          fleet={pins}
          onFleetSelect={(id) => {
            const r = rows.find((x) => x.id === id);
            if (r && !r.mine) switchVehicle(status, id, toast);
          }}
        />
      </div>
    </div>
  );
}
