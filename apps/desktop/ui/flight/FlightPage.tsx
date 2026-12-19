import { useEffect, useState } from "react";
import type { VehicleStatus } from "../api";
import { alertHistory } from "../audio/AlertCenter";
import { MapView } from "../plan/MapView";
import { Hud } from "./Hud";
import { InfoBar } from "./InfoBar";
import { useTelemetry } from "./telemetryStore";
import { EnergyCard, ringFor } from "../health/EnergyCard";
import { useTraffic } from "./traffic";
import { InstrumentDeck } from "../easy/dash/InstrumentDeck";

const noop = () => {};

export function FlightPage({ status }: { status: VehicleStatus }) {
  const t = useTelemetry(100);
  const [alerts, setAlerts] = useState(alertHistory.all);
  useEffect(() => alertHistory.subscribe((a) => setAlerts([...a])), []);
  const plane = status.vehicle?.class === "Plane";
  const vehicle = t && (t.lat || t.lon) ? { lat: t.lat, lon: t.lon, alt_rel: t.alt_rel, alt_amsl: t.alt_amsl, heading: t.heading } : null;
  const traffic = useTraffic(!!status.vehicle_alive);
  const [hudEl, setHudEl] = useState<HTMLDivElement | null>(null);

  return (
    <div className="flight">
      <InfoBar status={status} />
      <div className="flight-body">
        <div className="hud-wrap" ref={setHudEl}>
          <Hud useAirspeed={plane} />
        </div>
        <div className="flight-side">
          <div className="flight-map">
            <MapView
              items={[]}
              selectedId={null}
              home={null}
              vehicle={vehicle}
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
              ring={t?.armed ? ringFor(t) : null}
              traffic={traffic}
          locate
            />
          </div>
          {t?.armed && (
            <div className="flight-energy">
              <EnergyCard t={t} />
            </div>
          )}
          <section className="alerts-panel">
            <header>
              <b>Messages</b>
            </header>
            {alerts.length === 0 ? (
              <div className="empty">No alerts yet.</div>
            ) : (
              <ul>
                {alerts.slice(0, 40).map((a, i) => (
                  <li key={i} className={`sev-${a.severity.toLowerCase()}`}>
                    <span className="mono dim">{new Date(a.at).toLocaleTimeString()}</span> {a.text}
                  </li>
                ))}
              </ul>
            )}
          </section>
        </div>
      </div>
      <InstrumentDeck t={t} status={status} handleIn={hudEl} />
    </div>
  );
}
