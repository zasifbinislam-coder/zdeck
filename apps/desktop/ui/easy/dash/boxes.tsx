import type { ReactNode } from "react";
import type { FlightTelemetry, VehicleStatus } from "../../api";
import { voice } from "../../audio/voice";
import { ArcGauge, Attitude, Compass, MeterBox, SegBar, Tile, fmt, fmtTime, niceMax, type Tone } from "./Gauges";

const FIX = ["No GPS", "No fix", "2D", "3D", "DGPS", "RTK float", "RTK fixed", "Static", "PPP"];

export interface Ctx {
  t: FlightTelemetry | null;
  status: VehicleStatus;
}
export interface BoxDef {
  id: string;
  title: string;
  /** Group name shown in the "add a box" picker. */
  group: "Flight" | "Power" | "Navigation" | "System";
  render: (c: Ctx) => ReactNode;
}

const battTone = (pct: number | null | undefined): Tone => {
  if (pct == null) return undefined;
  const a = voice.settings.alerts;
  return pct <= a.critical_battery_pct ? "bad" : pct <= a.low_battery_pct ? "warn" : "ok";
};
const energyTone = (t: FlightTelemetry | null): Tone =>
  t?.energy.state === "return_now" ? "bad" : t?.energy.state === "return_soon" ? "warn" : t?.energy.state === "ok" ? "ok" : undefined;
const gpsTone = (t: FlightTelemetry | null): Tone => (!t ? undefined : t.gps.fix < 2 ? "bad" : t.gps.fix < 3 ? "warn" : "ok");

export const BOXES: BoxDef[] = [
  // ---- Flight ----
  {
    id: "attitude", title: "Attitude", group: "Flight",
    render: ({ t }) => (
      <MeterBox title="Attitude" foot={<><span>ROLL {fmt(t?.roll, 1)}°</span><span>PITCH {fmt(t?.pitch, 1)}°</span></>}>
        <Attitude roll={t?.roll ?? null} pitch={t?.pitch ?? null} />
      </MeterBox>
    ),
  },
  {
    id: "altitude", title: "Altitude", group: "Flight",
    render: ({ t }) => {
      const alt = t ? t.alt_rel : null;
      return (
        <MeterBox title="Altitude · above home" foot={<><span>AMSL {fmt(t?.alt_amsl, 0)} m</span><span>ERR {fmt(t?.nav.alt_error, 1)} m</span></>}>
          <ArcGauge value={alt} max={niceMax(Math.max(alt ?? 0, 0), [20, 50, 100, 150, 300, 500, 1000, 3000])} unit="m" decimals={1} />
        </MeterBox>
      );
    },
  },
  {
    id: "groundspeed", title: "Ground speed", group: "Flight",
    render: ({ t }) => (
      <MeterBox title="Ground speed">
        <ArcGauge value={t ? t.groundspeed : null} max={niceMax(t?.groundspeed ?? 0, [10, 20, 40, 80, 160])} unit="m/s" decimals={1} />
      </MeterBox>
    ),
  },
  {
    id: "heading", title: "Heading", group: "Flight",
    render: ({ t }) => (
      <MeterBox title="Heading" foot={<><span>TARGET {fmt(t?.nav.valid ? t.nav.target_bearing : null, 0)}°</span><span>MODE {t?.mode || "—"}</span></>}>
        <Compass heading={t ? t.heading : null} bug={t?.nav.valid ? t.nav.target_bearing : null} />
      </MeterBox>
    ),
  },
  {
    id: "vspeed", title: "Vertical speed", group: "Flight",
    render: ({ t }) => {
      const m = niceMax(Math.abs(t?.climb ?? 0), [3, 5, 10, 20]);
      return (
        <MeterBox title="Vertical speed">
          <ArcGauge value={t ? t.climb : null} min={-m} max={m} unit="m/s" decimals={1} bipolar ticks={6} />
        </MeterBox>
      );
    },
  },
  {
    id: "airspeed", title: "Airspeed", group: "Flight",
    render: ({ t }) => (
      <MeterBox title="Airspeed">
        <ArcGauge value={t ? t.airspeed : null} max={niceMax(t?.airspeed ?? 0, [20, 40, 80, 160])} unit="m/s" decimals={1} />
      </MeterBox>
    ),
  },
  {
    id: "throttle", title: "Throttle (dial)", group: "Flight",
    render: ({ t }) => (
      <MeterBox title="Throttle">
        <ArcGauge value={t ? t.throttle : null} max={100} unit="%" />
      </MeterBox>
    ),
  },
  {
    id: "speed", title: "Speeds (ground / air / climb)", group: "Flight",
    render: ({ t }) => (
      <MeterBox title="Speed">
        <div className="tiles">
          <Tile label="GROUND" value={fmt(t?.groundspeed, 1)} unit="m/s" />
          <Tile label="AIR" value={fmt(t?.airspeed, 1)} unit="m/s" />
          <Tile label="CLIMB" value={fmt(t?.climb, 1)} unit="m/s" />
        </div>
      </MeterBox>
    ),
  },
  // ---- Power ----
  {
    id: "battery", title: "Battery", group: "Power",
    render: ({ t }) => {
      const pct = t?.battery.remaining ?? null;
      return (
        <MeterBox title="Battery" tone={battTone(pct)}>
          <ArcGauge value={pct} max={100} unit="%" tone={battTone(pct)} />
        </MeterBox>
      );
    },
  },
  {
    id: "pack", title: "Pack (V / A / W)", group: "Power",
    render: ({ t }) => {
      const volts = t?.battery.voltage ?? null;
      const amps = t?.battery.current ?? null;
      return (
        <MeterBox title="Pack">
          <div className="tiles">
            <Tile label="VOLTAGE" value={fmt(volts, 2)} unit="V" />
            <Tile label="CURRENT" value={fmt(amps, 1)} unit="A" />
            <Tile label="POWER" value={volts != null && amps != null ? fmt(volts * amps, 0) : "—"} unit="W" />
          </div>
        </MeterBox>
      );
    },
  },
  {
    id: "throttlebar", title: "Throttle (bar)", group: "Power",
    render: ({ t }) => (
      <MeterBox title="Throttle">
        <div className="bigbar">
          <span className="bigbar-v">{fmt(t?.throttle, 0)}<small>%</small></span>
          <SegBar value={t ? t.throttle : null} />
        </div>
      </MeterBox>
    ),
  },
  {
    id: "consumed", title: "Consumed", group: "Power",
    render: ({ t }) => {
      const cap = t?.energy.capacity_mah ?? null;
      const used = t?.battery.consumed_mah ?? null;
      return (
        <MeterBox title="Consumed" foot={<span>PACK {cap != null ? `${Math.round(cap)} mAh` : "—"}</span>}>
          <div className="bigbar">
            <span className="bigbar-v">{fmt(used, 0)}<small>mAh</small></span>
            <SegBar value={used != null && cap ? (used / cap) * 100 : null} tone={used != null && cap && used / cap > 0.8 ? "warn" : undefined} />
          </div>
        </MeterBox>
      );
    },
  },
  {
    id: "rth", title: "Return to home", group: "Power",
    render: ({ t }) => {
      const margin = t?.energy.margin_pct ?? null;
      const tone = energyTone(t);
      return (
        <MeterBox title="Return to home" tone={tone} foot={<span>SAFE RANGE {t?.energy.return_range_m != null ? `${(t.energy.return_range_m / 1000).toFixed(2)} km` : "—"}</span>}>
          <div className="tiles">
            <Tile label="MARGIN" value={margin == null ? "—" : `${margin > 0 ? "+" : ""}${Math.round(margin)}`} unit="%" tone={tone} />
            <Tile label="TRIP HOME" value={fmtTime(t?.energy.return_time_s)} />
            <Tile label="COST" value={fmt(t?.energy.return_cost_pct, 0)} unit="%" />
          </div>
        </MeterBox>
      );
    },
  },
  {
    id: "endurance", title: "Endurance", group: "Power",
    render: ({ t }) => (
      <MeterBox title="Endurance">
        <div className="tiles">
          <Tile label="TIME LEFT" value={fmtTime(t?.energy.time_left_s)} />
          <Tile label="BURN" value={fmt(t?.energy.burn_pct_min, 1)} unit="%/min" />
        </div>
      </MeterBox>
    ),
  },
  // ---- Navigation ----
  {
    id: "gps", title: "GPS", group: "Navigation",
    render: ({ t }) => {
      const tone = gpsTone(t);
      const fix = t?.gps.fix ?? 0;
      return (
        <MeterBox title="GPS" tone={tone} foot={<><span>FIX {FIX[fix] ?? fix}</span><span>HDOP {fmt(t?.gps.hdop, 1)}</span></>}>
          <ArcGauge value={t?.gps.sats ?? null} max={20} unit="satellites" tone={tone} ticks={10} />
        </MeterBox>
      );
    },
  },
  {
    id: "position", title: "Position", group: "Navigation",
    render: ({ t }) => (
      <MeterBox title="Position">
        <div className="tiles">
          <Tile label="LATITUDE" value={t && t.gps.fix >= 2 ? t.lat.toFixed(6) : "—"} unit="°" />
          <Tile label="LONGITUDE" value={t && t.gps.fix >= 2 ? t.lon.toFixed(6) : "—"} unit="°" />
          <Tile label="ALT AMSL" value={fmt(t?.alt_amsl, 0)} unit="m" />
        </div>
      </MeterBox>
    ),
  },
  {
    id: "home", title: "Home", group: "Navigation",
    render: ({ t }) => {
      const home = t?.energy.dist_home_m ?? null;
      return (
        <MeterBox title="Home">
          <div className="tiles">
            <Tile label="DISTANCE" value={home == null ? "—" : home < 1000 ? String(Math.round(home)) : (home / 1000).toFixed(2)} unit={home != null && home >= 1000 ? "km" : "m"} />
            <Tile label="TRIP HOME" value={fmtTime(t?.energy.return_time_s)} />
          </div>
        </MeterBox>
      );
    },
  },
  {
    id: "waypoint", title: "Waypoint", group: "Navigation",
    render: ({ t }) => (
      <MeterBox title="Waypoint">
        <div className="tiles">
          <Tile label="DISTANCE" value={t?.nav.valid ? fmt(t.nav.wp_dist, 0) : "—"} unit="m" />
          <Tile label="BEARING" value={t?.nav.valid ? fmt(t.nav.target_bearing, 0) : "—"} unit="°" />
          <Tile label="ALT ERROR" value={t?.nav.valid ? fmt(t.nav.alt_error, 1) : "—"} unit="m" />
        </div>
      </MeterBox>
    ),
  },
  // ---- System ----
  {
    id: "status", title: "Status (armed / mode)", group: "System",
    render: ({ t }) => (
      <MeterBox title="Status" tone={t?.armed ? "warn" : undefined}>
        <div className="statusbig">
          <b>{t?.armed ? "ARMED" : "DISARMED"}</b>
          <span>{t?.mode || "—"}</span>
          <small>{t?.system_status || "—"}</small>
        </div>
      </MeterBox>
    ),
  },
  {
    id: "link", title: "Radio link", group: "System",
    render: ({ t }) => {
      const link = t?.rssi ?? null;
      const tone: Tone = link == null ? undefined : link < 30 ? "bad" : link < 60 ? "warn" : "ok";
      return (
        <MeterBox title="Radio link" tone={tone}>
          <ArcGauge value={link} max={100} unit="% signal" tone={tone} />
        </MeterBox>
      );
    },
  },
  {
    id: "health", title: "Health", group: "System",
    render: ({ t }) => {
      const hs = t?.health.score ?? null;
      const tone: Tone = hs == null ? undefined : hs < 50 ? "bad" : hs < 75 ? "warn" : "ok";
      return (
        <MeterBox title="Health" tone={tone} foot={<span>{t?.health.grade ?? "—"}</span>}>
          <ArcGauge value={hs} max={100} unit="score" tone={tone} />
        </MeterBox>
      );
    },
  },
  {
    id: "flighttime", title: "Flight time", group: "System",
    render: ({ t, status }) => (
      <MeterBox title="Flight time">
        <div className="tiles">
          <Tile label="AIRBORNE" value={fmtTime(t?.flight_time_s)} />
          <Tile label="PACKETS" value={String(status.packets_rx)} />
        </div>
      </MeterBox>
    ),
  },
  {
    id: "readiness", title: "Readiness", group: "System",
    render: ({ t }) => {
      const rl = t?.readiness;
      const tone: Tone = !rl ? undefined : rl.level === "ready" || rl.level === "flying" ? "ok" : rl.level === "caution" ? "warn" : "bad";
      return (
        <MeterBox title="Readiness" tone={tone}>
          <div className="ready-list">
            <b>{rl?.headline ?? "No vehicle connected"}</b>
            <ul>
              {(rl?.checks ?? []).slice(0, 6).map((c) => (
                <li key={c.id} className={`rc-${c.state}`}><i className="rc-dot" />{c.label}</li>
              ))}
            </ul>
          </div>
        </MeterBox>
      );
    },
  },
  {
    id: "vehicle", title: "Vehicle", group: "System",
    render: ({ t, status }) => {
      const v = status.vehicle;
      return (
        <MeterBox title="Vehicle">
          <div className="tiles">
            <Tile label="TYPE" value={v ? v.class : "—"} />
            <Tile label="AUTOPILOT" value={v ? v.autopilot : "—"} />
            <Tile label="FIRMWARE" value={t?.identity?.firmware ?? "—"} />
          </div>
        </MeterBox>
      );
    },
  },
];

export const BOX_BY_ID = new Map(BOXES.map((b) => [b.id, b]));
