import { VehicleSwitch } from "./components/VehicleSwitch";
import { useEffect, useState } from "react";
import { on, type CalFix, type VehicleStatus } from "./api";
import { ConnectionBar } from "./components/ConnectionBar";
import { ToastProvider } from "./components/Toasts";
import { ParamsPage } from "./params/ParamsPage";
import { ParamTreePage } from "./params/ParamTreePage";
import { SetupPage } from "./setup/SetupPage";
import { FirmwarePage } from "./firmware/FirmwarePage";
import { PlanPage } from "./plan/PlanPage";
import { FlightPage } from "./flight/FlightPage";
import { AlertCenter } from "./audio/AlertCenter";
import { startTelemetry } from "./flight/telemetryStore";
import { voice } from "./audio/voice";
import { api } from "./api";
import { useParams } from "./params/useParams";
import { useUiMode, type UiMode } from "./mode";
import { QuickConnect } from "./easy/QuickConnect";
import { EasyFlyPage } from "./easy/EasyFlyPage";
import { EasySetup } from "./easy/EasySetup";
import { EasyMissionPage } from "./easy/EasyMissionPage";
import { HealthPage, restoreEnergyConfig } from "./health/HealthPage";
import { GaragePage } from "./garage/GaragePage";
import { useGarage } from "./garage/useGarage";
import { fmtDur } from "./health/EnergyCard";
import { useToast } from "./components/Toasts";
import { TuningPage } from "./tuning/TuningPage";
import { ActionsPage } from "./actions/ActionsPage";
import { FilesPage } from "./files/FilesPage";
import { RadioPage } from "./radio/RadioPage";
import { P2Page, useP2Detected } from "./p2/P2Page";
import { P2Mode, restoreP2Mode } from "./p2/P2Mode";
import { LogsPage } from "./logs/LogsPage";
import { LogViewer } from "./logs/LogViewer";
import { DroneCanPage } from "./dronecan/DroneCanPage";
import { ConfigPage } from "./config/ConfigPage";
import { GeoPage } from "./geo/GeoPage";
import { ConsolePage } from "./console/ConsolePage";
import { PayloadPage } from "./payload/PayloadPage";
import { VideoPage } from "./video/VideoPage";
import { InspectorPage } from "./inspector/InspectorPage";
import { FleetPage } from "./fleet/FleetPage";
import type { FlightRecord } from "./api";
import { FlightReport } from "./report/FlightReport";
import { ShareLive } from "./components/ShareLive";

const EMPTY: VehicleStatus = {
  connected: false,
  link_up: false,
  vehicle_alive: false,
  vehicle: null,
  others: [],
  fleet: [],
  mode: null,
  packets_rx: 0,
  link: null,
  low_bandwidth: false,
  error: null,
};

type Page = "flight" | "video" | "plan" | "setup" | "health" | "tuning" | "config" | "geo" | "payload" | "actions" | "files" | "can" | "radio" | "p2" | "console" | "logs" | "logview" | "inspector" | "fleet" | "garage" | "params" | "paramtree" | "firmware";

const NAV: Record<UiMode, { id: Page; label: string }[]> = {
  easy: [
    { id: "flight", label: "Fly" },
    { id: "video", label: "Video" },
    { id: "plan", label: "Missions" },
    { id: "setup", label: "Setup" },
    { id: "health", label: "Health" },
    { id: "garage", label: "My Drone" },
  ],
  advanced: [
    { id: "flight", label: "Flight" },
    { id: "fleet", label: "Fleet" },
    { id: "video", label: "Video" },
    { id: "plan", label: "Plan" },
    { id: "setup", label: "Setup" },
    { id: "health", label: "Health" },
    { id: "tuning", label: "Tuning" },
    { id: "config", label: "Config" },
    { id: "geo", label: "Fence" },
    { id: "payload", label: "Payload" },
    { id: "actions", label: "Actions" },
    { id: "files", label: "Vehicle files" },
    { id: "can", label: "CAN" },
    { id: "radio", label: "Radio" },
    { id: "logs", label: "Logs" },
    { id: "logview", label: "Log Viewer" },
    { id: "inspector", label: "Inspector" },
    { id: "console", label: "Console" },
    { id: "garage", label: "Garage" },
    { id: "params", label: "Parameters" },
    { id: "paramtree", label: "Param Tree" },
    { id: "firmware", label: "Firmware" },
  ],
};

function ModeSwitch({ mode, setMode }: { mode: UiMode; setMode: (m: UiMode) => void }) {
  const [asking, setAsking] = useState(false);
  return (
    <>
      <div className="mode-switch" role="group" aria-label="Interface mode">
        <button className={mode === "easy" ? "sel" : ""} onClick={() => setMode("easy")}>
          Easy
        </button>
        <button className={mode === "advanced" ? "sel" : ""} onClick={() => mode !== "advanced" && setAsking(true)}>
          Advanced
        </button>
      </div>
      {asking && (
        <div className="modal-bg" onClick={() => setAsking(false)}>
          <div className="modal confirm" role="dialog" aria-modal onClick={(e) => e.stopPropagation()}>
            <h3>Switch to Advanced mode?</h3>
            <p>
              Advanced mode shows every parameter, firmware flashing and the full mission editor. Wrong settings there can make the
              drone crash or stop working.
            </p>
            <footer>
              <button onClick={() => setAsking(false)}>Stay in Easy</button>
              <button
                className="primary"
                onClick={() => {
                  setMode("advanced");
                  setAsking(false);
                }}
              >
                Switch to Advanced
              </button>
            </footer>
          </div>
        </div>
      )}
    </>
  );
}

function Shell() {
  const [status, setStatus] = useState<VehicleStatus>(EMPTY);
  const [page, setPage] = useState<Page>("flight");
  const [viewerPath, setViewerPath] = useState<string | null>(null);
  const [mode, setMode] = useUiMode();
  const [fix, setFix] = useState<CalFix | null>(null);
  const params = useParams();
  const toast = useToast();
  const { garage } = useGarage();
  const [report, setReport] = useState<FlightRecord | null>(null);
  const dueCount = garage?.due.filter((d) => d.vehicle_id === garage.current).length ?? 0;
  useEffect(
    () =>
      on<FlightRecord>("garage-flight", (f) => {
        const batt = f.start_pct != null && f.end_pct != null ? ` · battery ${Math.round(f.start_pct)}→${Math.round(f.end_pct)}%` : "";
        toast("ok", `Flight saved to the logbook: ${fmtDur(f.duration_s)}${batt}`);
        if (f.analysis) setReport(f);
      }),
    [toast],
  );

  useEffect(() => on<VehicleStatus>("vehicle-status", setStatus), []);
  // Parameter descriptions download in the background after connecting; only failures need a word.
  useEffect(
    () =>
      on<{ state: string; message: string }>("param-meta", (m) => {
        if (m.state === "failed") toast("warn", `Parameter descriptions unavailable: ${m.message}. Load an .xml in Parameters → Metadata, or connect to the internet once.`);
      }),
    [toast],
  );
  useEffect(() => {
    startTelemetry();
    api.alertConfig(voice.settings.alerts).catch(() => {});
    restoreEnergyConfig();
    restoreP2Mode();
  }, []);

  const openFix = (f: CalFix) => {
    setFix(f);
    setPage("setup");
  };
  const easy = mode === "easy";
  const isP2 = useP2Detected(status);
  // The P2 tab exists only for a connected P2; every other board sees exactly the pages it saw before.
  const nav = isP2 ? NAV[mode].flatMap((n) => (n.id === "setup" ? [n, { id: "p2" as Page, label: "P2" }] : [n])) : NAV[mode];
  // A page that is not offered (Easy mode, or P2 pages after disconnecting) falls back to Fly.
  useEffect(() => {
    if (!nav.some((n) => n.id === page)) setPage("flight");
  }, [nav, page]);

  // A long tab bar scrolls sideways on narrow screens: keep the active tab in view.
  useEffect(() => {
    document.querySelector(".pages button.sel")?.scrollIntoView({ inline: "nearest", block: "nearest" });
  }, [page, mode]);

  return (
    <div className={`app ${easy ? "is-easy" : ""}`}>
      <header className="topbar">
        <div className="brand">GCS</div>
        <nav className="pages">
          {nav.map((n) => (
            <button key={n.id} className={page === n.id ? "sel" : ""} onClick={() => setPage(n.id)}>
              {n.label}
              {(n.id === "params" || n.id === "paramtree") && params.summary && params.summary.dirty > 0 && <span className="badge-mod">{params.summary.dirty}</span>}
              {n.id === "garage" && dueCount > 0 && (
                <span className="badge-mod" title="Maintenance due">
                  {dueCount}
                </span>
              )}
            </button>
          ))}
        </nav>
        <ModeSwitch mode={mode} setMode={setMode} />
        {!easy && <P2Mode />}
        <ShareLive />
        <VehicleSwitch status={status} />
        {easy ? <QuickConnect status={status} /> : <ConnectionBar status={status} />}
      </header>
      <AlertCenter />
      {report && <FlightReport f={report} onClose={() => setReport(null)} />}
      <main>
        {page === "params" && <ParamsPage summary={params.summary} rows={params.rows} />}
        {page === "paramtree" && <ParamTreePage summary={params.summary} rows={params.rows} />}
        {page === "setup" && (easy ? <EasySetup status={status} params={params.summary} start={fix} /> : <SetupPage status={status} params={params.summary} />)}
        {page === "firmware" && <FirmwarePage status={status} />}
        {page === "health" && <HealthPage status={status} />}
        {page === "geo" && <GeoPage status={status} />}
        {page === "config" && <ConfigPage status={status} rows={params.rows} />}
        {page === "video" && <VideoPage />}
        {page === "payload" && <PayloadPage status={status} rows={params.rows} />}
        {page === "actions" && <ActionsPage status={status} />}
        {page === "files" && <FilesPage status={status} />}
        {page === "can" && <DroneCanPage status={status} />}
        {page === "p2" && isP2 && <P2Page status={status} />}
        {page === "radio" && <RadioPage status={status} />}
        {page === "console" && <ConsolePage status={status} />}
        {page === "fleet" && <FleetPage status={status} />}
        {page === "inspector" && <InspectorPage status={status} />}
        {page === "logs" && <LogsPage status={status} onView={(p) => { setViewerPath(p); setPage("logview"); }} />}
        {page === "logview" && <LogViewer initialPath={viewerPath} onConsumed={() => setViewerPath(null)} />}
        {page === "tuning" && <TuningPage status={status} rows={params.rows} />}
        {page === "garage" && <GaragePage status={status} advanced={!easy} onOpenParams={() => setPage("params")} />}
        {page === "plan" && (easy ? <EasyMissionPage status={status} onStarted={() => setPage("flight")} /> : <PlanPage status={status} />)}
        {page === "flight" && (easy ? <EasyFlyPage status={status} onFix={openFix} onHealth={() => setPage("health")} /> : <FlightPage status={status} />)}
      </main>
    </div>
  );
}

export default function App() {
  return (
    <ToastProvider>
      <Shell />
    </ToastProvider>
  );
}
