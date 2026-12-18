import { useEffect, useState } from "react";
import { api, on, type AutoConnectProgress, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

/**
 * Easy-mode connection: one button. The backend tries WiFi/UDP, USB, telemetry radios,
 * Bluetooth (Classic and LE) with auto-baud, and connects to whatever answers.
 */
export function QuickConnect({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [searching, setSearching] = useState(false);
  const [step, setStep] = useState("");

  useEffect(
    () =>
      on<AutoConnectProgress>("autoconnect", (p) => {
        setStep(p.message);
        if (p.done) setSearching(false);
      }),
    [],
  );

  const start = async () => {
    setSearching(true);
    setStep("Looking for your drone…");
    try {
      await api.autoConnect();
    } catch (e) {
      if (String(e) !== "Cancelled") toast("error", String(e));
    } finally {
      setSearching(false);
    }
  };

  const v = status.vehicle;
  if (status.connected) {
    const state = !status.link_up ? "Reconnecting…" : !status.vehicle_alive ? "Waiting for drone…" : `${v?.class ?? "Vehicle"} connected`;
    const tone = status.vehicle_alive ? "ok" : "warn";
    return (
      <div className="qc">
        <span className={`pill pill-${tone}`} title={status.error ?? undefined}>
          <span className="dot" />
          {state}
          {status.link && <span className="dim small">· {status.link}</span>}
        </span>
        {status.low_bandwidth && (
          <span className="qc-note" title="Bluetooth / slow link: telemetry is sent at a reduced rate">
            Low-speed link
          </span>
        )}
        <button onClick={() => api.disconnect().catch((e) => toast("error", String(e)))}>Disconnect</button>
      </div>
    );
  }

  return (
    <div className="qc">
      {searching ? (
        <>
          <span className="qc-spin" aria-hidden />
          <span className="qc-step">{step}</span>
          <button onClick={() => api.autoConnectCancel()}>Cancel</button>
        </>
      ) : (
        <>
          <button className="ghost" onClick={() => api.connectSim().catch((e) => toast("error", String(e)))} title="Try the app with a built-in simulated drone: no hardware needed">
            Simulator
          </button>
          <button className="primary qc-btn" onClick={start}>
            Connect drone
          </button>
        </>
      )}
    </div>
  );
}
