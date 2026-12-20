import { useRef, useState } from "react";
import { createPortal } from "react-dom";
import type { FlightTelemetry, VehicleStatus } from "../../api";
import { Dashboard } from "./Dashboard";

/**
 * The "▲ Instruments" handle (tap, or swipe up) plus the dashboard it opens. Drop it inside any
 * `position: relative` flight screen: the dashboard covers the whole screen while open.
 */
export function InstrumentDeck({ t, status, handleIn }: { t: FlightTelemetry | null; status: VehicleStatus; handleIn?: HTMLElement | null }) {
  const [deck, setDeck] = useState(0); // 0 = closed, 1..n = dashboard page
  const grab = useRef<number | null>(null);
  const handle = (
      <button
        className="deck-handle"
        onClick={() => setDeck(1)}
        onPointerDown={(e) => (grab.current = e.clientY)}
        onPointerUp={(e) => {
          if (grab.current != null && grab.current - e.clientY > 24) setDeck(1);
          grab.current = null;
        }}
        aria-label="Open the instrument dashboard"
      >
        <span aria-hidden>▲</span> Instruments
      </button>
  );
  return (
    <>
      {handleIn ? createPortal(handle, handleIn) : handle}
      {/* full screen on every platform and mode: rendered on <body> so no tab bar, top bar or handle stays visible around it */}
      {deck > 0 && createPortal(<Dashboard t={t} status={status} page={deck} onPage={setDeck} onClose={() => setDeck(0)} />, document.body)}
    </>
  );
}
