import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { api, type ParamRow, type PidSample, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { COPTER_TABS, PLANE_TABS, type TuneTab } from "./sets";
import { TuningChart } from "./TuningChart";
import { TuneField } from "./TuneField";

const KEEP_S = 12;

/** Roll/Pitch/Yaw/Altitude tuning: sliders write parameters immediately; live desired-vs-achieved graph. */
export function TuningPage({ status, rows }: { status: VehicleStatus; rows: ParamRow[] }) {
  const toast = useToast();
  const cls = status.vehicle?.class;
  const tabs: TuneTab[] | null = cls === "Copter" ? COPTER_TABS : cls === "Plane" ? PLANE_TABS : null;
  const [tabId, setTabId] = useState("roll");
  const byName = useMemo(() => new Map(rows.map((r) => [r.name, r])), [rows]);
  const tab = tabs?.find((t) => t.id === tabId) ?? tabs?.[0];

  // Values when the page first saw each parameter: "revert" goes back to these.
  const originals = useRef(new Map<string, string>());
  for (const r of rows) if (!originals.current.has(r.name)) originals.current.set(r.name, r.value);

  const [live, setLive] = useState(false);
  const [samples, setSamples] = useState<PidSample[]>([]);
  const savedMask = useRef<string | null>(null);
  const liveRef = useRef(false);
  liveRef.current = live;

  const write = useCallback(
    (name: string, value: string) => api.paramWrite(name, value).catch((e) => toast("error", `${name}: ${e}`)),
    [toast],
  );

  // GCS_PID_MASK selects which axes the vehicle streams. Remember the user's value and restore it.
  const setMask = async (bit: number) => {
    const cur = byName.get("GCS_PID_MASK");
    if (!cur) return;
    if (savedMask.current === null) savedMask.current = cur.value;
    const base = Number(savedMask.current) || 0;
    const want = base | bit;
    if (Number(cur.value) !== want) await write("GCS_PID_MASK", String(want));
  };
  const restoreMask = () => {
    if (savedMask.current !== null) {
      write("GCS_PID_MASK", savedMask.current);
      savedMask.current = null;
    }
  };

  const stopLive = useCallback(() => {
    api.tuningStream(false).catch(() => {});
    setLive(false);
  }, []);

  const startLive = async () => {
    if (!tab?.maskBit) return;
    try {
      await setMask(tab.maskBit);
      await api.tuningStream(true);
      setSamples([]);
      setLive(true);
    } catch (e) {
      toast("error", String(e));
    }
  };

  // Poll new samples while live.
  useEffect(() => {
    if (!live || !tab?.axis) return;
    let since = -1;
    let alive = true;
    const id = setInterval(async () => {
      try {
        const d = await api.tuningSamples(tab.axis!, since);
        if (!alive || !d.samples.length) return;
        since = d.samples[d.samples.length - 1].t;
        setSamples((prev) => {
          const all = prev.concat(d.samples);
          const cut = since - KEEP_S;
          return all.filter((s) => s.t >= cut);
        });
      } catch {
        /* disconnected */
      }
    }, 100);
    return () => {
      alive = false;
      clearInterval(id);
    };
  }, [live, tab?.axis]);

  // Switching tab changes the axis: restart the stream with the new mask bit.
  useEffect(() => {
    if (liveRef.current && tab?.maskBit) {
      setSamples([]);
      setMask(tab.maskBit).then(() => api.tuningStream(true)).catch(() => {});
    } else if (liveRef.current) {
      stopLive();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [tab?.id]);

  // Leaving the page (or the vehicle going away) stops the stream and restores the mask.
  useEffect(
    () => () => {
      if (liveRef.current) api.tuningStream(false).catch(() => {});
      restoreMask();
    },
    // eslint-disable-next-line react-hooks/exhaustive-deps
    [],
  );
  useEffect(() => {
    if (!status.connected && live) {
      setLive(false);
      savedMask.current = null;
    }
  }, [status.connected, live]);

  // Parameters normally arrive on connect; if we have none (page opened early / webview reloaded) ask again.
  const asked = useRef(false);
  useEffect(() => {
    if (status.vehicle_alive && rows.length === 0 && !asked.current) {
      asked.current = true;
      api.paramRequestAll().catch(() => {});
    }
    if (rows.length > 0) asked.current = false;
  }, [status.vehicle_alive, rows.length]);

  if (!status.vehicle_alive) {
    return <div className="tune-empty">Connect to the vehicle to tune it.</div>;
  }
  if (!tabs || !tab) {
    return <div className="tune-empty">PID tuning pages are available for multirotors and planes. Use the Parameters page for this vehicle.</div>;
  }
  if (rows.length === 0) {
    return <div className="tune-empty">Waiting for parameters to download…</div>;
  }

  const armed = status.vehicle?.armed;
  const present = tab.groups.map((g) => ({ ...g, rows: g.params.map((n) => byName.get(n)).filter((r): r is ParamRow => !!r) })).filter((g) => g.rows.length);
  const last = samples[samples.length - 1];

  return (
    <div className="tune">
      <div className="tune-tabs" role="tablist">
        {tabs.map((t) => (
          <button key={t.id} role="tab" aria-selected={t.id === tab.id} className={t.id === tab.id ? "sel" : ""} onClick={() => setTabId(t.id)}>
            {t.label}
          </button>
        ))}
        <div className="spacer" />
        {armed && <span className="tune-warn">Armed: changes apply to the flying vehicle instantly</span>}
      </div>

      <div className="tune-body">
        <div className="tune-params">
          {present.length === 0 && <div className="dim">This firmware has none of the parameters for this tab.</div>}
          {present.map((g) => (
            <section key={g.title} className="tune-group">
              <h3>{g.title}</h3>
              {g.hint && <p className="dim small">{g.hint}</p>}
              {g.rows.map((r) => (
                <TuneField key={r.name} row={r} original={originals.current.get(r.name) ?? r.value} onWrite={write} />
              ))}
            </section>
          ))}
        </div>

        <div className="tune-graph">
          {tab.axis ? (
            <>
              <div className="tune-graph-head">
                <b>{tab.axis === "accz" ? "Vertical acceleration" : `${tab.label} rate`}</b>
                <span className="legend"><i className="lg-d" /> desired <i className="lg-a" /> achieved</span>
                <div className="spacer" />
                <button className={live ? "" : "primary"} onClick={live ? stopLive : startLive}>
                  {live ? "Stop graph" : "Live graph"}
                </button>
              </div>
              <TuningChart samples={samples} unit={tab.axis === "accz" ? "m/s²" : "°/s"} />
              <div className="tune-readout mono small dim">
                {live
                  ? last
                    ? `desired ${last.desired.toFixed(1)} · achieved ${last.achieved.toFixed(1)} · P ${last.p.toFixed(3)} I ${last.i.toFixed(3)} D ${last.d.toFixed(3)}`
                    : "Waiting for data from the vehicle…"
                  : "Start the graph, then move the sticks (props off on the bench, or in a safe hover) and watch the achieved line follow the desired one."}
              </div>
            </>
          ) : (
            <div className="dim">No live graph for these settings.</div>
          )}
        </div>
      </div>
    </div>
  );
}
