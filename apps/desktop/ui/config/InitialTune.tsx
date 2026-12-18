import { useMemo, useState } from "react";
import { api, type ParamRow } from "../api";
import { useToast } from "../components/Toasts";
import { CHEMISTRIES, calculate, validate, type InitialTuneInput } from "../tuning/initialTune";

/** First-flight values from the propeller size and battery. Values are staged, never written blindly. */
export function InitialTune({ rows, vehicleClass }: { rows: ParamRow[]; vehicleClass?: string }) {
  const toast = useToast();
  const byName = useMemo(() => new Map(rows.map((r) => [r.name, r])), [rows]);
  const quadplane = vehicleClass === "Plane";
  const [prop, setProp] = useState("9");
  const [cells, setCells] = useState("4");
  const [chem, setChem] = useState(CHEMISTRIES[0].id);
  const [tmotor, setTmotor] = useState(false);
  const [failsafes, setFailsafes] = useState(false);
  const c = CHEMISTRIES.find((x) => x.id === chem) ?? CHEMISTRIES[0];
  const [cellMax, setCellMax] = useState<string | null>(null);
  const [cellMin, setCellMin] = useState<string | null>(null);

  const input: InitialTuneInput = {
    propInches: Number(prop), cells: Number(cells),
    cellMax: Number(cellMax ?? c.cellMax), cellMin: Number(cellMin ?? c.cellMin),
    tmotor, suggestedFailsafes: failsafes, vehicle: quadplane ? "quadplane" : "copter",
    has: (n) => byName.has(n),
  };
  const err = validate(input);
  const result = useMemo(() => (err ? null : calculate(input)), [prop, cells, chem, cellMax, cellMin, tmotor, failsafes, rows, quadplane]); // eslint-disable-line react-hooks/exhaustive-deps

  const stage = async () => {
    if (!result) return;
    let ok = 0;
    const bad: string[] = [];
    for (const s of result.params) {
      try { await api.paramStage(s.name, String(s.value)); ok++; } catch { bad.push(s.name); }
    }
    toast(bad.length ? "error" : "ok", bad.length ? `${ok} staged; could not stage ${bad.join(", ")}` : `${ok} parameters staged: review them and write on the Parameters page`);
  };

  return (
    <div>
      <section className="tune-group">
        <h3>Initial tune calculator</h3>
        <p className="dim small">Safe starting values for a new multirotor, from the propeller size and battery. They are staged for you to review: nothing is written until you confirm on the Parameters page. Always do a careful first hover after changing them.</p>
        <div className="act-row">
          <label>Propeller size (inches) <input value={prop} onChange={(e) => setProp(e.target.value)} inputMode="decimal" style={{ width: 70 }} /></label>
          <label>Battery cells (S) <input value={cells} onChange={(e) => setCells(e.target.value)} inputMode="numeric" style={{ width: 60 }} /></label>
          <label>Chemistry{" "}
            <select value={chem} onChange={(e) => { setChem(e.target.value); setCellMax(null); setCellMin(null); }}>
              {CHEMISTRIES.map((x) => <option key={x.id} value={x.id}>{x.label}</option>)}
            </select>
          </label>
          <label>Full cell (V) <input value={cellMax ?? String(c.cellMax)} onChange={(e) => setCellMax(e.target.value)} inputMode="decimal" style={{ width: 70 }} /></label>
          <label>Empty cell (V) <input value={cellMin ?? String(c.cellMin)} onChange={(e) => setCellMin(e.target.value)} inputMode="decimal" style={{ width: 70 }} /></label>
        </div>
        <div className="act-row">
          <label className="inline"><input type="checkbox" checked={tmotor} onChange={(e) => setTmotor(e.target.checked)} /> T-Motor motors/ESCs</label>
          {!quadplane && <label className="inline"><input type="checkbox" checked={failsafes} onChange={(e) => setFailsafes(e.target.checked)} /> Also set battery and geofence failsafes</label>}
          <div style={{ flex: 1 }} />
          <button className="primary" onClick={stage} disabled={!result || !result.params.length}>Stage {result ? result.params.length : 0} parameters</button>
        </div>
        {err && <p className="tune-warn">{err}</p>}
      </section>
      {result && (
        <>
          <section className="tune-group">
            <h3>Suggested values</h3>
            <table className="ptable">
              <thead><tr><th>Parameter</th><th>Now</th><th>Suggested</th><th /></tr></thead>
              <tbody>
                {result.params.map((s) => {
                  const now = byName.get(s.name)?.value;
                  const same = now !== undefined && Math.abs(Number(now) - s.value) < 1e-6;
                  return (
                    <tr key={s.name} className={same ? "dim" : ""}>
                      <td>{s.name}</td><td>{now ?? "–"}</td><td><b>{s.value}</b></td><td className="dim small">{same ? "already set" : s.note ?? ""}</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
            {result.skipped.length > 0 && <p className="dim small">Not on this firmware, skipped: {result.skipped.join(", ")}</p>}
          </section>
          <section className="tune-group">
            <h3>After the first test flight</h3>
            <ol className="small">{result.afterFlight.map((l) => <li key={l}>{l}</li>)}</ol>
          </section>
        </>
      )}
    </div>
  );
}
