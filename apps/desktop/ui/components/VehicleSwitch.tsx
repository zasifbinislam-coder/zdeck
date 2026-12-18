import { ask } from "@tauri-apps/plugin-dialog";
import { api, type VehicleStatus } from "../api";
import { useToast } from "./Toasts";

/** Makes `id` the controlled vehicle (reconnects); asks first when the current one is armed. */
export async function switchVehicle(status: VehicleStatus, id: number, toast: (kind: "error", msg: string) => void) {
  const v = status.vehicle;
  if (!v || id === v.system_id) return;
  if (v.armed && !(await ask(`Vehicle ${v.system_id} is armed. Stop controlling it and switch to vehicle ${id}? It keeps flying its current command or failsafe.`, { title: "Switch vehicle", kind: "warning" }))) return;
  try {
    await api.selectVehicle(id);
  } catch (e) {
    toast("error", String(e));
  }
}

/**
 * Shown only when more than one vehicle is on the link. Commands, telemetry and parameters always
 * belong to the one selected here; switching reconnects so nothing of the previous vehicle lingers.
 */
export function VehicleSwitch({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const v = status.vehicle;
  if (!status.connected || !v || status.others.length === 0) return null;
  const all = [v, ...status.others].sort((a, b) => a.system_id - b.system_id);
  const pick = (id: number) => switchVehicle(status, id, toast);
  return (
    <label className="vehicle-switch" title="More than one vehicle is on this link. You control the selected one.">
      <span className="dim small">Vehicle</span>
      <select value={v.system_id} onChange={(e) => pick(Number(e.target.value))}>
        {all.map((x) => (
          <option key={x.system_id} value={x.system_id}>
            #{x.system_id} · {x.vehicle_type}
            {x.armed ? " · armed" : ""}
          </option>
        ))}
      </select>
    </label>
  );
}
