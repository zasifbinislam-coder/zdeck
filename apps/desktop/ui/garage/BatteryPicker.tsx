import { api } from "../api";
import { useToast } from "../components/Toasts";
import { useGarage } from "./useGarage";

/** "Which battery is in?" — so the logbook and the range estimate use the right pack. */
export function BatteryPicker() {
  const toast = useToast();
  const { garage, reload } = useGarage();
  const v = garage?.vehicles.find((x) => x.id === garage.current);
  const packs = garage?.batteries.filter((b) => !b.retired) ?? [];
  if (!v || packs.length === 0) return null;
  return (
    <label className="bat-pick">
      <span className="easy-label">Battery</span>
      <select
        value={v.battery_id ?? ""}
        onChange={(e) => api.garageSelectBattery(v.id, e.target.value || null).then(reload, (err) => toast("error", String(err)))}
      >
        <option value="">Not set</option>
        {packs.map((b) => (
          <option key={b.id} value={b.id}>
            {b.name} · {b.cycles.toFixed(0)} cycles
          </option>
        ))}
      </select>
    </label>
  );
}
