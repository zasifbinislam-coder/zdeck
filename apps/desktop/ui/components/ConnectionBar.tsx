import { useEffect, useState } from "react";
import { api, type BleDevice, type PortInfo, type Transport, type VehicleStatus } from "../api";
import { useToast } from "./Toasts";
import { isAndroid, isIOS } from "../platform";

const BAUDS = [115200, 57600, 921600, 460800, 230400, 38400, 19200, 9600];
const KIND_TAG: Record<PortInfo["kind"], string> = { autopilot: "USB", radio: "Radio", bluetooth: "BT", other: "" };

type UiKind = "udp" | "tcp" | "usb" | "serial" | "bluetooth" | "ble" | "sim";
/** USB / Serial / Bluetooth are separate sections in the UI; all three open a serial port underneath. */
const PORT_KINDS: Partial<Record<UiKind, PortInfo["kind"][]>> = {
  usb: ["autopilot", "radio"],
  serial: ["other"],
  bluetooth: ["bluetooth"],
};
const EMPTY_TEXT: Partial<Record<UiKind, string>> = {
  usb: "No USB devices",
  serial: "No serial ports",
  bluetooth: "No paired Bluetooth ports",
};

/** Advanced-mode connection controls: explicit transport, port, baud (or Auto), BLE device. */
export function ConnectionBar({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [kind, setKind] = useState<UiKind>(isIOS ? "udp" : "usb");
  const [udp, setUdp] = useState("0.0.0.0:14550");
  const [tcp, setTcp] = useState("127.0.0.1:5760");
  const [allPorts, setPorts] = useState<PortInfo[]>([]);
  const [port, setPort] = useState("");
  const [baud, setBaud] = useState<number | null>(null); // null = auto
  const [ble, setBle] = useState<BleDevice[]>([]);
  const [bleId, setBleId] = useState("");
  const [scanning, setScanning] = useState(false);
  const [connected, setConnected] = useState(false);

  const isPortKind = kind === "usb" || kind === "serial" || kind === "bluetooth";
  const ports = allPorts.filter((p) => PORT_KINDS[kind]?.includes(p.kind));

  const refreshPorts = () =>
    api
      .listPorts()
      .then(setPorts)
      .catch(() => setPorts([]));

  // Keep the selection valid for the section that is showing.
  useEffect(() => {
    setPort((cur) => (cur && ports.some((x) => x.name === cur) ? cur : ports[0]?.name ?? ""));
  }, [allPorts, kind]);

  const scanBle = async () => {
    setScanning(true);
    try {
      const d = await api.bleScan(4);
      setBle(d);
      setBleId((cur) => (cur && d.some((x) => x.id === cur) ? cur : d[0]?.id ?? ""));
      if (!d.length) toast("info", "No Bluetooth LE devices found");
    } catch (e) {
      toast("error", String(e));
    } finally {
      setScanning(false);
    }
  };

  useEffect(() => {
    if (isPortKind) refreshPorts();
    if (kind === "ble" && !ble.length) scanBle();
  }, [kind]);

  // The backend can close the session on its own (e.g. rebooting into the bootloader to flash).
  useEffect(() => setConnected(status.connected), [status.connected]);

  const toggle = async () => {
    try {
      if (connected) {
        await api.disconnect();
        setConnected(false);
        return;
      }
      if (kind === "sim") {
        await api.connectSim();
        setConnected(true);
        return;
      }
      const dev = ble.find((d) => d.id === bleId);
      const t: Transport =
        isPortKind
          ? { kind: "serial", port, baud }
          : kind === "udp"
            ? { kind, bind: udp }
            : kind === "tcp"
              ? { kind, addr: tcp }
              : { kind, id: bleId, name: dev?.name ?? null };
      await api.connect(t);
      setConnected(true);
    } catch (e) {
      toast("error", String(e));
    }
  };

  const v = status.vehicle;
  const pill = !connected
    ? { cls: "off", text: "Disconnected" }
    : !status.link_up
      ? { cls: "warn", text: status.error ? "Retrying…" : "Connecting…" }
      : !status.vehicle_alive
        ? { cls: "warn", text: "Waiting for heartbeat" }
        : { cls: "ok", text: `${v?.autopilot === "Px4" ? "PX4" : v?.autopilot} · ${v?.vehicle_type}` };
  const canConnect = connected || (isPortKind ? !!port : kind === "ble" ? !!bleId : true);

  return (
    <div className="conn">
      <select value={kind} onChange={(e) => setKind(e.target.value as UiKind)} disabled={connected}>
        <option value="udp">UDP</option>
        <option value="tcp">TCP</option>
        {!isIOS && <option value="usb">USB</option>}
        {!isIOS && <option value="serial">Serial</option>}
        {!isIOS && <option value="bluetooth">Bluetooth</option>}
        <option value="ble">Bluetooth LE</option>
        <option value="sim">Simulator (demo)</option>
      </select>
      {kind === "udp" && <input className="mono" value={udp} onChange={(e) => setUdp(e.target.value)} disabled={connected} size={16} />}
      {kind === "tcp" && <input className="mono" value={tcp} onChange={(e) => setTcp(e.target.value)} disabled={connected} size={16} />}
      {isPortKind && (
        <>
          <select value={port} onChange={(e) => setPort(e.target.value)} disabled={connected} onFocus={refreshPorts} title={port}>
            {ports.length === 0 && <option value="">{isAndroid && kind === "bluetooth" ? "No ports (pair in Android Bluetooth settings, allow Bluetooth)" : EMPTY_TEXT[kind]}</option>}
            {ports.map((p) => (
              <option key={p.name} value={p.name}>
                {KIND_TAG[p.kind] ? `[${KIND_TAG[p.kind]}] ` : ""}
                {p.label}
              </option>
            ))}
          </select>
          <select value={baud ?? "auto"} onChange={(e) => setBaud(e.target.value === "auto" ? null : Number(e.target.value))} disabled={connected}>
            <option value="auto">Auto baud</option>
            {BAUDS.map((b) => (
              <option key={b} value={b}>
                {b}
              </option>
            ))}
          </select>
        </>
      )}
      {kind === "ble" && (
        <>
          <select value={bleId} onChange={(e) => setBleId(e.target.value)} disabled={connected || scanning}>
            {ble.length === 0 && <option value="">{scanning ? "Scanning…" : "No devices"}</option>}
            {ble.map((d) => (
              <option key={d.id} value={d.id}>
                {d.likely ? "★ " : ""}
                {d.name}
                {d.rssi != null ? ` (${d.rssi} dBm)` : ""}
              </option>
            ))}
          </select>
          <button onClick={scanBle} disabled={connected || scanning}>
            {scanning ? "Scanning…" : "Scan"}
          </button>
        </>
      )}
      <button className={connected ? "" : "primary"} onClick={toggle} disabled={!canConnect}>
        {connected ? "Disconnect" : "Connect"}
      </button>
      <span className={`pill pill-${pill.cls}`} title={[status.link, status.error].filter(Boolean).join(" — ") || undefined}>
        <span className="dot" />
        {pill.text}
        {status.vehicle_alive && v && <b className={v.armed ? "armed" : "disarmed"}>{v.armed ? "ARMED" : "DISARMED"}</b>}
        {connected && status.low_bandwidth && <span className="dim small">low-rate</span>}
      </span>
    </div>
  );
}
