import { useEffect, useState } from "react";
import { ask, open } from "@tauri-apps/plugin-dialog";
import { api, on, type FirmwareSummary, type FlashMode, type FlashStage, type FlashState, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";
import { dialogFilters } from "../platform";

const STEPS: { stage: FlashStage; label: string }[] = [
  { stage: "Rebooting", label: "Rebooting" },
  { stage: "WaitingForBootloader", label: "Bootloader" },
  { stage: "Identifying", label: "Board check" },
  { stage: "Erasing", label: "Erasing flash" },
  { stage: "Writing", label: "Writing firmware" },
  { stage: "Verifying", label: "Verifying" },
  { stage: "Booting", label: "Starting" },
];
const ORDER = STEPS.map((s) => s.stage);
const ACTIVE: FlashStage[] = ["Rebooting", "WaitingForBootloader", "Identifying", "Erasing", "Writing", "Verifying", "Booting"];

const kib = (n: number) => `${(n / 1024).toFixed(0)} KiB`;

export function FirmwarePage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [path, setPath] = useState<string | null>(null);
  const [fw, setFw] = useState<FirmwareSummary | null>(null);
  const [mode, setMode] = useState<FlashMode["kind"]>(status.vehicle_alive ? "reboot" : "plug");
  const [flash, setFlash] = useState<FlashState | null>(null);

  useEffect(() => {
    api.flashState().then(setFlash, () => {});
    return on<FlashState>("flash-state", setFlash);
  }, []);

  const busy = flash !== null && ACTIVE.includes(flash.stage);

  const pick = async () => {
    const p = await open({ multiple: false, filters: dialogFilters([{ name: "Firmware (.apj, .px4)", extensions: ["apj", "px4"] }]) });
    if (typeof p !== "string") return;
    try {
      setFw(await api.flashInspect(p));
      setPath(p);
    } catch (e) {
      setFw(null);
      setPath(null);
      toast("error", String(e));
    }
  };

  const start = async () => {
    if (!path || !fw) return;
    const what = [fw.summary, fw.version].filter(Boolean).join(" ") || "this firmware";
    const ok = await ask(
      `Flash ${what} (board ID ${fw.board_id})?\n\nThe board ID is checked before anything is written. Do not unplug the board until it finishes.`,
      { title: "Flash firmware", kind: "warning", okLabel: "Flash", cancelLabel: "Cancel" },
    );
    if (!ok) return;
    api.flashStart(path, { kind: mode }).catch((e) => toast("error", String(e)));
  };

  const cancel = async () => {
    if (flash?.erased) {
      const ok = await ask("The flash is already erased. Cancelling leaves the board without firmware (the bootloader stays, so you can flash again). Cancel anyway?", {
        title: "Cancel flashing",
        kind: "warning",
      });
      if (!ok) return;
    }
    api.flashCancel();
  };

  const stepState = (s: FlashStage) => {
    if (!flash) return "";
    if (flash.stage === "Done") return "done";
    const cur = ORDER.indexOf(flash.stage);
    const i = ORDER.indexOf(s);
    if (flash.stage === "Failed" || flash.stage === "Cancelled") {
      return "";
    }
    return i < cur ? "done" : i === cur ? "cur" : "";
  };

  const board = flash?.board;
  const fwBoard = flash?.firmware?.board_id ?? fw?.board_id;
  const showProgress = flash && flash.stage !== "Idle";

  return (
    <div className="fw">
      <section className="fw-pick">
        <h2>Firmware</h2>
        <p className="dim">
          Load an ArduPilot <span className="mono">.apj</span> or PX4 <span className="mono">.px4</span> file. Its board ID must match the hardware; the flasher checks this before erasing anything.
        </p>
        <div className="actions-row">
          <button onClick={pick} disabled={busy}>
            Choose firmware file…
          </button>
          {path && <span className="mono dim small fw-path">{path}</span>}
        </div>

        {fw && (
          <dl className="fw-info">
            <dt>Board ID</dt>
            <dd className="mono">{fw.board_id}</dd>
            <dt>Target</dt>
            <dd>{fw.summary ?? "—"}</dd>
            <dt>Version</dt>
            <dd>{fw.version ?? "—"}</dd>
            <dt>Git</dt>
            <dd className="mono">{fw.git_identity ?? "—"}</dd>
            <dt>Built</dt>
            <dd>{fw.build_time ? new Date(fw.build_time * 1000).toLocaleString() : "—"}</dd>
            <dt>Size</dt>
            <dd>{kib(fw.image_size)}</dd>
            {fw.description && (
              <>
                <dt>Description</dt>
                <dd>{fw.description}</dd>
              </>
            )}
          </dl>
        )}

        <fieldset className="fw-mode" disabled={busy}>
          <legend>How to reach the bootloader</legend>
          <label>
            <input type="radio" checked={mode === "reboot"} onChange={() => setMode("reboot")} />
            <span>
              <b>Reboot the connected vehicle</b>
              <br />
              <span className="dim">Vehicle connected over USB: the GCS reboots it into the bootloader and follows the new port (10 s).</span>
            </span>
          </label>
          <label>
            <input type="radio" checked={mode === "plug"} onChange={() => setMode("plug")} />
            <span>
              <b>I'll plug the board in</b>
              <br />
              <span className="dim">Unplug the board, press Flash, then plug it in within 30 s.</span>
            </span>
          </label>
        </fieldset>

        <div className="actions-row">
          {!busy ? (
            <button className="commit big" disabled={!fw || (mode === "reboot" && !status.vehicle_alive)} onClick={start}>
              Flash firmware
            </button>
          ) : (
            <button onClick={cancel}>Cancel</button>
          )}
          {mode === "reboot" && !status.vehicle_alive && !busy && <span className="warn-text">Connect to the vehicle over USB first.</span>}
        </div>
      </section>

      {showProgress && flash && (
        <section className={`fw-progress st-${flash.stage.toLowerCase()}`}>
          <ol className="steps fw-steps">
            {STEPS.filter((s) => s.stage !== "Rebooting" || flash.log.some((l) => l.startsWith("Rebooting"))).map((s) => (
              <li key={s.stage} className={stepState(s.stage)}>
                {s.label}
              </li>
            ))}
          </ol>

          <div className="fw-bar">
            <div className="bar" style={{ width: `${Math.round(flash.overall * 100)}%` }} />
            <span>{Math.round(flash.overall * 100)}%</span>
          </div>

          <div className={`fw-msg ${flash.stage === "Failed" ? "bad" : flash.stage === "Done" ? "good" : ""}`}>
            {flash.message}
            {flash.stage === "Writing" && (
              <span className="dim">
                {" "}
                {kib(flash.bytes_written)} / {kib(flash.bytes_total)}
              </span>
            )}
          </div>
          {busy && flash.erased && <div className="warn-text">Do not unplug the board.</div>}
          {flash.stage === "Done" && <div className="dim">Reconnect to the vehicle once it has booted (a few seconds).</div>}

          {board && (
            <dl className="fw-info">
              <dt>Port</dt>
              <dd className="mono">{flash.port}</dd>
              <dt>Board ID</dt>
              <dd className="mono">
                {board.board_id}{" "}
                {fwBoard !== undefined &&
                  (board.board_id === fwBoard ? <span className="good">✓ matches firmware</span> : <span className="bad">✗ firmware is for {fwBoard}</span>)}
              </dd>
              <dt>Board rev</dt>
              <dd className="mono">{board.board_rev}</dd>
              <dt>Flash</dt>
              <dd>{kib(board.flash_size)}</dd>
              <dt>Bootloader</dt>
              <dd>protocol v{board.bl_rev}</dd>
            </dl>
          )}

          <details className="cal-log">
            <summary>Log ({flash.log.length})</summary>
            <div className="lines mono">
              {flash.log.map((l, i) => (
                <div key={i}>{l}</div>
              ))}
            </div>
          </details>
        </section>
      )}
    </div>
  );
}
