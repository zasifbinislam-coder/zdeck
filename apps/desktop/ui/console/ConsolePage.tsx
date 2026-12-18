import { useEffect, useRef, useState } from "react";
import { api, type VehicleStatus } from "../api";
import { useToast } from "../components/Toasts";

const QUICK_AP = ["help", "ver", "free", "uptime"];
const QUICK_PX4 = ["help", "ver all", "free", "top once", "dmesg", "uorb top -1", "param show"];

/** The autopilot's own shell over MAVLink (SERIAL_CONTROL). For diagnostics; wrong commands can upset the vehicle. */
export function ConsolePage({ status }: { status: VehicleStatus }) {
  const toast = useToast();
  const [text, setText] = useState("");
  const [line, setLine] = useState("");
  const next = useRef(0);
  const out = useRef<HTMLPreElement>(null);
  const history = useRef<string[]>([]);
  const hist = useRef(-1);
  const stick = useRef(true);
  const live = status.vehicle_alive;
  const px4 = status.vehicle?.autopilot === "Px4";

  // Poll while the page is open; the backend only asks the vehicle for output while "open".
  useEffect(() => {
    if (!live) return;
    api.consoleOpen(true).catch(() => {});
    let alive = true;
    const tick = async () => {
      try {
        const r = await api.consoleRead(next.current);
        if (!alive) return;
        // `next` moved past what we asked for only if something arrived (or the buffer was trimmed).
        if (r.text) setText((t) => (t + r.text).slice(-60000));
        next.current = r.next;
      } catch {
        /* not connected */
      }
    };
    tick();
    const id = setInterval(tick, 200);
    return () => {
      alive = false;
      clearInterval(id);
      api.consoleOpen(false).catch(() => {});
    };
  }, [live]);

  useEffect(() => {
    const el = out.current;
    if (el && stick.current) el.scrollTop = el.scrollHeight;
  }, [text]);

  const send = (cmd: string) => {
    if (!cmd.trim()) {
      api.consoleSend("").catch(() => {}); // a bare Enter just re-prompts
      return;
    }
    history.current = [...history.current.filter((h) => h !== cmd), cmd].slice(-50);
    hist.current = -1;
    api.consoleSend(cmd).catch((e) => toast("error", String(e)));
  };

  if (!live) return <div className="tune-empty">Connect to the vehicle to open its console.</div>;

  return (
    <div className="cons">
      <pre
        ref={out}
        className="cons-out"
        onScroll={(e) => {
          const el = e.currentTarget;
          stick.current = el.scrollHeight - el.scrollTop - el.clientHeight < 24;
        }}
      >
        {text || "Type a command below (try “help”). If nothing answers, this firmware may have no MAVLink shell."}
      </pre>
      <div className="cons-quick">
        <span className="dim small">Quick:</span>
        {(px4 ? QUICK_PX4 : QUICK_AP).map((c) => (
          <button key={c} className="ghost" onClick={() => send(c)}>
            {c}
          </button>
        ))}
        <div style={{ flex: 1 }} />
        <button
          className="ghost"
          onClick={() => {
            api.consoleClear().catch(() => {});
            setText("");
          }}
        >
          Clear
        </button>
      </div>
      <form
        className="cons-in"
        onSubmit={(e) => {
          e.preventDefault();
          send(line);
          setLine("");
        }}
      >
        <input
          value={line}
          onChange={(e) => setLine(e.target.value)}
          placeholder="command"
          autoCapitalize="off"
          autoCorrect="off"
          spellCheck={false}
          onKeyDown={(e) => {
            const h = history.current;
            if (e.key === "ArrowUp" && h.length) {
              e.preventDefault();
              hist.current = Math.min(h.length - 1, hist.current + 1);
              setLine(h[h.length - 1 - hist.current]);
            } else if (e.key === "ArrowDown") {
              e.preventDefault();
              hist.current = Math.max(-1, hist.current - 1);
              setLine(hist.current < 0 ? "" : h[h.length - 1 - hist.current]);
            }
          }}
        />
        <button className="primary" type="submit">
          Send
        </button>
      </form>
    </div>
  );
}
