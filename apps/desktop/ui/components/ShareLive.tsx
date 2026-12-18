import { useEffect, useState } from "react";
import { invoke } from "@tauri-apps/api/core";
import { useToast } from "./Toasts";

interface SpectatorInfo {
  running: boolean;
  port: number;
  urls: string[];
  qr_svg: string;
  viewers: number;
}

/**
 * "Share live view": starts a read-only web page on this network that phones and tablets can
 * open (scan the QR). A new private link is made each time; stopping kills the old one.
 */
export function ShareLive() {
  const toast = useToast();
  const [open, setOpen] = useState(false);
  const [info, setInfo] = useState<SpectatorInfo | null>(null);

  useEffect(() => {
    invoke<SpectatorInfo | null>("spectator_status").then(setInfo, () => {});
  }, []);
  useEffect(() => {
    if (!open || !info) return;
    const h = setInterval(() => invoke<SpectatorInfo | null>("spectator_status").then(setInfo, () => {}), 2000);
    return () => clearInterval(h);
  }, [open, !!info]);

  const start = () => invoke<SpectatorInfo>("spectator_start", { port: null }).then(setInfo, (e) => toast("error", String(e)));
  const stop = () => invoke("spectator_stop").then(() => setInfo(null), (e) => toast("error", String(e)));
  const copy = (u: string) => navigator.clipboard.writeText(u).then(() => toast("ok", "Link copied"), () => toast("warn", u));

  return (
    <div className="share">
      <button className={info ? "sel share-on" : ""} onClick={() => setOpen(!open)} aria-expanded={open} title="Let phones/tablets on this network watch the flight">
        {info ? `Live view · ${info.viewers}` : (
          <>
            Share<span className="share-long"> live view</span>
          </>
        )}
      </button>
      {open && (
        <div className="share-pop" role="dialog" aria-label="Share live view">
          {!info ? (
            <>
              <b>Watch on another phone or tablet</b>
              <p className="dim">
                Starts a view-only page on this Wi-Fi/network: map, attitude, battery and messages. Nobody can control the drone from it.
              </p>
              <button className="primary" onClick={start}>
                Start live view
              </button>
            </>
          ) : (
            <>
              <b>Scan with the other device's camera</b>
              {info.qr_svg && <div className="share-qr" dangerouslySetInnerHTML={{ __html: info.qr_svg }} />}
              {info.urls.map((u) => (
                <div key={u} className="share-url">
                  <code>{u}</code>
                  <button className="ghost" onClick={() => copy(u)}>
                    Copy
                  </button>
                </div>
              ))}
              <p className="dim small">
                Both devices must be on the same network. {info.viewers} watching now (max 8). The link stops working when you stop sharing. If nothing loads, allow GCS through the computer's firewall.
              </p>
              <button onClick={stop}>Stop sharing</button>
            </>
          )}
        </div>
      )}
    </div>
  );
}
