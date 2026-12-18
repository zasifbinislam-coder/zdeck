import { useEffect, useLayoutEffect, useRef, useState } from "react";
import { api, type VideoStatus } from "../api";
import { hasNativeVideo } from "../platform";
import { REMOTE_PRESETS } from "../remotes";

const KEY = "gcs.video";
interface Saved {
  url: string;
  tcp: boolean;
}
function load(): Saved {
  try {
    return { url: "", tcp: false, ...JSON.parse(localStorage.getItem(KEY) ?? "{}") };
  } catch {
    return { url: "", tcp: false };
  }
}


/** rtsp:// and HLS/MP4 need the Android native player; plain http streams are MJPEG shown as an image. */
const isNativeUrl = (u: string) => /^rtsps?:\/\//i.test(u) || /\.(m3u8|mp4|ts)(\?|$)/i.test(u);

/** Live camera view. Android: native RTSP/HLS player over the page. Anywhere: MJPEG (http) as an image. */
export function VideoPage() {
  const saved = useRef(load());
  const [url, setUrl] = useState(saved.current.url);
  const [tcp, setTcp] = useState(saved.current.tcp);
  const [active, setActive] = useState<string | null>(null); // the address being shown
  const [status, setStatus] = useState<VideoStatus | null>(null);
  const [err, setErr] = useState<string | null>(null);
  const [hint, setHint] = useState<string | null>(null);
  const box = useRef<HTMLDivElement>(null);
  const startedAt = useRef(0);
  const [slow, setSlow] = useState(false);
  const native = !!active && isNativeUrl(active);

  const start = () => {
    const u = url.trim();
    if (!u) return;
    try {
      localStorage.setItem(KEY, JSON.stringify({ url: u, tcp }));
    } catch {
      /* private mode */
    }
    setErr(null);
    if (isNativeUrl(u) && !hasNativeVideo) {
      setErr("RTSP video plays in the Android app. On a computer or iPhone, use an MJPEG address (http://…).");
      return;
    }
    startedAt.current = Date.now();
    setSlow(false);
    setActive(u);
  };
  const stop = () => {
    setActive(null);
    setStatus(null);
    api.videoHide().catch(() => {});
  };

  // Native player: keep it glued to the box (size changes, rotation, scrolling), in device pixels.
  useLayoutEffect(() => {
    if (!native || !active) return;
    const el = box.current;
    if (!el) return;
    let last = "";
    const place = () => {
      const r = el.getBoundingClientRect();
      const d = window.devicePixelRatio || 1;
      const [x, y, w, h] = [r.left, r.top, r.width, r.height].map((v) => Math.round(v * d));
      const key = `${x},${y},${w},${h}`;
      if (key === last || w < 2 || h < 2) return;
      last = key;
      api.videoShow(active, x, y, w, h, tcp).catch((e) => setErr(String(e)));
    };
    place();
    const ro = new ResizeObserver(place);
    ro.observe(el);
    window.addEventListener("resize", place);
    const poll = setInterval(place, 1000); // catches moves ResizeObserver doesn't see (layout shifts)
    return () => {
      ro.disconnect();
      window.removeEventListener("resize", place);
      clearInterval(poll);
    };
  }, [native, active, tcp]);

  // Leaving the page must remove the native view, or it would cover the next page.
  useEffect(() => () => void api.videoHide().catch(() => {}), []);

  useEffect(() => {
    if (!native) return;
    const id = setInterval(() => {
      api.videoStatus().then(setStatus, () => {});
      setSlow(Date.now() - startedAt.current > 10_000);
    }, 1000);
    return () => clearInterval(id);
  }, [native]);

  const line = !active
    ? ""
    : native
      ? status?.state === "playing"
        ? `Playing${status.width ? ` · ${status.width}×${status.height}` : ""}`
        : status?.state === "error"
          ? status.error ?? "Error"
          : status?.state === "ended"
            ? "The stream ended. Press Stop, then Play to restart."
            : slow
              ? "Still connecting… check the address, that the camera is on, and that this device is on its Wi-Fi/network. Try the TCP box."
              : "Connecting…"
      : "MJPEG stream";

  return (
    <div className="video">
      <div className="video-bar">
        <input
          className="mono video-url"
          placeholder="rtsp://… or http://… (MJPEG)"
          value={url}
          onChange={(e) => setUrl(e.target.value)}
          onKeyDown={(e) => e.key === "Enter" && start()}
          autoCapitalize="off"
          autoCorrect="off"
          spellCheck={false}
        />
        <select
          value=""
          onChange={(e) => {
            const p = REMOTE_PRESETS.find((r) => r.id === e.target.value);
            if (p) {
              setUrl(p.video);
              setTcp(!!p.tcp);
              setHint(`${p.link}${p.unverified ? " (Default address, not tested: check your remote's manual.)" : ""}`);
            }
          }}
          title="Typical addresses of common remotes and cameras"
        >
          <option value="">Presets…</option>
          {REMOTE_PRESETS.map((p) => (
            <option key={p.id} value={p.id}>
              {p.label}
            </option>
          ))}
        </select>
        <label className="toggle" title="More reliable on Wi-Fi with packet loss, slightly more delay">
          <input type="checkbox" checked={tcp} onChange={(e) => setTcp(e.target.checked)} />
          TCP
        </label>
        {active ? (
          <button onClick={stop}>Stop</button>
        ) : (
          <button className="primary" onClick={start} disabled={!url.trim()}>
            Play
          </button>
        )}
      </div>
      <div ref={box} className="video-box">
        {!active && <div className="dim video-hint">{hint ?? "Enter the camera address and press Play. Your phone or remote must be on the camera's network."}</div>}
        {active && !native && <img className="video-img" src={active} alt="Live video" onError={() => setErr("Can't open the stream. Check the address and that this device can reach it.")} onLoad={() => setErr(null)} />}
      </div>
      <div className={`video-status small ${status?.state === "error" || err ? "bad" : "dim"}`}>{err ?? line}</div>
    </div>
  );
}
