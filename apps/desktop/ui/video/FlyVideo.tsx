import { useLayoutEffect, useRef, useState } from "react";
import { api, type VideoStatus } from "../api";
import { hasNativeVideo } from "../platform";

export const VIDEO_KEY = "gcs.video";
export interface VideoSource {
  url: string;
  tcp: boolean;
}
export function loadVideoSource(): VideoSource {
  try {
    return { url: "", tcp: false, ...JSON.parse(localStorage.getItem(VIDEO_KEY) ?? "{}") };
  } catch {
    return { url: "", tcp: false };
  }
}
/** rtsp:// and HLS/MP4 need the Android native player; plain http streams are MJPEG shown as an image. */
export const isNativeUrl = (u: string) => /^rtsps?:\/\//i.test(u) || /\.(m3u8|mp4|ts)(\?|$)/i.test(u);

/**
 * Fills its parent with the live camera picture, to sit *under* other controls.
 * Native streams (Android) are drawn by a player view placed behind a transparent webview, so
 * this component also makes the page backgrounds transparent (`video-behind` on <html>) while it is shown.
 */
export function FlyVideo({ source }: { source: VideoSource }) {
  const box = useRef<HTMLDivElement>(null);
  const native = isNativeUrl(source.url);
  const [status, setStatus] = useState<VideoStatus | null>(null);
  const [err, setErr] = useState<string | null>(null);
  const startedAt = useRef(Date.now());

  useLayoutEffect(() => {
    if (!native || !hasNativeVideo) return;
    const el = box.current;
    if (!el) return;
    document.documentElement.classList.add("video-behind");
    startedAt.current = Date.now();
    let last = "";
    const place = () => {
      const r = el.getBoundingClientRect();
      const d = window.devicePixelRatio || 1;
      const [x, y, w, h] = [r.left, r.top, r.width, r.height].map((v) => Math.round(v * d));
      const key = `${x},${y},${w},${h}`;
      if (key === last || w < 2 || h < 2) return;
      last = key;
      api.videoShow(source.url, x, y, w, h, source.tcp, true).catch((e) => setErr(String(e)));
    };
    place();
    const ro = new ResizeObserver(place);
    ro.observe(el);
    window.addEventListener("resize", place);
    const poll = setInterval(place, 1000);
    const st = setInterval(() => api.videoStatus().then(setStatus, () => {}), 1000);
    return () => {
      ro.disconnect();
      window.removeEventListener("resize", place);
      clearInterval(poll);
      clearInterval(st);
      document.documentElement.classList.remove("video-behind");
      api.videoHide().catch(() => {});
    };
  }, [native, source.url, source.tcp]);

  const msg =
    native && !hasNativeVideo
      ? "RTSP video plays in the Android app. On a computer or iPhone use an MJPEG (http) address."
      : err ??
        (native
          ? status?.state === "error"
            ? status.error
            : status && status.state !== "playing"
              ? Date.now() - startedAt.current > 10_000
                ? "No picture yet: check the camera address and network (Video page)."
                : "Connecting to the camera…"
              : null
          : null);

  return (
    <div ref={box} className="fly-video">
      {!native && <img className="fly-video-img" src={source.url} alt="Camera" onError={() => setErr("Can't open the camera stream (Video page).")} onLoad={() => setErr(null)} />}
      {msg && <div className="fly-video-msg">{msg}</div>}
    </div>
  );
}
