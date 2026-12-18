/**
 * Known Android RC remotes / camera systems: where their video and telemetry usually are.
 * These are vendor defaults from memory of their docs, NOT tested against real hardware here
 * (only the Skydroid T10's Bluetooth telemetry has been tried, on the desktop app). Addresses
 * can be changed on the remote, so the UI always lets the user edit them.
 */
export interface RemotePreset {
  id: string;
  label: string;
  /** Default camera stream address. */
  video: string;
  /** Prefer RTSP over TCP (more reliable on lossy Wi-Fi, slightly more delay). */
  tcp?: boolean;
  /** How telemetry normally reaches the app, shown to the user next to the preset. */
  link: string;
  /** Not confirmed against a real device or the vendor's documentation. */
  unverified?: boolean;
}

export const REMOTE_PRESETS: RemotePreset[] = [
  {
    id: "siyi",
    label: "SIYI (MK15 / A8 / ZR10)",
    video: "rtsp://192.168.144.25:8554/main.264",
    link: "Telemetry: “Connect drone” (UDP 14550 over the remote's Wi-Fi/Ethernet).",
    unverified: true,
  },
  {
    id: "herelink",
    label: "Herelink",
    video: "rtsp://192.168.43.1:8554/fpv_stream",
    link: "Telemetry: “Connect drone” (UDP 14550 on the remote itself).",
    unverified: true,
  },
  {
    id: "skydroid",
    label: "Skydroid (T10 / H16)",
    video: "rtsp://192.168.144.108:554/stream=0",
    link: "Telemetry: T10 sends it over Bluetooth (works on the desktop app); other models: see the manual. Try this video address, then the manual.",
    unverified: true,
  },
];
