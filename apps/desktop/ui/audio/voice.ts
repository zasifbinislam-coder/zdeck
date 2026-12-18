import { api, type AlertConfig } from "../api";

export interface VoiceSettings {
  enabled: boolean;
  /** Altitude callout interval while armed, seconds (0 = off). */
  altitudeEvery: number;
  /** Battery callout interval while armed, seconds (0 = off). */
  batteryEvery: number;
  rate: number;
  alerts: AlertConfig;
}

export const DEFAULT_VOICE: VoiceSettings = {
  enabled: true,
  altitudeEvery: 30,
  batteryEvery: 60,
  rate: 1.05,
  alerts: { low_battery_pct: 25, critical_battery_pct: 15, gps_loss_grace_s: 2 },
};

const KEY = "gcs.voice";

export function loadVoiceSettings(): VoiceSettings {
  try {
    const v = JSON.parse(localStorage.getItem(KEY) ?? "null");
    return v ? { ...DEFAULT_VOICE, ...v, alerts: { ...DEFAULT_VOICE.alerts, ...v.alerts } } : DEFAULT_VOICE;
  } catch {
    return DEFAULT_VOICE;
  }
}

export function saveVoiceSettings(v: VoiceSettings) {
  try {
    localStorage.setItem(KEY, JSON.stringify(v));
  } catch {
    /* ignore */
  }
}

/**
 * Speech output. Uses the webview's Web Speech API when it has voices; otherwise the OS engine
 * via Rust (`say` / SAPI / speech-dispatcher). Critical messages interrupt anything queued.
 */
class Voice {
  settings: VoiceSettings = loadVoiceSettings();
  private native: boolean | null = null;

  private hasWebSpeech(): boolean {
    if (this.native !== null) return this.native;
    const ss = typeof window !== "undefined" ? window.speechSynthesis : undefined;
    this.native = !!ss && typeof ss.speak === "function" && ss.getVoices().length > 0;
    // Voices load asynchronously in some engines; re-check once they arrive.
    if (ss && !this.native) ss.onvoiceschanged = () => (this.native = ss.getVoices().length > 0);
    return this.native;
  }

  say(text: string, critical = false) {
    if (!this.settings.enabled || !text) return;
    if (this.hasWebSpeech()) {
      const ss = window.speechSynthesis;
      if (critical) ss.cancel();
      const u = new SpeechSynthesisUtterance(text);
      u.rate = this.settings.rate;
      ss.speak(u);
    } else {
      api.speak(text).catch(() => {});
    }
  }
}

export const voice = new Voice();
