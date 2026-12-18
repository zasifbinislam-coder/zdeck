/** Runtime platform facts the UI needs (the same bundle runs on desktop, Android and iOS). */

/** iPhone/iPad, including iPadOS which reports a Mac user agent but has touch. Pure, so it is testable. */
export function detectIOS(ua: string, maxTouchPoints: number): boolean {
  if (/iPhone|iPad|iPod/i.test(ua)) return true;
  return /Macintosh/i.test(ua) && maxTouchPoints > 1;
}

export const isAndroid = typeof navigator !== "undefined" && /Android/i.test(navigator.userAgent);
export const isIOS = typeof navigator !== "undefined" && detectIOS(navigator.userAgent, navigator.maxTouchPoints ?? 0);
export const isMobile = isAndroid || isIOS;
/** The app has a native video player view (Android ExoPlayer, iOS AVPlayer). */
export const hasNativeVideo = isMobile;

type Filter = { name: string; extensions: string[] };

/**
 * File-dialog filters. Android's picker filters by MIME type, and drone files (.param,
 * .waypoints, .apj…) have none: a filter list containing ".txt" would then show *only* text
 * files and hide the real ones. iOS maps extensions to UTIs, which unknown types lack too.
 * So phones get no filter; the parser rejects wrong files.
 */
export function dialogFilters(f: Filter[]): Filter[] | undefined {
  return isMobile ? undefined : f;
}
