import { detectIOS } from "../ui/platform.ts";
let bad = 0;
const eq = (n: string, a: unknown, b: unknown) => {
  const ok = JSON.stringify(a) === JSON.stringify(b);
  if (!ok) bad++;
  console.log(ok ? "ok  " : "FAIL", n, ok ? "" : `got ${JSON.stringify(a)} want ${JSON.stringify(b)}`);
};
const iphone = "Mozilla/5.0 (iPhone; CPU iPhone OS 19_0 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) Mobile/15E148";
const mac = "Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/605.1.15 (KHTML, like Gecko)";
const android = "Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 Chrome/120 Mobile Safari/537.36";
eq("iPhone", detectIOS(iphone, 5), true);
eq("iPadOS reports a Mac UA but has touch", detectIOS(mac, 5), true);
eq("desktop Mac has no touch", detectIOS(mac, 0), false);
eq("Android", detectIOS(android, 5), false);
if (bad) process.exit(1);
