import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// Tauri expects a fixed port and no screen clearing (keeps Rust logs visible).
// `tauri ios dev` / `tauri android dev` on a physical device sets TAURI_DEV_HOST to this machine's LAN address:
// the dev server must listen there, or the phone cannot load the page.
declare const process: { env: Record<string, string | undefined> }; // Node global; @types/node is not installed
const host = process.env.TAURI_DEV_HOST;

export default defineConfig({
  root: "ui",
  plugins: [react()],
  clearScreen: false,
  server: {
    port: 1420,
    strictPort: true,
    host: host || false,
    hmr: host ? { protocol: "ws", host, port: 1421 } : undefined,
    watch: { ignored: ["**/src-tauri/**"] },
  },
  build: { outDir: "../dist", emptyOutDir: true, target: "es2021" },
});
