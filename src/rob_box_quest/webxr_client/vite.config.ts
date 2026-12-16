import { defineConfig, type Plugin } from "vite";

import {
  buildFingerprint,
  DEV_BUILD,
  digestOf,
  directoryEntries,
  injectBuildMeta
} from "./scripts/build_fingerprint.ts";
import { bakeKerrDisk } from "./src/scene/kerr_disk.ts";

// Таблица пересчитывается из того же исходника при сборке, в dev и в Vitest.
// Данные входят в отпечаток сборки. Браузеру не нужны ни решатель, ни пересчёт при подключении.
function kerrDiskPlugin(): Plugin {
  const name = "virtual:kerr-disk";
  return {
    name: "rob-box-kerr-disk",
    resolveId(id) {
      if (id === name) return "\0" + name;
    },
    load(id) {
      if (id !== "\0" + name) return;
      const { latitudeDeg, rows, samples } = bakeKerrDisk();
      return `export const latitudeDeg = ${latitudeDeg};
        export const rows = ${JSON.stringify(rows)};
        export const encoded = "${Buffer.from(samples.buffer).toString("base64")}";`;
    }
  };
}

/**
 * Имя сборки в `index.html` (issue #5721): `<meta name="rob-box-build" content="…">`.
 *
 * При `vite build` — отпечаток всех файлов сборки (бандл, `public/`, сам `index.html`); в режиме разработки — `dev`.
 * Страница читает имя из своего документа, узел — из `index.html`, который отдаёт (`server/static_build.py`).
 */
function buildFingerprintPlugin(): Plugin {
  let publicDir = "";
  let building = false;
  return {
    name: "rob-box-build-fingerprint",
    configResolved(config) {
      publicDir = config.publicDir;
      building = config.command === "build";
    },
    transformIndexHtml: {
      order: "post",
      handler(html, ctx) {
        if (!building || !ctx.bundle) return injectBuildMeta(html, DEV_BUILD);
        const entries = Object.values(ctx.bundle).map((item) => ({
          path: item.fileName,
          digest: digestOf(item.type === "chunk" ? item.code : item.source)
        }));
        entries.push(...directoryEntries(publicDir));
        entries.push({ path: "index.html", digest: digestOf(html) });
        return injectBuildMeta(html, buildFingerprint(entries));
      }
    }
  };
}

// Phase 1.5: клиент собирается vite'ом, артефакт уезжает в dist/.
// base='/' — ассеты Three.js идут по /assets/*, обслуживаются Caddy file_server
// из /srv/quest_static (см. docker/sound/quest/Caddyfile).
// WSS-канал /quest остаётся в aiohttp через reverse_proxy.
// Никаких CDN: все зависимости через npm + bundle.
export default defineConfig({
  base: "/",
  root: ".",
  plugins: [kerrDiskPlugin(), buildFingerprintPlugin()],
  build: {
    outDir: "dist",
    emptyOutDir: true,
    sourcemap: false,
    target: "es2022",
    rollupOptions: {
      output: {
        // Vite 8 (rolldown) принимает только функцию, объектная форма удалена.
        manualChunks(id: string) {
          // Кэшируем таблицу отдельно, чтобы правка панели не меняла имя файла лучей.
          if (id === "\0virtual:kerr-disk") return "kerr-disk";
          if (id.includes("/node_modules/three/")) return "three";
        }
      }
    }
  },
  server: {
    // Bind IPv4 loopback explicitly: `adb reverse tcp:5173 tcp:5173`
    // tunnels to 127.0.0.1 on the host; the default `localhost` binding
    // resolves to ::1 on Windows, which adb reverse cannot reach.
    host: "127.0.0.1",
    port: 5173,
    proxy: {
      "/quest": {
        target: "ws://127.0.0.1:8443",
        ws: true,
        rewriteWsOrigin: true
      }
    }
  },
  test: {
    globals: true,
    environment: "jsdom",
    include: ["tests/**/*.test.ts"]
  }
});
