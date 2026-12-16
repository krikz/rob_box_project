// Заливки текстур до отрисовки кадра (issue #5539 — рябь в левом глазу).
//
// Что проверяется и почему:
//   * панель помечает текстуру, а на GPU она уходит только в `flush()` —
//     то есть в начале кадра, до `renderer.render()`;
//   * бюджет кадра: большая заливка идёт одна, очередь не обгоняется;
//   * кадр камеры подставляется в текстуру в момент заливки, устаревший
//     кадр закрывается (не течёт память GPU);
//   * счётчик поздних заливок считает только то, что пришлось на отрисовку;
//   * сторож: в исходниках сцены нет `texture.needsUpdate = true` мимо
//     планировщика — иначе новая панель вернёт заливки в середину кадра.

import { describe, it, expect, beforeAll, beforeEach, afterEach, vi } from "vitest";
import * as THREE from "three";
import { readdirSync, readFileSync } from "node:fs";
import { join, relative } from "node:path";
import {
  DEFAULT_UPLOAD_BUDGET_BYTES,
  TextureUploadScheduler,
  activateTextureUploads,
  activeTextureUploads,
  collectSceneTextures,
  markTextureDirty,
  requestTextureUpload,
  textureBytes,
  warmSceneTextures,
  watchLateUploads
} from "../src/scene/texture_uploads";
import { VideoPanel, videoSourceName } from "../src/scene/video_panel";
import type { PanelState } from "../src/scene/panel_manager";

/** Текстура с источником заданного размера (как canvas или ImageBitmap). */
function textureOfSize(width: number, height: number): THREE.Texture {
  const texture = new THREE.Texture();
  texture.image = { width, height };
  return texture;
}

/** Рендерер-заглушка: помнит, что и в каком порядке залито. */
function fakeRenderer() {
  const order: THREE.Texture[] = [];
  const initTexture = vi.fn<(texture: THREE.Texture) => void>((texture) => {
    order.push(texture);
  });
  return { initTexture, order };
}

afterEach(() => {
  activateTextureUploads(null);
});

describe("TextureUploadScheduler", () => {
  it("заявка сама ничего не заливает — только flush", () => {
    const scheduler = new TextureUploadScheduler();
    const texture = textureOfSize(64, 64);
    const versionBefore = texture.version;

    scheduler.request(texture, textureBytes(texture));

    expect(texture.version).toBe(versionBefore);
    expect(scheduler.pendingCount()).toBe(1);

    const renderer = fakeRenderer();
    const result = scheduler.flush(renderer);

    expect(renderer.initTexture).toHaveBeenCalledTimes(1);
    expect(renderer.initTexture).toHaveBeenCalledWith(texture);
    // needsUpdate выставлен перед заливкой: three.js заливает по версии.
    expect(texture.version).toBe(versionBefore + 1);
    expect(result).toEqual({ uploaded: 1, bytes: 64 * 64 * 4, pending: 0 });
  });

  it("заливает в порядке первой заявки; повторная заявка места не меняет", () => {
    const scheduler = new TextureUploadScheduler();
    const first = textureOfSize(8, 8);
    const second = textureOfSize(8, 8);
    const third = textureOfSize(8, 8);
    scheduler.request(first, 256);
    scheduler.request(second, 256);
    scheduler.request(third, 256);
    scheduler.request(first, 256); // перерисовали ещё раз — очередь та же

    const renderer = fakeRenderer();
    scheduler.flush(renderer);

    expect(renderer.order).toEqual([first, second, third]);
    expect(renderer.initTexture).toHaveBeenCalledTimes(3);
  });

  it("большая заливка идёт в кадре одна, остальные — в следующих", () => {
    const scheduler = new TextureUploadScheduler({ maxBytesPerFrame: 2_000_000 });
    const console1280 = textureOfSize(1280, 720); // 3,7 МБ — больше бюджета
    const hud = textureOfSize(1536, 256); // 1,5 МБ
    const camera = textureOfSize(640, 360); // 0,9 МБ
    scheduler.request(console1280, textureBytes(console1280));
    scheduler.request(hud, textureBytes(hud));
    scheduler.request(camera, textureBytes(camera));

    const renderer = fakeRenderer();
    const frame1 = scheduler.flush(renderer);
    expect(renderer.order).toEqual([console1280]);
    expect(frame1.pending).toBe(2);

    const frame2 = scheduler.flush(renderer);
    // 1,5 + 0,9 = 2,4 МБ > 2 МБ: таблица одна, кадр камеры ждёт.
    expect(renderer.order).toEqual([console1280, hud]);
    expect(frame2.pending).toBe(1);

    const frame3 = scheduler.flush(renderer);
    expect(renderer.order).toEqual([console1280, hud, camera]);
    expect(frame3.pending).toBe(0);
  });

  it("мелкие заливки делят кадр в пределах бюджета", () => {
    const scheduler = new TextureUploadScheduler({ maxBytesPerFrame: 2_000_000 });
    const textures = [textureOfSize(512, 240), textureOfSize(512, 240), textureOfSize(512, 240)];
    for (const texture of textures) scheduler.request(texture, textureBytes(texture));

    const renderer = fakeRenderer();
    const result = scheduler.flush(renderer);

    expect(result.uploaded).toBe(3);
    expect(result.bytes).toBe(3 * 512 * 240 * 4);
    expect(result.bytes).toBeLessThanOrEqual(DEFAULT_UPLOAD_BUDGET_BYTES);
  });

  it("prepare выполняется перед заливкой; false — заливки нет", () => {
    const scheduler = new TextureUploadScheduler();
    const accepted = textureOfSize(8, 8);
    const rejected = textureOfSize(8, 8);
    const calls: string[] = [];
    scheduler.request(accepted, 256, () => {
      calls.push("accepted");
      return true;
    });
    scheduler.request(rejected, 256, () => {
      calls.push("rejected");
      return false;
    });

    const renderer = fakeRenderer();
    const result = scheduler.flush(renderer);

    expect(calls).toEqual(["accepted", "rejected"]);
    expect(renderer.order).toEqual([accepted]);
    expect(rejected.version).toBe(0);
    expect(result.uploaded).toBe(1);
    expect(result.pending).toBe(0);
  });

  it("освобождённая текстура из очереди уходит", () => {
    const scheduler = new TextureUploadScheduler();
    const texture = textureOfSize(8, 8);
    scheduler.request(texture, 256);

    texture.dispose();

    const renderer = fakeRenderer();
    scheduler.flush(renderer);
    expect(renderer.initTexture).not.toHaveBeenCalled();
    expect(scheduler.pendingCount()).toBe(0);
  });

  it("stats копит залитое и худший кадр", () => {
    const scheduler = new TextureUploadScheduler({ maxBytesPerFrame: 1000 });
    const renderer = fakeRenderer();
    scheduler.request(textureOfSize(10, 10), 400);
    scheduler.request(textureOfSize(10, 10), 400);
    scheduler.flush(renderer); // 800 байт
    scheduler.flush(renderer); // пусто — кадр без заливок не считается
    scheduler.request(textureOfSize(10, 10), 400);
    scheduler.flush(renderer); // 400 байт

    expect(scheduler.stats()).toEqual({
      uploaded: 3,
      bytes: 1200,
      framesWithUploads: 2,
      worstFrameBytes: 800,
      pending: 0
    });
  });

  it("takeSources: заливки по имени текстуры за окно, потом с нуля (#5977)", () => {
    const scheduler = new TextureUploadScheduler({ maxBytesPerFrame: 10_000 });
    const renderer = fakeRenderer();
    const video = textureOfSize(10, 10);
    video.name = "video";
    const row = textureOfSize(10, 10);
    row.name = "tars1-row";
    const unnamed = textureOfSize(10, 10);
    const skipped = textureOfSize(10, 10);
    skipped.name = "skipped";
    scheduler.request(video, 400);
    scheduler.request(row, 100);
    scheduler.request(unnamed, 50);
    // Подготовка сказала «заливать нечего» — заливки не было, источник не считается.
    scheduler.request(skipped, 50, () => false);
    scheduler.flush(renderer);
    scheduler.request(video, 400);
    scheduler.flush(renderer);

    expect(scheduler.takeSources()).toEqual([
      { name: "video", uploads: 2, bytes: 800 },
      { name: "tars1-row", uploads: 1, bytes: 100 },
      { name: "?", uploads: 1, bytes: 50 }
    ]);
    expect(scheduler.takeSources()).toEqual([]);
  });

  it("takeFlushTiming: время flush с заливками и медленные кадры за окно, потом с нуля (#5977)", () => {
    let clock = 0;
    const scheduler = new TextureUploadScheduler({ maxBytesPerFrame: 10_000, now: () => clock });
    const costs = new Map<THREE.Texture, number>();
    const renderer = {
      initTexture: (texture: THREE.Texture) => {
        clock += costs.get(texture) ?? 0;
      }
    };
    const slow = textureOfSize(10, 10);
    costs.set(slow, 6);
    const quick = textureOfSize(10, 10);
    costs.set(quick, 1);
    scheduler.request(slow, 400);
    scheduler.flush(renderer); // 6 мс — дольше SLOW_FLUSH_MS
    scheduler.request(quick, 100);
    scheduler.flush(renderer); // 1 мс
    clock += 50;
    scheduler.flush(renderer); // заливать нечего — не считается

    expect(scheduler.takeFlushTiming()).toEqual({ maxMs: 6, totalMs: 7, slow: 1 });
    expect(scheduler.takeFlushTiming()).toEqual({ maxMs: 0, totalMs: 0, slow: 0 });
  });
});

describe("markTextureDirty / requestTextureUpload", () => {
  it("без планировщика — как раньше: needsUpdate сразу", () => {
    const texture = textureOfSize(8, 8);
    expect(activeTextureUploads()).toBeNull();

    markTextureDirty(texture);

    expect(texture.version).toBe(1);
  });

  it("с планировщиком — версия не меняется до flush", () => {
    const scheduler = new TextureUploadScheduler();
    activateTextureUploads(scheduler);
    const texture = textureOfSize(8, 8);

    markTextureDirty(texture);
    markTextureDirty(texture);

    expect(texture.version).toBe(0);
    expect(scheduler.pendingCount()).toBe(1);

    const renderer = fakeRenderer();
    scheduler.flush(renderer);
    expect(texture.version).toBe(1);
    expect(renderer.initTexture).toHaveBeenCalledTimes(1);
  });

  it("requestTextureUpload без планировщика выполняет prepare сразу", () => {
    const texture = textureOfSize(8, 8);
    const prepare = vi.fn(() => true);

    requestTextureUpload(texture, 256, prepare);

    expect(prepare).toHaveBeenCalledTimes(1);
    expect(texture.version).toBe(1);
  });

  it("requestTextureUpload с планировщиком откладывает prepare до flush", () => {
    const scheduler = new TextureUploadScheduler();
    activateTextureUploads(scheduler);
    const texture = textureOfSize(8, 8);
    const prepare = vi.fn(() => true);

    requestTextureUpload(texture, 256, prepare);
    expect(prepare).not.toHaveBeenCalled();

    scheduler.flush(fakeRenderer());
    expect(prepare).toHaveBeenCalledTimes(1);
  });
});

describe("warmSceneTextures", () => {
  it("отдаёт рендереру каждую текстуру сцены один раз; без данных — пропускает", () => {
    const shared = textureOfSize(8, 8);
    shared.needsUpdate = true;
    const own = textureOfSize(8, 8);
    own.needsUpdate = true;
    const empty = new THREE.Texture(); // version 0: картинка ещё грузится

    const root = new THREE.Group();
    root.add(new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: shared })));
    root.add(new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: shared })));
    root.add(new THREE.Sprite(new THREE.SpriteMaterial({ map: own })));
    root.add(new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({ map: empty })));

    expect(collectSceneTextures(root)).toHaveLength(3);

    const renderer = fakeRenderer();
    const versions = [shared.version, own.version];
    const count = warmSceneTextures(renderer, root);

    expect(count).toBe(2);
    expect(new Set(renderer.order)).toEqual(new Set([shared, own]));
    // Прогрев версию не трогает: уже залитое three.js пропустит сам.
    expect([shared.version, own.version]).toEqual(versions);
  });
});

describe("watchLateUploads", () => {
  it("считает поздними только заливки внутри отрисовки; выделение памяти не считает", () => {
    const calls: string[] = [];
    const gl = {
      texImage2D: (...args: unknown[]) => {
        calls.push(`texImage2D:${args.length}`);
      },
      texSubImage2D: (...args: unknown[]) => {
        calls.push(`texSubImage2D:${args.length}`);
      }
    } as unknown as WebGL2RenderingContext;
    const source = { width: 4, height: 4 };

    const watch = watchLateUploads(gl);
    // До отрисовки — заливка планировщика.
    (gl.texSubImage2D as unknown as (...args: unknown[]) => void)(0, 0, 0, 0, 0, 0, source);
    watch.beginRender();
    // Выделение памяти под цель рендера: пикселей нет.
    (gl.texImage2D as unknown as (...args: unknown[]) => void)(0, 0, 0, 4, 4, 0, 0, 0, null);
    // Ленивая заливка посреди кадра — та самая.
    (gl.texSubImage2D as unknown as (...args: unknown[]) => void)(0, 0, 0, 0, 0, 0, source);
    watch.endRender();
    (gl.texSubImage2D as unknown as (...args: unknown[]) => void)(0, 0, 0, 0, 0, 0, source);

    expect(watch.totalCount()).toBe(3);
    expect(watch.lateCount()).toBe(1);
    // Оригинальные вызовы дошли до контекста.
    expect(calls).toHaveLength(4);
  });
});

// ── Кадры камер: подстановка в текстуру — в момент заливки ──────────────

const STATE: PanelState = {
  id: "main_screen",
  topic: "camera_rear",
  position: { x: 0, y: 1.5, z: -3.9 },
  facing: { x: 0, z: 1 },
  size: { width: 4.8, height: 2.7 },
  selected: false
};

interface FakeBitmap {
  width: number;
  height: number;
  closed: boolean;
  close(): void;
}

function makeBitmap(width = 640, height = 360): FakeBitmap {
  const bitmap: FakeBitmap = {
    width,
    height,
    closed: false,
    close() {
      bitmap.closed = true;
    }
  };
  return bitmap;
}

const JPEG = new Uint8Array([0xff, 0xd8, 0xff, 0xdb, 0x00, 0x01]);

async function settle(): Promise<void> {
  for (let i = 0; i < 4; i += 1) await Promise.resolve();
}

describe("VideoPanel с планировщиком", () => {
  const globals = globalThis as unknown as { createImageBitmap?: unknown };
  let savedCreateImageBitmap: unknown;
  let decodes: Array<(bitmap: FakeBitmap) => void>;
  let scheduler: TextureUploadScheduler;
  let panel: VideoPanel;

  beforeAll(() => {
    const stubContext = {
      fillStyle: "",
      font: "",
      textBaseline: "",
      fillRect: () => {},
      fillText: () => {},
      strokeRect: () => {},
      setLineDash: () => {},
      clearRect: () => {},
      measureText: (text: string) => ({ width: text.length * 7 }),
      drawImage: () => {}
    } as unknown as CanvasRenderingContext2D;
    HTMLCanvasElement.prototype.getContext = function () {
      return stubContext;
    } as unknown as typeof HTMLCanvasElement.prototype.getContext;
  });

  beforeEach(() => {
    decodes = [];
    savedCreateImageBitmap = globals.createImageBitmap;
    globals.createImageBitmap = vi.fn(
      () =>
        new Promise<FakeBitmap>((resolve) => {
          decodes.push(resolve);
        })
    );
    scheduler = new TextureUploadScheduler();
    activateTextureUploads(scheduler);
    panel = new VideoPanel(STATE, { showLabel: false });
  });

  afterEach(() => {
    panel.dispose();
    globals.createImageBitmap = savedCreateImageBitmap;
  });

  function texture(): THREE.Texture {
    const map = (panel.mesh.material as THREE.MeshBasicMaterial).map;
    if (!map) throw new Error("panel material has no map");
    return map;
  }

  it("декодированный кадр ждёт начала кадра отрисовки", async () => {
    const versionBefore = texture().version;
    panel.ingestJpeg(JPEG);
    const frame = makeBitmap();
    decodes[0](frame);
    await settle();

    // Кадр готов, но в текстуре ещё заглушка: three.js не зальёт его лениво.
    expect(texture().image).not.toBe(frame);
    expect(texture().version).toBe(versionBefore);
    expect(scheduler.pendingCount()).toBe(1);

    const renderer = fakeRenderer();
    scheduler.flush(renderer);

    expect(texture().image).toBe(frame);
    expect(texture().version).toBe(versionBefore + 1);
    expect(renderer.initTexture).toHaveBeenCalledWith(texture());
    expect(frame.closed).toBe(false);
  });

  it("кадр, не дождавшийся заливки, закрывается; на экран идёт свежий", async () => {
    panel.ingestJpeg(JPEG);
    const stale = makeBitmap();
    decodes[0](stale);
    await settle();

    panel.ingestJpeg(JPEG);
    const fresh = makeBitmap();
    decodes[1](fresh);
    await settle();

    expect(stale.closed).toBe(true);
    expect(scheduler.pendingCount()).toBe(1);

    const renderer = fakeRenderer();
    scheduler.flush(renderer);

    expect(texture().image).toBe(fresh);
    expect(renderer.initTexture).toHaveBeenCalledTimes(1);
    expect(fresh.closed).toBe(false);
  });

  it("предыдущий показанный кадр закрывается после замены", async () => {
    const renderer = fakeRenderer();
    panel.ingestJpeg(JPEG);
    const first = makeBitmap();
    decodes[0](first);
    await settle();
    scheduler.flush(renderer);

    panel.ingestJpeg(JPEG);
    const second = makeBitmap();
    decodes[1](second);
    await settle();
    expect(first.closed).toBe(false); // ещё на экране
    scheduler.flush(renderer);

    expect(first.closed).toBe(true);
    expect(texture().image).toBe(second);
  });

  it("dispose закрывает кадр, который ждал заливки", async () => {
    panel.ingestJpeg(JPEG);
    const waiting = makeBitmap();
    decodes[0](waiting);
    await settle();

    panel.dispose();

    expect(waiting.closed).toBe(true);
    const renderer = fakeRenderer();
    scheduler.flush(renderer);
    expect(renderer.initTexture).not.toHaveBeenCalled();
  });

  it("заглушка «поток выключен» отменяет ждущий кадр", async () => {
    panel.ingestJpeg(JPEG);
    const waiting = makeBitmap();
    decodes[0](waiting);
    await settle();

    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН"]);

    expect(waiting.closed).toBe(true);
    const renderer = fakeRenderer();
    scheduler.flush(renderer);
    // Заливается заглушка (canvas), а не отменённый кадр.
    expect(texture().image).toBeInstanceOf(HTMLCanvasElement);
    expect(renderer.initTexture).toHaveBeenCalledTimes(1);
  });
});

// ── Сторож: текстуры сцены не помечаются мимо планировщика ──────────────

const SOURCE_ROOT = join(__dirname, "..", "src");
/** Каталоги, чьи текстуры рисует мостик. `dev/` — мок-робот, ему можно. */
const GUARDED_DIRS = ["scene", "ui", "nav", "interaction"];
/** Единственный файл, которому можно ставить needsUpdate текстуре. */
const ALLOWED_FILE = join("scene", "texture_uploads.ts");

function listSources(dir: string): string[] {
  const out: string[] = [];
  for (const entry of readdirSync(dir, { withFileTypes: true })) {
    const full = join(dir, entry.name);
    if (entry.isDirectory()) out.push(...listSources(full));
    else if (entry.name.endsWith(".ts")) out.push(full);
  }
  return out;
}

describe("сторож #5539: needsUpdate текстур — только через планировщик", () => {
  it("в исходниках сцены нет `<текстура>.needsUpdate = true`", () => {
    // Имя получателя с «tex» — текстура (texture, armTexture, tabTexture, tex).
    // Материалы и атрибуты геометрии (mat, positionAttr) сюда не попадают.
    const pattern = /([A-Za-z_][\w]*)\s*\.needsUpdate\s*=\s*true/g;
    const violations: string[] = [];
    const files = [
      ...GUARDED_DIRS.flatMap((dir) => listSources(join(SOURCE_ROOT, dir))),
      join(SOURCE_ROOT, "main.ts")
    ];
    for (const file of files) {
      const rel = relative(SOURCE_ROOT, file);
      if (rel === ALLOWED_FILE) continue;
      const lines = readFileSync(file, "utf-8").split("\n");
      lines.forEach((line, index) => {
        const code = line.replace(/\/\/.*$/, "");
        for (const match of code.matchAll(pattern)) {
          if (/tex/i.test(match[1])) violations.push(`${rel}:${index + 1}: ${line.trim()}`);
        }
      });
    }
    expect(
      violations,
      "текстура помечена мимо планировщика — замени на markTextureDirty(texture) из scene/texture_uploads.ts (issue #5539)"
    ).toEqual([]);
  });

  it("сторож ловит нарушение (проверка самого сторожа)", () => {
    const pattern = /([A-Za-z_][\w]*)\s*\.needsUpdate\s*=\s*true/g;
    const hits = (line: string): boolean =>
      [...line.matchAll(pattern)].some((match) => /tex/i.test(match[1]));
    expect(hits("    armTexture.needsUpdate = true;")).toBe(true);
    expect(hits("    this.texture.needsUpdate = true;")).toBe(true);
    expect(hits("    e.texture.needsUpdate = true;")).toBe(true);
    expect(hits("    mapMaterial.needsUpdate = true;")).toBe(false);
    expect(hits("    this.positionAttr.needsUpdate = true;")).toBe(false);
  });
});

describe("сторож #5977: у текстур мостика есть имя", () => {
  it("за созданием текстуры в следующих двух строках стоит `.name =`", () => {
    const creation = /new THREE\.(CanvasTexture|DataTexture|VideoTexture|Texture)\(/;
    const missing: string[] = [];
    const files = [
      ...GUARDED_DIRS.flatMap((dir) => listSources(join(SOURCE_ROOT, dir))),
      join(SOURCE_ROOT, "main.ts")
    ];
    for (const file of files) {
      const rel = relative(SOURCE_ROOT, file);
      const lines = readFileSync(file, "utf-8").split("\n");
      lines.forEach((line, index) => {
        if (!creation.test(line.replace(/\/\/.*$/, ""))) return;
        const next = lines.slice(index + 1, index + 3).join("\n");
        if (!/\.name\s*=/.test(next)) missing.push(`${rel}:${index + 1}: ${line.trim()}`);
      });
    }
    expect(
      missing,
      'назови текстуру (texture.name = "панель"): по имени журнал клиента показывает, кто заливает в окна долгих кадров (#5977)'
    ).toEqual([]);
  });
});

describe("имена видеотекстур по потоку (#5977: журнал отличает камеры)", () => {
  it("camera_rear → video:rear; без префикса и со слешем — тоже коротко; пустой — просто video", () => {
    expect(videoSourceName("camera_rear")).toBe("video:rear");
    expect(videoSourceName("camera_oak_depth")).toBe("video:oak_depth");
    expect(videoSourceName("/front")).toBe("video:front");
    expect(videoSourceName("")).toBe("video");
  });
});
