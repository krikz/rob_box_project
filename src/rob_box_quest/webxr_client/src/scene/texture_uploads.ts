// Заливки текстур — до отрисовки кадра, а не посреди неё (issue #5539).
//
// Зачем. three.js заливает изменившуюся текстуру лениво: в момент, когда
// привязывает её материал, то есть между draw-вызовами. В VR глаза рисуются
// по очереди, сначала левый, поэтому все ленивые заливки кадра приходятся на
// проход левого глаза. Буфер кадра XR на Quest — с MSAA; заливка вперемешку
// с draw-вызовами на мобильном GPU даёт мерцание (three.js #33458, #29294).
// Замер симулятора 12.12.2026: 28 заливок в секунду на простаивающем
// мостике, и все — после первого draw-вызова кадра.
//
// Как. Панель не ставит `texture.needsUpdate = true` сама, а зовёт
// `markTextureDirty(texture)`. Заявки копит планировщик; цикл кадра один раз
// до `renderer.render()` зовёт `flush()`, и тот заливает их через
// `renderer.initTexture()` — пока в кадре не отрисовано ничего.
//
// Бюджет. За кадр уходит не больше `maxBytesPerFrame`, но не меньше одной
// текстуры: большая заливка не делит кадр с остальными, а не ждёт вечно.
// Очередь — по времени первой заявки; повторная заявка на ту же текстуру
// места в очереди не меняет (зальётся свежее содержимое).
//
// Без планировщика (юнит-тесты панелей, сцена без цикла кадра)
// `markTextureDirty` ставит `needsUpdate` сразу — как было до #5539.

import type * as THREE from "three";

/** Часть рендерера, которая нужна планировщику. */
export interface UploadRenderer {
  initTexture(texture: THREE.Texture): void;
}

/**
 * Подготовка заливки: вызывается в начале кадра, прямо перед заливкой.
 * Здесь панель подставляет в текстуру новый источник (кадр камеры) или
 * меняет карту у материала. `false` — заливать уже нечего.
 */
export type UploadPrepare = () => boolean;

export interface UploadFlushResult {
  /** Сколько текстур залито в этом кадре. */
  uploaded: number;
  /** Сколько байт (оценка: ширина × высота × 4). */
  bytes: number;
  /** Сколько заявок осталось на следующие кадры. */
  pending: number;
}

export interface TextureUploadStats {
  /** Залито текстур с момента создания планировщика. */
  uploaded: number;
  /** Залито байт (оценка). */
  bytes: number;
  /** Кадров, в которых хоть что-то заливалось. */
  framesWithUploads: number;
  /** Самая большая заливка одного кадра, байт. */
  worstFrameBytes: number;
  /** Заявок в очереди сейчас. */
  pending: number;
}

/** Заливки одного источника за окно (`TextureUploadScheduler.takeSources`). */
export interface UploadSourceCount {
  /** `texture.name` — панель, которой принадлежит текстура; безымянная — «?». */
  name: string;
  uploads: number;
  /** Байт (оценка, как в `bytes` сводки). */
  bytes: number;
}

/** Время заливок за окно (`TextureUploadScheduler.takeFlushTiming`): сколько кадр тратит на `flush`. */
export interface FlushTiming {
  /** Самый долгий `flush` с заливками, мс. */
  maxMs: number;
  /** Сумма времени `flush` с заливками, мс. */
  totalMs: number;
  /** Кадров, в которых `flush` шёл дольше `SLOW_FLUSH_MS`. */
  slow: number;
}

/** Заливка дольше этого — заметная доля кадра 90 Гц (11,1 мс). */
export const SLOW_FLUSH_MS = 4;

export interface TextureUploadSchedulerOptions {
  /** Бюджет заливки на кадр, байт. По умолчанию `DEFAULT_UPLOAD_BUDGET_BYTES`. */
  maxBytesPerFrame?: number;
  /** Часы для замера заливок, мс. По умолчанию `performance.now`. */
  now?: () => number;
}

/**
 * Бюджет на кадр: 2 МБ. Один canvas 1280×720 (3,7 МБ) идёт в кадре один;
 * таблица статуса (1,5 МБ) и кадр камеры 640×360 (0,9 МБ) — в соседних.
 */
export const DEFAULT_UPLOAD_BUDGET_BYTES = 2_000_000;

interface PendingUpload {
  texture: THREE.Texture;
  bytes: number;
  prepare: UploadPrepare | null;
}

/** Оценка объёма заливки: RGBA, по размеру источника текстуры. */
export function textureBytes(texture: THREE.Texture): number {
  const image = texture.image as { width?: number; height?: number } | null | undefined;
  const width = Number(image?.width) || 0;
  const height = Number(image?.height) || 0;
  return width * height * 4;
}

export class TextureUploadScheduler {
  /** Map держит порядок вставки — это и есть очередь. */
  private readonly queue = new Map<THREE.Texture, PendingUpload>();
  private readonly watched = new WeakSet<THREE.Texture>();
  private readonly maxBytesPerFrame: number;
  private totalUploaded = 0;
  private totalBytes = 0;
  private framesWithUploads = 0;
  private worstFrameBytes = 0;
  /** Заливки по источникам с прошлого `takeSources` (#5977: что именно заливается в окна долгих кадров). */
  private readonly sources = new Map<string, UploadSourceCount>();
  /** Время `flush` с прошлого `takeFlushTiming` (#5977: сколько стоят заливки кадру). */
  private timing: FlushTiming = { maxMs: 0, totalMs: 0, slow: 0 };
  private readonly now: () => number;

  constructor(opts: TextureUploadSchedulerOptions = {}) {
    this.maxBytesPerFrame = Math.max(1, opts.maxBytesPerFrame ?? DEFAULT_UPLOAD_BUDGET_BYTES);
    this.now = opts.now ?? (() => performance.now());
  }

  /**
   * Заявка на заливку. `bytes` — оценка объёма; `prepare` — что сделать
   * прямо перед заливкой (см. `UploadPrepare`).
   */
  request(texture: THREE.Texture, bytes: number, prepare: UploadPrepare | null = null): void {
    const existing = this.queue.get(texture);
    if (existing) {
      existing.bytes = bytes;
      existing.prepare = prepare;
      return;
    }
    this.queue.set(texture, { texture, bytes, prepare });
    this.watchDispose(texture);
  }

  /** Снять заявку (текстура больше не нужна). */
  cancel(texture: THREE.Texture): void {
    this.queue.delete(texture);
  }

  /**
   * Залить накопленное. Зовётся один раз за кадр, ДО `renderer.render()`.
   */
  flush(renderer: UploadRenderer): UploadFlushResult {
    if (this.queue.size === 0) return { uploaded: 0, bytes: 0, pending: 0 };
    const started = this.now();
    let uploaded = 0;
    let bytes = 0;
    for (const item of [...this.queue.values()]) {
      // Очередь не обгоняем: большая заявка в голове ждёт своего кадра,
      // а не пропускает мелкие вперёд бесконечно.
      if (uploaded > 0 && bytes + item.bytes > this.maxBytesPerFrame) break;
      this.queue.delete(item.texture);
      if (item.prepare !== null && !item.prepare()) continue;
      item.texture.needsUpdate = true;
      renderer.initTexture(item.texture);
      uploaded += 1;
      // После prepare источник мог смениться (кадр другого размера).
      const itemBytes = item.prepare !== null ? textureBytes(item.texture) || item.bytes : item.bytes;
      bytes += itemBytes;
      this.countSource(item.texture.name, itemBytes);
    }
    if (uploaded > 0) {
      this.totalUploaded += uploaded;
      this.totalBytes += bytes;
      this.framesWithUploads += 1;
      this.worstFrameBytes = Math.max(this.worstFrameBytes, bytes);
      this.noteFlushTime(this.now() - started);
    }
    return { uploaded, bytes, pending: this.queue.size };
  }

  pendingCount(): number {
    return this.queue.size;
  }

  /** Заливки по источникам с прошлого вызова — больше заливок раньше; счётчики начинаются заново. */
  takeSources(): UploadSourceCount[] {
    const rows = [...this.sources.values()].sort((a, b) => b.uploads - a.uploads || b.bytes - a.bytes);
    this.sources.clear();
    return rows;
  }

  /** Время заливок с прошлого вызова; счётчики начинаются заново. */
  takeFlushTiming(): FlushTiming {
    const timing = this.timing;
    this.timing = { maxMs: 0, totalMs: 0, slow: 0 };
    return timing;
  }

  private noteFlushTime(spentMs: number): void {
    this.timing.maxMs = Math.max(this.timing.maxMs, spentMs);
    this.timing.totalMs += spentMs;
    if (spentMs > SLOW_FLUSH_MS) this.timing.slow += 1;
  }

  private countSource(name: string, bytes: number): void {
    const key = name || "?";
    const row = this.sources.get(key);
    if (row) {
      row.uploads += 1;
      row.bytes += bytes;
      return;
    }
    this.sources.set(key, { name: key, uploads: 1, bytes });
  }

  stats(): TextureUploadStats {
    return {
      uploaded: this.totalUploaded,
      bytes: this.totalBytes,
      framesWithUploads: this.framesWithUploads,
      worstFrameBytes: this.worstFrameBytes,
      pending: this.queue.size
    };
  }

  /** Освобождённая текстура не должна залиться заново из очереди. */
  private watchDispose(texture: THREE.Texture): void {
    if (this.watched.has(texture)) return;
    this.watched.add(texture);
    texture.addEventListener("dispose", () => this.queue.delete(texture));
  }
}

// ── Планировщик сцены ───────────────────────────────────────────────────
//
// Панели создаются фабриками без общего контекста, поэтому действующий
// планировщик держим здесь. Его ставит и снимает `createCaptainBridge`.

let activeScheduler: TextureUploadScheduler | null = null;

export function activateTextureUploads(scheduler: TextureUploadScheduler | null): void {
  activeScheduler = scheduler;
}

export function activeTextureUploads(): TextureUploadScheduler | null {
  return activeScheduler;
}

/** Содержимое источника текстуры (canvas) изменилось — залить в начале кадра. */
export function markTextureDirty(texture: THREE.Texture): void {
  if (activeScheduler === null) {
    texture.needsUpdate = true;
    return;
  }
  activeScheduler.request(texture, textureBytes(texture));
}

/**
 * Заливка с подготовкой: `prepare` выполнится в начале кадра, прямо перед
 * заливкой. Без планировщика — сразу.
 */
export function requestTextureUpload(texture: THREE.Texture, bytes: number, prepare: UploadPrepare): void {
  if (activeScheduler === null) {
    if (prepare()) texture.needsUpdate = true;
    return;
  }
  activeScheduler.request(texture, bytes, prepare);
}

// ── Прогрев ─────────────────────────────────────────────────────────────

type TexturedMaterial = THREE.Material & Record<string, unknown>;

/** Свойства материалов, в которых лежат текстуры. */
const MATERIAL_TEXTURE_SLOTS = [
  "map",
  "alphaMap",
  "emissiveMap",
  "normalMap",
  "roughnessMap",
  "metalnessMap",
  "aoMap",
  "lightMap",
  "envMap"
] as const;

/** Все текстуры материалов под `root` (без повторов). */
export function collectSceneTextures(root: THREE.Object3D): THREE.Texture[] {
  const found = new Set<THREE.Texture>();
  root.traverse((object) => {
    const material = (object as THREE.Mesh).material as THREE.Material | THREE.Material[] | undefined;
    if (!material) return;
    for (const one of Array.isArray(material) ? material : [material]) {
      for (const slot of MATERIAL_TEXTURE_SLOTS) {
        const texture = (one as TexturedMaterial)[slot] as THREE.Texture | null | undefined;
        if (texture && (texture as { isTexture?: boolean }).isTexture === true) found.add(texture);
      }
    }
  });
  return [...found];
}

/**
 * Прогрев: залить всё, что ещё не на GPU, одним разом. three.js заливает
 * текстуру, когда её объект впервые попал в кадр, — в VR это середина
 * прохода левого глаза в тот момент, когда оператор впервые повернул
 * голову к панели. Прогрев зовут до первых кадров сессии.
 *
 * `needsUpdate` не трогаем: `initTexture` сам пропускает текстуры, у
 * которых на GPU уже лежит текущая версия. Возвращает число текстур,
 * отданных рендереру.
 */
export function warmSceneTextures(renderer: UploadRenderer, root: THREE.Object3D): number {
  let count = 0;
  for (const texture of collectSceneTextures(root)) {
    // version 0 — данных ещё нет (картинка грузится): заливать нечего.
    if (texture.version === 0) continue;
    renderer.initTexture(texture);
    count += 1;
  }
  return count;
}

// ── Счётчик поздних заливок ─────────────────────────────────────────────

export interface LateUploadWatch {
  /** Перед `renderer.render()`. */
  beginRender(): void;
  /** После `renderer.render()`. */
  endRender(): void;
  /** Заливок, пришедшихся на отрисовку кадра, с момента установки. */
  lateCount(): number;
  /** Всего заливок через этот контекст. */
  totalCount(): number;
}

type UploadMethod = "texImage2D" | "texSubImage2D";

/**
 * Считает заливки текстур, которые случились ВНУТРИ `renderer.render()`.
 * После #5539 таких быть не должно: ненулевой счётчик значит, что какая-то
 * текстура идёт мимо планировщика. Работает и на шлеме — цифру видно в
 * `bridge.uploadStats()`.
 */
export function watchLateUploads(gl: WebGLRenderingContext | WebGL2RenderingContext): LateUploadWatch {
  let rendering = false;
  let late = 0;
  let total = 0;
  const target = gl as unknown as Record<UploadMethod, (...args: unknown[]) => unknown>;
  for (const method of ["texImage2D", "texSubImage2D"] as const) {
    const original = target[method];
    if (typeof original !== "function") continue;
    target[method] = function countedUpload(this: unknown, ...args: unknown[]): unknown {
      // Последний аргумент — источник пикселей. Без него это выделение
      // памяти под текстуру (цели рендера), а не заливка.
      const source = args[args.length - 1];
      if (source !== null && source !== undefined) {
        total += 1;
        if (rendering) late += 1;
      }
      return original.apply(this, args);
    };
  }
  return {
    beginRender: () => {
      rendering = true;
    },
    endRender: () => {
      rendering = false;
    },
    lateCount: () => late,
    totalCount: () => total
  };
}
