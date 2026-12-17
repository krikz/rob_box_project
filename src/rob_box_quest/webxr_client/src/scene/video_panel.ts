// Video panel — PlaneGeometry + текстура, обновляется из JPEG payload.
//
// Архитектура (issue #2144): JPEG декодируется через `createImageBitmap()`
// вне главного потока, а готовый `ImageBitmap` кладётся в текстуру как
// есть (`texture.image = bitmap`), без промежуточного 2D-canvas.
//
// Почему не как было. Старый путь на каждый входящий кадр делал три
// дорогие вещи на главном потоке:
//   1. `new Image()` + `URL.createObjectURL` — синхронный декод JPEG;
//   2. `ctx.drawImage` — CPU-блит с масштабированием в canvas 1280×720
//      (главный экран) и 960×540 (потолочная камера);
//   3. `CanvasTexture.needsUpdate` → полный `texImage2D` из
//      HTMLCanvasElement, ≈3.7 МБ + ≈2 МБ на кадр, синхронно ВНУТРИ
//      `renderer.render()`.
// XR-кадр не укладывался в дедлайн композитора; three.js в стерео рисует
// оба глаза последовательными вьюпортами в один буфер, и при обрыве один
// глаз оставался с clearColor — оператор видел мигание левого глаза.
// Бисект 2026-09-08 (`docker stop oak-d ceiling-camera` → мерцание
// пропало, камеры вернули) закрепил причину именно за этим трактом.
//
// Механизм — СТОИМОСТЬ заливки, а не «аплоад попал между глазами»: JS
// однопоточный, колбэк WebSocket не может прервать `render()`. Поэтому
// заливку надо было удешевить, а не отложить в XR-цикл.
//
// Подпись топика (`showLabel: true` — панели PanelManager) — отдельный
// маленький меш поверх видео (issue #5539). Раньше ради неё кадр
// блитовался в canvas 640×360 и canvas целиком заливался на GPU на каждый
// кадр потока; теперь все панели идут одним путём — ImageBitmap прямо в
// текстуру, а текстура подписи меняется только вместе с текстом.
//
// Drop-oldest сохранён: пока предыдущий кадр декодируется, новый
// пропускается с инкрементом `droppedCount`.
//
// Заливка на GPU — в начале кадра, до отрисовки (issue #5539,
// `texture_uploads.ts`): готовый кадр ждёт в `pendingFrame`, в текстуру его
// подставляет планировщик. Пришёл следующий кадр раньше — прежний
// отбрасывается, на экран идёт свежий.
//
// Размер кадра может смениться посреди сеанса (issue #5788): сервер
// уменьшает кадр под размер панели в кадре (`video_lod.ts`), камера
// робота может прийти в другом разрешении. Память текстуры three.js
// выделяет один раз (`texStorage2D`), и кадр другого размера в неё не
// зальётся — поэтому при смене размера источника текстура освобождается
// и следующая заливка создаёт её заново (`applySource`).
//
// Панель, на которую не смотрят, кадры в текстуру не кладёт (issue #5797):
// декодирует, держит последний и заливает его, как только сцена скажет, что
// панель снова в поле зрения (`setInView`). Решает сцена, по позе головы
// (`video_lod.ts`, `PanelViewGate`).

import * as THREE from "three";
import type { PanelState } from "./panel_manager";
import { markTextureDirty, requestTextureUpload } from "./texture_uploads";

/**
 * Имя текстуры видеопанели по её потоку: `camera_rear` → `video:rear`. По имени строка журнала о плохом окне (#5977)
 * отличает заднюю камеру от потолочной и глубины; раньше все три были одним «video».
 */
export function videoSourceName(topic: string): string {
  const short = topic.replace(/^\/+/, "").replace(/^camera_/, "");
  return short ? `video:${short}` : "video";
}
import { distanceToPanel } from "./video_lod";

/** Что вернул декодер: быстрый путь — ImageBitmap, фолбэк — <img>. */
type DecodedFrame = ImageBitmap | HTMLImageElement;

/**
 * ImageBitmap отличается от HTMLImageElement наличием `close()`.
 * Проверяем по утке, а не через `instanceof ImageBitmap`: конструктора
 * может не быть (старый браузер, jsdom в тестах), и тогда `instanceof`
 * молча увёл бы нас в неверную ветку.
 */
function asBitmap(frame: DecodedFrame): ImageBitmap | null {
  const maybe = frame as ImageBitmap;
  return typeof maybe.close === "function" ? maybe : null;
}

export interface VideoPanelOptions {
  /** Рисовать debug-подпись topic в углу панели (default true). */
  showLabel?: boolean;
  /**
   * Разрешение canvas заглушки «поток выключен» (default 640×360). Видео
   * берёт разрешение прямо из JPEG.
   */
  canvasWidth?: number;
  canvasHeight?: number;
}

/** Canvas подписи топика, px. */
export const LABEL_CANVAS_W = 256;
export const LABEL_CANVAS_H = 32;
/** Подпись занимает такую долю ширины и высоты панели (как 200×24 на 640×360). */
export const LABEL_WIDTH_FRACTION = 200 / 640;
export const LABEL_HEIGHT_FRACTION = 24 / 360;
/** Подпись лежит на волос перед видео, м. */
const LABEL_Z = 0.002;

/** Заглушка «поток выключен»: тёмный фон, первая строка крупно. */
export function drawPlaceholder(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  lines: readonly string[]
): void {
  ctx.fillStyle = "#0a0d11";
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = "#3a4450";
  ctx.lineWidth = Math.max(2, Math.round(w / 320));
  ctx.setLineDash([Math.round(w / 40), Math.round(w / 60)]);
  ctx.strokeRect(w * 0.04, h * 0.06, w * 0.92, h * 0.88);
  ctx.setLineDash([]);
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  const big = Math.round(h / 9);
  const small = Math.round(h / 18);
  const total = big + (lines.length - 1) * small * 1.5;
  // Через середину камеры проходят метки мест. Ниже верхних кнопок оставляем место трём строкам.
  let y = h * 0.32 - total / 2 + big / 2;
  lines.forEach((line, i) => {
    ctx.fillStyle = i === 0 ? "#8b98a5" : "#5d6b7a";
    ctx.font = `bold ${i === 0 ? big : small}px monospace`;
    ctx.fillText(line, w / 2, y, w * 0.88);
    y += i === 0 ? big * 0.6 + small * 1.1 : small * 1.5;
  });
  ctx.textAlign = "start";
}

export class VideoPanel {
  readonly mesh: THREE.Mesh;
  private texture: THREE.Texture;
  /** Подпись топика: свой canvas, своя текстура, свой меш. null без подписи. */
  private labelCanvas: HTMLCanvasElement | null = null;
  private labelCtx: CanvasRenderingContext2D | null = null;
  private labelTexture: THREE.CanvasTexture | null = null;
  private labelMesh: THREE.Mesh | null = null;
  private labelText: string | null = null;
  private readonly placeholderWidth: number;
  private readonly placeholderHeight: number;
  /** Битмап, который сейчас лежит в текстуре (быстрый путь). */
  private currentBitmap: ImageBitmap | null = null;
  /** Декодированный кадр, который ждёт заливки в начале кадра (быстрый путь). */
  private pendingFrame: DecodedFrame | null = null;
  /** Кадр в процессе декодирования — основа drop-oldest. */
  private decoding = false;
  private disposed = false;
  private state: PanelState;
  private frameCount = 0;
  private droppedCount = 0;
  private readonly showLabel: boolean;
  // three.js игнорирует `texture.flipY` для ImageBitmap (см. доку
  // ImageBitmapLoader), поэтому переворот заказываем у декодера, а сам
  // flipY для битмапа выключаем — так кадр не перевернётся дважды там,
  // где UNPACK_FLIP_Y всё-таки применяется.
  private readonly bitmapOptions: ImageBitmapOptions = { imageOrientation: "flipY" };
  /** Текст заглушки «поток выключен»; null — показываем видео. */
  private placeholderKey: string | null = null;
  /** Размер источника, под который выделена память текстуры (до первого кадра — заглушка 2×2). */
  private textureWidth = 2;
  private textureHeight = 2;
  private readonly localPoint = new THREE.Vector3();
  /** В поле зрения ли панель: вне его кадры ждут в `pendingFrame` и не заливаются (issue #5797). */
  private inView = true;
  /** Сколько кадров легло в текстуру. */
  private uploadCount = 0;
  private readonly corners = [new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3(), new THREE.Vector3()];
  private readonly diagnostics = { topic: "", uploads: 0, inView: true };

  constructor(state: PanelState, opts: VideoPanelOptions = {}) {
    this.state = state;
    this.showLabel = opts.showLabel ?? true;
    this.placeholderWidth = opts.canvasWidth ?? 640;
    this.placeholderHeight = opts.canvasHeight ?? 360;

    // Заглушка до первого кадра: чёрный 2×2. Держим именно canvas, а не
    // пустую текстуру, — иначе three.js ругается «no image data».
    const initial = document.createElement("canvas");
    initial.width = 2;
    initial.height = 2;

    this.texture = new THREE.CanvasTexture(initial);
    this.texture.name = "video";
    this.texture.minFilter = THREE.LinearFilter;
    this.texture.magFilter = THREE.LinearFilter;
    this.texture.colorSpace = THREE.SRGBColorSpace;

    const geom = new THREE.PlaneGeometry(state.size.width, state.size.height);
    const mat = new THREE.MeshBasicMaterial({
      map: this.texture,
      side: THREE.DoubleSide,
      toneMapped: false
    });
    this.mesh = new THREE.Mesh(geom, mat);
    this.publishDiagnostics();

    if (this.showLabel) {
      const canvas = document.createElement("canvas");
      canvas.width = LABEL_CANVAS_W;
      canvas.height = LABEL_CANVAS_H;
      const ctx = canvas.getContext("2d", { alpha: false });
      if (!ctx) {
        throw new Error("VideoPanel: failed to acquire 2D context");
      }
      this.labelCanvas = canvas;
      this.labelCtx = ctx;
      this.labelTexture = new THREE.CanvasTexture(canvas);
      this.labelTexture.name = "video-label";
      this.labelTexture.minFilter = THREE.LinearFilter;
      this.labelTexture.magFilter = THREE.LinearFilter;
      this.labelTexture.colorSpace = THREE.SRGBColorSpace;
      this.labelMesh = new THREE.Mesh(
        new THREE.PlaneGeometry(1, 1),
        new THREE.MeshBasicMaterial({ map: this.labelTexture, toneMapped: false })
      );
      this.labelMesh.name = "video-panel-label";
      // До первого setLabel подписи нет — пустую плашку не показываем.
      this.labelMesh.visible = false;
      this.mesh.add(this.labelMesh);
    }
    this.applyTransform();
  }

  /** topic текущего стрима панели. */
  get topic(): string {
    return this.state.topic;
  }

  /** Обновить состояние панели (позиция / размер / facing). */
  setState(s: PanelState): void {
    this.state = s;
    this.applyTransform();
    const geom = this.mesh.geometry as THREE.PlaneGeometry;
    geom.dispose();
    const newGeom = new THREE.PlaneGeometry(s.size.width, s.size.height);
    this.mesh.geometry = newGeom;
    geom.dispose();
  }

  /** Меш подписи топика (для тестов); null — панель без подписи. */
  get label(): THREE.Mesh | null {
    return this.labelMesh;
  }

  /**
   * Подсветка при наведении луча (interaction/pointer). MeshBasicMaterial
   * умножает map на color, поэтому «подсветка» — это лёгкий голубой тон,
   * а выбранная панель светится сильнее.
   */
  setHighlight(state: "none" | "hover" | "selected"): void {
    const mat = this.mesh.material as THREE.MeshBasicMaterial;
    if (state === "hover") mat.color.setHex(0xbfe6ff);
    else if (state === "selected") mat.color.setHex(0x8fd4ff);
    else mat.color.setHex(0xffffff);
  }

  /** Подпись с topic в углу панели (для UI/отладки). */
  setLabel(text: string): void {
    if (!this.labelCtx || !this.labelCanvas || !this.labelTexture || !this.labelMesh) return;
    // Текстура подписи меняется только вместе с текстом.
    if (text === this.labelText) return;
    this.labelText = text;
    const ctx = this.labelCtx;
    ctx.fillStyle = "#000";
    ctx.fillRect(0, 0, this.labelCanvas.width, this.labelCanvas.height);
    ctx.fillStyle = "#fff";
    ctx.font = "16px monospace";
    ctx.textBaseline = "middle";
    ctx.fillText(text, 8, this.labelCanvas.height / 2 + 1);
    this.labelMesh.visible = true;
    markTextureDirty(this.labelTexture);
  }

  /** Подставить JPEG-байты. Возвращает false, если кадр дропнут (GPU занят). */
  ingestJpeg(jpeg: Uint8Array): boolean {
    this.frameCount += 1;
    // Drop-oldest: предыдущий кадр ещё декодируется — этот пропускаем.
    if (this.decoding) {
      this.droppedCount += 1;
      return false;
    }
    this.decoding = true;
    const blob = new Blob([jpeg as BlobPart], { type: "image/jpeg" });
    this.decodeFrame(blob).then(
      (frame) => {
        this.decoding = false;
        this.presentFrame(frame);
      },
      () => {
        this.decoding = false;
        this.droppedCount += 1;
      }
    );
    return true;
  }

  /**
   * Заглушка вместо видео (#3150): поток выключен на панели «ПОТОКИ» —
   * вместо замёрзшего последнего кадра честная надпись. `null` — снять
   * заглушку: следующий кадр потока ляжет как обычно. Пока заглушка
   * висит, запоздавшие кадры (уже летели до UNSUBSCRIBE) отбрасываются.
   */
  setPlaceholder(lines: readonly string[] | null): void {
    const key = lines ? lines.join("\n") : null;
    if (key === this.placeholderKey) return;
    this.placeholderKey = key;
    if (!lines) return;
    const w = this.placeholderWidth;
    const h = this.placeholderHeight;
    const canvas = document.createElement("canvas");
    canvas.width = w;
    canvas.height = h;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;
    drawPlaceholder(ctx, w, h, lines);
    // Кадр-битмап заменяем canvas-заглушкой. Кадр, который ждал заливки,
    // уже не нужен: пока висит заглушка, кадры отбрасываются. Подпись
    // топика остаётся поверх — это отдельный меш.
    this.dropPendingFrame();
    if (this.currentBitmap) {
      this.currentBitmap.close();
      this.currentBitmap = null;
    }
    // Источник меняется в начале кадра, прямо перед заливкой: если размер другой, текстура освобождается, и между
    // освобождением и новой заливкой кадр рисоваться не должен.
    this.texture.name = videoSourceName(this.state.topic);
    requestTextureUpload(this.texture, w * h * 4, () => {
      this.applySource(canvas, true);
      return true;
    });
  }

  /** Ширина панели, м. */
  get widthM(): number {
    return this.state.size.width;
  }

  /** Размер кадра, который сейчас лежит в текстуре, точек (для тестов и расчёта размера потока). */
  sourceSize(): { width: number; height: number } {
    return { width: this.textureWidth, height: this.textureHeight };
  }

  /** Расстояние от точки мира до ближайшей точки панели, м: по нему сцена выбирает ширину потока (#5788). */
  distanceFrom(worldPoint: THREE.Vector3): number {
    this.mesh.updateWorldMatrix(true, false);
    const local = this.mesh.worldToLocal(this.localPoint.copy(worldPoint));
    return distanceToPanel(local, this.state.size.width, this.state.size.height);
  }

  /**
   * Углы панели в осях наблюдателя, по обходу (issue #5797). `worldToView` — обратная матрица позы головы.
   * Возвращает один и тот же массив: прочитать до следующего вызова.
   */
  cornersIn(worldToView: THREE.Matrix4): readonly THREE.Vector3[] {
    this.mesh.updateWorldMatrix(true, false);
    const halfWidth = this.state.size.width / 2;
    const halfHeight = this.state.size.height / 2;
    this.corners[0].set(-halfWidth, -halfHeight, 0);
    this.corners[1].set(halfWidth, -halfHeight, 0);
    this.corners[2].set(halfWidth, halfHeight, 0);
    this.corners[3].set(-halfWidth, halfHeight, 0);
    for (const corner of this.corners) corner.applyMatrix4(this.mesh.matrixWorld).applyMatrix4(worldToView);
    return this.corners;
  }

  /**
   * Смотрит ли оператор на панель (issue #5797). Вне поля зрения кадры декодируются, но в текстуру не идут:
   * панель держит последний и заливает его в ближайшем кадре отрисовки после того, как на неё посмотрели.
   */
  setInView(inView: boolean): void {
    if (inView === this.inView) return;
    this.inView = inView;
    this.publishDiagnostics();
    if (inView) this.requestPendingUpload();
  }

  /** В поле зрения ли панель, как сказала сцена (до первого слова — да). */
  isInView(): boolean {
    return this.inView;
  }

  /** Сейчас на панели заглушка (для тестов и HUD). */
  hasPlaceholder(): boolean {
    return this.placeholderKey !== null;
  }

  getStats(): { frameCount: number; droppedCount: number; uploadCount: number } {
    return { frameCount: this.frameCount, droppedCount: this.droppedCount, uploadCount: this.uploadCount };
  }

  dispose(): void {
    this.disposed = true;
    (this.mesh.geometry as THREE.BufferGeometry).dispose();
    (this.mesh.material as THREE.Material).dispose();
    this.texture.dispose();
    if (this.labelMesh) {
      (this.labelMesh.geometry as THREE.BufferGeometry).dispose();
      (this.labelMesh.material as THREE.Material).dispose();
    }
    this.labelTexture?.dispose();
    this.dropPendingFrame();
    if (this.currentBitmap) {
      this.currentBitmap.close();
      this.currentBitmap = null;
    }
  }

  /** Декод JPEG вне главного потока; фолбэк — <img>, если API нет. */
  private decodeFrame(blob: Blob): Promise<DecodedFrame> {
    if (typeof createImageBitmap !== "function") {
      return this.decodeViaImageElement(blob);
    }
    try {
      return createImageBitmap(blob, this.bitmapOptions);
    } catch {
      // Реализация без второго аргумента / без поддержки Blob.
      return this.decodeViaImageElement(blob);
    }
  }

  /** Старый путь: медленно (декод на главном потоке), зато везде есть. */
  private decodeViaImageElement(blob: Blob): Promise<DecodedFrame> {
    return new Promise<DecodedFrame>((resolve, reject) => {
      const url = URL.createObjectURL(blob);
      const img = new Image();
      img.onload = () => {
        URL.revokeObjectURL(url);
        resolve(img);
      };
      img.onerror = () => {
        URL.revokeObjectURL(url);
        reject(new Error("VideoPanel: JPEG decode failed"));
      };
      img.src = url;
    });
  }

  /** Декодированный кадр → текстура. */
  private presentFrame(frame: DecodedFrame): void {
    if (this.disposed || this.placeholderKey !== null) {
      asBitmap(frame)?.close();
      return;
    }
    // Кадр станет источником текстуры в начале кадра отрисовки. Кадр,
    // который ждал до него, устарел — на экран идёт свежий.
    this.dropPendingFrame();
    this.pendingFrame = frame;
    // На панель не смотрят — кадр ждёт: заливка стоит такта шлема, а показать её некому (issue #5797).
    if (this.inView) this.requestPendingUpload();
  }

  /** Заявка на заливку ждущего кадра. Кадра нет — заливать нечего. */
  private requestPendingUpload(): void {
    const frame = this.pendingFrame;
    if (frame === null) return;
    this.texture.name = videoSourceName(this.state.topic);
    requestTextureUpload(this.texture, frame.width * frame.height * 4, () => this.commitPendingFrame());
  }

  /** Подставить ждущий кадр в текстуру. `false` — подставлять нечего. */
  private commitPendingFrame(): boolean {
    const frame = this.pendingFrame;
    this.pendingFrame = null;
    if (frame === null) return false;
    if (this.disposed || this.placeholderKey !== null) {
      asBitmap(frame)?.close();
      return false;
    }
    const previous = this.currentBitmap;
    const bitmap = asBitmap(frame);
    this.currentBitmap = bitmap;
    this.applySource(frame, bitmap === null);
    // Предыдущий кадр освобождаем ПОСЛЕ замены, иначе течёт GPU-память.
    if (previous && previous !== bitmap) previous.close();
    this.uploadCount += 1;
    this.publishDiagnostics();
    return true;
  }

  /**
   * Счётчики панели в `mesh.userData.video` — для отладки со шлема и для эмулятора (`__robBoxBridge.scene`):
   * какой поток, сколько кадров залито и смотрят ли на панель.
   */
  private publishDiagnostics(): void {
    this.diagnostics.topic = this.state.topic;
    this.diagnostics.uploads = this.uploadCount;
    this.diagnostics.inView = this.inView;
    this.mesh.userData.video = this.diagnostics;
  }

  /**
   * Подставить источник в текстуру. Источник другого размера — текстура освобождается: память под неё выделена
   * один раз, и three.js зальёт новый кадр в старый размер (issue #5788). Следующая заливка создаст её заново.
   */
  private applySource(source: DecodedFrame | HTMLCanvasElement, flipY: boolean): void {
    const width = source.width;
    const height = source.height;
    if (width !== this.textureWidth || height !== this.textureHeight) {
      this.texture.dispose();
      this.textureWidth = width;
      this.textureHeight = height;
    }
    this.texture.flipY = flipY;
    this.texture.image = source;
  }

  /** Отбросить кадр, который ждал заливки (пришёл новый, заглушка, dispose). */
  private dropPendingFrame(): void {
    if (this.pendingFrame === null) return;
    asBitmap(this.pendingFrame)?.close();
    this.pendingFrame = null;
  }

  private applyTransform(): void {
    this.mesh.position.set(this.state.position.x, this.state.position.y, this.state.position.z);
    // Смотрит на пользователя: rotateY по углу между facing и +Z.
    const angle = Math.atan2(this.state.facing.x, this.state.facing.z);
    this.mesh.rotation.y = angle;
    this.layoutLabel();
  }

  /** Подпись — в левом верхнем углу панели, в тех же долях, что были в canvas. */
  private layoutLabel(): void {
    if (!this.labelMesh) return;
    const { width, height } = this.state.size;
    const labelW = width * LABEL_WIDTH_FRACTION;
    const labelH = height * LABEL_HEIGHT_FRACTION;
    this.labelMesh.scale.set(labelW, labelH, 1);
    this.labelMesh.position.set(-width / 2 + labelW / 2, height / 2 - labelH / 2, LABEL_Z);
  }
}
