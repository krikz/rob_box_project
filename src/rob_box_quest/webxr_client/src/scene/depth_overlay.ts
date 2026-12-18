// Глубина поверх главного экрана (#5785): галочка «ГЛУБИНА» и прозрачность «◂ 40 % ▸» вместо отдельной панели.
//
// Слово владельца 14.12: «на главном экране сделаем просто галочку и ползунок, чтоб накладывать глубину на
// видеопоток и менять прозрачность глубины». Глубина OAK-D выровнена по цветному кадру той же камеры, поэтому слой —
// плоскость размером с экран, кадр поверх кадра. Поверх кадра цвета ложится только кадр глубины, снятый почти
// одновременно (штампы съёмки, `state/depth_pairing.ts`); пары нет — слой гаснет. Чёрное («нет данных», консоль
// красит глубину по шкале 0,3–5 м) — прозрачно. Глубина приходит позже своего кадра цвета (на роботе — на 60–130 мс),
// поэтому пара подбирается и на приходе цвета, и на приходе глубины.
//
// Заливки (#5539): кадр глубины декодируется вне главного потока (`createImageBitmap`), в текстуру его ставит
// планировщик в начале кадра, и только когда сменилась пара. Выключенный слой ничего не декодирует и не заливает.

import * as THREE from "three";
import { markTextureDirty, requestTextureUpload } from "./texture_uploads";
import {
  DEPTH_FRAMES_KEPT,
  DEPTH_OPACITY_DEFAULT,
  DEPTH_PAIR_KEEP_GAP_S,
  depthJoinsColor,
  opacityWords,
  pickDepthFrame,
  snapOpacity,
  stepOpacity,
  type StampedFrame
} from "../state/depth_pairing";
import { jpegStampSeconds } from "../state/frame_stamp";

/** Поток глубины, который ложится на экран-стену (выровнен по цветному кадру OAK-D). */
export const DEPTH_OVERLAY_TOPIC = "camera_oak_depth";
/** Цель луча: галочка «ГЛУБИНА». */
export const DEPTH_TOGGLE_TARGET_ID = "depth:toggle";
/** Цель луча: «◂» — прозрачнее. */
export const DEPTH_LESS_TARGET_ID = "depth:less";
/** Цель луча: «▸» — плотнее. */
export const DEPTH_MORE_TARGET_ID = "depth:more";
/** Кадров цвета нет дольше, мс, — слой гаснет (камера замолчала). */
export const DEPTH_COLOR_STALE_MS = 1500;
/** Порог «нет данных» по самому яркому каналу (линейный свет): чёрное с артефактами JPEG — прозрачно. */
export const DEPTH_NO_DATA_LEVEL = 0.08;

/** Над видео, под рамками детекций (0,01 м). */
const OVERLAY_Z = 0.005;
const CONTROL_Z = 0.014;
// Как галочка «РАМКИ» (detection_overlay.ts): тот же размер и отступ, следующей в ряду.
const TOGGLE_W_M = 0.9;
const TOGGLE_H_M = 0.16;
const MARGIN_M = 0.05;
const GAP_M = 0.05;
const STEP_W_M = 0.16;
const VALUE_W_M = 0.34;

const vertexShader = `
  varying vec2 vUv;
  void main() {
    vUv = uv;
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }
`;

const fragmentShader = `
  uniform sampler2D map;
  uniform float opacity;
  uniform float noData;
  varying vec2 vUv;
  void main() {
    vec4 c = texture2D(map, vUv);
    float seen = step(noData, max(c.r, max(c.g, c.b)));
    gl_FragColor = vec4(c.rgb, seen * opacity);
    #include <colorspace_fragment>
  }
`;

export interface DepthOverlayOptions {
  /** Размер главного экрана, м. */
  size: { width: number; height: number };
}

export interface DepthOverlayView {
  enabled: boolean;
  opacity: number;
  /** Слой виден: есть пара «цвет + глубина». */
  visible: boolean;
  /** Кадров глубины в запасе. */
  frames: number;
  /** Разница штампов показанной пары, мс; пары нет — `null`. */
  gapMs: number | null;
}

export interface DepthOverlayHandle {
  /** Дочерняя к мешу главного экрана (сцена добавляет). */
  readonly object: THREE.Group;
  readonly mesh: THREE.Mesh;
  readonly toggle: THREE.Mesh;
  readonly less: THREE.Mesh;
  readonly more: THREE.Mesh;
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  enabled(): boolean;
  opacity(): number;
  /** Включить / выключить слой (без вызова `onChange`). */
  setEnabled(on: boolean): void;
  /** Прозрачность — одна из ступеней `DEPTH_OPACITY_STEPS` (без вызова `onChange`). */
  setOpacity(value: number): void;
  /** Галочку или прозрачность сменили лучом — сцена сообщает main.ts (подписка, сохранение). */
  onChange(handler: (on: boolean, opacity: number) => void): void;
  /** Кадр потока глубины (JPEG со штампом). */
  ingestDepth(jpeg: Uint8Array): void;
  /** Кадр цвета главного экрана пришёл: подобрать к нему глубину. */
  noteColor(jpeg: Uint8Array, nowMs: number): void;
  /** Экран сменил размер (камера вставкой в углу плана, #5766). */
  setSize(width: number, height: number): void;
  tick(nowMs: number): void;
  select(id: string): boolean;
  view(): DepthOverlayView;
  dispose(): void;
}

function canvasButton(width: number, height: number, name: string): {
  mesh: THREE.Mesh;
  draw: (label: string, lit: boolean) => void;
} {
  const canvas = document.createElement("canvas");
  canvas.width = Math.max(64, Math.round(384 * (width / TOGGLE_W_M)));
  canvas.height = Math.round((canvas.width * height) / width);
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = name;
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(width, height),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthWrite: false, toneMapped: false })
  );
  mesh.name = name;
  let drawn = "";
  const draw = (label: string, lit: boolean): void => {
    const key = `${label}|${lit}`;
    const ctx = canvas.getContext("2d");
    if (key === drawn || !ctx) return;
    drawn = key;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "rgba(11, 20, 28, 0.85)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.strokeStyle = lit ? "#39ff88" : "#7ee8c8";
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, canvas.width - 4, canvas.height - 4);
    ctx.fillStyle = lit ? "#39ff88" : "#f4fffb";
    ctx.font = `bold ${Math.round(canvas.height * 0.5)}px monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, canvas.width / 2, canvas.height / 2 + 1, canvas.width - 12);
    markTextureDirty(texture);
  };
  return { mesh, draw };
}

export function createDepthOverlay(opts: DepthOverlayOptions): DepthOverlayHandle {
  let { width, height } = opts.size;
  const group = new THREE.Group();
  group.name = "depth_overlay";

  const texture = new THREE.Texture();
  texture.name = "video:depth_overlay";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.flipY = false;
  const uniforms = {
    map: { value: texture },
    opacity: { value: DEPTH_OPACITY_DEFAULT },
    noData: { value: DEPTH_NO_DATA_LEVEL }
  };
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.ShaderMaterial({
      uniforms,
      vertexShader,
      fragmentShader,
      transparent: true,
      depthWrite: false,
      toneMapped: false
    })
  );
  mesh.name = "depth_overlay_layer";
  mesh.position.z = OVERLAY_Z;
  // Прозрачные объекты three.js сортирует по расстоянию до центра: центр слоя ближе к оператору, чем углы экрана с
  // кнопками, и без порядка слой ложился бы поверх кнопок и подписей. Рамки детекций пишут глубину — слой под ними.
  // На экране-стене порядок по уровню глубины ставит сцена (`liftWallScreenOverFloor`): слой — сразу за видео.
  mesh.renderOrder = -1;
  mesh.visible = false;
  group.add(mesh);

  const toggle = canvasButton(TOGGLE_W_M, TOGGLE_H_M, DEPTH_TOGGLE_TARGET_ID);
  const less = canvasButton(STEP_W_M, TOGGLE_H_M, DEPTH_LESS_TARGET_ID);
  const value = canvasButton(VALUE_W_M, TOGGLE_H_M, "depth:value");
  const more = canvasButton(STEP_W_M, TOGGLE_H_M, DEPTH_MORE_TARGET_ID);
  for (const item of [toggle, less, value, more]) group.add(item.mesh);

  let on = false;
  let opacity = DEPTH_OPACITY_DEFAULT;
  let handler: ((on: boolean, opacity: number) => void) | null = null;
  let frames: StampedFrame<ImageBitmap>[] = [];
  let shown: StampedFrame<ImageBitmap> | null = null;
  // Выбранный для показа кадр: в текстуру его ставит планировщик в начале кадра (тогда он и станет `shown`).
  let chosen: StampedFrame<ImageBitmap> | null = null;
  let shownGapMs: number | null = null;
  let decoding = false;
  let lastColorMs = -Infinity;
  // Штамп кадра цвета на экране; камера замолчала — `null`.
  let colorStampS: number | null = null;
  let textureSize = { width: 0, height: 0 };
  let disposed = false;

  function compact(): boolean {
    return width < 2 * (MARGIN_M + TOGGLE_W_M + GAP_M + STEP_W_M) + VALUE_W_M;
  }

  function layout(): void {
    mesh.scale.set(width, height, 1);
    const top = height / 2 - TOGGLE_H_M / 2 - MARGIN_M;
    // Первая в ряду — галочка «РАМКИ»; «ГЛУБИНА» — вторая, за ней «◂ 60 % ▸».
    // На миниатюре плана под «РАМКИ» оставляем только галочку, сохраняя значение прозрачности.
    const left = -width / 2 + TOGGLE_W_M / 2 + MARGIN_M;
    const toggleX = compact() ? left : left + TOGGLE_W_M + GAP_M;
    toggle.mesh.position.set(toggleX, compact() ? -top : top, CONTROL_Z);
    const lessX = toggleX + TOGGLE_W_M / 2 + GAP_M + STEP_W_M / 2;
    less.mesh.position.set(lessX, top, CONTROL_Z);
    const valueX = lessX + STEP_W_M / 2 + VALUE_W_M / 2;
    value.mesh.position.set(valueX, top, CONTROL_Z);
    more.mesh.position.set(valueX + VALUE_W_M / 2 + STEP_W_M / 2, top, CONTROL_Z);
  }

  function drawControls(): void {
    toggle.draw(on ? "☑ ГЛУБИНА" : "☐ ГЛУБИНА", on);
    less.draw("◂", false);
    value.draw(opacityWords(opacity), false);
    more.draw("▸", false);
    for (const item of [less, value, more]) item.mesh.visible = on && !compact();
    uniforms.opacity.value = opacity;
  }

  function hide(): void {
    mesh.visible = false;
    shownGapMs = null;
  }

  function release(): void {
    for (const item of frames) if (item !== shown) item.frame.close();
    frames = [];
    chosen = null;
    hide();
  }

  function keep(item: StampedFrame<ImageBitmap>): void {
    frames.push(item);
    while (frames.length > DEPTH_FRAMES_KEPT) {
      const old = frames.shift() as StampedFrame<ImageBitmap>;
      if (old !== shown) old.frame.close();
    }
  }

  function show(item: StampedFrame<ImageBitmap>): void {
    chosen = item;
    const bitmap = item.frame;
    requestTextureUpload(texture, bitmap.width * bitmap.height * 4, () => {
      if (disposed || !on || (!frames.includes(item) && item !== shown)) return false;
      if (bitmap.width !== textureSize.width || bitmap.height !== textureSize.height) {
        texture.dispose();
        textureSize = { width: bitmap.width, height: bitmap.height };
      }
      const previous = shown;
      shown = item;
      texture.image = bitmap;
      if (previous && previous !== item && !frames.includes(previous)) previous.frame.close();
      return true;
    });
  }

  /** Кадр глубины `item` — поверх кадра цвета со штампом `colorS`. */
  function pair(item: StampedFrame<ImageBitmap>, colorS: number): void {
    shownGapMs = Math.round(Math.abs(item.stampS - colorS) * 1000);
    if (item !== chosen) show(item);
    mesh.visible = true;
  }

  function notify(): void {
    handler?.(on, opacity);
  }

  layout();
  drawControls();

  return {
    object: group,
    mesh,
    toggle: toggle.mesh,
    less: less.mesh,
    more: more.mesh,
    targets: () => [
      { id: DEPTH_TOGGLE_TARGET_ID, object: toggle.mesh },
      { id: DEPTH_LESS_TARGET_ID, object: less.mesh },
      { id: DEPTH_MORE_TARGET_ID, object: more.mesh }
    ],
    enabled: () => on,
    opacity: () => opacity,
    setEnabled(value: boolean): void {
      if (value === on) return;
      on = value;
      if (!on) release();
      drawControls();
    },
    setOpacity(next: number): void {
      opacity = snapOpacity(next);
      drawControls();
    },
    onChange(next): void {
      handler = next;
    },
    ingestDepth(jpeg: Uint8Array): void {
      if (!on || decoding || disposed || typeof createImageBitmap !== "function") return;
      const stampS = jpegStampSeconds(jpeg);
      if (stampS === null) return; // без штампа пару не подобрать — слой честно гаснет
      decoding = true;
      createImageBitmap(new Blob([jpeg as BlobPart], { type: "image/jpeg" }), { imageOrientation: "flipY" }).then(
        (bitmap) => {
          decoding = false;
          if (!on || disposed) {
            bitmap.close();
            return;
          }
          const item = { stampS, frame: bitmap };
          keep(item);
          // Глубина обычно приходит позже своего кадра цвета — пара подбирается и здесь, к цвету на экране.
          if (colorStampS !== null && depthJoinsColor(stampS, colorStampS, mesh.visible && chosen ? chosen.stampS : null)) {
            pair(item, colorStampS);
          }
        },
        () => {
          decoding = false;
        }
      );
    },
    noteColor(jpeg: Uint8Array, nowMs: number): void {
      lastColorMs = nowMs;
      const colorS = jpegStampSeconds(jpeg);
      colorStampS = colorS;
      if (!on) return;
      const match = pickDepthFrame(frames, colorS);
      if (match !== null && colorS !== null) {
        pair(match, colorS);
        return;
      }
      // Новой пары нет (глубина этого кадра ещё в пути): показанная держится, пока не отстала больше запаса.
      const keepGapS = mesh.visible && chosen && colorS !== null ? Math.abs(chosen.stampS - colorS) : Infinity;
      if (keepGapS <= DEPTH_PAIR_KEEP_GAP_S) {
        shownGapMs = Math.round(keepGapS * 1000);
        return;
      }
      hide();
    },
    setSize(newWidth: number, newHeight: number): void {
      if (newWidth === width && newHeight === height) return;
      width = newWidth;
      height = newHeight;
      layout();
      drawControls();
    },
    tick(nowMs: number): void {
      if (nowMs - lastColorMs <= DEPTH_COLOR_STALE_MS) return;
      // Камера замолчала: слой гаснет, и запоздавшая глубина к старому кадру цвета уже не ляжет.
      colorStampS = null;
      if (mesh.visible) hide();
    },
    select(id: string): boolean {
      if (id === DEPTH_TOGGLE_TARGET_ID) {
        on = !on;
        if (!on) release();
        drawControls();
        notify();
        return true;
      }
      if (id === DEPTH_LESS_TARGET_ID || id === DEPTH_MORE_TARGET_ID) {
        if (on && !compact()) {
          opacity = stepOpacity(opacity, id === DEPTH_MORE_TARGET_ID ? 1 : -1);
          drawControls();
          notify();
        }
        return true;
      }
      return false;
    },
    view: () => ({ enabled: on, opacity, visible: mesh.visible, frames: frames.length, gapMs: shownGapMs }),
    dispose(): void {
      disposed = true;
      release();
      shown?.frame.close();
      shown = null;
      texture.dispose();
      mesh.geometry.dispose();
      (mesh.material as THREE.Material).dispose();
      for (const item of [toggle, less, value, more]) {
        ((item.mesh.material as THREE.MeshBasicMaterial).map as THREE.Texture | null)?.dispose();
        (item.mesh.material as THREE.Material).dispose();
        item.mesh.geometry.dispose();
      }
    }
  };
}
