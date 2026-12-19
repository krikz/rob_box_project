// Рамки детекций поверх главного экрана (#6037): кого и что видит детектор робота — рамка и подпись по-русски.
//
// Слово владельца 16.12: «рамки детекции объектов на главном экране и галочку включать-выключать». Источник —
// поток `person_detections` консоли (кадры детектора `/vision/hailo/events`, ≤5 Гц, `state/detections.ts`); камера та
// же, что на главном экране, рамка — доли кадра, поэтому ложится на видео без пересчёта.
//
// Рисование. Рамки — четыре тонкие полосы-квадрата на рамку в одной геометрии: вершины переписываются раз в кадр
// детекций, текстур нет (линии в 1 пиксель в шлеме мерцают — полосы шириной `BAR_M` нет). Подписи — плашки с
// текстурой на каждую разную подпись: текстура рисуется и заливается один раз (через планировщик, #5539), потом
// переиспользуется. Галочка «РАМКИ» — кнопка в левом верхнем углу экрана; выбор хранит шлем (main.ts).
//
// Программы шейдеров (#5805). У материала плашки карта есть с самого начала — заглушка в пиксель: вариант шейдера
// «с картой» сцена собирает заранее, в фоне (`precompileHidden`), а подпись меняет только картинку. Без заглушки
// карта появлялась с первой подписью и программа собиралась посреди сеанса, в кадре: в сеансе владельца 16.12 при
// включении «РАМКИ» программ стало 27 из 26 (повторено в симуляторе).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { DETECTIONS_MAX, DETECTIONS_STALE_MS, detectionLabel, type Detection } from "../state/detections";

/** Цель луча: галочка «РАМКИ». */
export const DETECTIONS_TOGGLE_TARGET_ID = "detections:toggle";
/** Толщина полосы рамки, м: видна с места оператора и не мерцает. */
const BAR_M = 0.012;
/** Над видео, м. */
const OVERLAY_Z = 0.01;
const LABEL_H_M = 0.12;
const LABEL_CANVAS_H = 64;
// Как вкладки мостика («ПЛАН ЭТАЖА», «ЛИЦА ▸»): читается с места оператора.
const TOGGLE_W_M = 0.9;
const TOGGLE_H_M = 0.16;
const TOGGLE_MARGIN_M = 0.05;
const BOX_COLOR = 0x39ff88;
const FACE_COLOR = 0xffc94d;

export interface DetectionOverlayOptions {
  /** Размер главного экрана, м: рамки в долях кадра переводятся в метры его плоскости. */
  size: { width: number; height: number };
}

export interface DetectionOverlayHandle {
  /** Группа рамок и галочки — дочерняя к мешу главного экрана (сцена добавляет). */
  readonly object: THREE.Group;
  readonly toggle: THREE.Mesh;
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  enabled(): boolean;
  /** Включить / выключить рамки (галочка; без вызова `onToggle`). */
  setEnabled(on: boolean): void;
  /** Галочку нажали лучом — сцена сообщает main.ts (подписка на поток). */
  onToggle(handler: (on: boolean) => void): void;
  /** Новый кадр детекций. */
  update(detections: readonly Detection[], nowMs: number): void;
  /** Экран сменил размер (камера вставкой в углу плана этажа, #5766): рамки и галочка — по новому размеру. */
  setSize(width: number, height: number): void;
  tick(nowMs: number): void;
  select(id: string): boolean;
  view(): { enabled: boolean; boxes: number; labels: string[] };
  dispose(): void;
}

function labelTexture(text: string, faceColor: boolean): { texture: THREE.CanvasTexture; aspect: number } {
  const probe = document.createElement("canvas").getContext("2d");
  const font = `bold ${Math.round(LABEL_CANVAS_H * 0.62)}px monospace`;
  let width = 256;
  if (probe) {
    probe.font = font;
    width = Math.min(1024, Math.max(96, Math.ceil(probe.measureText(text).width) + 24));
  }
  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = LABEL_CANVAS_H;
  const ctx = canvas.getContext("2d");
  if (ctx) {
    ctx.fillStyle = "rgba(2, 10, 7, 0.78)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = faceColor ? "#ffc94d" : "#39ff88";
    ctx.font = font;
    ctx.textBaseline = "middle";
    ctx.fillText(text, 12, canvas.height / 2 + 1, canvas.width - 24);
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "detection-label";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  markTextureDirty(texture);
  return { texture, aspect: width / LABEL_CANVAS_H };
}

/** Заглушка подписи до первой детекции: прозрачный пиксель (см. шапку модуля). */
function labelPlaceholder(): THREE.DataTexture {
  const texture = new THREE.DataTexture(new Uint8Array([0, 0, 0, 0]), 1, 1, THREE.RGBAFormat);
  texture.name = "detection-label-placeholder";
  texture.colorSpace = THREE.SRGBColorSpace;
  markTextureDirty(texture);
  return texture;
}

function toggleCanvasTexture(): { canvas: HTMLCanvasElement; texture: THREE.CanvasTexture } {
  const canvas = document.createElement("canvas");
  canvas.width = 384;
  canvas.height = Math.round((384 * TOGGLE_H_M) / TOGGLE_W_M);
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "detections-toggle";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  return { canvas, texture };
}

/** Четыре полосы рамки — 8 треугольников в `positions` с вершины `offset` (в вершинах). */
function writeBox(positions: Float32Array, offset: number, left: number, top: number, right: number, bottom: number): void {
  const t = BAR_M;
  const bars: Array<[number, number, number, number]> = [
    [left, top, right, top - t],
    [left, bottom + t, right, bottom],
    [left, top, left + t, bottom],
    [right - t, top, right, bottom]
  ];
  let v = offset * 3;
  for (const [x0, y0, x1, y1] of bars) {
    const quad = [x0, y0, x1, y0, x1, y1, x0, y0, x1, y1, x0, y1];
    for (let i = 0; i < quad.length; i += 2) {
      positions[v] = quad[i];
      positions[v + 1] = quad[i + 1];
      positions[v + 2] = 0;
      v += 3;
    }
  }
}

const VERTS_PER_BOX = 4 * 6;

export function createDetectionOverlay(opts: DetectionOverlayOptions): DetectionOverlayHandle {
  let { width, height } = opts.size;
  const group = new THREE.Group();
  group.name = "detection_overlay";

  const positions = new Float32Array(DETECTIONS_MAX * VERTS_PER_BOX * 3);
  const colors = new Float32Array(DETECTIONS_MAX * VERTS_PER_BOX * 3);
  const geometry = new THREE.BufferGeometry();
  const positionAttr = new THREE.BufferAttribute(positions, 3);
  const colorAttr = new THREE.BufferAttribute(colors, 3);
  positionAttr.setUsage(THREE.DynamicDrawUsage);
  colorAttr.setUsage(THREE.DynamicDrawUsage);
  geometry.setAttribute("position", positionAttr);
  geometry.setAttribute("color", colorAttr);
  geometry.setDrawRange(0, 0);
  const boxes = new THREE.Mesh(
    geometry,
    // Глубину пишут (#5785): слой глубины на экране рисуется позже и под рамками гаснет, а не закрывает их.
    new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.DoubleSide, toneMapped: false })
  );
  boxes.name = "detection_boxes";
  boxes.position.z = OVERLAY_Z;
  boxes.frustumCulled = false;
  boxes.visible = false;
  group.add(boxes);

  const labelCache = new Map<string, { texture: THREE.CanvasTexture; aspect: number }>();
  const labelPool: THREE.Mesh[] = [];
  const labelGeometry = new THREE.PlaneGeometry(1, 1);
  const placeholder = labelPlaceholder();
  for (let i = 0; i < DETECTIONS_MAX; i += 1) {
    const mesh = new THREE.Mesh(
      labelGeometry,
      new THREE.MeshBasicMaterial({
        map: placeholder,
        transparent: true,
        depthWrite: false,
        toneMapped: false,
        side: THREE.DoubleSide
      })
    );
    mesh.name = "detection_label";
    mesh.visible = false;
    mesh.position.z = OVERLAY_Z + 0.002;
    group.add(mesh);
    labelPool.push(mesh);
  }

  const toggleArt = toggleCanvasTexture();
  const toggle = new THREE.Mesh(
    new THREE.PlaneGeometry(TOGGLE_W_M, TOGGLE_H_M),
    new THREE.MeshBasicMaterial({ map: toggleArt.texture, transparent: true, depthWrite: false, toneMapped: false })
  );
  toggle.name = DETECTIONS_TOGGLE_TARGET_ID;
  group.add(toggle);
  const placeToggle = (): void => {
    toggle.position.set(-(width / 2 - TOGGLE_W_M / 2 - TOGGLE_MARGIN_M), height / 2 - TOGGLE_H_M / 2 - TOGGLE_MARGIN_M, OVERLAY_Z + 0.004);
  };
  placeToggle();

  let on = false;
  let lastFrameMs = -Infinity;
  let shownLabels: string[] = [];
  let toggleHandler: ((value: boolean) => void) | null = null;
  const faceRgb = new THREE.Color(FACE_COLOR);
  const boxRgb = new THREE.Color(BOX_COLOR);

  function drawToggle(): void {
    const ctx = toggleArt.canvas.getContext("2d");
    if (!ctx) return;
    const { canvas } = toggleArt;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "rgba(11, 20, 28, 0.85)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.strokeStyle = on ? "#39ff88" : "#7ee8c8";
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, canvas.width - 4, canvas.height - 4);
    ctx.fillStyle = on ? "#39ff88" : "#f4fffb";
    ctx.font = `bold ${Math.round(canvas.height * 0.5)}px monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(on ? "☑ РАМКИ" : "☐ РАМКИ", canvas.width / 2, canvas.height / 2 + 1, canvas.width - 16);
    markTextureDirty(toggleArt.texture);
  }

  function hide(): void {
    geometry.setDrawRange(0, 0);
    boxes.visible = false;
    for (const mesh of labelPool) mesh.visible = false;
    shownLabels = [];
  }

  function label(text: string, face: boolean): { texture: THREE.CanvasTexture; aspect: number } {
    const key = `${face ? "f" : "o"}:${text}`;
    let entry = labelCache.get(key);
    if (!entry) {
      entry = labelTexture(text, face);
      labelCache.set(key, entry);
    }
    return entry;
  }

  function update(detections: readonly Detection[], nowMs: number): void {
    lastFrameMs = nowMs;
    if (!on) return;
    const count = Math.min(DETECTIONS_MAX, detections.length);
    shownLabels = [];
    for (let i = 0; i < DETECTIONS_MAX; i += 1) {
      const mesh = labelPool[i];
      if (i >= count) {
        mesh.visible = false;
        continue;
      }
      const d = detections[i];
      const left = (d.x - d.w / 2 - 0.5) * width;
      const right = (d.x + d.w / 2 - 0.5) * width;
      const top = (0.5 - (d.y - d.h / 2)) * height;
      const bottom = (0.5 - (d.y + d.h / 2)) * height;
      writeBox(positions, i * VERTS_PER_BOX, left, top, right, bottom);
      const face = d.cls === "face";
      const rgb = face ? faceRgb : boxRgb;
      for (let v = i * VERTS_PER_BOX; v < (i + 1) * VERTS_PER_BOX; v += 1) {
        colors[v * 3] = rgb.r;
        colors[v * 3 + 1] = rgb.g;
        colors[v * 3 + 2] = rgb.b;
      }
      const text = detectionLabel(d);
      shownLabels.push(text);
      const art = label(text, face);
      // Шейдер тот же, что с заглушкой: меняется только картинка, пересборка материала не нужна.
      const material = mesh.material as THREE.MeshBasicMaterial;
      if (material.map !== art.texture) material.map = art.texture;
      const labelW = LABEL_H_M * art.aspect;
      mesh.scale.set(labelW, LABEL_H_M, 1);
      // Над левым верхним углом рамки; у верхнего края кадра — внутри рамки.
      const above = top + LABEL_H_M / 2 + 0.01;
      mesh.position.x = Math.min(width / 2 - labelW / 2, left + labelW / 2);
      mesh.position.y = above + LABEL_H_M / 2 > height / 2 ? top - LABEL_H_M / 2 - 0.01 : above;
      mesh.visible = true;
    }
    geometry.setDrawRange(0, count * VERTS_PER_BOX);
    positionAttr.needsUpdate = true;
    colorAttr.needsUpdate = true;
    boxes.visible = count > 0;
  }

  drawToggle();

  return {
    object: group,
    toggle,
    targets: () => [{ id: DETECTIONS_TOGGLE_TARGET_ID, object: toggle }],
    enabled: () => on,
    setEnabled(value: boolean): void {
      if (value === on) return;
      on = value;
      drawToggle();
      if (!on) hide();
    },
    onToggle(handler): void {
      toggleHandler = handler;
    },
    update,
    setSize(newWidth: number, newHeight: number): void {
      if (newWidth === width && newHeight === height) return;
      width = newWidth;
      height = newHeight;
      placeToggle();
      hide();
    },
    tick(nowMs: number): void {
      if (boxes.visible && nowMs - lastFrameMs > DETECTIONS_STALE_MS) hide();
    },
    select(id: string): boolean {
      if (id !== DETECTIONS_TOGGLE_TARGET_ID) return false;
      on = !on;
      drawToggle();
      if (!on) hide();
      toggleHandler?.(on);
      return true;
    },
    view: () => ({ enabled: on, boxes: geometry.drawRange.count / VERTS_PER_BOX, labels: [...shownLabels] }),
    dispose(): void {
      geometry.dispose();
      (boxes.material as THREE.Material).dispose();
      labelGeometry.dispose();
      for (const mesh of labelPool) (mesh.material as THREE.Material).dispose();
      for (const entry of labelCache.values()) entry.texture.dispose();
      placeholder.dispose();
      toggleArt.texture.dispose();
      toggle.geometry.dispose();
      (toggle.material as THREE.Material).dispose();
    }
  };
}
