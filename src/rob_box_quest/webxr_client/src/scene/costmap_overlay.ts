// Локальный костмап Nav2 на полу мостика (issue #5660).
//
// Что это. Окно 5×5 м вокруг робота, в котором контроллер решает, куда
// ехать в ближайшие секунды. Карта на полу (floor_overlay.ts) показывает,
// что робот ЗНАЕТ о помещении; костмап — чего он сейчас ИЗБЕГАЕТ:
//   красное          — препятствие (цена 100);
//   оранжевая линия  — граница зоны, куда центр робота поставить нельзя:
//                      корпус заденет препятствие (цена 99). Внутри зоны —
//                      слабая заливка: залитая ярко, она на полу читается
//                      бурым ковром и забивает карту (проба в симуляторе);
//   жёлтая дымка     — раздутие, гаснет от препятствия; ехать можно, но дорого.
// Свободные и неизвестные клетки не рисуются вовсе: слой только добавляет
// свет (аддитивное смешивание, как у карты) и ничего не затемняет.
//
// Кадр. Решётка лежит в кадре локального костмапа (`odom`), не в `map`.
// На пол её кладёт то же преобразование, что и карту (`mapPlaneTransform`),
// только поза робота берётся в кадре решётки — она едет в каждом кадре
// потока (nav/local_nav_payload.ts). Строки решётки идут от нижнего левого
// угла, как у OccupancyGrid; у DataTexture нулевая строка — тоже нижняя,
// поэтому клетки ложатся в текстуру без переворота.
//
// Высота: 0.06 — над картой (0.05), под следом и путём (0.075…0.08).
//
// Текстура. Материал с первого кадра стоит в сцене с прозрачной заглушкой
// 1×1 (как карта, issue #5579): программа собирается вместе со сценой, а не
// в кадре, когда пришёл первый костмап. Клетки перекрашиваются раз в
// секунду (40 КБ) и заливаются в начале кадра (texture_uploads.ts, #5539).

import * as THREE from "three";
import { COST_UNKNOWN, type LocalCostmapFrame } from "../nav/local_nav_payload";
import type { Pose2D } from "../nav/nav_frames";
import { mapPlaneTransform, type GridPlacement } from "./map_payload";
import { markTextureDirty, requestTextureUpload } from "./texture_uploads";

/** Высота слоя: над картой (0.05), под следом робота (0.075). */
export const COSTMAP_Y = 0.06;

/** Цена «препятствие» в OccupancyGrid локального костмапа. */
export const COST_LETHAL = 100;
/** Цена «центр робота здесь — корпус уже в препятствии». */
export const COST_INSCRIBED = 99;

const LETHAL_RGBA = [255, 56, 56, 242] as const;
/** Заливка зоны «центр робота нельзя» — слабая, см. шапку модуля. */
const INSCRIBED_RGBA = [255, 96, 32, 36] as const;
/** Граница этой зоны: клетка с ценой 99, у которой сосед дешевле. */
export const INSCRIBED_EDGE_RGBA = [255, 150, 40, 235] as const;
const INFLATION_RGB = [255, 208, 80] as const;
/** Альфа раздутия: от цены 1 до цены 98. */
const INFLATION_ALPHA_MIN = 4;
const INFLATION_ALPHA_MAX = 28;

/**
 * Палитра: цена клетки (байт) → RGBA. 256 строк по 4 байта. Свободно (0),
 * неизвестно (255) и всё, чего в костмапе не бывает (101…254), — прозрачно.
 */
export function buildCostmapPalette(): Uint8Array {
  const palette = new Uint8Array(256 * 4);
  for (let cost = 1; cost < COST_INSCRIBED; cost += 1) {
    const t = (cost - 1) / (COST_INSCRIBED - 2);
    const alpha = Math.round(INFLATION_ALPHA_MIN + t * (INFLATION_ALPHA_MAX - INFLATION_ALPHA_MIN));
    palette.set([INFLATION_RGB[0], INFLATION_RGB[1], INFLATION_RGB[2], alpha], cost * 4);
  }
  palette.set(INSCRIBED_RGBA, COST_INSCRIBED * 4);
  palette.set(LETHAL_RGBA, COST_LETHAL * 4);
  palette.fill(0, COST_UNKNOWN * 4, COST_UNKNOWN * 4 + 4);
  return palette;
}

/**
 * Раскрасить решётку `width × height`: `out` — `cells.length × 4` байт RGBA.
 * Клетки красятся по палитре; граница зоны «центр робота нельзя» — ярче
 * заливки. Край окна границей не считается: там зона не кончается, а обрезана.
 */
export function colorizeCostmap(
  cells: Uint8Array,
  width: number,
  height: number,
  out: Uint8Array,
  palette: Uint8Array
): void {
  for (let i = 0; i < cells.length; i += 1) {
    const p = cells[i] * 4;
    const o = i * 4;
    out[o] = palette[p];
    out[o + 1] = palette[p + 1];
    out[o + 2] = palette[p + 2];
    out[o + 3] = palette[p + 3];
  }
  for (let row = 0; row < height; row += 1) {
    for (let col = 0; col < width; col += 1) {
      const i = row * width + col;
      if (cells[i] !== COST_INSCRIBED) continue;
      const cheaperNeighbour =
        (col > 0 && cells[i - 1] < COST_INSCRIBED) ||
        (col < width - 1 && cells[i + 1] < COST_INSCRIBED) ||
        (row > 0 && cells[i - width] < COST_INSCRIBED) ||
        (row < height - 1 && cells[i + width] < COST_INSCRIBED);
      if (cheaperNeighbour) out.set(INSCRIBED_EDGE_RGBA, i * 4);
    }
  }
}

export interface CostmapOverlayHandle {
  object: THREE.Group;
  /** Новый кадр решётки: перекрасить текстуру. Где она лежит, задаёт `place`. */
  setGrid(frame: LocalCostmapFrame): void;
  /** Положить решётку по позе робота в её кадре. `null` — спрятать слой. */
  place(robot: Pose2D | null): void;
  /** Виден ли костмап (решётка пришла и её есть куда положить). */
  isVisible(): boolean;
  dispose(): void;
}

function transparentPixel(): THREE.DataTexture {
  const texture = new THREE.DataTexture(new Uint8Array([0, 0, 0, 0]), 1, 1, THREE.RGBAFormat);
  texture.name = "costmap";
  texture.colorSpace = THREE.SRGBColorSpace;
  markTextureDirty(texture);
  return texture;
}

export function createCostmapOverlay(): CostmapOverlayHandle {
  const object = new THREE.Group();
  object.name = "costmap_overlay";

  const palette = buildCostmapPalette();
  let texture: THREE.DataTexture = transparentPixel();
  const material = new THREE.MeshBasicMaterial({
    map: texture,
    transparent: true,
    depthTest: false, // поверх геометрии комнаты, как карта
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
  // Единичная плоскость: размер решётки задаёт масштаб, геометрию не пересоздаём.
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), material);
  mesh.rotation.x = -Math.PI / 2;
  mesh.renderOrder = 5.5; // над картой (5), под следом (6)
  mesh.frustumCulled = false;
  object.add(mesh);

  let rgba: Uint8Array<ArrayBuffer> | null = null;
  let grid: Omit<GridPlacement, "robot"> | null = null;
  let placed = false;
  let disposed = false;

  function syncVisible(): void {
    // До первой решётки в сцене стоит заглушка: она ничего не добавляет,
    // но держит программу материала собранной (см. шапку модуля).
    mesh.visible = grid === null || placed;
  }

  function requestUpload(): void {
    const target = texture;
    requestTextureUpload(target, target.image.width * target.image.height * 4, () => {
      // Пока заявка ждала кадра, решётка могла смениться на другую по размеру.
      if (disposed || target !== texture) return false;
      if (material.map !== target) {
        const previous = material.map;
        material.map = target;
        previous?.dispose();
      }
      return true;
    });
  }

  function setGrid(frame: LocalCostmapFrame): void {
    const { width, height } = frame;
    if (rgba === null || texture.image.width !== width || texture.image.height !== height) {
      // Текстура, которая так и не дошла до материала, больше не нужна.
      if (material.map !== texture) texture.dispose();
      rgba = new Uint8Array(width * height * 4);
      texture = new THREE.DataTexture(rgba, width, height, THREE.RGBAFormat);
      texture.name = "costmap";
      texture.colorSpace = THREE.SRGBColorSpace;
      // Клетки — данные: вблизи видны клетками, вдали не рябят.
      texture.magFilter = THREE.NearestFilter;
      texture.minFilter = THREE.LinearMipmapLinearFilter;
      texture.generateMipmaps = true;
    }
    colorizeCostmap(frame.cells, width, height, rgba, palette);
    grid = {
      resolution: frame.resolution,
      width,
      height,
      originX: frame.originX,
      originY: frame.originY
    };
    requestUpload();
  }

  function place(robot: Pose2D | null): void {
    const t = grid && robot ? mapPlaneTransform({ ...grid, robot }) : null;
    placed = t !== null;
    if (t) {
      object.rotation.y = t.groupYaw;
      mesh.position.set(t.planeX, COSTMAP_Y, t.planeZ);
      mesh.scale.set(t.sizeX, t.sizeZ, 1);
    }
    syncVisible();
  }

  return {
    object,
    setGrid,
    place,
    isVisible: () => grid !== null && placed,
    dispose() {
      disposed = true;
      if (material.map !== texture) material.map?.dispose();
      texture.dispose();
      material.dispose();
      mesh.geometry.dispose();
    }
  };
}
