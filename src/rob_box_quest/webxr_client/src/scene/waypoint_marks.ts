// Метки сохранённых точек навигации на мостике (issue #5698): стойка у точки
// на карте и табличка с именем. Только рисование — точки уже в сцене
// (= base_link); из `map` их перекладывает nav/nav_layer.ts, где стоит каждая
// табличка — решает nav/waypoint_labels.ts.
//
// Цена кадра. Все таблички — один меш с одной текстурой-атласом, все стойки
// и кружки — второй меш без текстуры: два вызова отрисовки на любое число
// точек. Холст атласа одного размера на всё время жизни: текстура заливается
// при прогреве сцены, а потом — только когда меняется список имён, в начале
// кадра (texture_uploads.ts, #5539). Менять размер холста нельзя: three.js
// пересоздаёт такую текстуру лениво, посреди кадра. Положение меток меняется
// с позой робота (~5 Гц) — это правка вершин, не текстуры.
//
// Глубина. Как путь, цель и лидар — `depthTest: false` + renderOrder: карта
// больше мостика, и экран-стена с крыльями закрыла бы всё, что дальше четырёх
// метров. Метки рисуются поверх экрана (11) и под пультами (15) — на кнопки
// имена не ложатся. Поверх крыльев ТАРС — нет: место за крылом таблички не
// получает (`placeLabels(…, WING_OCCLUDERS)`, #5866), иначе таблички коридора
// вставали башней на графиках ТАРС 2 и тексте ТАРС 1.
//
// Цвет — мятный (0x7ee8c8), как рамки пультов: не спорит с пурпурным путём,
// голубой картой и жёлто-красным костмапом.
//
// Тот же атлас подписывает план этажа. Имена, которым таблички на полу нет — мебель карты (issue #5473), — занимают
// место после имён точек: тесно станет им, а не точкам.

import * as THREE from "three";
import type { SceneXz } from "../nav/nav_frames";
import { MAX_WAYPOINT_MARKS } from "../nav/waypoints";
import { FOOT_RADIUS_M, placeLabels, type LabelPlacement } from "../nav/waypoint_labels";
import { markTextureDirty } from "./texture_uploads";
import { tarsWingFloorSegments } from "./tars_wing_geometry";

/** Крылья ТАРС на полу: места за ними без табличек (#5866). */
const WING_OCCLUDERS = tarsWingFloorSegments();

/** Высота основания стойки и кружка над полом: над слоями навигации (0.085). */
export const MARK_FLOOR_Y = 0.09;
const MARK_COLOR = 0x7ee8c8;
/** Рамка таблички в атласе: место из реестра и мебель (цвет её кольца, scene/map_furniture.ts). */
const MARK_FRAME = "#7ee8c8";
const FURNITURE_FRAME = "#dcb183";

/**
 * Атлас подписей: холст 1024 × 640 (2,6 МБ на GPU), 16 строк по 40 пикселей. Табличка в шлеме Quest 2
 * занимает около 40 пикселей по высоте — текстура идёт на экран почти пиксель в пиксель.
 */
export const ATLAS_WIDTH_PX = 1024;
export const ATLAS_ROW_PX = 40;
export const ATLAS_ROWS = 16;
const ATLAS_PAD_PX = 12;
const FONT_PX = 26;
const ATLAS_FONT = `bold ${FONT_PX}px monospace`;
/** Ширина знака моноширинного шрифта к его кеглю — когда холст измерить нечем. */
const GLYPH_ASPECT = 0.6;

export interface WaypointMark {
  name: string;
  /** Точка на полу сцены. */
  point: SceneXz;
}

export interface WaypointMarksHandle {
  object: THREE.Group;
  /** Положить метки; пустой массив — убрать все. Лишние сверх `MAX_WAYPOINT_MARKS` не рисуются. */
  set(marks: readonly WaypointMark[]): void;
  /** Имена, которые подписывает только план этажа, — мебель карты. */
  setPlanNames(names: readonly string[]): void;
  /** Сколько табличек сейчас видно. */
  visibleCount(): number;
  /** Где стоят таблички (в порядке `set`): для тестов и отладки. */
  placements(): readonly LabelPlacement[];
  /**
   * Атлас подписей — для панели «КАРТА» (issue #5766): та же текстура, что уже на GPU, и место каждого имени
   * в ней — точек (`cells`) и имён плана (`planCells`). Текстуры нет (холст недоступен) — `null`.
   */
  atlas(): {
    texture: THREE.Texture | null;
    cells: ReadonlyMap<string, AtlasCell>;
    planCells: ReadonlyMap<string, AtlasCell>;
  };
  dispose(): void;
}

export interface AtlasCell {
  u0: number;
  v0: number;
  u1: number;
  v1: number;
  /** Ширина таблички к её высоте. */
  aspect: number;
}

/**
 * Разложить подписи по строкам атласа. `measure` — ширина текста в пикселях.
 * Подпись, которой не хватило строки, получает `null`: её метка не рисуется.
 */
export function layoutAtlas(names: readonly string[], measure: (name: string) => number): (AtlasCell | null)[] {
  let x = 0;
  let row = 0;
  return names.map((name) => {
    const width = Math.min(ATLAS_WIDTH_PX, Math.ceil(measure(name)) + 2 * ATLAS_PAD_PX);
    if (x + width > ATLAS_WIDTH_PX) {
      x = 0;
      row += 1;
    }
    if (row >= ATLAS_ROWS) return null;
    // Пиксели → доли холста; v растёт вверх, строки идут сверху вниз.
    const cell: AtlasCell = {
      u0: x / ATLAS_WIDTH_PX,
      u1: (x + width) / ATLAS_WIDTH_PX,
      v0: 1 - (row + 1) / ATLAS_ROWS,
      v1: 1 - row / ATLAS_ROWS,
      aspect: width / ATLAS_ROW_PX
    };
    x += width;
    return cell;
  });
}

function drawAtlas(
  ctx: CanvasRenderingContext2D,
  names: readonly string[],
  cells: readonly (AtlasCell | null)[],
  frameOf: (index: number) => string
): void {
  const heightPx = ATLAS_ROWS * ATLAS_ROW_PX;
  ctx.clearRect(0, 0, ATLAS_WIDTH_PX, heightPx);
  ctx.font = ATLAS_FONT;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  names.forEach((name, index) => {
    const cell = cells[index];
    if (!cell) return;
    const x0 = cell.u0 * ATLAS_WIDTH_PX;
    const x1 = cell.u1 * ATLAS_WIDTH_PX;
    const y0 = (1 - cell.v1) * heightPx;
    // Поле в два пикселя: соседние таблички не подмешиваются при сглаживании.
    ctx.fillStyle = "rgba(6, 22, 24, 0.86)";
    ctx.fillRect(x0 + 2, y0 + 2, x1 - x0 - 4, ATLAS_ROW_PX - 4);
    ctx.strokeStyle = frameOf(index);
    ctx.lineWidth = 3;
    ctx.strokeRect(x0 + 3.5, y0 + 3.5, x1 - x0 - 7, ATLAS_ROW_PX - 7);
    ctx.fillStyle = "#f4fffb";
    ctx.fillText(name, (x0 + x1) / 2, y0 + ATLAS_ROW_PX / 2 + 1, x1 - x0 - 2 * ATLAS_PAD_PX + 8);
  });
}

/** Имя → его место; имени, которому места не хватило, в списке нет. */
function cellsOf(names: readonly string[], cells: readonly (AtlasCell | null)[]): Map<string, AtlasCell> {
  const byName = new Map<string, AtlasCell>();
  names.forEach((name, index) => {
    const cell = cells[index];
    if (cell) byName.set(name, cell);
  });
  return byName;
}

function quad(positions: Float32Array, offset: number, corners: readonly number[]): void {
  positions.set(corners, offset * 3);
}

export function createWaypointMarks(): WaypointMarksHandle {
  const object = new THREE.Group();
  object.name = "nav_waypoints";

  const canvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
  const ctx = canvas?.getContext("2d") ?? null;
  let texture: THREE.CanvasTexture | null = null;
  if (canvas && ctx) {
    canvas.width = ATLAS_WIDTH_PX;
    canvas.height = ATLAS_ROWS * ATLAS_ROW_PX;
    texture = new THREE.CanvasTexture(canvas);
    texture.name = "waypoint";
    texture.generateMipmaps = false;
    texture.minFilter = THREE.LinearFilter;
    texture.magFilter = THREE.LinearFilter;
  }

  // Оба материала — в один проход (`forceSinglePass`): таблички и стойки плоские, а второй проход прозрачного
  // двустороннего материала — это ещё одна программа шейдера и ещё один вызов отрисовки на кадр (issue #5805).
  const plateMaterial = new THREE.MeshBasicMaterial({
    color: texture ? 0xffffff : 0x0c2c30,
    map: texture,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
  const stemMaterial = new THREE.MeshBasicMaterial({
    color: MARK_COLOR,
    transparent: true,
    opacity: 0.62,
    depthTest: false,
    depthWrite: false,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });

  // Четыре вершины на табличку; восемь на стойку с кружком (кружок — ромб на полу).
  const platePositions = new Float32Array(MAX_WAYPOINT_MARKS * 4 * 3);
  const plateUvs = new Float32Array(MAX_WAYPOINT_MARKS * 4 * 2);
  const stemPositions = new Float32Array(MAX_WAYPOINT_MARKS * 8 * 3);
  const quadIndices = (quads: number): Uint16Array => {
    const indices = new Uint16Array(quads * 6);
    for (let q = 0; q < quads; q += 1) indices.set([q * 4, q * 4 + 1, q * 4 + 2, q * 4, q * 4 + 2, q * 4 + 3], q * 6);
    return indices;
  };

  const plateGeometry = new THREE.BufferGeometry();
  plateGeometry.setAttribute("position", new THREE.BufferAttribute(platePositions, 3));
  plateGeometry.setAttribute("uv", new THREE.BufferAttribute(plateUvs, 2));
  plateGeometry.setIndex(new THREE.BufferAttribute(quadIndices(MAX_WAYPOINT_MARKS), 1));
  plateGeometry.setDrawRange(0, 0);
  const stemGeometry = new THREE.BufferGeometry();
  stemGeometry.setAttribute("position", new THREE.BufferAttribute(stemPositions, 3));
  stemGeometry.setIndex(new THREE.BufferAttribute(quadIndices(MAX_WAYPOINT_MARKS * 2), 1));
  stemGeometry.setDrawRange(0, 0);

  const plates = new THREE.Mesh(plateGeometry, plateMaterial);
  plates.name = "nav_waypoint_plates";
  const stems = new THREE.Mesh(stemGeometry, stemMaterial);
  stems.name = "nav_waypoint_stems";
  for (const mesh of [stems, plates]) {
    mesh.renderOrder = 11; // над слоями на полу (до 10), под кнопкой отмены (12) и пультами (15)
    mesh.frustumCulled = false; // точки лежат по всему этажу
    mesh.visible = false;
    object.add(mesh);
  }

  let markNames: readonly string[] = [];
  let planNames: readonly string[] = [];
  let atlasKey = "";
  /** Места имён точек, потом — имён плана. */
  let cells: (AtlasCell | null)[] = [];
  let markCells = new Map<string, AtlasCell>();
  let planCells = new Map<string, AtlasCell>();
  let current: LabelPlacement[] = [];
  let shown = 0;

  function ensureAtlas(): void {
    const names = [...markNames, ...planNames];
    const key = [markNames.length, ...names].join("\n");
    if (key === atlasKey) return;
    atlasKey = key;
    if (ctx) ctx.font = ATLAS_FONT;
    const measure = (name: string): number =>
      ctx ? ctx.measureText(name).width : name.length * FONT_PX * GLYPH_ASPECT;
    cells = layoutAtlas(names, measure);
    markCells = cellsOf(markNames, cells);
    planCells = cellsOf(planNames, cells.slice(markNames.length));
    if (!ctx || !texture) return;
    drawAtlas(ctx, names, cells, (index) => (index < markNames.length ? MARK_FRAME : FURNITURE_FRAME));
    markTextureDirty(texture);
  }

  function set(marks: readonly WaypointMark[]): void {
    const list = marks.slice(0, MAX_WAYPOINT_MARKS);
    markNames = list.map((mark) => mark.name);
    ensureAtlas();
    // Метка без места в атласе не рисуется и другим не мешает: её точка — под ногами (расстояние 0).
    current = placeLabels(
      list.map((mark, index) => {
        const cell = cells[index];
        return cell ? { x: mark.point.x, z: mark.point.z, aspect: cell.aspect } : { x: 0, z: 0, aspect: 1 };
      }),
      WING_OCCLUDERS
    );
    let plateCount = 0;
    let stemQuads = 0;
    current.forEach((label, index) => {
      const cell = cells[index];
      // Оставляем свободной линию взгляда в центральной камере. На плане все точки остаются.
      if (label.z < 0 && Math.abs(label.x) < -label.z * 0.64 && label.elevation > -3 * Math.PI / 180) {
        label.visible = false;
      }
      if (!label.visible || !cell) return;
      const halfW = label.width / 2;
      const halfH = label.height / 2;
      const rx = label.rightX;
      const rz = label.rightZ;
      // Табличка: слева-снизу, справа-снизу, справа-сверху, слева-сверху — как её видит оператор.
      quad(platePositions, plateCount * 4, [
        label.x - rx * halfW, label.y - halfH, label.z - rz * halfW,
        label.x + rx * halfW, label.y - halfH, label.z + rz * halfW,
        label.x + rx * halfW, label.y + halfH, label.z + rz * halfW,
        label.x - rx * halfW, label.y + halfH, label.z - rz * halfW
      ]);
      plateUvs.set([cell.u0, cell.v0, cell.u1, cell.v0, cell.u1, cell.v1, cell.u0, cell.v1], plateCount * 8);
      plateCount += 1;

      // Стойка: от пола до нижнего края таблички.
      const halfStem = label.stemWidth / 2;
      const stemTop = Math.max(MARK_FLOOR_Y, label.y - halfH);
      quad(stemPositions, stemQuads * 4, [
        label.x - rx * halfStem, MARK_FLOOR_Y, label.z - rz * halfStem,
        label.x + rx * halfStem, MARK_FLOOR_Y, label.z + rz * halfStem,
        label.x + rx * halfStem, stemTop, label.z + rz * halfStem,
        label.x - rx * halfStem, stemTop, label.z - rz * halfStem
      ]);
      stemQuads += 1;
      if (label.foot) {
        // Кружок у основания — ромб на полу.
        quad(stemPositions, stemQuads * 4, [
          label.x - FOOT_RADIUS_M, MARK_FLOOR_Y, label.z,
          label.x, MARK_FLOOR_Y, label.z + FOOT_RADIUS_M,
          label.x + FOOT_RADIUS_M, MARK_FLOOR_Y, label.z,
          label.x, MARK_FLOOR_Y, label.z - FOOT_RADIUS_M
        ]);
        stemQuads += 1;
      }
    });
    shown = plateCount;
    plateGeometry.setDrawRange(0, plateCount * 6);
    stemGeometry.setDrawRange(0, stemQuads * 6);
    plateGeometry.attributes.position.needsUpdate = true;
    plateGeometry.attributes.uv.needsUpdate = true;
    stemGeometry.attributes.position.needsUpdate = true;
    plates.visible = plateCount > 0;
    stems.visible = stemQuads > 0;
  }

  return {
    object,
    set,
    setPlanNames(names) {
      planNames = [...new Set(names)];
      ensureAtlas();
    },
    visibleCount: () => shown,
    placements: () => current,
    atlas: () => ({ texture, cells: markCells, planCells }),
    dispose() {
      plateGeometry.dispose();
      stemGeometry.dispose();
      plateMaterial.dispose();
      stemMaterial.dispose();
      texture?.dispose();
    }
  };
}
