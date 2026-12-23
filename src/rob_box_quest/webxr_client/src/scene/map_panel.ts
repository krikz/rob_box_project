// Панель «КАРТА» мостика (issue #5766): план этажа, на котором цель ставится лучом.
//
// Только рисование и цели для луча. Что показывать и что делает нажатие, решают чистые модули:
// nav/map_panel_view.ts (какой кусок карты на панели), nav/map_panel_layout.ts (где карта, подсказка и кнопки),
// nav/map_panel_controller.ts (булавка, протяжка, кнопки). Куда панель поставить, решает сцена.
//
// Цена кадра (issue #5539, #5788). Карта на панели — та же текстура, что лежит на полу мостика: второй заливки
// нет, вид меняется правкой четырёх вершин. Робот, путь, булавки и точки — геометрия, а не холст: поза робота
// приходит пять раз в секунду, и перерисовка холста на каждую позу была бы заливкой текстуры на каждую позу.
// Подписи точек берутся из атласа меток пола (scene/waypoint_marks.ts) — он уже на GPU. Холстов два, маленьких:
// строка подсказки (меняется с выбором) и кнопки (меняются, когда кнопка становится доступной или гаснет).
//
// Порядок рисования. Панель рисуется после слоёв пола (карта, лидар, путь — до renderOrder 12) и до пультов (15),
// подложка почти непрозрачная: дальние точки лидара и подписи сквозь план не просвечивают. Глубину панель
// проверяет, но не пишет: то, что стоит перед ней и пишет глубину (вставка камеры на экране-стене, модель робота),
// её закрывает. Свои слои панель кладёт по порядку `renderOrder` — дробному, по слою на меш: сортировка по
// расстоянию до центра меша на плоской панели, на которую смотрят под углом, порядок слоёв не держит.
//
// Шейдеры (issue #5579). Вариантов шейдера у панели два: цвет и цвет с текстурой — прозрачные, односторонние
// (панель смотрит на оператора; двусторонний прозрачный материал — это два прохода и две программы), без тумана
// и тональной кривой. Панель до первого открытия скрыта, а скрытый материал three.js не компилирует, поэтому
// сцена собирает её программы заранее, в фоне (scene/bridge_assets.ts, `precompileHidden`). Материал карты и
// материал подписей до своей текстуры стоят с прозрачной заглушкой 1×1: текстура приходит — вариант тот же.

import * as THREE from "three";
import type { Pose2D, Xy } from "../nav/nav_frames";
import {
  MapPanelController,
  mapPanelHint,
  type MapPanelCommand,
  type MapWaypoint
} from "../nav/map_panel_controller";
import {
  MAP_BUTTON_LABELS,
  layoutMapPanel,
  type MapButtonId,
  type MapPanelLayout,
  type PanelRect
} from "../nav/map_panel_layout";
import {
  clipToPanel,
  insidePanel,
  mapToPanel,
  placePanelLabels,
  viewQuad,
  type MapRect,
  type PanelSize
} from "../nav/map_panel_view";
import { MAX_WAYPOINT_MARKS } from "../nav/waypoints";
import { MAX_CEILING_TAGS } from "../nav/ceiling_tags";
import { transparentPixel } from "./floor_overlay";
import { markTextureDirty } from "./texture_uploads";

export const MAP_TARGET_PREFIX = "map:";
/** Область карты — цель луча: щелчок ставит булавку, протяжка двигает карту. */
export const MAP_AREA_TARGET_ID = `${MAP_TARGET_PREFIX}area`;

export function mapButtonTargetId(id: MapButtonId): string {
  return `${MAP_TARGET_PREFIX}${id}`;
}

/** Разбор id цели: кнопка, область карты или `null` — цель не от этой панели. */
export function parseMapTargetId(id: string): MapButtonId | "area" | null {
  if (!id.startsWith(MAP_TARGET_PREFIX)) return null;
  const rest = id.slice(MAP_TARGET_PREFIX.length);
  if (rest === "area") return "area";
  return rest in MAP_BUTTON_LABELS ? (rest as MapButtonId) : null;
}

/** Ячейка атласа подписей точек (scene/waypoint_marks.ts). */
export interface LabelCell {
  u0: number;
  v0: number;
  u1: number;
  v1: number;
  /** Ширина подписи к её высоте. */
  aspect: number;
}

/** Что лежит на карте сейчас — всё в кадре `map`. */
export interface MapPanelPlan {
  robot: Pose2D | null;
  path: readonly Xy[];
  waypoints: readonly MapWaypoint[];
  /** Метки потолка (issue #5888): раскладка в `map` и номера видимых; нет поля или `null` — меток нет. */
  ceilingTags?: { tags: readonly (Xy & { id: number })[]; seen: readonly number[] } | null;
  /** Живая цель оператора. */
  goal: (Xy & { yaw: number }) | null;
  /** Строка навигации для подсказки и едет ли робот, чья бы ни была поездка; `null` — про навигацию сказать нечего. */
  nav: { text: string; live: boolean } | null;
}

export interface MapPanelOptions {
  /** Размер панели, м. */
  size: PanelSize;
  /** С какого расстояния на неё смотрят, м: от него считаются кнопки и текст. */
  distanceM: number;
  /**
   * Правый верхний угол области карты, занятый чужим (вставка камеры), м: карта встаёт под ним или слева от него
   * (nav/map_panel_view.ts, `PanelSize.clear`).
   */
  clearCorner?: { width: number; height: number };
}

export interface MapPanelHandle {
  object: THREE.Group;
  readonly layout: MapPanelLayout;
  readonly controller: MapPanelController;
  /** Цели для луча: область карты и кнопки. */
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Текстура карты с пола мостика и её границы в `map`; `null` — карты нет. */
  setMap(texture: THREE.Texture | null, rect: MapRect | null): void;
  /** Атлас подписей точек с пола мостика. */
  setLabelAtlas(texture: THREE.Texture | null, cells: ReadonlyMap<string, LabelCell>): void;
  setPlan(plan: MapPanelPlan): void;
  /** Кадр указателя: точка луча в мире, если он на области карты, и зажат ли курок. */
  pointer(worldPoint: { x: number; y: number; z: number } | null, pressed: boolean): void;
  /** Нажата кнопка панели. */
  press(id: MapButtonId): MapPanelCommand | null;
  setVisible(visible: boolean): void;
  isVisible(): boolean;
  /** Сколько подписей точек сейчас на панели (тесты). */
  visibleLabels(): number;
  /** Сколько отрезков пути сейчас на панели (тесты). */
  visiblePathPieces(): number;
  /** Сколько меток потолка на плане сейчас (issue #5888): все и видимые. */
  visibleCeilingTags(): { all: number; seen: number };
  dispose(): void;
}

const COLOR = {
  backing: 0x070c12,
  mapArea: 0x0b141c,
  frame: 0x2a8f86,
  path: 0xff4fd8,
  goal: 0xff4fd8,
  candidate: 0xffd23a,
  robot: 0xffffff,
  waypoint: 0x7ee8c8,
  ceilingTag: 0x3fb6a8,
  ceilingTagSeen: 0xffc94d
} as const;

/** Непрозрачность ромба видимой метки потолка: он лежит поверх стрелки робота, и стрелка видна сквозь него. */
export const SEEN_TAG_OPACITY = 0.6;

/** Слой панели над слоями пола и под пультами. */
const RENDER_ORDER = 13;
/** Слои панели снизу вверх: у каждого свой `renderOrder` между 13 и 14. */
const LAYER = {
  backing: 0,
  frame: 1,
  mapArea: 2,
  map: 3,
  strip: 4,
  path: 5,
  ceilingTags: 5.5,
  markers: 6,
  labels: 7,
  goal: 8,
  candidateRing: 9,
  candidate: 10,
  robot: 11,
  // Видимая метка потолка — поверх стрелки робота (#5888).
  ceilingSeen: 12
} as const;

function layerOrder(layer: number): number {
  return RENDER_ORDER + layer * 0.01;
}
/** Путь Nav2 приходит не длиннее двухсот точек (meta-quest-api.md §4, `nav_path`). */
const MAX_PATH_POINTS = 256;
/** Холсты подсказки и кнопок: ширина в пикселях; высота — по пропорциям полосы. */
const STRIP_CANVAS_W = 2048;

function basic(color: number, opacity = 1): THREE.MeshBasicMaterial {
  return new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity,
    depthTest: true,
    depthWrite: false,
    fog: false,
    toneMapped: false
  });
}

function plane(rect: PanelRect, material: THREE.Material, z: number, layer: number): THREE.Mesh {
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(rect.width, rect.height), material);
  mesh.position.set(rect.x, rect.y, z);
  mesh.renderOrder = layerOrder(layer);
  return mesh;
}

/** Геометрия из четырёхугольников: по четыре вершины, с UV или без. */
function quadGeometry(quads: number, withUv: boolean): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(quads * 12), 3));
  if (withUv) geometry.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(quads * 8), 2));
  const indices = new Uint16Array(quads * 6);
  for (let q = 0; q < quads; q += 1) indices.set([q * 4, q * 4 + 1, q * 4 + 2, q * 4, q * 4 + 2, q * 4 + 3], q * 6);
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.setDrawRange(0, 0);
  return geometry;
}

function setQuad(geometry: THREE.BufferGeometry, index: number, corners: readonly number[]): void {
  (geometry.attributes.position.array as Float32Array).set(corners, index * 12);
}

/** Стрелка-наконечник вдоль +X с центром в начале координат: робот и курс цели. */
function arrowGeometry(length: number): THREE.BufferGeometry {
  const half = length / 2;
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute(
    "position",
    new THREE.BufferAttribute(
      new Float32Array([half, 0, 0, -half, half * 0.72, 0, -half * 0.45, 0, 0, -half, -half * 0.72, 0]),
      3
    )
  );
  geometry.setIndex([0, 1, 2, 0, 2, 3]);
  return geometry;
}

export function createMapPanel(opts: MapPanelOptions): MapPanelHandle {
  const layout = layoutMapPanel(opts.size, opts.distanceM);
  const area: PanelSize = { width: layout.map.width, height: layout.map.height, clear: opts.clearCorner };
  const unit = opts.distanceM / 1000; // 1 dmm в метрах панели
  const controller = new MapPanelController({
    size: area,
    // Курок ближе половины цели для луча к подписи берёт саму точку.
    reachM: 32 * unit,
    dragSlopM: 12 * unit
  });

  const group = new THREE.Group();
  group.name = "map_panel";

  // ── Подложка и рамка области карты ──────────────────────────────────
  const backing = plane(
    { x: 0, y: 0, width: opts.size.width, height: opts.size.height },
    basic(COLOR.backing, 0.97),
    0,
    LAYER.backing
  );
  backing.name = "map_panel_backing";
  const mapFrame = plane(
    { ...layout.map, width: layout.map.width + 4 * unit, height: layout.map.height + 4 * unit },
    basic(COLOR.frame, 0.55),
    0.001,
    LAYER.frame
  );
  const mapBackground = plane(layout.map, basic(COLOR.mapArea), 0.002, LAYER.mapArea);
  group.add(backing, mapFrame, mapBackground);

  // Всё, что лежит на карте, живёт в группе с началом в центре области карты.
  const mapSpace = new THREE.Group();
  mapSpace.position.set(layout.map.x, layout.map.y, 0);
  group.add(mapSpace);

  // ── Карта: четыре вершины, текстура с пола ──────────────────────────
  // До первой карты — прозрачная точка 1×1, как у карты на полу (issue #5579): материал с первого кадра собран
  // «с текстурой», и приход карты меняет у него только картинку — шейдер посреди сеанса не пересобирается.
  const noMap = transparentPixel();
  let hasMap = false;
  const mapMaterial = new THREE.MeshBasicMaterial({
    map: noMap,
    transparent: true,
    depthTest: true,
    depthWrite: false,
    fog: false,
    toneMapped: false
  });
  const mapGeometry = quadGeometry(1, true);
  const mapMesh = new THREE.Mesh(mapGeometry, mapMaterial);
  mapMesh.name = "map_panel_map";
  mapMesh.renderOrder = layerOrder(LAYER.map);
  mapMesh.frustumCulled = false;
  mapMesh.visible = false;
  mapSpace.add(mapMesh);

  // ── Путь: лента из отрезков ──────────────────────────────────────────
  // Каждый отрезок — свой четырёхугольник, обрезанный краями области карты (clipToPanel): путь длиннее того,
  // что видно. Лента непрозрачная — на стыках отрезки перекрываются, и полупрозрачная темнела бы на изгибах.
  const pathGeometry = quadGeometry(MAX_PATH_POINTS - 1, false);
  const pathMesh = new THREE.Mesh(pathGeometry, basic(COLOR.path));
  pathMesh.name = "map_panel_path";
  pathMesh.renderOrder = layerOrder(LAYER.path);
  pathMesh.frustumCulled = false;
  pathMesh.position.z = 0.004;
  mapSpace.add(pathMesh);
  const pathHalfWidth = 3 * unit;

  // ── Метки потолка (issue #5888): квадраты под метками, видимые сейчас — ромбом ─────────────────────
  const tagGeometry = quadGeometry(MAX_CEILING_TAGS, false);
  const tagMesh = new THREE.Mesh(tagGeometry, basic(COLOR.ceilingTag, 0.75));
  tagMesh.name = "map_panel_ceiling_tags";
  const seenGeometry = quadGeometry(MAX_CEILING_TAGS, false);
  const seenMesh = new THREE.Mesh(seenGeometry, basic(COLOR.ceilingTagSeen, SEEN_TAG_OPACITY));
  seenMesh.name = "map_panel_ceiling_tags_seen";
  for (const mesh of [tagMesh, seenMesh]) {
    mesh.renderOrder = layerOrder(LAYER.ceilingTags);
    mesh.frustumCulled = false;
    mesh.visible = false;
    mesh.position.z = 0.0045;
    mapSpace.add(mesh);
  }
  // Видимую метку робот видит над собой — на плане она почти всегда под стрелкой робота, и стрелка её закрывала
  // (стенд 18.12.2026 04:33Z: на полу ромб есть, на плане — нет). Поэтому ромб рисуется поверх стрелки, полупрозрачным:
  // курс робота читается сквозь него.
  seenMesh.renderOrder = layerOrder(LAYER.ceilingSeen);
  seenMesh.position.z = 0.009;
  // Метка меньше точки навигации (у той 7 dmm), видимая — крупнее неё: её и ищут глазами.
  const tagHalf = 4 * unit;
  const seenHalf = 8 * unit;

  // ── Точки и их подписи ───────────────────────────────────────────────
  const markerGeometry = quadGeometry(MAX_WAYPOINT_MARKS, false);
  const markers = new THREE.Mesh(markerGeometry, basic(COLOR.waypoint, 0.95));
  markers.name = "map_panel_markers";
  const noLabels = transparentPixel();
  let hasLabels = false;
  const labelMaterial = new THREE.MeshBasicMaterial({
    map: noLabels,
    transparent: true,
    depthTest: true,
    depthWrite: false,
    fog: false,
    toneMapped: false
  });
  const labelGeometry = quadGeometry(MAX_WAYPOINT_MARKS, true);
  const labels = new THREE.Mesh(labelGeometry, labelMaterial);
  labels.name = "map_panel_labels";
  markers.renderOrder = layerOrder(LAYER.markers);
  labels.renderOrder = layerOrder(LAYER.labels);
  for (const mesh of [markers, labels]) {
    mesh.frustumCulled = false;
    mesh.visible = false;
    mesh.position.z = 0.005;
    mapSpace.add(mesh);
  }
  const markerRadius = 7 * unit;
  // Табличка атласа выше своего текста в полтора раза (строка 40 px, кегль 26): текст выходит не мельче 20 dmm.
  const labelHeight = layout.textHeight * 1.45;

  // ── Робот, цель, булавка ─────────────────────────────────────────────
  const robotMesh = new THREE.Mesh(arrowGeometry(30 * unit), basic(COLOR.robot));
  robotMesh.name = "map_panel_robot";
  const goalMesh = new THREE.Mesh(arrowGeometry(26 * unit), basic(COLOR.goal));
  goalMesh.name = "map_panel_goal";
  const candidateMesh = new THREE.Mesh(arrowGeometry(30 * unit), basic(COLOR.candidate));
  candidateMesh.name = "map_panel_candidate";
  const candidateRing = new THREE.Mesh(new THREE.RingGeometry(20 * unit, 25 * unit, 32), basic(COLOR.candidate, 0.9));
  candidateRing.name = "map_panel_candidate_ring";
  goalMesh.renderOrder = layerOrder(LAYER.goal);
  candidateRing.renderOrder = layerOrder(LAYER.candidateRing);
  candidateMesh.renderOrder = layerOrder(LAYER.candidate);
  robotMesh.renderOrder = layerOrder(LAYER.robot);
  [goalMesh, candidateRing, candidateMesh, robotMesh].forEach((mesh, index) => {
    mesh.frustumCulled = false;
    mesh.visible = false;
    mesh.position.z = 0.006 + index * 0.0005;
    mapSpace.add(mesh);
  });

  // ── Подсказка и кнопки: два холста ───────────────────────────────────
  function strip(rect: PanelRect): { canvas: HTMLCanvasElement | null; ctx: CanvasRenderingContext2D | null; texture: THREE.CanvasTexture | null; mesh: THREE.Mesh } {
    const canvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
    let ctx: CanvasRenderingContext2D | null = null;
    let texture: THREE.CanvasTexture | null = null;
    if (canvas) {
      canvas.width = STRIP_CANVAS_W;
      canvas.height = Math.max(2, 2 * Math.round((STRIP_CANVAS_W * rect.height) / rect.width / 2));
      ctx = canvas.getContext("2d");
      if (ctx) {
        texture = new THREE.CanvasTexture(canvas);
        texture.name = "map-strip";
        texture.generateMipmaps = false;
        texture.minFilter = THREE.LinearFilter;
        texture.magFilter = THREE.LinearFilter;
      }
    }
    const material = new THREE.MeshBasicMaterial({
      map: texture,
      color: texture ? 0xffffff : COLOR.mapArea,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      fog: false,
      toneMapped: false
    });
    const mesh = plane(rect, material, 0.003, LAYER.strip);
    group.add(mesh);
    return { canvas, ctx, texture, mesh };
  }
  const hint = strip(layout.hint);
  hint.mesh.name = "map_panel_hint";
  const bar = strip(layout.bar);
  bar.mesh.name = "map_panel_bar";
  const pxPerM = STRIP_CANVAS_W / layout.bar.width;
  const fontPx = Math.round(layout.textHeight * pxPerM);

  let hintText = "";
  function drawHint(text: string): void {
    if (text === hintText) return;
    hintText = text;
    const { canvas, ctx, texture } = hint;
    if (!canvas || !ctx || !texture) return;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "rgba(11, 20, 28, 0.96)";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#d9f3ee";
    ctx.font = `${fontPx}px monospace`;
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(text, Math.round(fontPx * 0.6), canvas.height / 2 + 1, canvas.width - Math.round(fontPx * 1.2));
    markTextureDirty(texture);
  }

  let barKey = "";
  function drawBar(): void {
    const key = layout.buttons.map((button) => (controller.enabled(button.id) ? "1" : "0")).join("");
    if (key === barKey) return;
    barKey = key;
    const { canvas, ctx, texture } = bar;
    if (!canvas || !ctx || !texture) return;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (const button of layout.buttons) {
      const enabled = controller.enabled(button.id);
      const x = (button.rect.x - button.rect.width / 2 - (layout.bar.x - layout.bar.width / 2)) * pxPerM;
      const w = button.rect.width * pxPerM;
      const h = canvas.height;
      const accent = button.id === "go" ? "#ffd23a" : button.id === "cancel" ? "#ff8a7a" : "#7ee8c8";
      ctx.fillStyle = enabled ? "rgba(18, 34, 44, 0.98)" : "rgba(14, 20, 26, 0.9)";
      ctx.fillRect(x, 0, w, h);
      ctx.strokeStyle = enabled ? accent : "#39464f";
      ctx.lineWidth = Math.max(2, Math.round(fontPx * 0.12));
      ctx.strokeRect(x + ctx.lineWidth / 2, ctx.lineWidth / 2, w - ctx.lineWidth, h - ctx.lineWidth);
      ctx.fillStyle = enabled ? (button.id === "go" ? "#ffd23a" : "#f4fffb") : "#5b6a74";
      const label = MAP_BUTTON_LABELS[button.id];
      // Значки «+» и «−» — крупнее слов: это одна черта, её должно быть видно.
      const size = label.length === 1 ? Math.round(fontPx * 1.9) : fontPx;
      ctx.font = `bold ${size}px monospace`;
      ctx.fillText(label, x + w / 2, h / 2 + 1, w - fontPx * 0.5);
    }
    markTextureDirty(texture);
  }

  // ── Цели для луча ────────────────────────────────────────────────────
  // Цели не рисуются вовсе (`visible: false` у материала): луч three.js видимость материала не проверяет, а
  // прозрачный прямоугольник во всю карту был бы лишним слоем смешивания на каждый кадр.
  const hitMaterial = new THREE.MeshBasicMaterial({ visible: false });
  const areaHit = plane(layout.map, hitMaterial, 0.008, LAYER.robot);
  areaHit.name = MAP_AREA_TARGET_ID;
  group.add(areaHit);
  const buttonHits = layout.buttons.map((button) => {
    const mesh = plane(button.rect, hitMaterial, 0.008, LAYER.robot);
    mesh.name = mapButtonTargetId(button.id);
    group.add(mesh);
    return { id: mapButtonTargetId(button.id), object: mesh as THREE.Object3D };
  });

  // ── Состояние ────────────────────────────────────────────────────────
  let plan: MapPanelPlan = { robot: null, path: [], waypoints: [], goal: null, nav: null };
  let atlasCells: ReadonlyMap<string, LabelCell> = new Map();
  let shownLabels = 0;
  let shownPathPieces = 0;
  let shownCeilingTags = { all: 0, seen: 0 };
  let drawnKey = "";
  const local = new THREE.Vector3();

  function place(mesh: THREE.Mesh, point: Xy | null, yaw: number): void {
    const view = controller.snapshot().view;
    if (!view || !point) {
      mesh.visible = false;
      return;
    }
    const at = mapToPanel(view, area, point);
    mesh.visible = insidePanel(area, at);
    mesh.position.x = at.u;
    mesh.position.y = at.v;
    // Север вверху, восток справа: курс в `map` (от +x против часовой) — это поворот вокруг нормали панели.
    mesh.rotation.z = yaw;
  }

  function redraw(): void {
    const snapshot = controller.snapshot();
    const view = snapshot.view;
    const rect = snapshot.rect;

    // Карта.
    const quad = view && rect && hasMap ? viewQuad(view, rect, area) : null;
    if (quad) {
      setQuad(mapGeometry, 0, [
        quad.panel.u0, quad.panel.v0, 0.003,
        quad.panel.u1, quad.panel.v0, 0.003,
        quad.panel.u1, quad.panel.v1, 0.003,
        quad.panel.u0, quad.panel.v1, 0.003
      ]);
      (mapGeometry.attributes.uv.array as Float32Array).set([
        quad.texture.u0, quad.texture.v0,
        quad.texture.u1, quad.texture.v0,
        quad.texture.u1, quad.texture.v1,
        quad.texture.u0, quad.texture.v1
      ]);
      mapGeometry.attributes.position.needsUpdate = true;
      mapGeometry.attributes.uv.needsUpdate = true;
      mapGeometry.setDrawRange(0, 6);
    }
    mapMesh.visible = quad !== null;

    // Путь.
    const pathPoints = view ? plan.path.slice(0, MAX_PATH_POINTS).map((point) => mapToPanel(view, area, point)) : [];
    let pathQuads = 0;
    for (let i = 1; i < pathPoints.length; i += 1) {
      const piece = clipToPanel(area, pathPoints[i - 1], pathPoints[i]);
      if (!piece) continue;
      const [from, to] = piece;
      const length = Math.hypot(to.u - from.u, to.v - from.v);
      if (length < 1e-9) continue;
      const nu = (-(to.v - from.v) / length) * pathHalfWidth;
      const nv = ((to.u - from.u) / length) * pathHalfWidth;
      setQuad(pathGeometry, pathQuads, [
        from.u + nu, from.v + nv, 0,
        from.u - nu, from.v - nv, 0,
        to.u - nu, to.v - nv, 0,
        to.u + nu, to.v + nv, 0
      ]);
      pathQuads += 1;
    }
    pathGeometry.attributes.position.needsUpdate = true;
    pathGeometry.setDrawRange(0, pathQuads * 6);
    pathMesh.visible = pathQuads > 0;
    shownPathPieces = pathQuads;

    // Метки потолка: только те, что попали в область карты.
    const tagFrame = view ? plan.ceilingTags ?? null : null;
    const seenIds = new Set(tagFrame?.seen ?? []);
    let tagCount = 0;
    let seenCount = 0;
    for (const tag of (tagFrame?.tags ?? []).slice(0, MAX_CEILING_TAGS)) {
      const at = mapToPanel(view!, area, tag);
      if (!insidePanel(area, at, seenHalf)) continue;
      setQuad(tagGeometry, tagCount, [
        at.u - tagHalf, at.v - tagHalf, 0,
        at.u + tagHalf, at.v - tagHalf, 0,
        at.u + tagHalf, at.v + tagHalf, 0,
        at.u - tagHalf, at.v + tagHalf, 0
      ]);
      tagCount += 1;
      if (!seenIds.has(tag.id)) continue;
      setQuad(seenGeometry, seenCount, [
        at.u - seenHalf, at.v, 0,
        at.u, at.v - seenHalf, 0,
        at.u + seenHalf, at.v, 0,
        at.u, at.v + seenHalf, 0
      ]);
      seenCount += 1;
    }
    tagGeometry.attributes.position.needsUpdate = true;
    tagGeometry.setDrawRange(0, tagCount * 6);
    tagMesh.visible = tagCount > 0;
    seenGeometry.attributes.position.needsUpdate = true;
    seenGeometry.setDrawRange(0, seenCount * 6);
    seenMesh.visible = seenCount > 0;
    shownCeilingTags = { all: tagCount, seen: seenCount };

    // Точки и подписи.
    const points = view ? plan.waypoints.slice(0, MAX_WAYPOINT_MARKS) : [];
    const onPanel = points.map((waypoint) => {
      const at = view ? mapToPanel(view, area, waypoint) : { u: 0, v: 0 };
      const cell = atlasCells.get(waypoint.name);
      return { ...at, width: cell ? labelHeight * cell.aspect : 0, cell, name: waypoint.name };
    });
    const placements = placePanelLabels(onPanel, area, labelHeight, markerRadius + labelHeight * 0.62, 2 * unit);
    let markerCount = 0;
    let labelCount = 0;
    placements.forEach((placement, index) => {
      if (!placement.markerVisible) return;
      const point = onPanel[index];
      // Точка под лучом и выбранная точка — крупнее: видно, что именно возьмёт курок.
      const chosen = point.name === snapshot.hoverWaypoint || point.name === snapshot.candidate?.name;
      const radius = chosen ? markerRadius * 1.7 : markerRadius;
      setQuad(markerGeometry, markerCount, [
        point.u - radius, point.v, 0,
        point.u, point.v - radius, 0,
        point.u + radius, point.v, 0,
        point.u, point.v + radius, 0
      ]);
      markerCount += 1;
      if (!placement.labelVisible || !point.cell || !hasLabels) return;
      const halfW = point.width / 2;
      const halfH = labelHeight / 2;
      setQuad(labelGeometry, labelCount, [
        placement.u - halfW, placement.v - halfH, 0,
        placement.u + halfW, placement.v - halfH, 0,
        placement.u + halfW, placement.v + halfH, 0,
        placement.u - halfW, placement.v + halfH, 0
      ]);
      (labelGeometry.attributes.uv.array as Float32Array).set(
        [point.cell.u0, point.cell.v0, point.cell.u1, point.cell.v0, point.cell.u1, point.cell.v1, point.cell.u0, point.cell.v1],
        labelCount * 8
      );
      labelCount += 1;
    });
    markerGeometry.attributes.position.needsUpdate = true;
    markerGeometry.setDrawRange(0, markerCount * 6);
    markers.visible = markerCount > 0;
    labelGeometry.attributes.position.needsUpdate = true;
    labelGeometry.attributes.uv.needsUpdate = true;
    labelGeometry.setDrawRange(0, labelCount * 6);
    labels.visible = labelCount > 0;
    shownLabels = labelCount;

    // Робот, цель, булавка.
    place(robotMesh, plan.robot, plan.robot?.yaw ?? 0);
    place(goalMesh, plan.goal, plan.goal?.yaw ?? 0);
    place(candidateMesh, snapshot.candidate, snapshot.candidate?.yaw ?? 0);
    place(candidateRing, snapshot.candidate, 0);

    drawHint(mapPanelHint(snapshot, controller.candidateDistanceM(), plan.nav));
    drawBar();
  }

  /** Перерисовать, если что-то из видимого изменилось: вершины правятся не чаще, чем меняется картинка. */
  function refresh(force = false): void {
    const snapshot = controller.snapshot();
    const view = snapshot.view;
    const key = [
      view ? `${view.centerX.toFixed(4)},${view.centerY.toFixed(4)},${view.span.toFixed(4)}` : "-",
      snapshot.candidate ? `${snapshot.candidate.x.toFixed(3)},${snapshot.candidate.y.toFixed(3)},${snapshot.candidate.name ?? ""}` : "-",
      snapshot.hoverWaypoint ?? "-"
    ].join("|");
    if (!force && key === drawnKey) return;
    drawnKey = key;
    redraw();
  }

  /** Скрытая панель не перерисовывается: её вершины и подсказка правятся, когда панель покажут. */
  function refreshShown(): void {
    if (group.visible) refresh(true);
  }

  refresh(true);

  return {
    object: group,
    layout,
    controller,
    targets: () => [{ id: MAP_AREA_TARGET_ID, object: areaHit }, ...buttonHits],
    setMap(texture, rect) {
      // Меняется только картинка материала — шейдер тот же (см. выше про заглушку).
      hasMap = texture !== null && rect !== null;
      mapMaterial.map = hasMap ? texture : noMap;
      controller.setMapRect(hasMap ? rect : null);
      refreshShown();
    },
    setLabelAtlas(texture, cells) {
      // Атлас меняется, только когда меняется набор имён: тот же атлас приходит с каждым планом.
      if (labelMaterial.map === (texture ?? noLabels) && atlasCells === cells) return;
      hasLabels = texture !== null;
      labelMaterial.map = texture ?? noLabels;
      atlasCells = cells;
      refreshShown();
    },
    setPlan(next) {
      plan = next;
      controller.setRobot(next.robot);
      controller.setWaypoints(next.waypoints);
      controller.setGoalLive(next.nav?.live === true);
      refreshShown();
    },
    pointer(worldPoint, pressed) {
      if (!group.visible) {
        controller.pointer(null, false);
        return;
      }
      if (worldPoint === null) {
        controller.pointer(null, pressed);
      } else {
        mapSpace.updateWorldMatrix(true, false);
        mapSpace.worldToLocal(local.set(worldPoint.x, worldPoint.y, worldPoint.z));
        controller.pointer({ u: local.x, v: local.y }, pressed);
      }
      refresh();
    },
    press(id) {
      const result = controller.button(id);
      refresh(true);
      return result;
    },
    setVisible(visible) {
      group.visible = visible;
      if (visible) refresh(true);
    },
    isVisible: () => group.visible,
    visibleLabels: () => shownLabels,
    visiblePathPieces: () => shownPathPieces,
    visibleCeilingTags: () => ({ ...shownCeilingTags }),
    dispose() {
      group.traverse((object) => {
        const mesh = object as THREE.Mesh;
        if (!mesh.isMesh) return;
        mesh.geometry.dispose();
        const material = mesh.material as THREE.Material;
        material.dispose();
      });
      hint.texture?.dispose();
      bar.texture?.dispose();
      noMap.dispose();
      noLabels.dispose();
    }
  };
}
