// Навигационный слой на полу мостика (issue #3151): путь Nav2, след
// робота, голо-пин цели, прицел и кнопка отмены. С issue #5660 — ещё
// локальный костмап (costmap_overlay.ts) и траектория контроллера, с
// issue #5698 — метки сохранённых точек (waypoint_marks.ts). Только
// рисование — координаты уже в сцене (= base_link), пересчёт map → сцена
// делает nav/nav_layer.ts через nav/nav_frames.ts.
//
// Высоты (снизу вверх, см. шапку floor_overlay.ts):
//   0.05  карта, 0.06 локальный костмап, 0.07 логотип,
//   0.075 след робота, 0.08 путь Nav2, 0.082 траектория контроллера,
//   0.085 кольцо/стрелка цели, 0.4765 луч лидара.
// Как карта и лидар — `depthTest: false` + renderOrder: путь длиннее
// комнаты мостика, стены не должны его обрезать.
//
// Вид «глазами робота» (issue #5796). Точки приходят уже на увеличенном полу
// (nav/world_view.ts), а размеры рисует слой: ленты и пин цели растут вместе
// с полом — из глаз они той же ширины, что у робота под ногами. Экран-стена
// в этом виде — окно, в котором виден тот же пол, поэтому путь, цель и прицел
// рисуются поверх него: иначе всё, что дальше пяти метров, пряталось бы за
// картинкой. Лидар, след, костмап и подписи точек остаются под окном: поверх
// видео они мешали его смотреть (issue #5767).
//
// Палитра. Карта — голубой holo (0x44ddff), лидар — красный→зелёный.
// Путь и цель — пурпурный (0xff4fd8): третий цвет, не спорящий ни с
// картой, ни со сканом. След — бледно-сиреневый и гаснет к хвосту: он
// вторичен, путь «куда едем» важнее, чем «где были». Траектория
// контроллера — лайм (0xb8ff3a): короткая (полторы секунды хода), лежит у
// самых ног поверх пути и показывает, куда робот поворачивает прямо сейчас.

import * as THREE from "three";
import type { SceneXz } from "../nav/nav_frames";
import { buildRibbon } from "../nav/ribbon";
import { PLAIN_VIEW, applyView, type WorldView } from "../nav/world_view";
import { createCostmapOverlay, type CostmapOverlayHandle } from "./costmap_overlay";
import { createWaypointMarks, type WaypointMarksHandle } from "./waypoint_marks";
import { createCeilingTagMarks, type CeilingTagMarksHandle } from "./ceiling_tag_marks";

export const TRAIL_Y = 0.075;
export const PATH_Y = 0.08;
export const LOCAL_PATH_Y = 0.082;
export const GOAL_Y = 0.085;

const PATH_COLOR = 0xff4fd8;
const LOCAL_PATH_COLOR = 0xb8ff3a;
const TRAIL_COLOR = new THREE.Color(0xc6b8ff);
const PREVIEW_COLOR = 0xffffff;

/** id цели указателя для кнопки отмены (prefix `nav:` — маршрутизация в captain_bridge). */
export const NAV_CANCEL_TARGET_ID = "nav:cancel";

/**
 * Где висит кнопка «ОТМЕНА НАВ»: по центру, сразу за кромкой подиума
 * (радиус 1 м), низко — под нижним краем экрана-стены из глаз оператора
 * (≈ 35° вниз против ≈ 20° у низа видео) и между голо-проекторами
 * (x = ±1, z = −1.8 — ≈ 29° по азимуту, кнопка — ±13°). Раньше стояла на
 * (−0.75, 1.0, −1.25) и налезала на левый проектор.
 */
export const NAV_CANCEL_POS = { x: 0, y: 0.75, z: -1.2 } as const;
export const NAV_CANCEL_SIZE = { width: 0.56, height: 0.14 } as const;
/** Высота глаз оператора — кнопка развёрнута нормалью к ним. */
const NAV_CANCEL_EYE_Y = 1.6;

/** Полуширина лент на полу, м. */
const PATH_HALF_WIDTH_M = 0.025;
const PATH_GLOW_HALF_WIDTH_M = 0.1;
const LOCAL_PATH_HALF_WIDTH_M = 0.035;
const TRAIL_HALF_WIDTH_M = 0.03;

/**
 * Порядок отрисовки пути, цели и прицела поверх экрана-окна (вид «глазами робота»): выше картинки камеры с её рамками
 * (13,2…13,25, `wing_render_order.ts`), ниже вкладки «ПЛАН ЭТАЖА» (13,5). Между собой порядок тот же, что на полу.
 */
export function orderOverWindow(floorOrder: number): number {
  return 13.3 + (floorOrder - 7) * 0.04;
}

export interface NavPin {
  point: SceneXz;
  /** Поворот вокруг +Y сцены (nav_frames.mapYawToSceneRotY). */
  rotY: number;
}

export interface TrailVertex extends SceneXz {
  freshness: number;
}

export interface NavOverlayHandle {
  object: THREE.Group;
  /** Кнопка «ОТМЕНА НАВ» — регистрируется в PointerSystem, пока видна. */
  cancelButton: THREE.Mesh;
  /** Локальный костмап Nav2 (issue #5660) — кладётся отдельно, по позе в своём кадре. */
  costmap: CostmapOverlayHandle;
  /** Сохранённые точки навигации (issue #5698): стойки и таблички с именами. */
  waypoints: WaypointMarksHandle;
  /** Метки потолка (issue #5888): квадраты на полу под метками, видимые сейчас — ромбом. */
  ceilingTags: CeilingTagMarksHandle;
  setPath(pts: readonly SceneXz[]): void;
  isPathVisible(): boolean;
  /** Траектория контроллера (issue #5660); пустой массив — погасить. */
  setLocalPath(pts: readonly SceneXz[]): void;
  isLocalPathVisible(): boolean;
  setTrail(pts: readonly TrailVertex[]): void;
  setGoal(pin: NavPin | null): void;
  setPreview(pin: NavPin | null): void;
  setReticle(p: SceneXz | null): void;
  /** Вид пола (issue #5796): толщина лент, размер пинов, место костмапа и что рисуется поверх экрана-окна. */
  setView(view: WorldView): void;
  setCancelVisible(visible: boolean): void;
  isCancelVisible(): boolean;
  dispose(): void;
}

/**
 * Материал слоя на полу. Двусторонний, в один проход (`forceSinglePass`): иначе three.js рисует прозрачный
 * двусторонний материал дважды, изнанку и лицо, двумя программами шейдера. Ленты и кольца плоские, луч цели —
 * аддитивный (порядок граней на сумму не влияет): второй проход картинку не менял (issue #5805).
 */
function overlayMaterial(color: number, opacity: number, additive = true): THREE.MeshBasicMaterial {
  return new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity,
    depthTest: false,
    depthWrite: false,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true,
    blending: additive ? THREE.AdditiveBlending : THREE.NormalBlending
  });
}

function ribbonMesh(material: THREE.Material, renderOrder: number): THREE.Mesh {
  const mesh = new THREE.Mesh(new THREE.BufferGeometry(), material);
  mesh.renderOrder = renderOrder;
  mesh.frustumCulled = false; // путь уходит за пределы комнаты
  mesh.visible = false;
  return mesh;
}

/** Знаков цвета на вершину следа: RGBA, альфа — свежесть точки. */
export const TRAIL_COLOR_ITEM_SIZE = 4;

function applyRibbon(mesh: THREE.Mesh, pts: readonly SceneXz[], halfWidth: number, y: number): void {
  const r = buildRibbon(pts, halfWidth, y);
  const g = mesh.geometry as THREE.BufferGeometry;
  g.setAttribute("position", new THREE.BufferAttribute(r.positions, 3));
  g.setIndex(new THREE.BufferAttribute(r.indices, 1));
  g.computeBoundingSphere();
  mesh.visible = r.indices.length > 0;
}

/** Голо-пин: кольцо на полу + стрелка курса + вертикальный луч. */
function createPin(color: number, opacity: number): THREE.Group {
  const pin = new THREE.Group();
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.22, 0.3, 40), overlayMaterial(color, opacity));
  ring.rotation.x = -Math.PI / 2;
  ring.position.y = GOAL_Y;
  ring.renderOrder = 9;
  pin.add(ring);
  // Стрелка «носом» в −Z (вперёд робота) — поворот пина задаёт курс.
  const arrowShape = new THREE.Shape();
  arrowShape.moveTo(0, 0.55);
  arrowShape.lineTo(0.14, 0.3);
  arrowShape.lineTo(-0.14, 0.3);
  arrowShape.closePath();
  const arrow = new THREE.Mesh(new THREE.ShapeGeometry(arrowShape), overlayMaterial(color, opacity));
  arrow.rotation.x = -Math.PI / 2; // локальный +Y фигуры → −Z сцены
  arrow.position.y = GOAL_Y;
  arrow.renderOrder = 9;
  pin.add(arrow);
  const beam = new THREE.Mesh(
    new THREE.CylinderGeometry(0.035, 0.035, 1.4, 12, 1, true),
    overlayMaterial(color, opacity * 0.45)
  );
  beam.position.y = 0.7 + GOAL_Y;
  beam.renderOrder = 9;
  pin.add(beam);
  pin.visible = false;
  return pin;
}

/** Пин растёт вместе с полом, а его кольцо остаётся на высоте слоя: приподнятое, оно съехало бы с точки цели. */
function placePin(pin: THREE.Group, p: NavPin | null, scale: number): void {
  if (!p) {
    pin.visible = false;
    return;
  }
  pin.position.set(p.point.x, GOAL_Y * (1 / scale - scale), p.point.z);
  pin.rotation.y = p.rotY;
  pin.scale.setScalar(scale);
  pin.visible = true;
}

function createCancelButton(): { mesh: THREE.Mesh; texture: THREE.Texture | null } {
  const material = new THREE.MeshBasicMaterial({
    color: 0xffffff,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    fog: false,
    toneMapped: false
  });
  let texture: THREE.Texture | null = null;
  const canvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
  const ctx = canvas?.getContext("2d") ?? null;
  if (canvas && ctx) {
    canvas.width = 512;
    canvas.height = 128;
    ctx.fillStyle = "rgba(90, 10, 60, 0.85)";
    ctx.fillRect(0, 0, 512, 128);
    ctx.strokeStyle = "#ff4fd8";
    ctx.lineWidth = 6;
    ctx.strokeRect(3, 3, 506, 122);
    ctx.fillStyle = "#ffffff";
    ctx.font = "bold 52px monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("✕ ОТМЕНА НАВ", 256, 66);
    texture = new THREE.CanvasTexture(canvas);
    texture.name = "nav-cancel";
    material.map = texture;
  } else {
    material.color.set(PATH_COLOR);
  }
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(NAV_CANCEL_SIZE.width, NAV_CANCEL_SIZE.height), material);
  // Как пульт: наклонена к глазам (нормаль → (0, EYE, 0)), читается при
  // взгляде вниз-вперёд на пол, где лежит путь и цель.
  const p = NAV_CANCEL_POS;
  mesh.position.set(p.x, p.y, p.z);
  mesh.rotation.x = -Math.atan2(NAV_CANCEL_EYE_Y - p.y, -p.z);
  mesh.renderOrder = 12;
  mesh.visible = false;
  return { mesh, texture };
}

export function createNavOverlay(): NavOverlayHandle {
  const object = new THREE.Group();
  object.name = "nav_overlay";

  const pathGlow = ribbonMesh(overlayMaterial(PATH_COLOR, 0.28), 7);
  const pathCore = ribbonMesh(overlayMaterial(PATH_COLOR, 0.95), 8);
  const trailMaterial = new THREE.MeshBasicMaterial({
    vertexColors: true,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
  const trail = ribbonMesh(trailMaterial, 6);
  // Цвет с альфой на вершину — с самого начала, ещё до первой точки следа. Вариант шейдера зависит от геометрии:
  // без атрибута цвета сцена заранее собрала бы программу «без альфы», а настоящая собиралась бы, когда робот
  // тронется, — посреди сеанса (issue #5805).
  trail.geometry.setAttribute("color", new THREE.BufferAttribute(new Float32Array(0), TRAIL_COLOR_ITEM_SIZE));
  // Обычное смешивание, не аддитивное: поверх пурпурного пути аддитивный
  // лайм выходит белым, и траектория теряет свой цвет.
  const localPath = ribbonMesh(overlayMaterial(LOCAL_PATH_COLOR, 0.95, false), 8.5);
  const costmap = createCostmapOverlay();
  const waypoints = createWaypointMarks();
  const ceilingTags = createCeilingTagMarks();
  object.add(costmap.object, trail, pathGlow, pathCore, localPath, waypoints.object, ceilingTags.object);

  const goalPin = createPin(PATH_COLOR, 0.9);
  const previewPin = createPin(PREVIEW_COLOR, 0.6);
  object.add(goalPin, previewPin);

  const reticle = new THREE.Mesh(new THREE.RingGeometry(0.1, 0.14, 32), overlayMaterial(PREVIEW_COLOR, 0.8));
  reticle.rotation.x = -Math.PI / 2;
  reticle.renderOrder = 10;
  reticle.visible = false;
  object.add(reticle);

  const cancel = createCancelButton();
  object.add(cancel.mesh);

  /** Во сколько раз увеличен пол: ленты и пины шире, а высоты над полом меньше во столько же раз. */
  let scale = PLAIN_VIEW.scale;
  /** Путь, цель и прицел с их порядком на полу: в окне «глазами робота» они рисуются поверх картинки. */
  const overWindow: { mesh: THREE.Object3D; floorOrder: number }[] = [
    pathGlow,
    pathCore,
    localPath,
    ...goalPin.children,
    ...previewPin.children,
    reticle
  ].map((mesh) => ({ mesh, floorOrder: mesh.renderOrder }));

  function layRibbon(mesh: THREE.Mesh, pts: readonly SceneXz[], halfWidth: number, y: number): void {
    applyRibbon(mesh, pts, halfWidth * scale, y / scale);
  }

  function setView(view: WorldView): void {
    scale = view.scale;
    applyView(costmap.object, view);
    reticle.scale.setScalar(scale);
    for (const { mesh, floorOrder } of overWindow) {
      mesh.renderOrder = scale === PLAIN_VIEW.scale ? floorOrder : orderOverWindow(floorOrder);
    }
  }

  function setTrail(pts: readonly TrailVertex[]): void {
    layRibbon(trail, pts, TRAIL_HALF_WIDTH_M, TRAIL_Y);
    if (!trail.visible) return;
    // RGBA на вершину: альфа = свежесть, две вершины на точку.
    const colors = new Float32Array(pts.length * 2 * TRAIL_COLOR_ITEM_SIZE);
    pts.forEach((p, i) => {
      const a = 0.85 * p.freshness;
      for (let k = 0; k < 2; k += 1) {
        const o = (i * 2 + k) * TRAIL_COLOR_ITEM_SIZE;
        colors[o] = TRAIL_COLOR.r;
        colors[o + 1] = TRAIL_COLOR.g;
        colors[o + 2] = TRAIL_COLOR.b;
        colors[o + 3] = a;
      }
    });
    (trail.geometry as THREE.BufferGeometry).setAttribute("color", new THREE.BufferAttribute(colors, TRAIL_COLOR_ITEM_SIZE));
  }

  function dispose(): void {
    object.traverse((obj) => {
      const mesh = obj as THREE.Mesh;
      if (!mesh.isMesh) return;
      mesh.geometry.dispose();
      (mesh.material as THREE.Material).dispose();
    });
    cancel.texture?.dispose();
    costmap.dispose();
    waypoints.dispose();
  }

  return {
    object,
    cancelButton: cancel.mesh,
    costmap,
    waypoints,
    ceilingTags,
    setPath(pts) {
      layRibbon(pathCore, pts, PATH_HALF_WIDTH_M, PATH_Y);
      layRibbon(pathGlow, pts, PATH_GLOW_HALF_WIDTH_M, PATH_Y - 0.001);
    },
    isPathVisible: () => pathCore.visible,
    setLocalPath(pts) {
      layRibbon(localPath, pts, LOCAL_PATH_HALF_WIDTH_M, LOCAL_PATH_Y);
    },
    isLocalPathVisible: () => localPath.visible,
    setTrail,
    setGoal: (pin) => placePin(goalPin, pin, scale),
    setPreview: (pin) => placePin(previewPin, pin, scale),
    setReticle(p) {
      reticle.visible = p !== null;
      if (p) reticle.position.set(p.x, GOAL_Y / scale, p.z);
    },
    setView,
    setCancelVisible(visible) {
      cancel.mesh.visible = visible;
    },
    isCancelVisible: () => cancel.mesh.visible,
    dispose
  };
}
