// Экран-стена мостика в двух видах (issue #5766): камера во всю стену — или план этажа, а камера вставкой в углу.
//
// Модуль ставит панель «КАРТА» (scene/map_panel.ts) на место экрана-стены, рисует вкладку «ПЛАН ЭТАЖА» в углу
// экрана и переключает вид. Сама камера ему не принадлежит: куда её поставить, он говорит сцене (`placeCamera`),
// а размер потока под маленькую вставку сцена выберет сама (scene/video_lod.ts, issue #5788). Команды навигации
// он тоже не шлёт: отдаёт их наружу (`onGo`, `onCancelGoal`). Обратно сцена говорит одно: экран ушёл со стены в вид
// «глазами робота» (issue #5796) — вкладка «ПЛАН ЭТАЖА» остаётся в его углу (`placeTab`).

import * as THREE from "three";
import type { PointerHit } from "../interaction/pointer";
import type { MapCandidate } from "../nav/map_panel_controller";
import { MAP_BUTTON_DMM, MAP_TEXT_DMM, layoutMapPanel } from "../nav/map_panel_layout";
import type { PanelSize } from "../nav/map_panel_view";
import { MAP_AREA_TARGET_ID, createMapPanel, parseMapTargetId, type MapPanelHandle } from "./map_panel";
import { markTextureDirty } from "./texture_uploads";

/** Вкладка «ПЛАН ЭТАЖА» в углу экрана-стены: открывает план. */
export const PLAN_OPEN_TARGET_ID = "plan:open";
/** Вставка камеры на плане: нажатие возвращает камеру во всю стену. */
export const PLAN_CAMERA_TARGET_ID = "plan:camera";

/** Вставка камеры — доля ширины стены. */
export const CAMERA_INSET_FRACTION = 0.3;
/** Отступ вставки и вкладки от края стены, dmm. */
export const WALL_CORNER_MARGIN_DMM = 14;
/** Рамка вставки и зазор между ней и картой этажа, dmm. */
export const INSET_BORDER_DMM = 5;
export const INSET_CLEARANCE_DMM = 12;
/** Вкладка «ПЛАН ЭТАЖА»: ширина к высоте. */
export const PLAN_TAB_ASPECT = 3.9;
/** План стоит перед экраном-стеной, вставка камеры — перед планом, м. */
export const PLAN_Z_OFFSET_M = 0.02;
export const CAMERA_INSET_Z_OFFSET_M = 0.05;

export interface WallPoint {
  x: number;
  y: number;
  z: number;
}

export interface WallRect extends WallPoint {
  width: number;
  height: number;
}

export interface WallPlanLayout {
  /** Камера во всю стену — как без плана. */
  camera: WallRect;
  /** Камера вставкой: правый верхний угол стены. */
  inset: WallRect;
  /** Вкладка «ПЛАН ЭТАЖА»: там же, где при открытом плане стоит вставка камеры. */
  tab: WallRect;
  /** Центр панели «КАРТА». */
  panel: WallPoint;
  /** Правый верхний угол области карты, который занимает вставка камеры (с рамкой и зазором), м. */
  clear: { width: number; height: number };
}

/**
 * Где на стене что стоит. Стена смотрит на оператора вдоль +Z; `distanceM` — с какого расстояния на неё
 * смотрят: от него считаются отступы и размер вкладки (в dmm — миллиметрах на метр расстояния).
 */
export function wallPlanLayout(center: WallPoint, size: PanelSize, distanceM: number): WallPlanLayout {
  const unit = distanceM / 1000;
  const margin = WALL_CORNER_MARGIN_DMM * unit;
  const right = center.x + size.width / 2 - margin;
  const top = center.y + size.height / 2 - margin;
  const insetWidth = size.width * CAMERA_INSET_FRACTION;
  const insetHeight = (insetWidth * size.height) / size.width;
  const tabHeight = MAP_BUTTON_DMM * unit;
  const tabWidth = tabHeight * PLAN_TAB_ASPECT;
  // Какой угол области карты занимает вставка: карта этажа встаёт под ним или слева от него (map_panel_view.ts).
  // Вставка стоит в верхнем правом углу стены, область карты доходит до тех же краёв: угол всегда больше нуля.
  const mapArea = layoutMapPanel(size, distanceM).map;
  const mapAreaTop = center.y + mapArea.y + mapArea.height / 2;
  const mapAreaRight = center.x + mapArea.x + mapArea.width / 2;
  const clearance = INSET_CLEARANCE_DMM * unit;
  return {
    clear: {
      width: mapAreaRight - (right - insetWidth - clearance),
      height: mapAreaTop - (top - insetHeight - clearance)
    },
    camera: { ...center, width: size.width, height: size.height },
    inset: {
      x: right - insetWidth / 2,
      y: top - insetHeight / 2,
      z: center.z + CAMERA_INSET_Z_OFFSET_M,
      width: insetWidth,
      height: insetHeight
    },
    tab: {
      x: right - tabWidth / 2,
      y: top - tabHeight / 2,
      z: center.z + PLAN_Z_OFFSET_M,
      width: tabWidth,
      height: tabHeight
    },
    panel: { x: center.x, y: center.y, z: center.z + PLAN_Z_OFFSET_M }
  };
}

export interface WallPlanOptions {
  /** Центр и размер экрана-стены, м. */
  center: WallPoint;
  size: PanelSize;
  /** С какого расстояния на стену смотрят, м. */
  distanceM: number;
  /** Поставить камеру экрана-стены: во всю стену или вставкой. */
  placeCamera(rect: WallRect): void;
  /** Оператор нажал «ЕХАТЬ»: цель в кадре `map`. */
  onGo(goal: MapCandidate): void;
  /** Оператор нажал «ОТМЕНА». */
  onCancelGoal(): void;
}

export interface WallPlanHandle {
  /** Корень: панель «КАРТА», вкладка и рамка вставки. Добавляется в сцену. */
  object: THREE.Group;
  readonly panel: MapPanelHandle;
  readonly layout: WallPlanLayout;
  /** Цели для луча. Скрытые цели луч не ловит — регистрируются все сразу. */
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  isOpen(): boolean;
  setOpen(open: boolean): void;
  toggle(): void;
  /** Нажата цель луча. `true` — цель этого модуля, нажатие разобрано. */
  select(id: string): boolean;
  /** Кадр указателя: куда светит луч и зажат ли курок. */
  pointer(hit: PointerHit): void;
  /** Поставить вкладку в угол экрана, который ушёл со стены; `null` — экран на своём месте. */
  placeTab(screen: THREE.Object3D | null): void;
  dispose(): void;
}

const TAB_CANVAS_W = 512;
const FRAME_COLOR = 0x2a8f86;
/** Вкладка и рамка вставки рисуются в одном слое с планом (13–14): после слоёв пола, до пультов. */
const TAB_RENDER_ORDER = 13.5;
const INSET_FRAME_RENDER_ORDER = 13.6;

function drawTab(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D, fontPx: number): void {
  const line = Math.max(2, Math.round(fontPx * 0.12));
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "rgba(11, 20, 28, 0.9)";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = "#7ee8c8";
  ctx.lineWidth = line;
  ctx.strokeRect(line / 2, line / 2, canvas.width - line, canvas.height - line);
  ctx.fillStyle = "#f4fffb";
  ctx.font = `bold ${fontPx}px monospace`;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText("ПЛАН ЭТАЖА", canvas.width / 2, canvas.height / 2 + 1, canvas.width - fontPx);
}

export function createWallPlan(opts: WallPlanOptions): WallPlanHandle {
  const layout = wallPlanLayout(opts.center, opts.size, opts.distanceM);
  const unit = opts.distanceM / 1000;

  const group = new THREE.Group();
  group.name = "wall_plan";

  const panel = createMapPanel({ size: opts.size, distanceM: opts.distanceM, clearCorner: layout.clear });
  panel.object.position.set(layout.panel.x, layout.panel.y, layout.panel.z);
  panel.setVisible(false);
  group.add(panel.object);

  // ── Вкладка «ПЛАН ЭТАЖА» ─────────────────────────────────────────────
  const tabCanvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
  let tabTexture: THREE.CanvasTexture | null = null;
  if (tabCanvas) {
    tabCanvas.width = TAB_CANVAS_W;
    tabCanvas.height = 2 * Math.round(TAB_CANVAS_W / PLAN_TAB_ASPECT / 2);
    const ctx = tabCanvas.getContext("2d");
    if (ctx) {
      // Кегль — по тому же правилу, что на панели: текст не мельче MAP_TEXT_DMM с расстояния до стены.
      drawTab(tabCanvas, ctx, Math.round((MAP_TEXT_DMM / MAP_BUTTON_DMM) * tabCanvas.height * 1.15));
      tabTexture = new THREE.CanvasTexture(tabCanvas);
      tabTexture.name = "wall-plan-tab";
      tabTexture.generateMipmaps = false;
      tabTexture.minFilter = THREE.LinearFilter;
      tabTexture.magFilter = THREE.LinearFilter;
      markTextureDirty(tabTexture);
    }
  }
  const tab = new THREE.Mesh(
    new THREE.PlaneGeometry(layout.tab.width, layout.tab.height),
    new THREE.MeshBasicMaterial({
      map: tabTexture,
      color: tabTexture ? 0xffffff : 0x0b141c,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      fog: false,
      toneMapped: false
    })
  );
  tab.name = PLAN_OPEN_TARGET_ID;
  tab.position.set(layout.tab.x, layout.tab.y, layout.tab.z);
  tab.renderOrder = TAB_RENDER_ORDER;
  group.add(tab);

  // ── Вставка камеры: рамка и цель для луча ────────────────────────────
  // Сама камера — меш сцены: он непрозрачный, пишет глубину и стоит перед рамкой, так что от рамки виден кант.
  const border = INSET_BORDER_DMM * unit;
  const insetFrame = new THREE.Mesh(
    new THREE.PlaneGeometry(layout.inset.width + 2 * border, layout.inset.height + 2 * border),
    new THREE.MeshBasicMaterial({
      color: FRAME_COLOR,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      fog: false,
      toneMapped: false
    })
  );
  insetFrame.name = "wall_plan_inset_frame";
  insetFrame.position.set(layout.inset.x, layout.inset.y, (layout.panel.z + layout.inset.z) / 2);
  insetFrame.renderOrder = INSET_FRAME_RENDER_ORDER;
  insetFrame.visible = false;
  group.add(insetFrame);

  // Цель не рисуется (`visible: false` у материала): луч three.js видимость материала не проверяет.
  const insetHit = new THREE.Mesh(
    new THREE.PlaneGeometry(layout.inset.width, layout.inset.height),
    new THREE.MeshBasicMaterial({ visible: false })
  );
  insetHit.name = PLAN_CAMERA_TARGET_ID;
  insetHit.position.set(layout.inset.x, layout.inset.y, layout.inset.z + 0.005);
  insetHit.visible = false;
  group.add(insetHit);

  let open = false;

  function placeTab(screen: THREE.Object3D | null): void {
    tab.position.set(layout.tab.x, layout.tab.y, layout.tab.z);
    tab.quaternion.identity();
    tab.scale.setScalar(1);
    if (!screen) return;
    tab.position
      .sub(opts.center)
      .multiply(screen.scale)
      .applyQuaternion(screen.quaternion)
      .add(screen.position);
    tab.quaternion.copy(screen.quaternion);
    tab.scale.copy(screen.scale);
  }

  function setOpen(next: boolean): void {
    if (next === open) return;
    open = next;
    panel.setVisible(open);
    tab.visible = !open;
    insetFrame.visible = open;
    insetHit.visible = open;
    opts.placeCamera(open ? layout.inset : layout.camera);
    // Луч ушёл с карты вместе с панелью: незаконченная протяжка не остаётся висеть до следующего открытия.
    if (!open) panel.pointer(null, false);
  }

  return {
    object: group,
    panel,
    layout,
    targets: () => [
      { id: PLAN_OPEN_TARGET_ID, object: tab },
      { id: PLAN_CAMERA_TARGET_ID, object: insetHit },
      ...panel.targets()
    ],
    isOpen: () => open,
    setOpen,
    toggle: () => setOpen(!open),
    select(id) {
      if (id === PLAN_OPEN_TARGET_ID) {
        setOpen(true);
        return true;
      }
      if (id === PLAN_CAMERA_TARGET_ID) {
        setOpen(false);
        return true;
      }
      const target = parseMapTargetId(id);
      if (target === null) return false;
      // Нажатие на карте разбирает кадр указателя (булавка или протяжка): здесь делать нечего.
      if (target === "area") return true;
      const command = panel.press(target);
      if (command?.kind === "go") opts.onGo(command.goal);
      else if (command?.kind === "cancel_goal") opts.onCancelGoal();
      else if (command?.kind === "close") setOpen(false);
      return true;
    },
    pointer(hit) {
      // Скрытая панель луч не слушает сама (scene/map_panel.ts): отдельной проверки «план открыт» здесь не нужно.
      panel.pointer(hit.id === MAP_AREA_TARGET_ID ? hit.point : null, hit.pressed);
    },
    placeTab,
    dispose() {
      panel.dispose();
      for (const mesh of [tab, insetFrame, insetHit]) {
        mesh.geometry.dispose();
        (mesh.material as THREE.Material).dispose();
      }
      tabTexture?.dispose();
    }
  };
}
