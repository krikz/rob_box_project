// Экран-стена мостика в двух видах (issue #5766): камера во всю стену или план этажа с камерой-вставкой.

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import type { PointerHit } from "../src/interaction/pointer";
import type { MapCandidate } from "../src/nav/map_panel_controller";
import { MAP_BUTTON_DMM, layoutMapPanel } from "../src/nav/map_panel_layout";
import { mapToPanel, type MapRect } from "../src/nav/map_panel_view";
import { MAP_AREA_TARGET_ID, mapButtonTargetId } from "../src/scene/map_panel";
import {
  CAMERA_INSET_FRACTION,
  CAMERA_INSET_Z_OFFSET_M,
  INSET_CLEARANCE_DMM,
  PLAN_CAMERA_TARGET_ID,
  PLAN_OPEN_TARGET_ID,
  PLAN_TAB_ASPECT,
  PLAN_Z_OFFSET_M,
  WALL_CORNER_MARGIN_DMM,
  createWallPlan,
  wallPlanLayout,
  type WallPlanHandle,
  type WallRect
} from "../src/scene/wall_plan";

// jsdom без npm-пакета canvas: getContext не реализован и шумит в stderr. Вкладка без холста — однотонная.
beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

// Экран-стена мостика (scene/captain_bridge.ts): 4,8 × 2,7 м в 3,9 м перед оператором.
const CENTER = { x: 0, y: 1.5, z: -3.9 };
const SIZE = { width: 4.8, height: 2.7 };
const DISTANCE_M = 3.9;
const DMM = DISTANCE_M / 1000;
const FLOOR: MapRect = { minX: -3.2, minY: -8.1, maxX: 57.85, maxY: 8.05 };
const CANTEEN = { name: "столовая", x: 6.0, y: -2.2, yaw: -Math.PI / 2 };
const ROBOT = { x: 5.6, y: 2.15, yaw: 1.5 };

function setup() {
  const placed: WallRect[] = [];
  const goals: MapCandidate[] = [];
  let cancels = 0;
  const plan = createWallPlan({
    center: CENTER,
    size: SIZE,
    distanceM: DISTANCE_M,
    placeCamera: (rect) => placed.push(rect),
    onGo: (goal) => goals.push(goal),
    onCancelGoal: () => (cancels += 1)
  });
  plan.panel.setMap(new THREE.Texture(), FLOOR);
  plan.panel.setPlan({ robot: ROBOT, path: [], waypoints: [CANTEEN], goal: null, nav: null });
  return { plan, placed, goals, cancels: () => cancels };
}

function object(plan: WallPlanHandle, name: string): THREE.Mesh {
  const found = plan.object.getObjectByName(name) as THREE.Mesh | undefined;
  if (!found) throw new Error(`на стене нет ${name}`);
  return found;
}

/** Виден ли объект вместе со всеми предками до корня стены — так его видит луч. */
function shown(plan: WallPlanHandle, name: string): boolean {
  for (let node: THREE.Object3D | null = object(plan, name); node; node = node.parent) {
    if (!node.visible) return false;
  }
  return true;
}

/** Попадание луча в точку карты: как его отдаёт PointerSystem. */
function hitAt(plan: WallPlanHandle, point: { x: number; y: number }, pressed: boolean): PointerHit {
  const view = plan.panel.controller.snapshot().view!;
  const area = { width: plan.panel.layout.map.width, height: plan.panel.layout.map.height };
  const at = mapToPanel(view, area, point);
  plan.object.updateWorldMatrix(true, true);
  const world = object(plan, MAP_AREA_TARGET_ID).localToWorld(new THREE.Vector3(at.u, at.v, 0));
  return { id: MAP_AREA_TARGET_ID, distanceM: 3.9, point: { x: world.x, y: world.y, z: world.z }, pressed };
}

function clickMap(plan: WallPlanHandle, point: { x: number; y: number }): void {
  plan.pointer(hitAt(plan, point, false));
  plan.pointer(hitAt(plan, point, true));
  plan.pointer(hitAt(plan, point, false));
}

describe("экран-стена: где что стоит", () => {
  const layout = wallPlanLayout(CENTER, SIZE, DISTANCE_M);
  const right = CENTER.x + SIZE.width / 2;
  const top = CENTER.y + SIZE.height / 2;
  const margin = WALL_CORNER_MARGIN_DMM * DMM;

  it("камера во всю стену — ровно экран-стена", () => {
    expect(layout.camera).toEqual({ ...CENTER, ...SIZE });
  });

  it("вставка камеры — в правом верхнем углу стены, тех же пропорций, что стена", () => {
    expect(layout.inset.width).toBeCloseTo(SIZE.width * CAMERA_INSET_FRACTION, 9);
    expect(layout.inset.width / layout.inset.height).toBeCloseTo(SIZE.width / SIZE.height, 9);
    expect(layout.inset.x + layout.inset.width / 2).toBeCloseTo(right - margin, 9);
    expect(layout.inset.y + layout.inset.height / 2).toBeCloseTo(top - margin, 9);
    // Вставка втрое уже стены: сцена попросит у сервера кадр поуже (issue #5788).
    expect(layout.inset.width).toBeCloseTo(1.44, 9);
    expect(layout.inset.height).toBeCloseTo(0.81, 9);
  });

  it("вкладка «ПЛАН ЭТАЖА» — в том же углу, размером с кнопку плана", () => {
    expect(layout.tab.height).toBeCloseTo(MAP_BUTTON_DMM * DMM, 9);
    expect(layout.tab.width).toBeCloseTo(layout.tab.height * PLAN_TAB_ASPECT, 9);
    expect(layout.tab.x + layout.tab.width / 2).toBeCloseTo(right - margin, 9);
    expect(layout.tab.y + layout.tab.height / 2).toBeCloseTo(top - margin, 9);
    // Вкладка целиком на стене.
    expect(layout.tab.x - layout.tab.width / 2).toBeGreaterThan(CENTER.x - SIZE.width / 2);
    expect(layout.tab.y - layout.tab.height / 2).toBeGreaterThan(CENTER.y - SIZE.height / 2);
  });

  it("план стоит перед экраном, вставка камеры — перед планом", () => {
    expect(layout.panel).toEqual({ x: CENTER.x, y: CENTER.y, z: CENTER.z + PLAN_Z_OFFSET_M });
    expect(layout.tab.z).toBeCloseTo(CENTER.z + PLAN_Z_OFFSET_M, 9);
    expect(layout.inset.z).toBeCloseTo(CENTER.z + CAMERA_INSET_Z_OFFSET_M, 9);
    expect(layout.inset.z).toBeGreaterThan(layout.panel.z);
    expect(layout.panel.z).toBeGreaterThan(CENTER.z);
  });

  it("занятый угол области карты считается от её верхнего правого угла до края вставки с зазором", () => {
    const mapArea = layoutMapPanel(SIZE, DISTANCE_M).map;
    const mapAreaTop = CENTER.y + mapArea.y + mapArea.height / 2;
    const mapAreaRight = CENTER.x + mapArea.x + mapArea.width / 2;
    const insetBottom = layout.inset.y - layout.inset.height / 2;
    const insetLeft = layout.inset.x - layout.inset.width / 2;
    expect(layout.clear.height).toBeCloseTo(mapAreaTop - insetBottom + INSET_CLEARANCE_DMM * DMM, 9);
    expect(layout.clear.width).toBeCloseTo(mapAreaRight - insetLeft + INSET_CLEARANCE_DMM * DMM, 9);
    // Угол больше самой вставки ненамного и меньше половины области карты: этажу остаётся место.
    expect(layout.clear.height).toBeGreaterThan(layout.inset.height);
    expect(layout.clear.height).toBeLessThan(mapArea.height / 2);
    expect(layout.clear.width).toBeGreaterThan(layout.inset.width);
    expect(layout.clear.width).toBeLessThan(mapArea.width / 2);
  });

  it("стена в другом месте и другого размера: всё едет вместе с ней", () => {
    const moved = wallPlanLayout({ x: 2, y: 1, z: -6 }, { width: 3.2, height: 1.8 }, 6);
    expect(moved.inset.width).toBeCloseTo(0.96, 9);
    expect(moved.inset.x + moved.inset.width / 2).toBeCloseTo(2 + 1.6 - WALL_CORNER_MARGIN_DMM * 0.006, 9);
    expect(moved.tab.height).toBeCloseTo(MAP_BUTTON_DMM * 0.006, 9);
    expect(moved.panel.z).toBeCloseTo(-6 + PLAN_Z_OFFSET_M, 9);
  });

  it("занятый угол больше вставки у стены любых пропорций", () => {
    for (const size of [SIZE, { width: 4.8, height: 0.9 }, { width: 2.4, height: 2.4 }, { width: 1.6, height: 3.2 }]) {
      const layout = wallPlanLayout(CENTER, size, DISTANCE_M);
      expect(layout.clear.height).toBeGreaterThan(layout.inset.height);
      expect(layout.clear.width).toBeGreaterThan(layout.inset.width);
    }
  });
});

describe("экран-стена: камера и план", () => {
  it("сначала камера: план скрыт, вкладка видна, камеру никто не двигал", () => {
    const { plan, placed } = setup();
    expect(plan.isOpen()).toBe(false);
    expect(plan.panel.isVisible()).toBe(false);
    expect(shown(plan, PLAN_OPEN_TARGET_ID)).toBe(true);
    expect(shown(plan, PLAN_CAMERA_TARGET_ID)).toBe(false);
    expect(shown(plan, "wall_plan_inset_frame")).toBe(false);
    expect(shown(plan, MAP_AREA_TARGET_ID)).toBe(false);
    expect(placed).toHaveLength(0);
    plan.dispose();
  });

  it("вкладка открывает план: камера уходит во вставку, вкладки нет", () => {
    const { plan, placed } = setup();
    expect(plan.select(PLAN_OPEN_TARGET_ID)).toBe(true);
    expect(plan.isOpen()).toBe(true);
    expect(plan.panel.isVisible()).toBe(true);
    expect(shown(plan, PLAN_OPEN_TARGET_ID)).toBe(false);
    expect(shown(plan, PLAN_CAMERA_TARGET_ID)).toBe(true);
    expect(shown(plan, "wall_plan_inset_frame")).toBe(true);
    expect(placed).toEqual([plan.layout.inset]);
    // Повторное нажатие ничего не меняет и камеру второй раз не двигает.
    plan.setOpen(true);
    expect(placed).toHaveLength(1);
    plan.dispose();
  });

  it("нажатие на вставку и кнопка «КАМЕРА» возвращают камеру во всю стену", () => {
    const { plan, placed } = setup();
    plan.select(PLAN_OPEN_TARGET_ID);
    expect(plan.select(PLAN_CAMERA_TARGET_ID)).toBe(true);
    expect(plan.isOpen()).toBe(false);
    expect(placed.at(-1)).toEqual(plan.layout.camera);
    expect(shown(plan, PLAN_OPEN_TARGET_ID)).toBe(true);
    expect(shown(plan, PLAN_CAMERA_TARGET_ID)).toBe(false);

    plan.select(PLAN_OPEN_TARGET_ID);
    expect(plan.select(mapButtonTargetId("close"))).toBe(true);
    expect(plan.isOpen()).toBe(false);
    expect(placed).toEqual([plan.layout.inset, plan.layout.camera, plan.layout.inset, plan.layout.camera]);
    plan.dispose();
  });

  it("клавиша переключает вид туда и обратно", () => {
    const { plan } = setup();
    plan.toggle();
    expect(plan.isOpen()).toBe(true);
    plan.toggle();
    expect(plan.isOpen()).toBe(false);
    plan.dispose();
  });

  it("рамка вставки шире вставки и стоит между планом и камерой; цель вставки — перед камерой", () => {
    const { plan } = setup();
    const frame = object(plan, "wall_plan_inset_frame");
    const frameSize = (frame.geometry as THREE.PlaneGeometry).parameters;
    expect(frameSize.width).toBeGreaterThan(plan.layout.inset.width);
    expect(frameSize.height).toBeGreaterThan(plan.layout.inset.height);
    expect(frame.position.z).toBeGreaterThan(plan.layout.panel.z);
    expect(frame.position.z).toBeLessThan(plan.layout.inset.z);
    const hit = object(plan, PLAN_CAMERA_TARGET_ID);
    expect(hit.position.z).toBeGreaterThan(plan.layout.inset.z);
    expect(hit.position.x).toBeCloseTo(plan.layout.inset.x, 9);
    expect(hit.position.y).toBeCloseTo(plan.layout.inset.y, 9);
    // Цель вставки не рисуется; вкладка и рамка рисуются после слоёв пола и до пультов.
    expect((hit.material as THREE.Material).visible).toBe(false);
    for (const name of [PLAN_OPEN_TARGET_ID, "wall_plan_inset_frame"]) {
      expect(object(plan, name).renderOrder).toBeGreaterThan(13);
      expect(object(plan, name).renderOrder).toBeLessThan(14);
      expect((object(plan, name).material as THREE.Material).depthTest).toBe(true);
      expect((object(plan, name).material as THREE.Material).depthWrite).toBe(false);
    }
    plan.dispose();
  });

  it("план стоит на месте экрана-стены, этаж — под вставкой камеры", () => {
    const { plan } = setup();
    expect(plan.panel.object.position.x).toBe(plan.layout.panel.x);
    expect(plan.panel.object.position.y).toBe(plan.layout.panel.y);
    expect(plan.panel.object.position.z).toBe(plan.layout.panel.z);
    plan.select(PLAN_OPEN_TARGET_ID);
    // Верх карты этажа в мире ниже нижнего края вставки.
    plan.object.updateWorldMatrix(true, true);
    const map = object(plan, "map_panel_map");
    const corners = map.geometry.getAttribute("position").array as Float32Array;
    const topLocal = Math.max(corners[1], corners[4], corners[7], corners[10]);
    const topWorld = map.localToWorld(new THREE.Vector3(0, topLocal, 0)).y;
    expect(topWorld).toBeLessThan(plan.layout.inset.y - plan.layout.inset.height / 2);
    plan.dispose();
  });

  it("комната, близкая к квадрату, стоит слева от вставки камеры — вставка её не закрывает", () => {
    const { plan } = setup();
    // Карта боевого робота 14.12: 128 × 82 клетки по 5 см.
    plan.panel.setMap(new THREE.Texture(), { minX: -2.1, minY: -1.6, maxX: 4.3, maxY: 2.5 });
    plan.select(PLAN_OPEN_TARGET_ID);
    plan.object.updateWorldMatrix(true, true);
    const map = object(plan, "map_panel_map");
    const corners = map.geometry.getAttribute("position").array as Float32Array;
    const rightLocal = Math.max(corners[0], corners[3], corners[6], corners[9]);
    const topLocal = Math.max(corners[1], corners[4], corners[7], corners[10]);
    const rightWorld = map.localToWorld(new THREE.Vector3(rightLocal, 0, 0)).x;
    const topWorld = map.localToWorld(new THREE.Vector3(0, topLocal, 0)).y;
    // Правый край карты левее левого края вставки; верх карты выше её низа — карта стоит рядом, а не под ней.
    expect(rightWorld).toBeLessThan(plan.layout.inset.x - plan.layout.inset.width / 2);
    expect(topWorld).toBeGreaterThan(plan.layout.inset.y - plan.layout.inset.height / 2);
    plan.dispose();
  });
});

describe("экран-стена: вкладка на экране, ушедшем в вид «глазами робота» (issue #5796)", () => {
  /** Место вкладки в координатах экрана: где она относительно его центра и какого размера. */
  function tabOn(plan: WallPlanHandle, screen: THREE.Object3D): { at: THREE.Vector3; size: THREE.Vector3 } {
    const tab = object(plan, PLAN_OPEN_TARGET_ID);
    screen.updateWorldMatrix(true, false);
    tab.updateWorldMatrix(true, false);
    const local = screen.matrixWorld.clone().invert().multiply(tab.matrixWorld);
    const at = new THREE.Vector3();
    const size = new THREE.Vector3();
    const turn = new THREE.Quaternion();
    local.decompose(at, turn, size);
    expect(Math.abs(turn.w)).toBeCloseTo(1, 9);
    return { at, size };
  }

  it("остаётся в том же углу экрана, а возвращается на стену сама", () => {
    const { plan } = setup();
    const screen = new THREE.Object3D();
    screen.position.set(CENTER.x, CENTER.y, CENTER.z);
    const onWall = tabOn(plan, screen);

    screen.position.set(0, 5.1, -12.9);
    screen.rotation.x = Math.PI / 12;
    screen.scale.setScalar(3.9);
    plan.placeTab(screen);
    const moved = tabOn(plan, screen);
    expect(moved.at.distanceTo(onWall.at)).toBeLessThan(1e-9);
    expect(moved.size.distanceTo(new THREE.Vector3(1, 1, 1))).toBeLessThan(1e-9);

    plan.placeTab(null);
    const tab = object(plan, PLAN_OPEN_TARGET_ID);
    expect(tab.position.toArray()).toEqual([plan.layout.tab.x, plan.layout.tab.y, plan.layout.tab.z]);
    expect(tab.quaternion.toArray()).toEqual([0, 0, 0, 1]);
    expect(tab.scale.toArray()).toEqual([1, 1, 1]);
    plan.dispose();
  });
});

describe("экран-стена: цели луча", () => {
  it("вкладка, вставка, область карты и кнопки плана — все цели регистрируются сразу", () => {
    const { plan } = setup();
    const ids = plan.targets().map((target) => target.id);
    expect(ids.slice(0, 2)).toEqual([PLAN_OPEN_TARGET_ID, PLAN_CAMERA_TARGET_ID]);
    expect(ids).toContain(MAP_AREA_TARGET_ID);
    expect(ids).toContain(mapButtonTargetId("go"));
    expect(ids).toHaveLength(2 + 8);
    expect(new Set(ids).size).toBe(ids.length);
    for (const target of plan.targets()) {
      let node: THREE.Object3D | null = target.object;
      while (node && node !== plan.object) node = node.parent;
      expect(node).toBe(plan.object);
    }
    plan.dispose();
  });

  it("чужую цель не берёт", () => {
    const { plan, placed } = setup();
    expect(plan.select("nav:cancel")).toBe(false);
    expect(plan.select("sup:mode")).toBe(false);
    expect(plan.select("plan:other")).toBe(false);
    expect(plan.isOpen()).toBe(false);
    expect(placed).toHaveLength(0);
    plan.dispose();
  });

  it("точка лучом и «ЕХАТЬ»: цель уходит наружу с курсом сохранённой точки", () => {
    const { plan, goals } = setup();
    plan.select(PLAN_OPEN_TARGET_ID);
    // Без булавки «ЕХАТЬ» ничего не шлёт.
    expect(plan.select(mapButtonTargetId("go"))).toBe(true);
    expect(goals).toHaveLength(0);
    clickMap(plan, CANTEEN);
    // Нажатие на карте разбирает кадр указателя; выбор цели у PointerSystem для неё — пустой.
    expect(plan.select(MAP_AREA_TARGET_ID)).toBe(true);
    expect(goals).toHaveLength(0);
    expect(plan.select(mapButtonTargetId("go"))).toBe(true);
    expect(goals).toEqual([{ x: 6.0, y: -2.2, yaw: -Math.PI / 2, name: "столовая" }]);
    // План после «ЕХАТЬ» остаётся открытым: на нём видно, как робот едет.
    expect(plan.isOpen()).toBe(true);
    plan.dispose();
  });

  it("«ОТМЕНА» при живой цели останавливает робота; при булавке — только снимает её", () => {
    const { plan, cancels } = setup();
    plan.select(PLAN_OPEN_TARGET_ID);
    const nav = { text: "ЕДЕТ 14.4 м", live: true };
    plan.panel.setPlan({ robot: ROBOT, path: [], waypoints: [CANTEEN], goal: { x: 20, y: 0, yaw: 0 }, nav });
    clickMap(plan, { x: 30, y: 1 });
    plan.select(mapButtonTargetId("cancel"));
    expect(cancels()).toBe(0);
    expect(plan.panel.controller.snapshot().candidate).toBeNull();
    plan.select(mapButtonTargetId("cancel"));
    expect(cancels()).toBe(1);
    plan.dispose();
  });

  it("кнопки масштаба — дело плана: наружу ничего не уходит", () => {
    const { plan, goals, cancels, placed } = setup();
    plan.select(PLAN_OPEN_TARGET_ID);
    const whole = plan.panel.controller.snapshot().view!.span;
    expect(plan.select(mapButtonTargetId("zoom_in"))).toBe(true);
    expect(plan.panel.controller.snapshot().view!.span).toBeLessThan(whole);
    expect(goals).toHaveLength(0);
    expect(cancels()).toBe(0);
    expect(placed).toHaveLength(1);
    plan.dispose();
  });

  it("луч на карте ставит булавку, только пока план открыт", () => {
    const { plan } = setup();
    // План закрыт: кадры указателя до него не доходят.
    plan.pointer({ id: MAP_AREA_TARGET_ID, distanceM: 3.9, point: { x: 0, y: 1.5, z: -3.88 }, pressed: true });
    plan.pointer({ id: MAP_AREA_TARGET_ID, distanceM: 3.9, point: { x: 0, y: 1.5, z: -3.88 }, pressed: false });
    expect(plan.panel.controller.snapshot().candidate).toBeNull();
    plan.select(PLAN_OPEN_TARGET_ID);
    clickMap(plan, { x: 30, y: 1 });
    const pin = plan.panel.controller.snapshot().candidate;
    expect(pin?.x).toBeCloseTo(30, 6);
    expect(pin?.y).toBeCloseTo(1, 6);
    plan.dispose();
  });

  it("луч на кнопке или мимо стены — для карты «луча нет»: нажатие там булавку не ставит", () => {
    const { plan } = setup();
    plan.select(PLAN_OPEN_TARGET_ID);
    const onButton: PointerHit = { id: mapButtonTargetId("fit"), distanceM: 3.9, point: { x: 0, y: 1.5, z: -3.88 }, pressed: true };
    plan.pointer(onButton);
    plan.pointer({ ...onButton, pressed: false });
    plan.pointer({ id: null, distanceM: null, point: null, pressed: true });
    plan.pointer({ id: null, distanceM: null, point: null, pressed: false });
    expect(plan.panel.controller.snapshot().candidate).toBeNull();
    plan.dispose();
  });

  it("план закрыли посреди протяжки — она не продолжается при следующем открытии", () => {
    const { plan } = setup();
    plan.select(PLAN_OPEN_TARGET_ID);
    plan.select(mapButtonTargetId("robot"));
    const view = plan.panel.controller.snapshot().view!;
    plan.pointer(hitAt(plan, { x: view.centerX, y: view.centerY }, false));
    plan.pointer(hitAt(plan, { x: view.centerX, y: view.centerY }, true));
    plan.pointer(hitAt(plan, { x: view.centerX + 2, y: view.centerY }, true));
    expect(plan.panel.controller.snapshot().dragging).toBe(true);
    plan.setOpen(false);
    expect(plan.panel.controller.snapshot().dragging).toBe(false);
    plan.setOpen(true);
    const reopened = plan.panel.controller.snapshot().view!;
    // Луч без нажатия карту не тащит.
    plan.pointer(hitAt(plan, { x: reopened.centerX + 3, y: reopened.centerY }, false));
    expect(plan.panel.controller.snapshot().view).toEqual(reopened);
    plan.dispose();
  });

  it("dispose освобождает вкладку, рамку и план", () => {
    const { plan } = setup();
    let disposed = 0;
    for (const name of [PLAN_OPEN_TARGET_ID, "wall_plan_inset_frame", PLAN_CAMERA_TARGET_ID, "map_panel_backing"]) {
      object(plan, name).geometry.addEventListener("dispose", () => (disposed += 1));
    }
    plan.dispose();
    expect(disposed).toBe(4);
  });
});
