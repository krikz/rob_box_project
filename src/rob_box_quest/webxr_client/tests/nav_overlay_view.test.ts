// Слои навигации в виде «глазами робота» (issue #5796): размеры растут с полом, путь и цель — поверх экрана-окна.

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import { PLAIN_VIEW, applyView, toView } from "../src/nav/world_view";
import { createCostmapOverlay } from "../src/scene/costmap_overlay";
import { GOAL_Y, PATH_Y, createNavOverlay, orderOverWindow, type NavOverlayHandle } from "../src/scene/nav_overlay";
import { robotEyesView } from "../src/scene/robot_eyes";
import { WALL_SCREEN_LEVEL_STEP, WALL_SCREEN_RENDER_ORDER } from "../src/scene/wing_render_order";

// jsdom без npm-пакета canvas: getContext не реализован и шумит в stderr.
beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

const EYES = robotEyesView(1.6);
/** Вкладка «ПЛАН ЭТАЖА» на экране (wall_plan.ts). */
const PLAN_TAB = 13.5;
/** Уровней у экрана-стены со всем дочерним: видео, глубина, рамки, подписи, кнопки, карточка. */
const SCREEN_LEVELS = 6;
const SCREEN_TOP = WALL_SCREEN_RENDER_ORDER + (SCREEN_LEVELS - 1) * WALL_SCREEN_LEVEL_STEP;

function visibleMeshes(overlay: NavOverlayHandle): THREE.Mesh[] {
  const out: THREE.Mesh[] = [];
  overlay.object.traverseVisible((object) => {
    if (object instanceof THREE.Mesh) out.push(object);
  });
  return out;
}

/** Ширина ленты вдоль −Z и её высота над полом. */
function ribbon(mesh: THREE.Mesh): { width: number; y: number } {
  const position = mesh.geometry.getAttribute("position");
  return { width: Math.abs(position.getX(0) - position.getX(1)), y: position.getY(0) };
}

describe("порядок поверх окна", () => {
  it("выше картинки камеры со всеми её рамками, ниже вкладки плана; между собой — как на полу", () => {
    const floorOrders = [7, 8, 8.5, 9, 10];
    const lifted = floorOrders.map(orderOverWindow);
    for (const order of lifted) {
      expect(order).toBeGreaterThan(SCREEN_TOP);
      expect(order).toBeLessThan(PLAN_TAB);
    }
    expect([...lifted].sort((a, b) => a - b)).toEqual(lifted);
  });

  it("поверх окна — путь, траектория, цель и прицел; в обычном виде порядок прежний", () => {
    const overlay = createNavOverlay();
    const line = [{ x: 0, z: 0 }, { x: 0, z: -4 }];
    const draw = (): number[] => {
      overlay.setPath(line);
      overlay.setLocalPath(line);
      overlay.setGoal({ point: { x: 0, z: -4 }, rotY: 0.5 });
      overlay.setPreview({ point: { x: 1, z: -4 }, rotY: 0 });
      overlay.setReticle({ x: 1, z: -3 });
      return visibleMeshes(overlay)
        .filter((mesh) => mesh.parent?.name !== "costmap_overlay")
        .map((mesh) => mesh.renderOrder);
    };
    const plain = draw();
    expect(plain).toEqual([7, 8, 8.5, 9, 9, 9, 9, 9, 9, 10]);
    overlay.setView(EYES);
    expect(draw()).toEqual(plain.map(orderOverWindow));
    overlay.setView(PLAIN_VIEW);
    expect(draw()).toEqual(plain);
    overlay.dispose();
  });

  it("след, костмап и подписи точек остаются под экраном: поверх видео они мешали его смотреть (#5767)", () => {
    const overlay = createNavOverlay();
    overlay.setView(EYES);
    overlay.setTrail([
      { x: 0, z: 0, freshness: 1 },
      { x: 0, z: 1, freshness: 0.5 }
    ]);
    overlay.waypoints.set([{ name: "кухня", point: { x: 0, z: -5 } }]);
    const below = visibleMeshes(overlay);
    expect(below.length).toBeGreaterThan(0);
    for (const mesh of below) expect(mesh.renderOrder, mesh.name).toBeLessThan(WALL_SCREEN_RENDER_ORDER);
    overlay.dispose();
  });
});

describe("размеры на увеличенном полу", () => {
  it("лента пути шире во столько же раз, во сколько больше пол, и ближе к нему", () => {
    const overlay = createNavOverlay();
    const path = [{ x: 0, z: 0 }, { x: 0, z: -2 }];
    overlay.setPath(path);
    const core = visibleMeshes(overlay).find((mesh) => mesh.renderOrder === 8)!;
    const plain = ribbon(core);
    expect(plain.y).toBeCloseTo(PATH_Y, 6);

    overlay.setView(EYES);
    overlay.setPath(path.map((p) => toView(EYES, p)));
    const eyes = ribbon(core);
    expect(eyes.width).toBeCloseTo(plain.width * EYES.scale, 5);
    expect(eyes.y).toBeCloseTo(PATH_Y / EYES.scale, 6);
    overlay.dispose();
  });

  it("пин цели растёт вместе с полом, а кольцо остаётся на высоте слоя", () => {
    const overlay = createNavOverlay();
    overlay.setView(EYES);
    const point = toView(EYES, { x: 0.5, z: -3 });
    overlay.setGoal({ point, rotY: 0.8 });
    overlay.object.updateMatrixWorld(true);
    const ring = visibleMeshes(overlay).find((mesh) => mesh.geometry instanceof THREE.RingGeometry)!;
    const at = ring.getWorldPosition(new THREE.Vector3());
    expect(at.x).toBeCloseTo(point.x, 9);
    expect(at.z).toBeCloseTo(point.z, 9);
    expect(at.y).toBeCloseTo(GOAL_Y / EYES.scale, 9);
    expect(ring.getWorldScale(new THREE.Vector3()).x).toBeCloseTo(EYES.scale, 9);
    expect(ring.parent!.rotation.y).toBeCloseTo(0.8, 12);
    overlay.dispose();
  });

  it("костмап лежит там же, где карта под ним", () => {
    const overlay = createNavOverlay();
    overlay.setView(EYES);
    const expected = createCostmapOverlay();
    applyView(expected.object, EYES);
    expect(overlay.costmap.object.scale.toArray()).toEqual(expected.object.scale.toArray());
    expect(overlay.costmap.object.position.toArray()).toEqual(expected.object.position.toArray());
    overlay.dispose();
    expected.dispose();
  });
});
