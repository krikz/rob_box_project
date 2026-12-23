// Перевод «пол робота ↔ пол сцены» для вида «глазами робота» (issue #5796).

import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { rayFloorHit } from "../src/nav/nav_goal_gesture";
import { PLAIN_VIEW, applyView, fromView, rayFromView, toView, type WorldView } from "../src/nav/world_view";

/** Пол в три раза больше, под оператором — точка в 11 см позади центра робота. */
const EYES: WorldView = { scale: 3, center: { x: 0, z: 0.11 } };
const POINTS = [
  { x: 0, z: 0 },
  { x: 0, z: 0.11 },
  { x: -1.2, z: -3.4 },
  { x: 2.5, z: 1.7 }
];

describe("пол робота ↔ пол сцены", () => {
  it("туда и обратно — та же точка, в любом виде", () => {
    for (const view of [PLAIN_VIEW, EYES]) {
      for (const point of POINTS) {
        const back = fromView(view, toView(view, point));
        expect(back.x).toBeCloseTo(point.x, 12);
        expect(back.z).toBeCloseTo(point.z, 12);
      }
    }
  });

  it("обычный вид ничего не меняет", () => {
    for (const point of POINTS) expect(toView(PLAIN_VIEW, point)).toEqual(point);
  });

  it("под оператором остаётся точка под камерой, остальное расходится от неё в `scale` раз", () => {
    expect(toView(EYES, EYES.center)).toEqual({ x: 0, z: 0 });
    const far = toView(EYES, { x: 1, z: 0.11 - 2 });
    expect(far.x).toBeCloseTo(3, 12);
    expect(far.z).toBeCloseTo(-6, 12);
  });
});

describe("луч оператора → луч в метрах робота", () => {
  // Глаз, правая рука, голова в стороне от центра мостика.
  const ORIGINS = [
    { x: 0, y: 1.6, z: 0 },
    { x: 0.25, y: 1.1, z: -0.3 },
    { x: -0.6, y: 1.45, z: 0.4 }
  ];

  it("светит в ту же точку пола, что и на сцене", () => {
    for (const origin of ORIGINS) {
      for (const target of [{ x: 0.4, z: -5 }, { x: -3, z: -11 }, { x: 1, z: 2 }]) {
        const ray = { origin, direction: { x: target.x - origin.x, y: -origin.y, z: target.z - origin.z } };
        const hit = rayFloorHit(rayFromView(EYES, ray))!;
        const expected = fromView(EYES, target);
        expect(hit.x).toBeCloseTo(expected.x, 9);
        expect(hit.z).toBeCloseTo(expected.z, 9);
      }
    }
  });

  it("направление и курок — те же: меняется только начало", () => {
    const ray = { origin: ORIGINS[1], direction: { x: 0.2, y: -0.4, z: -0.9 }, pressed: true };
    const own = rayFromView(EYES, ray);
    expect(own.direction).toEqual(ray.direction);
    expect(own.pressed).toBe(true);
    expect(own.origin.y).toBeCloseTo(ray.origin.y / EYES.scale, 12);
  });

  it("в обычном виде луч тот же", () => {
    const ray = { origin: ORIGINS[0], direction: { x: 0, y: -1.6, z: -2 } };
    expect(rayFromView(PLAIN_VIEW, ray)).toEqual(ray);
  });
});

describe("группа, построенная в метрах робота, на увеличенном полу", () => {
  it("повёрнутая карта: каждая её точка — там же, где её кладёт toView; высота слоя меньше в `scale` раз", () => {
    const group = new THREE.Group();
    group.rotation.y = 0.7;
    const mark = new THREE.Object3D();
    mark.position.set(1.3, 0.05, -2.1);
    group.add(mark);
    group.updateMatrixWorld(true);
    const plain = mark.getWorldPosition(new THREE.Vector3());

    applyView(group, EYES);
    group.updateMatrixWorld(true);
    const seen = mark.getWorldPosition(new THREE.Vector3());
    const expected = toView(EYES, plain);
    expect(seen.x).toBeCloseTo(expected.x, 9);
    expect(seen.z).toBeCloseTo(expected.z, 9);
    expect(seen.y).toBeCloseTo(0.05 / EYES.scale, 9);

    applyView(group, PLAIN_VIEW);
    group.updateMatrixWorld(true);
    expect(mark.getWorldPosition(new THREE.Vector3()).distanceTo(plain)).toBeCloseTo(0, 12);
  });
});
