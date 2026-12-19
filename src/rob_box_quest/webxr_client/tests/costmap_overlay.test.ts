// Локальный костмап на полу (issue #5660): палитра и укладка решётки.

import { describe, it, expect } from "vitest";
import * as THREE from "three";
import {
  COSTMAP_Y,
  COST_INSCRIBED,
  COST_LETHAL,
  INSCRIBED_EDGE_RGBA,
  buildCostmapPalette,
  colorizeCostmap,
  createCostmapOverlay
} from "../src/scene/costmap_overlay";
import { MAP_Y } from "../src/scene/floor_overlay";
import { TRAIL_Y } from "../src/scene/nav_overlay";
import { COST_UNKNOWN, type LocalCostmapFrame } from "../src/nav/local_nav_payload";
import { mapToScene } from "../src/nav/nav_frames";

function grid(overrides: Partial<LocalCostmapFrame> = {}): LocalCostmapFrame {
  const width = 4;
  const height = 3;
  return {
    frame: "odom",
    resolution: 0.5,
    width,
    height,
    originX: 10,
    originY: -2,
    cells: new Uint8Array(width * height),
    robot: { x: 11, y: -1, yaw: 0.6 },
    tsMs: 0,
    ...overrides
  };
}

describe("палитра костмапа", () => {
  const palette = buildCostmapPalette();
  const rgba = (cost: number) => [...palette.slice(cost * 4, cost * 4 + 4)];

  it("свободно и неизвестно — прозрачно: слой ничего не затемняет", () => {
    expect(rgba(0)).toEqual([0, 0, 0, 0]);
    expect(rgba(COST_UNKNOWN)).toEqual([0, 0, 0, 0]);
    // Значений 101…254 в костмапе не бывает; на всякий случай они тоже пусты.
    expect(rgba(101)[3]).toBe(0);
    expect(rgba(254)[3]).toBe(0);
  });

  it("препятствие — красное и почти непрозрачное, зона вокруг — оранжевая и слабая", () => {
    const [lr, lg, , la] = rgba(COST_LETHAL);
    const [, ig, , ia] = rgba(COST_INSCRIBED);
    expect(lr).toBeGreaterThan(2 * lg);
    expect(la).toBeGreaterThan(220);
    expect(ig).toBeGreaterThan(lg);
    // Заливка зоны слабая: яркая читается на полу бурым ковром и забивает карту.
    expect(ia).toBeLessThan(la / 4);
  });

  it("раздутие гаснет с ценой и всегда слабее вписанного радиуса", () => {
    for (let cost = 2; cost < COST_INSCRIBED; cost += 1) {
      expect(rgba(cost)[3], `цена ${cost}`).toBeGreaterThanOrEqual(rgba(cost - 1)[3]);
    }
    expect(rgba(1)[3]).toBeGreaterThan(0);
    expect(rgba(COST_INSCRIBED - 1)[3]).toBeLessThan(rgba(COST_INSCRIBED)[3]);
  });

  it("клетки раскрашиваются по палитре", () => {
    const out = new Uint8Array(3 * 4);
    colorizeCostmap(new Uint8Array([0, COST_LETHAL, COST_UNKNOWN]), 3, 1, out, palette);
    expect([...out.slice(0, 4)]).toEqual([0, 0, 0, 0]);
    expect([...out.slice(4, 8)]).toEqual(rgba(COST_LETHAL));
    expect([...out.slice(8, 12)]).toEqual([0, 0, 0, 0]);
  });

  it("граница зоны «центр робота нельзя» ярче её заливки; край окна — не граница", () => {
    const I = COST_INSCRIBED;
    const L = COST_LETHAL;
    // Строка 0 — нижняя. Зона 99 вокруг препятствия, справа от неё раздутие и свободно.
    const cells = new Uint8Array([
      I, I, I, 60, 0,
      I, L, I, 60, 0,
      I, I, I, 60, 0
    ]);
    const out = new Uint8Array(cells.length * 4);
    colorizeCostmap(cells, 5, 3, out, palette);
    const at = (col: number, row: number) => [...out.slice((row * 5 + col) * 4, (row * 5 + col) * 4 + 4)];
    // Правый столбец зоны граничит с раздутием — это линия.
    for (const row of [0, 1, 2]) expect(at(2, row), `строка ${row}`).toEqual([...INSCRIBED_EDGE_RGBA]);
    // Левый столбец упирается в край окна: зона там обрезана, линии нет.
    for (const row of [0, 1, 2]) expect(at(0, row), `строка ${row}`).toEqual(rgba(I));
    expect(at(1, 0)).toEqual(rgba(I));
    expect(at(1, 1)).toEqual(rgba(L));
    expect(at(3, 1)).toEqual(rgba(60));
    expect(INSCRIBED_EDGE_RGBA[3]).toBeGreaterThan(4 * rgba(I)[3]);
  });
});

describe("укладка костмапа на пол", () => {
  const mesh = (overlay: ReturnType<typeof createCostmapOverlay>) => overlay.object.children[0] as THREE.Mesh;

  /** Где в сцене лежит центр клетки (col, row) текстуры. */
  function cellInScene(overlay: ReturnType<typeof createCostmapOverlay>, frame: LocalCostmapFrame, col: number, row: number) {
    overlay.object.updateMatrixWorld(true);
    // PlaneGeometry(1, 1): uv (0, 0) — угол (−0.5, −0.5); строка 0 данных — v = 0.
    const local = new THREE.Vector3((col + 0.5) / frame.width - 0.5, (row + 0.5) / frame.height - 0.5, 0);
    return local.applyMatrix4(mesh(overlay).matrixWorld);
  }

  it("до первой решётки слой не виден, но заглушка стоит в сцене", () => {
    const overlay = createCostmapOverlay();
    expect(overlay.isVisible()).toBe(false);
    expect(mesh(overlay).visible).toBe(true);
    const map = (mesh(overlay).material as THREE.MeshBasicMaterial).map!;
    expect([map.image.width, map.image.height]).toEqual([1, 1]);
    overlay.dispose();
  });

  it("клетка решётки ложится туда же, куда её кладёт nav_frames, — без переворота строк", () => {
    const overlay = createCostmapOverlay();
    const frame = grid();
    overlay.setGrid(frame);
    overlay.place(frame.robot);
    expect(overlay.isVisible()).toBe(true);
    const map = (mesh(overlay).material as THREE.MeshBasicMaterial).map!;
    expect(map.flipY).toBe(false);
    for (const [col, row] of [
      [0, 0],
      [3, 0],
      [0, 2],
      [2, 1]
    ]) {
      const center = {
        x: frame.originX + (col + 0.5) * frame.resolution,
        y: frame.originY + (row + 0.5) * frame.resolution
      };
      const expected = mapToScene(frame.robot!, center);
      const actual = cellInScene(overlay, frame, col, row);
      expect(actual.x, `клетка ${col},${row}: x`).toBeCloseTo(expected.x, 6);
      expect(actual.z, `клетка ${col},${row}: z`).toBeCloseTo(expected.z, 6);
      expect(actual.y).toBeCloseTo(COSTMAP_Y, 6);
    }
    overlay.dispose();
  });

  it("робот сдвинулся в кадре решётки — слой уезжает назад, решётка та же", () => {
    const overlay = createCostmapOverlay();
    const frame = grid({ robot: { x: 11, y: -1, yaw: 0 } });
    overlay.setGrid(frame);
    overlay.place({ x: 11, y: -1, yaw: 0 });
    const before = cellInScene(overlay, frame, 0, 0).clone();
    // Робот проехал 0,4 м вперёд (по +x кадра): клетка отъехала на 0,4 м назад (+Z сцены).
    overlay.place({ x: 11.4, y: -1, yaw: 0 });
    const after = cellInScene(overlay, frame, 0, 0);
    expect(after.z - before.z).toBeCloseTo(0.4, 6);
    expect(after.x - before.x).toBeCloseTo(0, 6);
    overlay.dispose();
  });

  it("текстура повторяет размер решётки и раскрашена", () => {
    const overlay = createCostmapOverlay();
    const cells = new Uint8Array(12);
    cells[5] = COST_LETHAL;
    overlay.setGrid(grid({ cells }));
    const map = (mesh(overlay).material as THREE.MeshBasicMaterial).map as THREE.DataTexture;
    expect([map.image.width, map.image.height]).toEqual([4, 3]);
    const data = map.image.data as Uint8Array;
    expect(data[5 * 4 + 3]).toBeGreaterThan(220);
    expect(data[4 * 4 + 3]).toBe(0);
    // Следующий кадр того же размера перекрашивает ту же текстуру.
    overlay.setGrid(grid({ cells: new Uint8Array(12) }));
    expect((mesh(overlay).material as THREE.MeshBasicMaterial).map).toBe(map);
    expect(data[5 * 4 + 3]).toBe(0);
    overlay.dispose();
  });

  it("решётка другого размера — новая текстура", () => {
    const overlay = createCostmapOverlay();
    overlay.setGrid(grid());
    const first = (mesh(overlay).material as THREE.MeshBasicMaterial).map!;
    overlay.setGrid(grid({ width: 2, height: 2, cells: new Uint8Array(4) }));
    const second = (mesh(overlay).material as THREE.MeshBasicMaterial).map!;
    expect(second).not.toBe(first);
    expect([second.image.width, second.image.height]).toEqual([2, 2]);
    overlay.dispose();
  });

  it("позы нет — слой спрятан", () => {
    const overlay = createCostmapOverlay();
    const frame = grid();
    overlay.setGrid(frame);
    overlay.place(frame.robot);
    overlay.place(null);
    expect(overlay.isVisible()).toBe(false);
    expect(mesh(overlay).visible).toBe(false);
    overlay.dispose();
  });

  it("лежит над картой и под следом робота", () => {
    expect(COSTMAP_Y).toBeGreaterThan(MAP_Y);
    expect(COSTMAP_Y).toBeLessThan(TRAIL_Y);
  });
});
