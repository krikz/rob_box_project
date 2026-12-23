// Слои местной навигации симулятора (issue #5660): костмап из скана и
// траектория контроллера — те же числа, что у Nav2 на роботе.

import { describe, it, expect } from "vitest";
import {
  INFLATION_RADIUS_M,
  INSCRIBED_RADIUS_M,
  LOCAL_COSTMAP_RESOLUTION_M,
  LOCAL_PLAN_HORIZON_S,
  SIM_ODOM_IN_MAP,
  inflationCost,
  mapPoseToOdom,
  odomPointToMap,
  simLocalCostmap,
  simLocalPlan
} from "../src/dev/sim_local_nav";
import type { SimScan } from "../src/dev/sim_world";
import { LIDAR_OFFSET_Z_M } from "../src/scene/lidar_payload";

/** Скан из одного луча: препятствие прямо по носу в `ahead` метрах от центра робота (лидар стоит позади него). */
function oneRayScan(ahead: number): SimScan {
  return {
    angleMin: 0,
    angleMax: 0,
    angleIncrement: 0,
    rangeMin: 0.15,
    rangeMax: 12,
    scanTime: 0.1,
    ranges: new Float32Array([ahead + LIDAR_OFFSET_Z_M]),
    intensities: new Float32Array([47])
  };
}

describe("кадр odom симулятора", () => {
  it("не совпадает с map: начало сдвинуто и повёрнуто", () => {
    expect(Math.hypot(SIM_ODOM_IN_MAP.x, SIM_ODOM_IN_MAP.y)).toBeGreaterThan(0.5);
    expect(Math.abs(SIM_ODOM_IN_MAP.yaw)).toBeGreaterThan(0.1);
  });

  it("поза в odom возвращается в map той же точкой", () => {
    const inMap = { x: 4.2, y: -1.3, yaw: 1.1 };
    const inOdom = mapPoseToOdom(inMap);
    const back = odomPointToMap(inOdom);
    expect(back.x).toBeCloseTo(inMap.x, 9);
    expect(back.y).toBeCloseTo(inMap.y, 9);
    expect(inOdom.yaw).toBeCloseTo(inMap.yaw - SIM_ODOM_IN_MAP.yaw, 9);
  });
});

describe("цена раздутия", () => {
  it("препятствие 100, вписанный радиус 99, дальше спад, за радиусом раздутия 0", () => {
    expect(inflationCost(0)).toBe(100);
    expect(inflationCost(INSCRIBED_RADIUS_M - 0.01)).toBe(99);
    const near = inflationCost(INSCRIBED_RADIUS_M + 0.02);
    const far = inflationCost(INFLATION_RADIUS_M - 0.01);
    expect(near).toBeLessThan(99);
    expect(near).toBeGreaterThan(far);
    expect(far).toBeGreaterThan(0);
    expect(inflationCost(INFLATION_RADIUS_M + 0.01)).toBe(0);
  });

  it("на краю раздутия цена около 47 — как у Nav2 с cost_scaling_factor 3.0", () => {
    expect(inflationCost(INFLATION_RADIUS_M)).toBeGreaterThanOrEqual(45);
    expect(inflationCost(INFLATION_RADIUS_M)).toBeLessThanOrEqual(49);
  });
});

describe("локальный костмап из скана", () => {
  const pose = { x: 7.31, y: -2.48, yaw: 0 };

  it("окно 5×5 м, 100×100 клеток, угол привязан к сетке и робот в центре", () => {
    const grid = simLocalCostmap(pose, oneRayScan(1));
    expect([grid.width, grid.height]).toEqual([100, 100]);
    expect(grid.cells).toHaveLength(10_000);
    expect(grid.originX / LOCAL_COSTMAP_RESOLUTION_M).toBeCloseTo(Math.round(grid.originX / LOCAL_COSTMAP_RESOLUTION_M), 6);
    expect(Math.abs(grid.originX + 2.5 - pose.x)).toBeLessThanOrEqual(LOCAL_COSTMAP_RESOLUTION_M);
    expect(Math.abs(grid.originY + 2.5 - pose.y)).toBeLessThanOrEqual(LOCAL_COSTMAP_RESOLUTION_M);
  });

  it("препятствие в метре перед роботом: клетка 100, вокруг 99, дальше спад, у робота чисто", () => {
    const grid = simLocalCostmap(pose, oneRayScan(1));
    const at = (x: number, y: number) =>
      grid.cells[
        Math.floor((y - grid.originY) / grid.resolution) * grid.width + Math.floor((x - grid.originX) / grid.resolution)
      ];
    expect(at(pose.x + 1, pose.y)).toBe(100);
    expect(at(pose.x + 1 - 0.2, pose.y)).toBe(99);
    const halo = at(pose.x + 1 - 0.45, pose.y);
    expect(halo).toBeGreaterThan(0);
    expect(halo).toBeLessThan(99);
    expect(at(pose.x, pose.y)).toBe(0);
    expect(at(pose.x - 1, pose.y)).toBe(0);
  });

  it("дальше 2,5 м препятствие в костмап не попадает", () => {
    const grid = simLocalCostmap(pose, oneRayScan(2.6));
    expect(grid.cells.some((c) => c > 0)).toBe(false);
  });

  it("луч считается от курса робота", () => {
    const turned = { ...pose, yaw: Math.PI / 2 };
    const grid = simLocalCostmap(turned, oneRayScan(1));
    const row = Math.floor((pose.y + 1 - grid.originY) / grid.resolution);
    const col = Math.floor((pose.x - grid.originX) / grid.resolution);
    expect(grid.cells[row * grid.width + col]).toBe(100);
  });
});

describe("траектория контроллера", () => {
  it("стоящий робот траектории не даёт", () => {
    expect(simLocalPlan({ x: 0, y: 0, yaw: 0 }, 0, 0)).toEqual([]);
  });

  it("прямо: полторы секунды хода от позы робота", () => {
    const plan = simLocalPlan({ x: 1, y: 2, yaw: 0 }, 0.3, 0);
    expect(plan[0]).toEqual({ x: 1, y: 2 });
    const last = plan.at(-1)!;
    expect(last.x).toBeCloseTo(1 + 0.3 * LOCAL_PLAN_HORIZON_S, 6);
    expect(last.y).toBeCloseTo(2, 6);
  });

  it("с поворотом влево траектория уходит влево", () => {
    const plan = simLocalPlan({ x: 0, y: 0, yaw: 0 }, 0.3, 0.8);
    expect(plan.at(-1)!.y).toBeGreaterThan(0.1);
  });
});
