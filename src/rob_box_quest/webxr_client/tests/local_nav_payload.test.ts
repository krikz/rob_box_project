// Кадры местной навигации (issue #5660): costmap_local и nav_local_path.
// Байты собирает энкодер симулятора — зеркало серверного
// (rob_box_quest/streams/local_nav.py), разбирает НАСТОЯЩИЙ парсер клиента.

import { describe, it, expect } from "vitest";
import { encodeCostmapLocal, encodeLocalPath } from "../src/dev/sim_encoders";
import { COSTMAP_MAX_SIDE, COST_UNKNOWN, parseLocalCostmap, parseLocalPath } from "../src/nav/local_nav_payload";
import { encodeMsgpackMap } from "../src/wire/msgpack";

const POSE = { x: 3.25, y: -1.5, yaw: 0.75 };

function costmap(overrides: Partial<Parameters<typeof encodeCostmapLocal>[0]> = {}) {
  const cells = new Uint8Array(6);
  cells.set([0, 40, 99, 100, COST_UNKNOWN, 0]);
  return encodeCostmapLocal({
    frame: "odom",
    resolution: 0.05,
    width: 3,
    height: 2,
    originX: 0.75,
    originY: -4,
    cells,
    robot: POSE,
    tsMs: 1234,
    ...overrides
  });
}

describe("costmap_local", () => {
  it("кадр читается: решётка, угол, клетки и поза робота в том же кадре", () => {
    const frame = parseLocalCostmap(costmap())!;
    expect(frame.frame).toBe("odom");
    expect(frame.resolution).toBeCloseTo(0.05, 9);
    expect([frame.width, frame.height]).toEqual([3, 2]);
    expect([frame.originX, frame.originY]).toEqual([0.75, -4]);
    expect([...frame.cells]).toEqual([0, 40, 99, 100, COST_UNKNOWN, 0]);
    expect(frame.robot).toEqual(POSE);
    expect(frame.tsMs).toBe(1234);
  });

  it("позы нет (одометрия в другом кадре) — кадр цел, поза null", () => {
    const frame = parseLocalCostmap(costmap({ robot: null }))!;
    expect(frame.robot).toBeNull();
    expect(frame.cells).toHaveLength(6);
  });

  it("клеток не столько, сколько в решётке, — кадр битый", () => {
    expect(parseLocalCostmap(costmap({ width: 4 }))).toBeNull();
    expect(parseLocalCostmap(costmap({ cells: new Uint8Array(5) }))).toBeNull();
  });

  it("решётка больше локального костмапа, нулевая клетка, пустой кадр — не рисуем", () => {
    const big = COSTMAP_MAX_SIDE + 1;
    expect(parseLocalCostmap(costmap({ width: big, height: 1, cells: new Uint8Array(big) }))).toBeNull();
    expect(parseLocalCostmap(costmap({ resolution: 0 }))).toBeNull();
    expect(parseLocalCostmap(costmap({ frame: "" }))).toBeNull();
    expect(parseLocalCostmap(new Uint8Array([0xc0]))).toBeNull();
  });
});

describe("nav_local_path", () => {
  const points = [
    { x: 1, y: 2 },
    { x: 1.5, y: 2.25 },
    { x: 2, y: 3 }
  ];

  it("кадр читается: точки float32 и поза робота", () => {
    const frame = parseLocalPath(encodeLocalPath({ frame: "odom", points, robot: POSE, tsMs: 77 }))!;
    expect(frame.frame).toBe("odom");
    expect(frame.points).toEqual(points);
    expect(frame.robot).toEqual(POSE);
    expect(frame.tsMs).toBe(77);
  });

  it("одна точка — не траектория", () => {
    expect(parseLocalPath(encodeLocalPath({ frame: "odom", points: points.slice(0, 1), robot: POSE, tsMs: 1 }))).toBeNull();
  });

  it("длина xy не сходится с n — кадр битый", () => {
    const broken = encodeMsgpackMap({ frame: "odom", n: 3, xy: new Uint8Array(16), rx: 0, ry: 0, ryaw: 0, ts_ms: 1 });
    expect(parseLocalPath(broken)).toBeNull();
  });

  it("поза неполная — считается, что её нет", () => {
    const partial = encodeMsgpackMap({
      frame: "odom",
      n: 2,
      xy: new Uint8Array(16),
      rx: 1,
      ry: null,
      ryaw: 0.5,
      ts_ms: 1
    });
    expect(parseLocalPath(partial)!.robot).toBeNull();
  });
});
