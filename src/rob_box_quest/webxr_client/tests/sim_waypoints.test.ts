// Точки навигации в симуляторе клиента (issue #5698): мок отдаёт их тем же событием, что и сервер.

import { describe, it, expect } from "vitest";
import { MockRobot } from "../src/dev/mock_robot";
import { ROBOT_RADIUS_M, createDefaultWorld, isFree } from "../src/dev/sim_world";
import { parseWaypointsEvent } from "../src/nav/waypoints";

describe("симулятор: сохранённые точки", () => {
  it("событие мока разбирается тем же разбором, что и событие сервера", () => {
    const robot = new MockRobot();
    const frame = parseWaypointsEvent(robot.waypointsEvent(1000));
    expect(frame).not.toBeNull();
    expect(frame!.map).toBe("мастерская");
    expect(frame!.points.map((point) => point.name)).toContain("склад");
    expect(frame!.points).toHaveLength(createDefaultWorld().waypoints!.length);
  });

  it("каждая точка мастерской стоит на свободном полу: робот симулятора может туда приехать", () => {
    const world = createDefaultWorld();
    for (const point of world.waypoints ?? []) {
      expect(isFree(world, point.x, point.y, ROBOT_RADIUS_M), point.name).toBe(true);
    }
  });

  it("имена не повторяются: по имени оператор называет место голосом", () => {
    const names = (createDefaultWorld().waypoints ?? []).map((point) => point.name);
    expect(new Set(names).size).toBe(names.length);
  });

  it("помещение без точек отдаёт пустой список и пустое имя карты", () => {
    const world = { ...createDefaultWorld(), waypoints: [] };
    const robot = new MockRobot({ world });
    expect(robot.waypointsEvent(5)).toEqual({ type: "nav_waypoints", map: "", points: [], ts_ms: 5 });
  });
});
