// Сохранённые точки навигации (issue #5698): разбор события nav_waypoints.

import { describe, it, expect } from "vitest";
import { parseWaypointsEvent } from "../src/nav/waypoints";

describe("nav_waypoints: разбор события", () => {
  it("годное событие → точки в map с именами", () => {
    const frame = parseWaypointsEvent({
      type: "nav_waypoints",
      map: "этаж полный",
      points: [
        { name: "холл", x: 0.75, y: 0.28, yaw: 2.62 },
        { name: "аудитория 101", x: 13.98, y: 0.08, yaw: -0.01 }
      ],
      ts_ms: 1
    });
    expect(frame).toEqual({
      map: "этаж полный",
      points: [
        { name: "холл", x: 0.75, y: 0.28, yaw: 2.62 },
        { name: "аудитория 101", x: 13.98, y: 0.08, yaw: -0.01 }
      ]
    });
  });

  it("пустой список — это ответ «меток нет», а не ошибка", () => {
    expect(parseWaypointsEvent({ type: "nav_waypoints", map: "", points: [] })).toEqual({ map: "", points: [] });
  });

  it("чужое событие и событие без списка — null", () => {
    expect(parseWaypointsEvent({ type: "nav_status", points: [] })).toBeNull();
    expect(parseWaypointsEvent({ type: "nav_waypoints", points: "холл" })).toBeNull();
    expect(parseWaypointsEvent(null)).toBeNull();
  });

  it("точка без имени или координат пропускается, остальные остаются; курса нет — ноль", () => {
    const frame = parseWaypointsEvent({
      type: "nav_waypoints",
      points: [
        { name: "  вход ", x: 1, y: 2 },
        { name: "", x: 1, y: 2 },
        { name: "без координат" },
        { name: "не число", x: "1", y: 2 },
        { name: "бесконечность", x: Infinity, y: 0 },
        null
      ]
    });
    expect(frame).toEqual({ map: "", points: [{ name: "вход", x: 1, y: 2, yaw: 0 }] });
  });
});
