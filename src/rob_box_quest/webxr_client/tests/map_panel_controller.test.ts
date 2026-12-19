// Панель «КАРТА» (issue #5766): раскладка и поведение — луч на карте, кнопки, подсказка.

import { describe, it, expect } from "vitest";
import {
  MapPanelController,
  formatDistance,
  mapPanelHint,
  type MapWaypoint
} from "../src/nav/map_panel_controller";
import {
  MAP_BUTTON_DMM,
  MAP_BUTTONS_LEFT,
  MAP_BUTTONS_RIGHT,
  MAP_TEXT_DMM,
  layoutMapPanel,
  minPanelWidth
} from "../src/nav/map_panel_layout";
import {
  ROBOT_SPAN_M,
  ZOOM_STEP,
  fitView,
  mapToPanel,
  panelToMap,
  type MapRect,
  type PanelPoint,
  type PanelSize
} from "../src/nav/map_panel_view";
import { CONSOLE_DISTANCE_M, dmm } from "../src/scene/console_layout";

// Экран-стена мостика: 4,8 × 2,7 м в 3,9 м от глаз.
const WALL: PanelSize = { width: 4.8, height: 2.7 };
const WALL_DISTANCE_M = 3.9;
const FLOOR: MapRect = { minX: -3.2, minY: -8.1, maxX: 57.85, maxY: 8.05 };
const WAYPOINTS: MapWaypoint[] = [
  { name: "холл", x: 0, y: 0, yaw: 0 },
  { name: "аудитория 101", x: 5.6, y: 2.1, yaw: Math.PI / 2 },
  { name: "столовая", x: 6.0, y: -2.2, yaw: -Math.PI / 2 },
  { name: "деканат", x: 15.1, y: -2.1, yaw: -Math.PI / 2 }
];

// ────────────────────────── раскладка ──────────────────────────

describe("layoutMapPanel", () => {
  const layout = layoutMapPanel(WALL, WALL_DISTANCE_M);

  it("buttons are ray targets of at least 64 dmm and the text is at least 20 dmm", () => {
    for (const button of layout.buttons) {
      expect(dmm(button.rect.height, WALL_DISTANCE_M)).toBeGreaterThanOrEqual(64 - 1e-9);
      expect(dmm(button.rect.width, WALL_DISTANCE_M)).toBeGreaterThanOrEqual(64 - 1e-9);
    }
    expect(dmm(layout.textHeight, WALL_DISTANCE_M)).toBeGreaterThanOrEqual(20);
    expect(MAP_BUTTON_DMM).toBe(64);
    expect(MAP_TEXT_DMM).toBeGreaterThanOrEqual(20);
  });

  it("zoom is on the left, actions are on the right, nothing overlaps and everything is on the panel", () => {
    const ids = layout.buttons.map((button) => button.id);
    expect(ids).toEqual([...MAP_BUTTONS_LEFT, ...MAP_BUTTONS_RIGHT]);
    const edges = layout.buttons.map((button) => ({
      id: button.id,
      left: button.rect.x - button.rect.width / 2,
      right: button.rect.x + button.rect.width / 2
    }));
    for (let i = 1; i < edges.length; i += 1) {
      expect(edges[i].left).toBeGreaterThan(edges[i - 1].right);
    }
    expect(edges[0].left).toBeGreaterThan(-WALL.width / 2);
    expect(edges[edges.length - 1].right).toBeLessThan(WALL.width / 2);
    // «ЕХАТЬ» отделена от масштаба свободным местом: случайно её вместо «РОБОТ» не нажать.
    const robot = edges.find((edge) => edge.id === "robot")!;
    const go = edges.find((edge) => edge.id === "go")!;
    expect(go.left - robot.right).toBeGreaterThan(layout.buttons[0].rect.height);
  });

  it("the map, the hint and the buttons stack top to bottom without overlap and fill the panel", () => {
    const top = (rect: { y: number; height: number }): number => rect.y + rect.height / 2;
    const bottom = (rect: { y: number; height: number }): number => rect.y - rect.height / 2;
    expect(top(layout.map)).toBeLessThan(WALL.height / 2);
    expect(bottom(layout.map)).toBeGreaterThan(top(layout.hint));
    expect(bottom(layout.hint)).toBeGreaterThan(top(layout.bar));
    expect(bottom(layout.bar)).toBeGreaterThan(-WALL.height / 2);
    // Карте достаётся почти вся панель.
    expect(layout.map.height / WALL.height).toBeGreaterThan(0.8);
    expect(layout.map.width / WALL.width).toBeGreaterThan(0.97);
  });

  it("fits the wall screen and a console-sized panel; says when a panel is too narrow", () => {
    expect(minPanelWidth(WALL_DISTANCE_M)).toBeLessThan(WALL.width);
    // Пульт в 1,2 м от глаз: тот же ряд кнопок занимает 1,26 м.
    expect(minPanelWidth(CONSOLE_DISTANCE_M)).toBeCloseTo((minPanelWidth(WALL_DISTANCE_M) * CONSOLE_DISTANCE_M) / WALL_DISTANCE_M, 9);
    expect(minPanelWidth(CONSOLE_DISTANCE_M)).toBeGreaterThan(1.0);
  });
});

// ────────────────────────── поведение ──────────────────────────

const AREA: PanelSize = { width: layoutMapPanel(WALL, WALL_DISTANCE_M).map.width, height: layoutMapPanel(WALL, WALL_DISTANCE_M).map.height };
const REACH_M = (32 * WALL_DISTANCE_M) / 1000;
const SLOP_M = (12 * WALL_DISTANCE_M) / 1000;

function make(): MapPanelController {
  const controller = new MapPanelController({ size: AREA, reachM: REACH_M, dragSlopM: SLOP_M });
  controller.setMapRect(FLOOR);
  controller.setRobot({ x: 0.2, y: -0.1, yaw: 0 });
  controller.setWaypoints(WAYPOINTS);
  return controller;
}

/** Где на панели сейчас лежит точка карты. */
function at(controller: MapPanelController, x: number, y: number): PanelPoint {
  return mapToPanel(controller.snapshot().view!, AREA, { x, y });
}

/** Щелчок: нажал и отпустил в одной точке. */
function click(controller: MapPanelController, point: PanelPoint): void {
  controller.pointer(point, false);
  controller.pointer(point, true);
  controller.pointer(point, false);
}

describe("MapPanelController — карта", () => {
  it("the first map shows the whole floor; without a map there is nothing to click", () => {
    const empty = new MapPanelController({ size: AREA, reachM: REACH_M, dragSlopM: SLOP_M });
    expect(empty.snapshot().view).toBeNull();
    click(empty, { u: 0, v: 0 });
    expect(empty.snapshot().candidate).toBeNull();
    for (const id of ["zoom_in", "zoom_out", "fit", "robot", "go", "cancel"] as const) expect(empty.enabled(id)).toBe(false);
    expect(empty.enabled("close")).toBe(true);

    empty.setMapRect(FLOOR);
    expect(empty.snapshot().view).toEqual(fitView(FLOOR, AREA));
  });

  it("a grown map keeps the view where the operator left it", () => {
    const controller = make();
    controller.button("robot");
    const before = controller.snapshot().view!;
    controller.setMapRect({ ...FLOOR, maxX: FLOOR.maxX + 12, maxY: FLOOR.maxY + 3 });
    expect(controller.snapshot().view).toEqual(before);
  });

  it("the map is gone — the view is gone with it, and a new map starts from the whole floor", () => {
    const controller = make();
    controller.button("robot");
    controller.setMapRect(null);
    expect(controller.snapshot().view).toBeNull();
    controller.setMapRect(FLOOR);
    expect(controller.snapshot().view).toEqual(fitView(FLOOR, AREA));
  });
});

describe("MapPanelController — щелчок", () => {
  it("a click on a free place puts a pin there, heading from the robot to the place", () => {
    const controller = make();
    const point = at(controller, 30, 3);
    click(controller, point);
    const candidate = controller.snapshot().candidate!;
    expect(candidate.name).toBeNull();
    expect(candidate.x).toBeCloseTo(30, 6);
    expect(candidate.y).toBeCloseTo(3, 6);
    expect(candidate.yaw).toBeCloseTo(Math.atan2(3 - -0.1, 30 - 0.2), 9);
    expect(controller.candidateDistanceM()).toBeCloseTo(Math.hypot(29.8, 3.1), 6);
  });

  it("a click near a saved point takes the point itself, with its own heading", () => {
    const controller = make();
    controller.button("robot");
    const near = at(controller, 5.6, 2.1);
    click(controller, { u: near.u + REACH_M * 0.6, v: near.v - REACH_M * 0.5 });
    expect(controller.snapshot().candidate).toEqual({ x: 5.6, y: 2.1, yaw: Math.PI / 2, name: "аудитория 101" });
  });

  it("a click farther than the reach is a free place, not the point", () => {
    const controller = make();
    controller.button("robot");
    const near = at(controller, 5.6, 2.1);
    click(controller, { u: near.u + REACH_M * 1.2, v: near.v });
    expect(controller.snapshot().candidate!.name).toBeNull();
  });

  it("a click beyond the edge of the map puts no pin", () => {
    const controller = make();
    // Весь этаж: сверху и снизу от карты на панели пусто.
    click(controller, { u: 0, v: AREA.height / 2 - 0.02 });
    expect(controller.snapshot().candidate).toBeNull();
  });

  it("without the robot pose a free pin still works, heading east", () => {
    const controller = make();
    controller.setRobot(null);
    click(controller, at(controller, 20, 1));
    expect(controller.snapshot().candidate!.yaw).toBe(0);
    expect(controller.candidateDistanceM()).toBeNull();
    expect(controller.enabled("robot")).toBe(false);
  });

  it("a press that started outside the map is not a click on it", () => {
    const controller = make();
    controller.pointer(null, true);
    controller.pointer(at(controller, 20, 1), true);
    controller.pointer(at(controller, 20, 1), false);
    expect(controller.snapshot().candidate).toBeNull();
  });

  it("a press released outside the map is not a click", () => {
    const controller = make();
    const point = at(controller, 20, 1);
    controller.pointer(point, true);
    controller.pointer(null, false);
    expect(controller.snapshot().candidate).toBeNull();
  });
});

describe("MapPanelController — протяжка", () => {
  it("dragging moves the map under the ray and puts no pin", () => {
    const controller = make();
    controller.button("robot");
    const start = at(controller, 3, 0);
    const grabbed = panelToMap(controller.snapshot().view!, AREA, start);
    controller.pointer(start, true);
    const end = { u: start.u - 0.8, v: start.v + 0.1 };
    controller.pointer({ u: start.u - 0.4, v: start.v + 0.05 }, true);
    expect(controller.snapshot().dragging).toBe(true);
    controller.pointer(end, true);
    // Точка, за которую взялись, осталась под лучом.
    const now = mapToPanel(controller.snapshot().view!, AREA, grabbed);
    expect(now.u).toBeCloseTo(end.u, 6);
    controller.pointer(end, false);
    expect(controller.snapshot().candidate).toBeNull();
    expect(controller.snapshot().dragging).toBe(false);
  });

  it("the map grabbed at a saved point: while it is dragged the point is not offered, and the release selects nothing", () => {
    const controller = make();
    controller.button("robot");
    // Курок зажат прямо на «холле»: до протяжки точка под лучом называется.
    const hall = at(controller, 0, 0);
    controller.pointer(hall, false);
    expect(controller.snapshot().hoverWaypoint).toBe("холл");
    controller.pointer(hall, true);
    // Влево: вид у робота упирается в западный край карты, вправо карту тащить некуда.
    const end = { u: hall.u - 0.5, v: hall.v };
    controller.pointer(end, true);
    expect(controller.snapshot().dragging).toBe(true);
    // Карта едет за лучом, «холл» всё время под ним — но курок сейчас его не выберет, и план его не предлагает.
    expect(at(controller, 0, 0).u).toBeCloseTo(end.u, 6);
    expect(controller.snapshot().hoverWaypoint).toBeNull();
    // Курок отпущен: булавки нет, точка под лучом снова называется.
    controller.pointer(end, false);
    expect(controller.snapshot().candidate).toBeNull();
    expect(controller.snapshot().hoverWaypoint).toBe("холл");
  });

  it("a shaky hand inside the slop is still a click", () => {
    const controller = make();
    const point = at(controller, 20, 1);
    controller.pointer(point, true);
    controller.pointer({ u: point.u + SLOP_M * 0.5, v: point.v - SLOP_M * 0.5 }, true);
    expect(controller.snapshot().dragging).toBe(false);
    controller.pointer({ u: point.u + SLOP_M * 0.5, v: point.v }, false);
    expect(controller.snapshot().candidate).not.toBeNull();
  });

  it("the ray left the panel in the middle of a drag: the map stays where it was dragged to", () => {
    const controller = make();
    controller.button("robot");
    const start = at(controller, 3, 0);
    controller.pointer(start, true);
    controller.pointer({ u: start.u - 0.5, v: start.v }, true);
    const dragged = controller.snapshot().view!;
    controller.pointer(null, true);
    controller.pointer(null, false);
    expect(controller.snapshot().view).toEqual(dragged);
    expect(controller.snapshot().candidate).toBeNull();
  });
});

describe("MapPanelController — кнопки", () => {
  it("«РОБОТ» centres on the robot, «ЭТАЖ» shows everything", () => {
    const controller = make();
    controller.setRobot({ x: 20, y: 1, yaw: 0 });
    controller.button("robot");
    const view = controller.snapshot().view!;
    expect(view.span).toBe(ROBOT_SPAN_M);
    expect(view.centerX).toBeCloseTo(20, 9);
    controller.button("fit");
    expect(controller.snapshot().view).toEqual(fitView(FLOOR, AREA));
  });

  it("zoom goes around the pin when it is on the panel", () => {
    const controller = make();
    controller.setRobot({ x: 28, y: 0, yaw: 0 });
    controller.button("robot");
    // Булавка в стороне от робота: приближение идёт вокруг неё, а не вокруг середины панели.
    click(controller, at(controller, 30, 1));
    const before = at(controller, 30, 1);
    controller.button("zoom_in");
    const after = at(controller, 30, 1);
    expect(controller.snapshot().view!.span).toBeCloseTo(ROBOT_SPAN_M / ZOOM_STEP, 9);
    expect(after.u).toBeCloseTo(before.u, 6);
    expect(after.v).toBeCloseTo(before.v, 6);
    expect(Math.abs(before.u)).toBeGreaterThan(0.5);
  });

  it("from the whole floor zoom keeps the pin in place along the floor; across it the map stays centred", () => {
    const controller = make();
    click(controller, at(controller, 30, 3));
    const before = at(controller, 30, 3);
    controller.button("zoom_in");
    const after = at(controller, 30, 3);
    expect(controller.snapshot().view!.span).toBeCloseTo(fitView(FLOOR, AREA).span / ZOOM_STEP, 9);
    expect(after.u).toBeCloseTo(before.u, 6);
    // Этаж узкий: поперёк он всё ещё меньше панели и стоит по центру.
    expect(controller.snapshot().view!.centerY).toBeCloseTo((FLOOR.minY + FLOOR.maxY) / 2, 9);
  });

  it("without a pin zoom goes around the robot", () => {
    const controller = make();
    controller.setRobot({ x: 40, y: 2, yaw: 0 });
    controller.button("robot");
    controller.setRobot({ x: 42, y: 1, yaw: 0 });
    const before = at(controller, 42, 1);
    controller.button("zoom_in");
    const after = at(controller, 42, 1);
    expect(after.u).toBeCloseTo(before.u, 6);
    expect(after.v).toBeCloseTo(before.v, 6);
    expect(Math.abs(before.u)).toBeGreaterThan(0.5);
  });

  it("when neither the pin nor the robot is on the panel zoom goes around its centre", () => {
    const controller = make();
    controller.setRobot({ x: 2, y: 0, yaw: 0 });
    controller.button("robot");
    controller.setRobot({ x: 50, y: 0, yaw: 0 });
    const centre = panelToMap(controller.snapshot().view!, AREA, { u: 0, v: 0 });
    controller.button("zoom_in");
    const after = panelToMap(controller.snapshot().view!, AREA, { u: 0, v: 0 });
    expect(after.x).toBeCloseTo(centre.x, 6);
    expect(after.y).toBeCloseTo(centre.y, 6);
  });

  it("«ЕХАТЬ» is dead without a pin; with a pin it hands out the goal and removes the pin", () => {
    const controller = make();
    expect(controller.enabled("go")).toBe(false);
    expect(controller.button("go")).toBeNull();
    click(controller, at(controller, 5.6, 2.1));
    expect(controller.enabled("go")).toBe(true);
    expect(controller.button("go")).toEqual({
      kind: "go",
      goal: { x: 5.6, y: 2.1, yaw: Math.PI / 2, name: "аудитория 101" }
    });
    expect(controller.snapshot().candidate).toBeNull();
    // Второе нажатие подряд ничего не шлёт.
    expect(controller.button("go")).toBeNull();
  });

  it("«ОТМЕНА» first removes the pin and only then stops the robot", () => {
    const controller = make();
    expect(controller.enabled("cancel")).toBe(false);
    controller.setGoalLive(true);
    click(controller, at(controller, 20, 1));
    expect(controller.button("cancel")).toBeNull();
    expect(controller.snapshot().candidate).toBeNull();
    expect(controller.button("cancel")).toEqual({ kind: "cancel_goal" });
    controller.setGoalLive(false);
    expect(controller.button("cancel")).toBeNull();
  });

  it("«КАМЕРА» always closes the panel", () => {
    expect(make().button("close")).toEqual({ kind: "close" });
  });

  it("a saved point that disappeared takes its pin with it; a free pin stays", () => {
    const controller = make();
    click(controller, at(controller, 5.6, 2.1));
    controller.setWaypoints(WAYPOINTS.filter((w) => w.name !== "аудитория 101"));
    expect(controller.snapshot().candidate).toBeNull();
    click(controller, at(controller, 30, 3));
    controller.setWaypoints([]);
    expect(controller.snapshot().candidate).not.toBeNull();
  });
});

describe("MapPanelController — подсказка", () => {
  it("names the saved point under the ray", () => {
    const controller = make();
    controller.button("robot");
    controller.pointer(at(controller, 6.0, -2.2), false);
    expect(controller.snapshot().hoverWaypoint).toBe("столовая");
    controller.pointer(null, false);
    expect(controller.snapshot().hoverWaypoint).toBeNull();
  });

  it("tells what is chosen and what to press", () => {
    const controller = make();
    expect(mapPanelHint(controller.snapshot(), null, null)).toContain("нажмите курок");
    controller.button("robot");
    controller.pointer(at(controller, 6.0, -2.2), false);
    expect(mapPanelHint(controller.snapshot(), null, null)).toBe("столовая — курок выберет эту точку");
    click(controller, at(controller, 6.0, -2.2));
    expect(mapPanelHint(controller.snapshot(), controller.candidateDistanceM(), null)).toBe(
      "Цель: столовая · 6,2 м по прямой — нажмите ЕХАТЬ"
    );
    // Луч уходит с карты на кнопку «ЕХАТЬ».
    controller.pointer(null, false);
    controller.button("go");
    expect(mapPanelHint(controller.snapshot(), null, { text: "ЕДЕТ 5.9 м", live: true })).toBe(
      "ЕДЕТ 5.9 м — ОТМЕНА остановит робота"
    );
    // Цель завершилась: итог без совета про отмену.
    expect(mapPanelHint(controller.snapshot(), null, { text: "ПРИЕХАЛ", live: false })).toBe("ПРИЕХАЛ");
    // Под лучом новая точка — про неё важнее, чем про прошлый итог; про живую цель — важнее, чем про точку.
    controller.pointer(at(controller, 6.0, -2.2), false);
    expect(mapPanelHint(controller.snapshot(), null, { text: "ПРИЕХАЛ", live: false })).toBe(
      "столовая — курок выберет эту точку"
    );
    expect(mapPanelHint(controller.snapshot(), null, { text: "ЕДЕТ 5.9 м", live: true })).toBe(
      "ЕДЕТ 5.9 м — ОТМЕНА остановит робота"
    );
  });

  it("a free pin is called a point on the map; no map — says so", () => {
    const controller = make();
    click(controller, at(controller, 30, 3));
    expect(mapPanelHint(controller.snapshot(), 30, null)).toBe("Цель: точка на карте · 30,0 м по прямой — нажмите ЕХАТЬ");
    expect(mapPanelHint(controller.snapshot(), null, null)).toBe("Цель: точка на карте — нажмите ЕХАТЬ");
    controller.setMapRect(null);
    expect(mapPanelHint(controller.snapshot(), null, null)).toContain("Карты этажа пока нет");
  });

  it("formats distances the way people read them", () => {
    expect(formatDistance(12.44)).toBe("12,4 м");
    expect(formatDistance(0.95)).toBe("0,9 м");
    expect(formatDistance(0.04)).toBe("рядом");
  });
});
