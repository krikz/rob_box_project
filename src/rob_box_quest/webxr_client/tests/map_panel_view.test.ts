// Вид панели «КАРТА» (issue #5766): перевод «панель ↔ карта», масштаб, протяжка, кусок текстуры.

import { describe, it, expect } from "vitest";
import {
  FIT_MARGIN,
  MIN_SPAN_M,
  ROBOT_SPAN_M,
  ZOOM_STEP,
  clampView,
  clipToPanel,
  fitSpan,
  fitView,
  gridRect,
  headingTo,
  insidePanel,
  mapToPanel,
  nearestOnPanel,
  panBy,
  panelToMap,
  placePanelLabels,
  robotView,
  spanLimits,
  viewQuad,
  zoomAt,
  type MapRect,
  type MapView,
  type PanelSize
} from "../src/nav/map_panel_view";

// Этаж стенда: 61 × 16 м (решётка 1221 × 323 клетки по 5 см), начало в юго-западном углу карты.
const FLOOR: MapRect = { minX: -3.2, minY: -8.1, maxX: 57.85, maxY: 8.05 };
// Область карты на панели: 1,4 × 0,7 м.
const PANEL: PanelSize = { width: 1.4, height: 0.7 };

function expectView(actual: MapView, expected: MapView): void {
  expect(actual.centerX).toBeCloseTo(expected.centerX, 9);
  expect(actual.centerY).toBeCloseTo(expected.centerY, 9);
  expect(actual.span).toBeCloseTo(expected.span, 9);
}

describe("gridRect", () => {
  it("is the grid origin plus its size in metres", () => {
    const rect = gridRect({ resolution: 0.05, width: 1221, height: 323, originX: -3.2, originY: -8.1 });
    expect(rect.minX).toBe(-3.2);
    expect(rect.minY).toBe(-8.1);
    expect(rect.maxX).toBeCloseTo(57.85, 9);
    expect(rect.maxY).toBeCloseTo(8.05, 9);
  });
});

describe("panel ↔ map", () => {
  const view: MapView = { centerX: 10, centerY: 2, span: 14 };

  it("the panel centre is the view centre; north is up, east is right", () => {
    expect(panelToMap(view, PANEL, { u: 0, v: 0 })).toEqual({ x: 10, y: 2 });
    // 14 м на 1,4 м панели — 10 м карты в метре панели.
    const east = panelToMap(view, PANEL, { u: 0.3, v: 0 });
    expect(east.x).toBeCloseTo(13, 9);
    expect(east.y).toBeCloseTo(2, 9);
    const north = panelToMap(view, PANEL, { u: 0, v: 0.2 });
    expect(north.x).toBeCloseTo(10, 9);
    expect(north.y).toBeCloseTo(4, 9);
  });

  it("there and back gives the same point at any scale", () => {
    for (const span of [4, 10, 14, 67]) {
      for (const point of [
        { u: 0.61, v: -0.33 },
        { u: -0.7, v: 0.35 },
        { u: 0.013, v: 0.2 }
      ]) {
        const scaled: MapView = { centerX: 21.3, centerY: -1.7, span };
        const back = mapToPanel(scaled, PANEL, panelToMap(scaled, PANEL, point));
        expect(back.u).toBeCloseTo(point.u, 9);
        expect(back.v).toBeCloseTo(point.v, 9);
      }
    }
  });

  it("a door 0.9 m wide is 9 cm on the panel at the robot scale", () => {
    const robot: MapView = { centerX: 5, centerY: 0, span: ROBOT_SPAN_M };
    const left = mapToPanel(robot, PANEL, { x: 5, y: 0 });
    const right = mapToPanel(robot, PANEL, { x: 5.9, y: 0 });
    expect(right.u - left.u).toBeCloseTo((0.9 * PANEL.width) / ROBOT_SPAN_M, 9);
  });

  it("insidePanel respects the margin", () => {
    expect(insidePanel(PANEL, { u: 0.7, v: 0.35 })).toBe(true);
    expect(insidePanel(PANEL, { u: 0.701, v: 0 })).toBe(false);
    expect(insidePanel(PANEL, { u: 0, v: -0.351 })).toBe(false);
    expect(insidePanel(PANEL, { u: 0.68, v: 0 }, 0.05)).toBe(false);
    expect(insidePanel(PANEL, { u: 0.64, v: 0.29 }, 0.05)).toBe(true);
  });
});

describe("whole floor", () => {
  it("fits the long floor by width with the margin and centres it", () => {
    const view = fitView(FLOOR, PANEL);
    expect(view.span).toBeCloseTo(61.05 * (1 + 2 * FIT_MARGIN), 6);
    expect(view.centerX).toBeCloseTo((FLOOR.minX + FLOOR.maxX) / 2, 9);
    expect(view.centerY).toBeCloseTo((FLOOR.minY + FLOOR.maxY) / 2, 9);
    // Все четыре угла карты на панели.
    for (const corner of [
      { x: FLOOR.minX, y: FLOOR.minY },
      { x: FLOOR.maxX, y: FLOOR.maxY }
    ]) {
      expect(insidePanel(PANEL, mapToPanel(view, PANEL, corner))).toBe(true);
    }
  });

  it("a tall map is fitted by height", () => {
    const tall: MapRect = { minX: 0, minY: 0, maxX: 6, maxY: 30 };
    // Панель 2:1 — высота 30 м требует 60 м по ширине.
    expect(fitSpan(tall, PANEL)).toBeCloseTo(60 * (1 + 2 * FIT_MARGIN), 9);
    const view = fitView(tall, PANEL);
    expect(insidePanel(PANEL, mapToPanel(view, PANEL, { x: 6, y: 30 }))).toBe(true);
    expect(insidePanel(PANEL, mapToPanel(view, PANEL, { x: 0, y: 0 }))).toBe(true);
  });

  it("a map smaller than the closest zoom is still shown whole", () => {
    const closet: MapRect = { minX: 0, minY: 0, maxX: 2, maxY: 1 };
    const limits = spanLimits(closet, PANEL);
    expect(limits.max).toBeCloseTo(2 * (1 + 2 * FIT_MARGIN), 9);
    expect(limits.min).toBe(limits.max);
    expectView(fitView(closet, PANEL), { centerX: 1, centerY: 0.5, span: limits.max });
  });
});

describe("clampView", () => {
  it("keeps the panel on the map along the long axis and centres the short one", () => {
    // 10 м по ширине → 5 м по высоте; карта по Y — 16,15 м, по X — 61 м.
    const farEast = clampView({ centerX: 999, centerY: 999, span: 10 }, FLOOR, PANEL);
    expect(farEast.centerX).toBeCloseTo(FLOOR.maxX - 5, 9);
    expect(farEast.centerY).toBeCloseTo(FLOOR.maxY - 2.5, 9);
    const farWest = clampView({ centerX: -999, centerY: -999, span: 10 }, FLOOR, PANEL);
    expect(farWest.centerX).toBeCloseTo(FLOOR.minX + 5, 9);
    expect(farWest.centerY).toBeCloseTo(FLOOR.minY + 2.5, 9);
    // 40 м по ширине → 20 м по высоте: карта по Y меньше — стоит по центру.
    const wide = clampView({ centerX: 20, centerY: 7, span: 40 }, FLOOR, PANEL);
    expect(wide.centerY).toBeCloseTo((FLOOR.minY + FLOOR.maxY) / 2, 9);
    expect(wide.centerX).toBe(20);
  });

  it("keeps the scale between the closest zoom and the whole floor", () => {
    expect(clampView({ centerX: 10, centerY: 0, span: 0.5 }, FLOOR, PANEL).span).toBe(MIN_SPAN_M);
    expect(clampView({ centerX: 10, centerY: 0, span: 5000 }, FLOOR, PANEL).span).toBeCloseTo(fitSpan(FLOOR, PANEL), 9);
  });

  it("does not move a view that is already inside", () => {
    const view: MapView = { centerX: 12, centerY: 1, span: 10 };
    expectView(clampView(view, FLOOR, PANEL), view);
  });
});

describe("занятый угол панели (вставка камеры)", () => {
  // Область карты 1,4 × 0,7 м; вставка камеры занимает её правый верхний угол: 0,45 × 0,25 м.
  const CORNER = { width: 0.45, height: 0.25 };
  const WITH_INSET: PanelSize = { ...PANEL, clear: CORNER };
  // Комната боевого робота: 6,4 × 4,1 м.
  const ROOM: MapRect = { minX: 0, minY: 0, maxX: 6.4, maxY: 4.1 };

  it("a long floor stands below the corner at the same scale, centred in what is left", () => {
    const view = fitView(FLOOR, WITH_INSET);
    // Масштаб тот же, что без вставки: длинный этаж ограничен шириной панели.
    expect(view.span).toBeCloseTo(fitView(FLOOR, PANEL).span, 9);
    const top = mapToPanel(view, WITH_INSET, { x: 0, y: FLOOR.maxY }).v;
    const bottom = mapToPanel(view, WITH_INSET, { x: 0, y: FLOOR.minY }).v;
    // Верх карты ниже нижнего края вставки.
    expect(top).toBeLessThanOrEqual(PANEL.height / 2 - CORNER.height + 1e-9);
    // Зазоры над картой (до вставки) и под ней (до края панели) равны.
    expect(PANEL.height / 2 - CORNER.height - top).toBeCloseTo(bottom + PANEL.height / 2, 9);
    // По ширине карта стоит как без вставки.
    expect(view.centerX).toBeCloseTo(fitView(FLOOR, PANEL).centerX, 9);
  });

  it("a room close to a square stands to the left of the corner, a little smaller", () => {
    const view = fitView(ROOM, WITH_INSET);
    // Свободная ширина слева от вставки — 0,95 м из 1,4: по ней и считается масштаб.
    expect(view.span).toBeCloseTo(((6.4 * 1.4) / 0.95) * (1 + 2 * FIT_MARGIN), 9);
    const left = mapToPanel(view, WITH_INSET, { x: ROOM.minX, y: 0 }).u;
    const right = mapToPanel(view, WITH_INSET, { x: ROOM.maxX, y: 0 }).u;
    // Правый край карты левее левого края вставки; зазоры слева и справа от карты равны.
    expect(right).toBeLessThanOrEqual(PANEL.width / 2 - CORNER.width + 1e-9);
    expect(left + PANEL.width / 2).toBeCloseTo(PANEL.width / 2 - CORNER.width - right, 9);
    // По высоте карта стоит по центру всей панели.
    expect(view.centerY).toBeCloseTo(2.05, 9);
    // Мельче, чем без вставки, но ненамного: комната теряет 15 % размера, а не угол.
    const plain = fitView(ROOM, PANEL);
    expect(view.span / plain.span).toBeGreaterThan(1.05);
    expect(view.span / plain.span).toBeLessThan(1.2);
  });

  it("a square map keeps its scale and moves to the left of the corner", () => {
    // Квадрат 16 × 16 м ограничен высотой панели: слева от вставки ему хватает места в том же масштабе.
    const square: MapRect = { minX: 0, minY: 0, maxX: 16, maxY: 16 };
    const view = fitView(square, WITH_INSET);
    const plain = fitView(square, PANEL);
    expect(view.span).toBeCloseTo(plain.span, 9);
    expect(mapToPanel(view, WITH_INSET, { x: 16, y: 0 }).u).toBeLessThanOrEqual(PANEL.width / 2 - CORNER.width + 1e-9);
    expect(view.centerY).toBeCloseTo(plain.centerY, 9);
  });

  it("a map that fits both below and beside goes below — and is not pushed to the left as well", () => {
    // 2,215 × 1 м: под вставкой карта ограничена высотой (0,45 м), и при том же масштабе ей хватило бы места и
    // слева от вставки (2,215 м карты — это 0,907 м панели из свободных 0,95 м).
    const both: MapRect = { minX: 0, minY: 0, maxX: 2.215, maxY: 1 };
    const view = fitView(both, WITH_INSET);
    expect(view.span).toBeCloseTo(((1 * 1.4) / 0.45) * (1 + 2 * FIT_MARGIN), 9);
    const widthOnPanel = mapToPanel(view, WITH_INSET, { x: 2.215, y: 0 }).u - mapToPanel(view, WITH_INSET, { x: 0, y: 0 }).u;
    expect(widthOnPanel).toBeLessThanOrEqual(PANEL.width - CORNER.width);
    // Встала под вставку: по ширине — по центру панели, верх — ниже вставки.
    expect(view.centerX).toBeCloseTo(2.215 / 2, 9);
    expect(mapToPanel(view, WITH_INSET, { x: 0, y: 1 }).v).toBeLessThanOrEqual(PANEL.height / 2 - CORNER.height + 1e-9);
  });

  it("the boundary below: a map exactly as tall as the space under the corner goes below; taller does not", () => {
    // Вид 14 м по ширине → 7 м по высоте панели; угол 0,25 м — это 2,5 м карты; под ним остаётся 4,5 м.
    const exact: MapRect = { minX: 0, minY: 0, maxX: 40, maxY: 4.5 };
    const moved = clampView({ centerX: 20, centerY: 0, span: 14 }, exact, WITH_INSET);
    expect(moved.centerY).toBeCloseTo(2.25 + 1.25, 9);
    expect(moved.centerX).toBeCloseTo(20, 9);
    const taller: MapRect = { ...exact, maxY: 4.6 };
    const kept = clampView({ centerX: 20, centerY: 0, span: 14 }, taller, WITH_INSET);
    expect(kept.centerY).toBeCloseTo(2.3, 9);
  });

  it("the boundary beside: a map exactly as wide as the space left of the corner goes beside; wider does not", () => {
    // Вид 14 м по ширине; угол 0,45 м — это 4,5 м карты; слева от него остаётся 9,5 м. Карта выше панели.
    const exact: MapRect = { minX: 0, minY: 0, maxX: 9.5, maxY: 30 };
    const moved = clampView({ centerX: 0, centerY: 15, span: 14 }, exact, WITH_INSET);
    expect(moved.centerX).toBeCloseTo(4.75 + 2.25, 9);
    // По высоте вид остаётся где был: карта выше панели, её двигают протяжкой.
    expect(moved.centerY).toBeCloseTo(15, 9);
    const wider: MapRect = { ...exact, maxX: 9.6 };
    const kept = clampView({ centerX: 0, centerY: 15, span: 14 }, wider, WITH_INSET);
    expect(kept.centerX).toBeCloseTo(4.8, 9);
  });

  it("zoomed in, when the map fits neither below nor beside, the corner changes nothing", () => {
    const onFloor: MapView = { centerX: 10, centerY: 2, span: MIN_SPAN_M };
    expectView(clampView(onFloor, FLOOR, WITH_INSET), clampView(onFloor, FLOOR, PANEL));
    const inRoom: MapView = { centerX: 3, centerY: 2, span: 5 };
    expectView(clampView(inRoom, ROOM, WITH_INSET), clampView(inRoom, ROOM, PANEL));
  });

  it("no corner, an empty corner and a negative corner are the same", () => {
    const view: MapView = { centerX: 10, centerY: 2, span: 40 };
    const square: MapRect = { minX: 0, minY: 0, maxX: 16, maxY: 16 };
    // Угол без ширины или без высоты ничего не занимает: ни длинный этаж, ни квадрат от него не отодвигаются.
    for (const clear of [{ width: 0, height: 0 }, { width: 0.45, height: 0 }, { width: 0, height: 0.25 }, { width: -1, height: -1 }]) {
      expectView(clampView(view, FLOOR, { ...PANEL, clear }), clampView(view, FLOOR, PANEL));
      for (const map of [ROOM, FLOOR, square]) {
        expectView(fitView(map, { ...PANEL, clear }), fitView(map, PANEL));
      }
    }
  });

  it("a corner as big as the panel leaves the map where it would stand without it", () => {
    const covered: PanelSize = { ...PANEL, clear: { width: 5, height: 5 } };
    expectView(fitView(ROOM, covered), fitView(ROOM, PANEL));
    expectView(fitView(FLOOR, covered), fitView(FLOOR, PANEL));
  });
});

describe("clipToPanel", () => {
  // Панель 1,4 × 0,7 м: края u = ±0,7, v = ±0,35.
  it("keeps a segment that lies inside", () => {
    expect(clipToPanel(PANEL, { u: -0.2, v: 0.1 }, { u: 0.3, v: -0.2 })).toEqual([
      { u: -0.2, v: 0.1 },
      { u: 0.3, v: -0.2 }
    ]);
  });

  it("cuts a segment that leaves through the right edge", () => {
    const piece = clipToPanel(PANEL, { u: 0.5, v: 0 }, { u: 0.9, v: 0.2 });
    expect(piece).not.toBeNull();
    expect(piece![0]).toEqual({ u: 0.5, v: 0 });
    expect(piece![1].u).toBeCloseTo(0.7, 9);
    expect(piece![1].v).toBeCloseTo(0.1, 9);
  });

  it("cuts both ends of a segment that crosses the whole panel", () => {
    const piece = clipToPanel(PANEL, { u: -1.4, v: -0.7 }, { u: 1.4, v: 0.7 });
    expect(piece).not.toBeNull();
    // Диагональ упирается в нижний и верхний края раньше, чем в боковые.
    expect(piece![0].u).toBeCloseTo(-0.7, 9);
    expect(piece![0].v).toBeCloseTo(-0.35, 9);
    expect(piece![1].u).toBeCloseTo(0.7, 9);
    expect(piece![1].v).toBeCloseTo(0.35, 9);
  });

  it("cuts by the top and the bottom edges too", () => {
    const down = clipToPanel(PANEL, { u: 0.1, v: 0.2 }, { u: 0.1, v: -0.9 });
    expect(down![1].v).toBeCloseTo(-0.35, 9);
    expect(down![1].u).toBeCloseTo(0.1, 9);
    const up = clipToPanel(PANEL, { u: 0.1, v: -0.2 }, { u: 0.1, v: 0.9 });
    expect(up![1].v).toBeCloseTo(0.35, 9);
    const left = clipToPanel(PANEL, { u: 0.1, v: 0.2 }, { u: -1.3, v: 0.2 });
    expect(left![1].u).toBeCloseTo(-0.7, 9);
  });

  it("drops a segment that lies beyond an edge", () => {
    expect(clipToPanel(PANEL, { u: 0.8, v: 0 }, { u: 1.2, v: 0.1 })).toBeNull();
    expect(clipToPanel(PANEL, { u: -0.9, v: 0 }, { u: -0.8, v: 0.3 })).toBeNull();
    expect(clipToPanel(PANEL, { u: 0, v: 0.4 }, { u: 0.3, v: 0.5 })).toBeNull();
    expect(clipToPanel(PANEL, { u: 0, v: -0.4 }, { u: 0.3, v: -0.5 })).toBeNull();
  });

  it("drops a segment parallel to an edge and outside it, keeps one on the edge", () => {
    expect(clipToPanel(PANEL, { u: -0.5, v: 0.36 }, { u: 0.5, v: 0.36 })).toBeNull();
    expect(clipToPanel(PANEL, { u: 0.71, v: -0.2 }, { u: 0.71, v: 0.2 })).toBeNull();
    expect(clipToPanel(PANEL, { u: -0.5, v: 0.35 }, { u: 0.5, v: 0.35 })).toEqual([
      { u: -0.5, v: 0.35 },
      { u: 0.5, v: 0.35 }
    ]);
  });

  it("drops a segment that passes by a corner outside the panel", () => {
    // Идёт мимо правого верхнего угла: пересекает продолжения обоих краёв, но не саму панель.
    expect(clipToPanel(PANEL, { u: 0.6, v: 0.6 }, { u: 0.9, v: 0.2 })).toBeNull();
  });
});

describe("robotView", () => {
  it("puts the robot in the centre at the robot scale", () => {
    expectView(robotView({ x: 20, y: 1.5 }, FLOOR, PANEL), { centerX: 20, centerY: 1.5, span: ROBOT_SPAN_M });
  });

  it("near the wall of the map the robot is off-centre but on the panel", () => {
    const robot = { x: FLOOR.minX + 0.4, y: FLOOR.maxY - 0.3 };
    const view = robotView(robot, FLOOR, PANEL);
    expect(view.centerX).toBeCloseTo(FLOOR.minX + ROBOT_SPAN_M / 2, 9);
    expect(insidePanel(PANEL, mapToPanel(view, PANEL, robot))).toBe(true);
  });
});

describe("zoomAt", () => {
  it("keeps the map point under the ray where it was", () => {
    const view: MapView = { centerX: 25, centerY: 0, span: 30 };
    const at = { u: 0.4, v: -0.1 };
    const before = panelToMap(view, PANEL, at);
    const zoomed = zoomAt(view, FLOOR, PANEL, ZOOM_STEP, at);
    expect(zoomed.span).toBeCloseTo(30 / ZOOM_STEP, 9);
    const after = panelToMap(zoomed, PANEL, at);
    expect(after.x).toBeCloseTo(before.x, 9);
    expect(after.y).toBeCloseTo(before.y, 9);
  });

  it("in and out by the same step returns to the same view", () => {
    const view: MapView = { centerX: 25, centerY: 0.5, span: 12 };
    const at = { u: -0.2, v: 0.1 };
    expectView(zoomAt(zoomAt(view, FLOOR, PANEL, ZOOM_STEP, at), FLOOR, PANEL, 1 / ZOOM_STEP, at), view);
  });

  it("stops at the closest zoom and at the whole floor", () => {
    let view: MapView = { centerX: 25, centerY: 0, span: 30 };
    for (let i = 0; i < 20; i += 1) view = zoomAt(view, FLOOR, PANEL, ZOOM_STEP, { u: 0, v: 0 });
    expect(view.span).toBe(MIN_SPAN_M);
    for (let i = 0; i < 20; i += 1) view = zoomAt(view, FLOOR, PANEL, 1 / ZOOM_STEP, { u: 0.5, v: 0.2 });
    expectView(view, fitView(FLOOR, PANEL));
  });

  it("ignores a broken factor", () => {
    const view: MapView = { centerX: 25, centerY: 0, span: 12 };
    for (const factor of [0, -2, Number.NaN, Number.POSITIVE_INFINITY]) {
      expectView(zoomAt(view, FLOOR, PANEL, factor, { u: 0.1, v: 0.1 }), view);
    }
  });
});

describe("panBy", () => {
  it("the map follows the ray: dragging right shows what lies to the west", () => {
    const view: MapView = { centerX: 25, centerY: 0, span: 14 };
    const grabbed = panelToMap(view, PANEL, { u: 0.1, v: 0.05 });
    const panned = panBy(view, FLOOR, PANEL, 0.3, -0.1);
    expect(panned.centerX).toBeCloseTo(25 - 3, 9);
    expect(panned.centerY).toBeCloseTo(0 + 1, 9);
    // Точка, за которую взялись, теперь под лучом на новом месте.
    const now = mapToPanel(panned, PANEL, grabbed);
    expect(now.u).toBeCloseTo(0.1 + 0.3, 9);
    expect(now.v).toBeCloseTo(0.05 - 0.1, 9);
  });

  it("does not drag the panel off the map", () => {
    const view: MapView = { centerX: 25, centerY: 0, span: 14 };
    const panned = panBy(view, FLOOR, PANEL, -500, 0);
    expect(panned.centerX).toBeCloseTo(FLOOR.maxX - 7, 9);
  });
});

describe("viewQuad", () => {
  it("whole floor: the map takes the middle of the panel and the whole texture", () => {
    const quad = viewQuad(fitView(FLOOR, PANEL), FLOOR, PANEL)!;
    expect(quad.texture.u0).toBeCloseTo(0, 9);
    expect(quad.texture.v0).toBeCloseTo(0, 9);
    expect(quad.texture.u1).toBeCloseTo(1, 9);
    expect(quad.texture.v1).toBeCloseTo(1, 9);
    // По ширине — почти вся панель (минус поле), по высоте — полоса посередине.
    expect(quad.panel.u1 - quad.panel.u0).toBeCloseTo(PANEL.width / (1 + 2 * FIT_MARGIN), 9);
    expect(quad.panel.v1 - quad.panel.v0).toBeLessThan(PANEL.height);
    expect(quad.panel.v0).toBeCloseTo(-quad.panel.v1, 9);
  });

  it("zoomed in: the panel is full and shows a part of the texture", () => {
    const view: MapView = { centerX: 27.325, centerY: -0.025, span: 10 };
    const quad = viewQuad(view, FLOOR, PANEL)!;
    expect(quad.panel).toEqual({ u0: -0.7, v0: -0.35, u1: 0.7, v1: 0.35 });
    const mapWidth = FLOOR.maxX - FLOOR.minX;
    const mapHeight = FLOOR.maxY - FLOOR.minY;
    expect(quad.texture.u1 - quad.texture.u0).toBeCloseTo(10 / mapWidth, 9);
    expect(quad.texture.v1 - quad.texture.v0).toBeCloseTo(5 / mapHeight, 9);
    // Центр вида — центр карты: кусок текстуры вокруг её середины.
    expect((quad.texture.u0 + quad.texture.u1) / 2).toBeCloseTo(0.5, 9);
    expect((quad.texture.v0 + quad.texture.v1) / 2).toBeCloseTo(0.5, 9);
  });

  it("texture coordinates stay inside the picture: no smeared edge on the panel", () => {
    for (const view of [
      { centerX: FLOOR.minX, centerY: FLOOR.minY, span: 10 },
      { centerX: FLOOR.maxX + 3, centerY: FLOOR.maxY + 3, span: 20 },
      fitView(FLOOR, PANEL)
    ]) {
      const quad = viewQuad(view, FLOOR, PANEL)!;
      for (const value of Object.values(quad.texture)) {
        expect(value).toBeGreaterThanOrEqual(-1e-9);
        expect(value).toBeLessThanOrEqual(1 + 1e-9);
      }
    }
  });

  it("a view that misses the map has nothing to draw", () => {
    expect(viewQuad({ centerX: 500, centerY: 0, span: 10 }, FLOOR, PANEL)).toBeNull();
    expect(viewQuad({ centerX: 20, centerY: -100, span: 10 }, FLOOR, PANEL)).toBeNull();
  });

  it("a point of the map sits on the panel where its texel is drawn", () => {
    const view: MapView = { centerX: 15, centerY: 1, span: 20 };
    const quad = viewQuad(view, FLOOR, PANEL)!;
    const point = { x: 12.4, y: 3.3 };
    const onPanel = mapToPanel(view, PANEL, point);
    // Доля точки внутри куска панели и внутри куска текстуры — одна и та же.
    const shareU = (onPanel.u - quad.panel.u0) / (quad.panel.u1 - quad.panel.u0);
    const shareV = (onPanel.v - quad.panel.v0) / (quad.panel.v1 - quad.panel.v0);
    const textureU = quad.texture.u0 + shareU * (quad.texture.u1 - quad.texture.u0);
    const textureV = quad.texture.v0 + shareV * (quad.texture.v1 - quad.texture.v0);
    expect(textureU).toBeCloseTo((point.x - FLOOR.minX) / (FLOOR.maxX - FLOOR.minX), 9);
    expect(textureV).toBeCloseTo((point.y - FLOOR.minY) / (FLOOR.maxY - FLOOR.minY), 9);
  });
});

describe("headingTo", () => {
  it("points from the robot to the goal", () => {
    expect(headingTo({ x: 0, y: 0 }, { x: 5, y: 0 }, 1)).toBeCloseTo(0, 9);
    expect(headingTo({ x: 0, y: 0 }, { x: 0, y: 3 }, 1)).toBeCloseTo(Math.PI / 2, 9);
    expect(headingTo({ x: 2, y: 2 }, { x: -1, y: 2 }, 1)).toBeCloseTo(Math.PI, 9);
  });

  it("a goal under the robot keeps the robot heading", () => {
    expect(headingTo({ x: 2, y: 2 }, { x: 2.0004, y: 2 }, 1.25)).toBe(1.25);
  });
});

describe("nearestOnPanel", () => {
  const view: MapView = { centerX: 10, centerY: 0, span: 14 };
  const points = [
    { name: "аудитория 101", x: 8, y: 1 },
    { name: "столовая", x: 12, y: -1 },
    { name: "деканат", x: 12.4, y: -1 }
  ];

  it("picks the closest saved point within reach", () => {
    const at = mapToPanel(view, PANEL, { x: 12.3, y: -1.05 });
    expect(nearestOnPanel(view, PANEL, points, at, 0.05)?.name).toBe("деканат");
  });

  it("returns nothing when the ray is farther than the reach", () => {
    const at = mapToPanel(view, PANEL, { x: 10, y: 0 });
    expect(nearestOnPanel(view, PANEL, points, at, 0.05)).toBeNull();
    expect(nearestOnPanel(view, PANEL, [], at, 0.05)).toBeNull();
  });

  it("the reach is in panel metres: zooming in separates neighbours", () => {
    const close: MapView = { centerX: 12.2, centerY: -1, span: MIN_SPAN_M };
    // При 4 м на панель 0,4 м карты — это 14 см панели: щелчок у «столовой» берёт её, а не «деканат».
    const at = mapToPanel(close, PANEL, { x: 12.05, y: -1 });
    expect(nearestOnPanel(close, PANEL, points, at, 0.05)?.name).toBe("столовая");
  });
});

describe("placePanelLabels", () => {
  const HEIGHT = 0.1;
  const OFFSET = 0.09;
  const GAP = 0.01;
  const place = (points: Array<{ u: number; v: number; width: number; offset?: number }>) =>
    placePanelLabels(points.map((point) => ({ offset: OFFSET, ...point })), PANEL, HEIGHT, GAP);

  it("a lone label stands above its point", () => {
    const [label] = place([{ u: 0.1, v: 0, width: 0.3 }]);
    expect(label).toEqual({ markerVisible: true, labelVisible: true, u: 0.1, v: OFFSET });
  });

  it("neighbours that would overlap go above and below; the third gets no label but keeps its marker", () => {
    const labels = place([
      { u: 0, v: 0, width: 0.3 },
      { u: 0.1, v: 0, width: 0.3 },
      { u: 0.05, v: 0, width: 0.3 }
    ]);
    expect(labels[0].labelVisible).toBe(true);
    expect(labels[0].v).toBeCloseTo(OFFSET, 9);
    expect(labels[1].labelVisible).toBe(true);
    expect(labels[1].v).toBeCloseTo(-OFFSET, 9);
    expect(labels[2]).toEqual({ markerVisible: true, labelVisible: false, u: 0.05, v: 0 });
  });

  it("a bigger mark pushes its label further away", () => {
    const [plain, wide] = place([
      { u: -0.4, v: 0, width: 0.3 },
      { u: 0.4, v: 0, width: 0.3, offset: 0.2 }
    ]);
    expect(plain.v).toBeCloseTo(OFFSET, 9);
    expect(wide.v).toBeCloseTo(0.2, 9);
  });

  it("labels far enough apart all stand above", () => {
    const labels = place([
      { u: -0.4, v: 0, width: 0.3 },
      { u: 0, v: 0, width: 0.3 },
      { u: 0.4, v: 0, width: 0.3 }
    ]);
    expect(labels.every((label) => label.labelVisible && Math.abs(label.v - OFFSET) < 1e-9)).toBe(true);
  });

  it("a point outside the panel has neither a marker nor a label and blocks nobody", () => {
    const labels = place([
      { u: 0.9, v: 0, width: 0.3 },
      { u: 0.55, v: 0, width: 0.3 }
    ]);
    expect(labels[0]).toEqual({ markerVisible: false, labelVisible: false, u: 0.9, v: 0 });
    expect(labels[1].labelVisible).toBe(true);
  });

  it("a label near the side edge is shifted inside; near the top edge it goes below", () => {
    const [side] = place([{ u: 0.68, v: 0, width: 0.3 }]);
    expect(side.u).toBeCloseTo(PANEL.width / 2 - 0.15, 9);
    const [top] = place([{ u: 0, v: 0.33, width: 0.3 }]);
    expect(top.labelVisible).toBe(true);
    expect(top.v).toBeCloseTo(0.33 - OFFSET, 9);
  });
});
