// Вид панели «КАРТА» (issue #5766): какая часть карты этажа лежит на панели и как точка панели переводится
// в точку карты. Чистая геометрия без three.js — scene/map_panel.ts по ней строит вершины.
//
// Панель — прямоугольник `width × height` (м) с началом в центре: +u — вправо, +v — вверх. Север карты всегда
// вверху: +u панели — восток (`+x` кадра `map`), +v — север (`+y`). Карта не крутится вместе с роботом — на плане
// этажа кабинеты должны оставаться на своих местах, а робот ездит по нему стрелкой.
//
// Масштаб задаётся одним числом — `span`: сколько метров карты умещается по ширине панели.

import type { Xy } from "./nav_frames";

/** Прямоугольник карты в кадре `map`, м. */
export interface MapRect {
  minX: number;
  minY: number;
  maxX: number;
  maxY: number;
}

/** Размер области карты на панели, м. */
export interface PanelSize {
  width: number;
  height: number;
  /**
   * Полоса у верхнего края, занятая чужим (вставка камеры на экране-стене), м. Карта, которая по высоте
   * умещается под полосой, под неё и встаёт; которая не умещается — стоит по всей высоте, как без полосы.
   */
  clearTop?: number;
}

/** Что показывает панель: точка карты в её центре и метров карты по её ширине. */
export interface MapView {
  centerX: number;
  centerY: number;
  span: number;
}

/** Точка панели, м от её центра. */
export interface PanelPoint {
  u: number;
  v: number;
}

/** Самый крупный план: столько метров карты по ширине панели. Дверь 0,9 м на панели шириной 1,2 м — 27 см. */
export const MIN_SPAN_M = 4;
/** «К роботу»: столько метров по ширине панели. */
export const ROBOT_SPAN_M = 10;
/** Поле вокруг карты в виде «весь этаж», доля от размера карты с каждой стороны. */
export const FIT_MARGIN = 0.05;
/** Шаг кнопок «+» и «−». */
export const ZOOM_STEP = 1.6;

/** Решётка карты → её прямоугольник в `map`. */
export function gridRect(grid: {
  resolution: number;
  width: number;
  height: number;
  originX: number;
  originY: number;
}): MapRect {
  return {
    minX: grid.originX,
    minY: grid.originY,
    maxX: grid.originX + grid.width * grid.resolution,
    maxY: grid.originY + grid.height * grid.resolution
  };
}

/** Метров карты в метре панели. */
function scaleOf(view: MapView, size: PanelSize): number {
  return view.span / size.width;
}

/** Точка панели → точка карты. */
export function panelToMap(view: MapView, size: PanelSize, point: PanelPoint): Xy {
  const scale = scaleOf(view, size);
  return { x: view.centerX + point.u * scale, y: view.centerY + point.v * scale };
}

/** Точка карты → точка панели (может лежать за краем панели). */
export function mapToPanel(view: MapView, size: PanelSize, point: Xy): PanelPoint {
  const scale = scaleOf(view, size);
  return { u: (point.x - view.centerX) / scale, v: (point.y - view.centerY) / scale };
}

/** Точка лежит на панели; `margin` — отступ от края внутрь, м. */
export function insidePanel(size: PanelSize, point: PanelPoint, margin = 0): boolean {
  return Math.abs(point.u) <= size.width / 2 - margin && Math.abs(point.v) <= size.height / 2 - margin;
}

/**
 * Отрезок пути, обрезанный краями панели (Лян — Барски). `null` — отрезок целиком за краем. Путь длиннее того,
 * что видно на панели, и обрезается здесь, на вершинах: плоскости отсечения потребовали бы у ленты своей
 * программы шейдера, а она собралась бы посреди сеанса, при первом открытии плана.
 */
export function clipToPanel(size: PanelSize, from: PanelPoint, to: PanelPoint): [PanelPoint, PanelPoint] | null {
  const halfW = size.width / 2;
  const halfH = size.height / 2;
  const du = to.u - from.u;
  const dv = to.v - from.v;
  let enter = 0;
  let leave = 1;
  const edges: Array<[number, number]> = [
    [-du, from.u + halfW],
    [du, halfW - from.u],
    [-dv, from.v + halfH],
    [dv, halfH - from.v]
  ];
  for (const [p, q] of edges) {
    if (p === 0) {
      if (q < 0) return null;
      continue;
    }
    const t = q / p;
    if (p < 0) enter = Math.max(enter, t);
    else leave = Math.min(leave, t);
    if (enter > leave) return null;
  }
  // Конец, который не обрезан, отдаётся как есть — без арифметики и её округлений.
  return [
    enter === 0 ? { u: from.u, v: from.v } : { u: from.u + du * enter, v: from.v + dv * enter },
    leave === 1 ? { u: to.u, v: to.v } : { u: from.u + du * leave, v: from.v + dv * leave }
  ];
}

/** `span`, при котором карта умещается на панели целиком, с полем. */
export function fitSpan(rect: MapRect, size: PanelSize): number {
  const mapWidth = Math.max(rect.maxX - rect.minX, 1e-6);
  const mapHeight = Math.max(rect.maxY - rect.minY, 1e-6);
  const aspect = size.width / size.height;
  return Math.max(mapWidth, mapHeight * aspect) * (1 + 2 * FIT_MARGIN);
}

/** Границы масштаба: от самого крупного плана до всего этажа (маленькая карта — крупнее не станет). */
export function spanLimits(rect: MapRect, size: PanelSize): { min: number; max: number } {
  const max = fitSpan(rect, size);
  return { min: Math.min(MIN_SPAN_M, max), max };
}

/**
 * Удержать вид в пределах карты. По оси, где карта меньше панели, она стоит по центру; где больше — панель
 * не выезжает за край карты, чтобы половина панели не оказалась пустой. Карта, которая по высоте умещается
 * под полосой `size.clearTop`, встаёт по центру того, что под полосой.
 */
export function clampView(view: MapView, rect: MapRect, size: PanelSize): MapView {
  const limits = spanLimits(rect, size);
  const span = Math.min(limits.max, Math.max(limits.min, view.span));
  const visibleX = span;
  const visibleY = (span * size.height) / size.width;
  const axis = (center: number, min: number, max: number, visible: number, clear = 0): number => {
    // Центр вида выше центра карты на полполосы — карта на панели ниже на те же полполосы.
    if (max - min <= visible - clear) return (min + max) / 2 + clear / 2;
    if (max - min <= visible) return (min + max) / 2;
    return Math.min(max - visible / 2, Math.max(min + visible / 2, center));
  };
  const clearTop = (Math.max(0, size.clearTop ?? 0) * span) / size.width;
  return {
    centerX: axis(view.centerX, rect.minX, rect.maxX, visibleX),
    centerY: axis(view.centerY, rect.minY, rect.maxY, visibleY, clearTop),
    span
  };
}

/** Весь этаж. */
export function fitView(rect: MapRect, size: PanelSize): MapView {
  return clampView(
    { centerX: (rect.minX + rect.maxX) / 2, centerY: (rect.minY + rect.maxY) / 2, span: fitSpan(rect, size) },
    rect,
    size
  );
}

/** Вокруг робота. */
export function robotView(robot: Xy, rect: MapRect, size: PanelSize): MapView {
  return clampView({ centerX: robot.x, centerY: robot.y, span: ROBOT_SPAN_M }, rect, size);
}

/**
 * Приблизить (`factor > 1`) или отдалить вокруг точки панели: точка карты под лучом остаётся под лучом, пока
 * вид не упирается в край карты.
 */
export function zoomAt(view: MapView, rect: MapRect, size: PanelSize, factor: number, point: PanelPoint): MapView {
  if (!(factor > 0) || !Number.isFinite(factor)) return clampView(view, rect, size);
  const limits = spanLimits(rect, size);
  const span = Math.min(limits.max, Math.max(limits.min, view.span / factor));
  const anchor = panelToMap(view, size, point);
  const scale = span / size.width;
  return clampView({ centerX: anchor.x - point.u * scale, centerY: anchor.y - point.v * scale, span }, rect, size);
}

/** Протяжка: луч увёл точку панели на (`du`, `dv`) — карта едет за лучом. */
export function panBy(view: MapView, rect: MapRect, size: PanelSize, du: number, dv: number): MapView {
  const scale = scaleOf(view, size);
  return clampView({ centerX: view.centerX - du * scale, centerY: view.centerY - dv * scale, span: view.span }, rect, size);
}

/**
 * Какой кусок панели занят картой и какой кусок текстуры карты на нём лежит. Текстура карты — та же, что на
 * полу мостика: `u` — от западного края к восточному, `v` — от южного к северному.
 *
 * `null` — карта в этот вид не попадает вовсе.
 */
export function viewQuad(
  view: MapView,
  rect: MapRect,
  size: PanelSize
): { panel: { u0: number; v0: number; u1: number; v1: number }; texture: { u0: number; v0: number; u1: number; v1: number } } | null {
  const southWest = mapToPanel(view, size, { x: rect.minX, y: rect.minY });
  const northEast = mapToPanel(view, size, { x: rect.maxX, y: rect.maxY });
  const u0 = Math.max(southWest.u, -size.width / 2);
  const v0 = Math.max(southWest.v, -size.height / 2);
  const u1 = Math.min(northEast.u, size.width / 2);
  const v1 = Math.min(northEast.v, size.height / 2);
  if (!(u1 > u0) || !(v1 > v0)) return null;
  const mapWidth = rect.maxX - rect.minX;
  const mapHeight = rect.maxY - rect.minY;
  const corner = (u: number, v: number): Xy => panelToMap(view, size, { u, v });
  const low = corner(u0, v0);
  const high = corner(u1, v1);
  return {
    panel: { u0, v0, u1, v1 },
    texture: {
      u0: (low.x - rect.minX) / mapWidth,
      v0: (low.y - rect.minY) / mapHeight,
      u1: (high.x - rect.minX) / mapWidth,
      v1: (high.y - rect.minY) / mapHeight
    }
  };
}

/** Курс цели в произвольной точке: «по ходу от робота к точке», рад в кадре `map`. */
export function headingTo(from: Xy, to: Xy, fallbackYaw: number): number {
  const dx = to.x - from.x;
  const dy = to.y - from.y;
  return Math.hypot(dx, dy) < 1e-3 ? fallbackYaw : Math.atan2(dy, dx);
}

/** Ближайшая сохранённая точка к точке панели, если она ближе `reachM` метров панели; иначе `null`. */
export function nearestOnPanel<T extends Xy>(
  view: MapView,
  size: PanelSize,
  points: readonly T[],
  at: PanelPoint,
  reachM: number
): T | null {
  let best: T | null = null;
  let bestDistance = reachM;
  for (const point of points) {
    const onPanel = mapToPanel(view, size, point);
    const distance = Math.hypot(onPanel.u - at.u, onPanel.v - at.v);
    if (distance <= bestDistance) {
      best = point;
      bestDistance = distance;
    }
  }
  return best;
}

/** Подпись точки на панели: где стоит её середина и видна ли она. */
export interface PanelLabelPlacement {
  /** Метка точки (ромб) видна: точка лежит на панели. */
  markerVisible: boolean;
  /** Подпись видна: ей нашлось место. */
  labelVisible: boolean;
  /** Середина подписи, м от центра панели. */
  u: number;
  v: number;
}

/**
 * Расставить подписи точек так, чтобы они не закрывали друг друга. Подпись встаёт над своей точкой; занято —
 * под ней; занято и там — подписи нет, остаётся метка (имя покажет строка подсказки под лучом, а при
 * приближении место найдётся). Раньше в списке — важнее: её подпись ставится первой.
 *
 * `points` — точки на панели с шириной их подписей; `height` — высота подписи; `offset` — от точки до середины
 * подписи; `gap` — зазор между подписями.
 */
export function placePanelLabels(
  points: ReadonlyArray<PanelPoint & { width: number }>,
  size: PanelSize,
  height: number,
  offset: number,
  gap: number
): PanelLabelPlacement[] {
  const placed: Array<{ u: number; v: number; halfWidth: number }> = [];
  const halfHeight = height / 2;
  return points.map((point) => {
    if (!insidePanel(size, point)) return { markerVisible: false, labelVisible: false, u: point.u, v: point.v };
    const halfWidth = point.width / 2;
    // По горизонтали подпись не выходит за край панели: сдвигается внутрь.
    const limit = Math.max(0, size.width / 2 - halfWidth);
    const u = Math.min(limit, Math.max(-limit, point.u));
    for (const v of [point.v + offset, point.v - offset]) {
      if (Math.abs(v) + halfHeight > size.height / 2) continue;
      const blocked = placed.some(
        (other) => Math.abs(other.u - u) < other.halfWidth + halfWidth + gap && Math.abs(other.v - v) < height + gap
      );
      if (blocked) continue;
      placed.push({ u, v, halfWidth });
      return { markerVisible: true, labelVisible: true, u, v };
    }
    return { markerVisible: true, labelVisible: false, u: point.u, v: point.v };
  });
}
