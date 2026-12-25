// Мебель и стены карты на плане этажа (issue #5473, ADR-0169): стена — линией, предмет — кольцом своей ширины. На месте
// его не нашли — кольцо прерывистое. Имена предметов ставит панель вместе с именами точек (scene/map_panel.ts).
//
// Кольцо — отрезки, как путь: у края панели они обрезаются, а материал тот же, что у соседних слоёв. Вершины правятся,
// когда сменился вид или пришла другая мебель, — не на каждую позу робота.

import * as THREE from "three";
import { MAX_MAP_ITEMS, MAX_MAP_WALLS, type MapItem, type MapItemsFrame } from "../nav/map_items";
import { mapToPanel, type MapView, type PanelPoint, type PanelSize } from "../nav/map_panel_view";
import { planMaterial, quadGeometry, setRibbon, showQuads } from "./panel_quads";

/** Цвет дерева: не спорит с мятными точками, пурпурным путём и жёлтой булавкой. */
const ITEM_COLOR = 0xdcb183;
const WALL_COLOR = 0x8d9cc4;
/** Чётное: у прерывистого кольца рисуется каждый второй отрезок. */
export const RING_SEGMENTS = 24;
/** Полуширина линии и наименьшее кольцо, dmm. */
const LINE_HALF_DMM = 1.5;
const MIN_RADIUS_DMM = 7;

export interface MapFurniture {
  /** Слои снизу вверх; место в порядке рисования им даёт панель. */
  readonly walls: THREE.Mesh;
  readonly rings: THREE.Mesh;
  /** Радиус кольца предмета, м панели. */
  radius(view: MapView, item: MapItem): number;
  /** Положить мебель и стены на нынешний вид карты; `null` — карты или слоя нет. */
  draw(view: MapView | null, frame: MapItemsFrame | null): void;
}

/** `unit` — 1 dmm в метрах панели. */
export function createMapFurniture(area: PanelSize, unit: number): MapFurniture {
  const walls = new THREE.Mesh(quadGeometry(MAX_MAP_WALLS, false), planMaterial(WALL_COLOR, 0.9));
  walls.name = "map_panel_walls";
  const rings = new THREE.Mesh(quadGeometry(MAX_MAP_ITEMS * RING_SEGMENTS, false), planMaterial(ITEM_COLOR));
  rings.name = "map_panel_furniture";
  for (const mesh of [walls, rings]) {
    mesh.frustumCulled = false;
    mesh.visible = false;
  }
  const half = LINE_HALF_DMM * unit;
  let drawnView: MapView | null = null;
  let drawnFrame: MapItemsFrame | null = null;

  function radius(view: MapView, item: MapItem): number {
    return Math.max(MIN_RADIUS_DMM * unit, ((item.width / 2) * area.width) / view.span);
  }

  function drawWalls(view: MapView, frame: MapItemsFrame): number {
    let quads = 0;
    for (const [x1, y1, x2, y2] of frame.walls) {
      const from = mapToPanel(view, area, { x: x1, y: y1 });
      const to = mapToPanel(view, area, { x: x2, y: y2 });
      if (setRibbon(walls.geometry, quads, area, from, to, half)) quads += 1;
    }
    return quads;
  }

  function drawRings(view: MapView, frame: MapItemsFrame): number {
    let quads = 0;
    for (const item of frame.items) {
      const centre = mapToPanel(view, area, item);
      const reach = radius(view, item);
      const at = (step: number): PanelPoint => {
        const angle = (step / RING_SEGMENTS) * 2 * Math.PI;
        return { u: centre.u + reach * Math.cos(angle), v: centre.v + reach * Math.sin(angle) };
      };
      for (let step = 0; step < RING_SEGMENTS; step += item.stale ? 2 : 1) {
        if (setRibbon(rings.geometry, quads, area, at(step), at(step + 1), half)) quads += 1;
      }
    }
    return quads;
  }

  return {
    walls,
    rings,
    radius,
    draw(view, frame) {
      if (view === drawnView && frame === drawnFrame) return;
      drawnView = view;
      drawnFrame = frame;
      showQuads(walls, view && frame ? drawWalls(view, frame) : 0);
      showQuads(rings, view && frame ? drawRings(view, frame) : 0);
    }
  };
}
