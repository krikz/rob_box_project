// Мок-робот симулятора: метки потолка для пола и плана мостика (issue #5888), как их сводит узел консоли
// (core/ceiling_tags.py → событие `ceiling_tags`).
//
// Раскладка — метка под каждой сохранённой точкой мира и по сетке 3 м внутри его границ; «видит сейчас» — метки
// ближе 0,8 м к роботу (потолочная камера видит пятно ~0,7 м пути). Событие — при смене видимых и раз в 5 с.

import type { CeilingTag } from "../nav/ceiling_tags";

export const SIM_TAG_SEEN_RADIUS_M = 0.8;
const GRID_STEP_M = 3;
const HEARTBEAT_MS = 5000;
const FIRST_ID = 100;

export interface SimTagWorld {
  outline: ReadonlyArray<readonly [number, number]>;
  bounds: { minX: number; minY: number; maxX: number; maxY: number };
  waypoints?: ReadonlyArray<{ x: number; y: number }>;
}

/** Точка внутри контура помещения (луч вправо, чётность пересечений). */
function insideOutline(outline: ReadonlyArray<readonly [number, number]>, x: number, y: number): boolean {
  let inside = false;
  for (let i = 0, j = outline.length - 1; i < outline.length; j = i, i += 1) {
    const [xi, yi] = outline[i];
    const [xj, yj] = outline[j];
    if (yi > y !== yj > y && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}

/** Раскладка меток мира: под точками и по сетке внутри помещения. */
export function simCeilingLayout(world: SimTagWorld): CeilingTag[] {
  const points: Array<{ x: number; y: number }> = [...(world.waypoints ?? [])];
  const { minX, minY, maxX, maxY } = world.bounds;
  for (let x = Math.ceil(minX / GRID_STEP_M) * GRID_STEP_M; x <= maxX; x += GRID_STEP_M) {
    for (let y = Math.ceil(minY / GRID_STEP_M) * GRID_STEP_M; y <= maxY; y += GRID_STEP_M) {
      if (insideOutline(world.outline, x, y)) points.push({ x, y });
    }
  }
  return points.map((p, index) => ({ id: FIRST_ID + index, x: Math.round(p.x * 100) / 100, y: Math.round(p.y * 100) / 100, yaw: 0 }));
}

export class SimCeilingTags {
  private readonly tags: CeilingTag[];
  private lastSeen = "";
  private lastSentMs = -Infinity;

  constructor(world: SimTagWorld) {
    this.tags = simCeilingLayout(world);
  }

  /** Событие к отправке или null — ничего не изменилось и повторять рано. */
  poll(robot: { x: number; y: number }, nowMs: number): Record<string, unknown> | null {
    const seen = this.tags
      .filter((tag) => Math.hypot(tag.x - robot.x, tag.y - robot.y) <= SIM_TAG_SEEN_RADIUS_M)
      .map((tag) => tag.id);
    const key = seen.join(",");
    if (key === this.lastSeen && nowMs - this.lastSentMs < HEARTBEAT_MS) return null;
    this.lastSeen = key;
    this.lastSentMs = nowMs;
    return { type: "ceiling_tags", tags: this.tags, size: 0.119, source: "sim", seen, ts_ms: nowMs };
  }
}
