// Сохранённые точки навигации на карте мостика (issue #5698).
//
// Сервер шлёт точки активной карты реестра событием JSON_EVENT
// `nav_waypoints` (core/waypoints.py): при изменении и раз в 5 с. Пустой
// список — меток нет: у реестра нет активной карты или источник замолчал.
// Координаты — в `map`; в сцену их перекладывает nav_layer по позе робота.

import type { Xy } from "./nav_frames";

export interface Waypoint extends Xy {
  /** Имя места, как его называет оператор: «холл», «аудитория 101». */
  name: string;
  /** Курс прибытия в `map`, рад. */
  yaw: number;
}

export interface WaypointsFrame {
  /** Имя карты реестра; пустое — активной карты нет. */
  map: string;
  points: Waypoint[];
}

/** Столько меток помещается в один атлас подписей (scene/waypoint_marks.ts). */
export const MAX_WAYPOINT_MARKS = 64;

const finite = (v: unknown): number | null => (typeof v === "number" && Number.isFinite(v) ? v : null);

/**
 * `nav_waypoints` → точки. Не наше событие или нет списка — `null`. Точка без
 * имени или координат пропускается: остальные от неё не страдают.
 */
export function parseWaypointsEvent(event: unknown): WaypointsFrame | null {
  const ev = event as Record<string, unknown> | null;
  if (!ev || ev.type !== "nav_waypoints" || !Array.isArray(ev.points)) return null;
  const points: Waypoint[] = [];
  for (const raw of ev.points as unknown[]) {
    const p = raw as Record<string, unknown> | null;
    const name = typeof p?.name === "string" ? p.name.trim() : "";
    const x = finite(p?.x);
    const y = finite(p?.y);
    if (!name || x === null || y === null) continue;
    points.push({ name, x, y, yaw: finite(p?.yaw) ?? 0 });
  }
  return { map: typeof ev.map === "string" ? ev.map : "", points };
}
