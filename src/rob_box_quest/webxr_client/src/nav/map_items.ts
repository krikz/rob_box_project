// Мебель и стены карты на мостике (issue #5473, ADR-0169): разбор события узла консоли `map_items` (core/map_items.py).
//
// Узел ужимает слой карты робота до того, что рисует план этажа: как предмет зовут, где он стоит, какой он ширины и на
// месте ли, и концы стен. Событие — при перемене и раз в 5 с. Пустые списки — на этой карте ни мебели, ни стен.

export const MAX_MAP_ITEMS = 200;
export const MAX_MAP_WALLS = 400;

export interface MapItem {
  /** «диван Барсик», а клички нет — «диван». */
  name: string;
  /** Место в кадре `map`, м. */
  x: number;
  y: number;
  /** Ширина, м; 0 — неизвестна. */
  width: number;
  /** Робот проезжал мимо и на месте его не нашёл. */
  stale: boolean;
}

/** Концы стены в кадре `map`, м: x1, y1, x2, y2. */
export type MapWall = readonly [number, number, number, number];

export interface MapItemsFrame {
  items: MapItem[];
  walls: MapWall[];
}

const finite = (value: unknown): value is number => typeof value === "number" && Number.isFinite(value);

const isWall = (value: unknown): value is MapWall => Array.isArray(value) && value.length === 4 && value.every(finite);

/** Событие `map_items` → мебель и стены; чужое/битое → null. Негодная запись пропускается, остальные — нет. */
export function parseMapItemsEvent(raw: unknown): MapItemsFrame | null {
  if (typeof raw !== "object" || raw === null) return null;
  const ev = raw as Record<string, unknown>;
  if (ev.type !== "map_items" || !Array.isArray(ev.items) || !Array.isArray(ev.walls)) return null;
  const items: MapItem[] = [];
  for (const entry of ev.items) {
    if (items.length >= MAX_MAP_ITEMS) break;
    if (typeof entry !== "object" || entry === null) continue;
    const { name, x, y, width, stale } = entry as Record<string, unknown>;
    if (typeof name !== "string" || !finite(x) || !finite(y)) continue;
    items.push({ name, x, y, width: finite(width) && width > 0 ? width : 0, stale: stale === true });
  }
  return { items, walls: ev.walls.filter(isWall).slice(0, MAX_MAP_WALLS) };
}
