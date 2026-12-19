// Метки потолка на мостике (issue #5888): разбор события узла консоли `ceiling_tags` (core/ceiling_tags.py).
//
// Узел сводит две темы робота — раскладку меток в кадре `map` и номера тех, что потолочная камера видит сейчас, — в одно
// событие: при изменении и раз в 5 с. Пустой список меток — источника нет (раскладка замолчала): метки с пола и плана
// убираются. Метка — точка на потолке; на полу и на плане она рисуется под собой.

export const MAX_CEILING_TAGS = 400;

export interface CeilingTag {
  id: number;
  /** Место в кадре `map`, м. */
  x: number;
  y: number;
  yaw: number;
}

export interface CeilingTagsFrame {
  tags: CeilingTag[];
  /** Номера меток, которые камера видит сейчас. */
  seen: number[];
  /** Сторона метки, м (если издатель сказал). */
  size: number | null;
  /** Откуда раскладка: `sim` — мир стенда HIL. */
  source: string;
}

const finite = (value: unknown): value is number => typeof value === "number" && Number.isFinite(value);

/** Событие `ceiling_tags` → кадр меток; чужое/битое → null. Негодная метка пропускается, остальные — нет. */
export function parseCeilingTagsEvent(raw: unknown): CeilingTagsFrame | null {
  if (typeof raw !== "object" || raw === null) return null;
  const ev = raw as Record<string, unknown>;
  if (ev.type !== "ceiling_tags" || !Array.isArray(ev.tags) || !Array.isArray(ev.seen)) return null;
  const tags: CeilingTag[] = [];
  for (const item of ev.tags) {
    if (tags.length >= MAX_CEILING_TAGS) break;
    if (typeof item !== "object" || item === null) continue;
    const tag = item as Record<string, unknown>;
    if (!Number.isInteger(tag.id) || !finite(tag.x) || !finite(tag.y)) continue;
    tags.push({ id: tag.id as number, x: tag.x, y: tag.y, yaw: finite(tag.yaw) ? tag.yaw : 0 });
  }
  const seen = ev.seen.filter((id): id is number => Number.isInteger(id));
  return {
    tags,
    seen,
    size: finite(ev.size) && ev.size > 0 ? ev.size : null,
    source: typeof ev.source === "string" ? ev.source : ""
  };
}
