// «Замок HIL» на мостике (ADR-0178 §4, Э2): робот на стенде — колёса стоят, руль и цели идут в симулятор.
//
// Консоль (`core/hil_state.py`) шлёт событие `hil_state` раз в 2 с, пока узел сима публикует `/hil/state`, и одно
// `on: false`, когда тема замолчала. Страница держит стенд, пока последнее `on: true` моложе `HIL_STALE_MS` по своим
// часам: «выключен» может не дойти (обрыв связи с консолью). Шлем — ячейка «РОБОТ: СТЕНД HIL» в таблице статуса,
// пульт — строка в шапке с миром и темпом сима.

export interface HilState {
  on: boolean;
  /** Имя мира SDF или файла (`building_recess`); `null` — не назван. */
  world: string | null;
  /** Сколько сим-секунд идёт за секунду стены; `null` — не назван. */
  rtf: number | null;
  /** Когда событие пришло, мс по часам страницы. */
  atMs: number;
}

/** Стенд держится, пока последнее «включён» моложе, мс (консоль шлёт раз в 2 с, сама гасит через 6 с). */
export const HIL_STALE_MS = 8000;
/**
 * Темп сима на пульте меняется, когда ушёл от показанного на столько: на стенде 18.12 он гулял 0,84–0,89 каждые 2 с, и
 * строка в шапке дёргалась.
 */
export const HIL_RTF_STEP = 0.05;

/** Русские имена миров стенда; неизвестный — как есть. */
const WORLD_WORDS: Record<string, string> = { building_recess: "Перемена" };

/** Событие `hil_state`; чужое — `null`. */
export function parseHilState(event: unknown, nowMs: number): HilState | null {
  if (event === null || typeof event !== "object" || Array.isArray(event)) return null;
  const e = event as Record<string, unknown>;
  if (e.type !== "hil_state" || typeof e.on !== "boolean") return null;
  return {
    on: e.on,
    world: typeof e.world === "string" && e.world.trim() ? e.world.trim() : null,
    rtf: typeof e.rtf === "number" && Number.isFinite(e.rtf) && e.rtf > 0 ? e.rtf : null,
    atMs: nowMs
  };
}

/** Робот сейчас на стенде. */
export function hilActive(state: HilState | null, nowMs: number): boolean {
  return state !== null && state.on && nowMs - state.atMs <= HIL_STALE_MS;
}

/** Мир стенда словами: «Перемена» или имя как есть. */
export function hilWorldWords(world: string | null): string | null {
  return world === null ? null : WORLD_WORDS[world] ?? world;
}

/** Пояснение для оператора: «Стенд HIL «Перемена»: колёса стоят, руль и цели — в симуляторе · время ×0,91». */
export function hilText(state: HilState): string {
  const world = hilWorldWords(state.world);
  const head = `Стенд HIL${world ? ` «${world}»` : ""}: колёса стоят, руль и цели — в симуляторе`;
  if (state.rtf === null || Math.abs(state.rtf - 1) < 0.05) return head;
  return `${head} · время ×${state.rtf.toFixed(2).replace(".", ",")}`;
}
