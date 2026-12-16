// Режим «наедине» ТАРС на мостике (#5972, слово владельца 16.12): «тарс, мы наедине» — ТАРС слушает фразы шлема без
// позывного, «мы не одни» или долгая тишина — снова по позывному. Решает супервизор (защёлкнутая тема
// `/avatar/alone_mode`), узел консоли кладёт его в событие `tars_status` полями `alone` и `alone_until_ms`. Здесь —
// только как это показать: строка «зовут» на ТАРС 1 и тост на смену. Таймера у шлема нет: выключение приходит само.
//
// У Личности свой режим («роббокс, мы наедине», dialog_node, `/dialog/alone_mode`): поля `personality_alone` и
// `personality_alone_until_ms`. Он показывается в строке «рядом» блока «КОНТЕКСТ» — Личность сейчас отвечает людям у
// робота без вейка. Тостов для него нет: это не голос оператора.

/** Режим «наедине», как его прислала консоль. */
export interface AloneMode {
  on: boolean;
  /** До какого момента режим держится без фраз, мс unix (часы платы Sound); null — не сказали. */
  untilMs: number | null;
}

export const ALONE_OFF: AloneMode = Object.freeze({ on: false, untilMs: null });

/**
 * Запас на расхождение часов шлема и платы Sound, мс: супервизор снимает режим по сроку тиком раз в 5 с, и выключение
 * около срока считается выключением по тишине.
 */
export const ALONE_EXPIRY_SLACK_MS = 15_000;

/** Чей режим читать из `tars_status`: ТАРС (`alone`) или Личности (`personality_alone`). */
export type AloneField = "alone" | "personality_alone";

/** Поля режима из события `tars_status`; не `tars_status` — null. Нет поля — режим выключен. */
export function parseAloneMode(event: unknown, field: AloneField = "alone"): AloneMode | null {
  if (typeof event !== "object" || event === null) return null;
  const e = event as Record<string, unknown>;
  if (e.type !== "tars_status") return null;
  if (e[field] !== true) return ALONE_OFF;
  const until = e[`${field}_until_ms`];
  return { on: true, untilMs: typeof until === "number" && Number.isFinite(until) ? until : null };
}

/** Строка «зовут» на ТАРС 1, пока режим включён: позывной не нужен. Выключен — null (строка как была). */
export function aloneWakeText(mode: AloneMode, clock: (ms: number) => string): string | null {
  if (!mode.on) return null;
  return mode.untilMs === null ? "без позывного (наедине)" : `без позывного (наедине) до ${clock(mode.untilMs)}`;
}

/**
 * Строка «рядом» на ТАРС 1: кого узнали по голосу и, если Личность в режиме «наедине», — до какого времени. Режим
 * выключен — узнанный как есть (или ничего).
 */
export function aloneNearbyText(
  nearby: string | null | undefined,
  mode: AloneMode,
  clock: (ms: number) => string
): string | null | undefined {
  if (!mode.on) return nearby;
  const alone = mode.untilMs === null ? "наедине" : `наедине до ${clock(mode.untilMs)}`;
  return nearby ? `${nearby} · ${alone}` : alone;
}

/**
 * Тост на смену режима; без смены — null. Выключение, когда срок уже вышел, — по тишине; раньше срока — фразой
 * «мы не одни» (или другим выходом супервизора).
 */
export function aloneTransitionText(prev: AloneMode, next: AloneMode, nowMs: number): string | null {
  if (!prev.on && next.on) return "Наедине: ТАРС слушает без позывного";
  if (prev.on && !next.on) {
    const expired = prev.untilMs !== null && nowMs >= prev.untilMs - ALONE_EXPIRY_SLACK_MS;
    return expired
      ? "Наедине выключено: долго не было фраз — ТАРС снова по позывному"
      : "Наедине выключено — ТАРС снова по позывному";
  }
  return null;
}
