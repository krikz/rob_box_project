// Куда робот едет на самом деле — цель Nav2 от любого источника (событие `nav_activity`, core/nav_activity.py).
//
// Замечание владельца из шлема 18.12.2026 07:33Z: «голова не всегда показывает текущие цели робота: он ещё ехал в
// холл, а в целях было уже пусто». «ЗАДАЧИ» и «ИСПОЛНЯЕТСЯ» знают только то, что делает диалог; поездка, отправленная
// мимо него (скрипт стенда, тул из Telegram, план мостика), или цель, которую Nav2 ещё ведёт после того, как диалог
// свою закрыл, там не видна. Консоль смотрит на сам Nav2 и называет цель именем точки реестра у конца пути.

/** Поездка без вестей от консоли дольше этого — уже не факт: весть идёт раз в секунду, пока цель в работе. */
export const NAV_ACTIVITY_STALE_MS = 5000;

export interface NavActivity {
  active: boolean;
  /** Имя точки реестра у конца пути; null — рядом точки нет или путь ещё не пришёл. */
  target: string | null;
  /** Остаток пути по Nav2, м; null — обратной связи нет. */
  distanceM: number | null;
  /** Сколько раз Nav2 выручал себя (повороты на месте, откат). */
  recoveries: number | null;
  /** Сколько цель уже идёт, с — на момент события. */
  ageS: number;
  /** Цель дала сама консоль (план мостика, руль автопилоту): `source: "console"` у события. */
  fromConsole: boolean;
}

const finite = (value: unknown): number | null => (typeof value === "number" && Number.isFinite(value) ? value : null);

/** Событие `nav_activity` → состояние; чужое или битое — null. */
export function parseNavActivity(raw: unknown): NavActivity | null {
  const event = raw as Record<string, unknown> | null;
  if (!event || event.type !== "nav_activity" || typeof event.active !== "boolean") return null;
  if (!event.active) return { active: false, target: null, distanceM: null, recoveries: null, ageS: 0, fromConsole: false };
  const target = typeof event.target === "string" && event.target.trim() ? event.target.trim() : null;
  const distance = finite(event.distance_m);
  const recoveries = finite(event.recoveries);
  return {
    active: true,
    target,
    distanceM: distance !== null && distance >= 0 ? distance : null,
    recoveries: recoveries !== null && recoveries >= 0 ? Math.round(recoveries) : null,
    ageS: Math.max(0, finite(event.age_s) ?? 0),
    fromConsole: event.source === "console"
  };
}

/** Остаток пути словами: «4,2 м». */
function metres(value: number): string {
  return `${value.toFixed(1).replace(".", ",")} м`;
}

/** Куда едет: «→ холл», без имени точки — «к точке на карте». */
function heading(activity: NavActivity): string {
  return activity.target !== null ? `→ ${activity.target}` : "к точке на карте";
}

/** Поездка на панели «КАРТА»: «ЕДЕТ → холл · 4,2 м». */
export function rideText(activity: NavActivity): string {
  const head = `ЕДЕТ ${heading(activity)}`;
  return activity.distanceM !== null ? `${head} · ${metres(activity.distanceM)}` : head;
}

/**
 * Строка «ИСПОЛНЯЕТСЯ» на «ГОЛОВЕ»: «▶ едет → холл · 4,2 м · 35 с · от диалога». Без имени точки — «к точке на карте».
 * `since` — уже готовая подпись длительности, `who` — чья цель (пусто — не писать); цели нет — null.
 */
export function navActivityLine(activity: NavActivity | null, since: string, who = ""): string | null {
  if (activity === null || !activity.active) return null;
  const parts = [`▶ едет ${heading(activity)}`];
  if (activity.distanceM !== null) parts.push(metres(activity.distanceM));
  parts.push(since);
  if (who) parts.push(who);
  if (activity.recoveries !== null && activity.recoveries > 0) parts.push(`выручался ×${activity.recoveries}`);
  return parts.join(" · ");
}
