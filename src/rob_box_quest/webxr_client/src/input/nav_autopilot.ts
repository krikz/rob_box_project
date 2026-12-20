// Автопилот цели с мостика (#5761, вариант 1). Слово владельца: 14.12.2026 13:38Z в Telegram ему сказано «после цели
// мостик сам отдаёт руль, стик возвращает его оператору — хочешь иначе, скажи»; возражений не было.
//
// Пока руль у оператора, арбитр робота держит замок `/teleop_lock` (twist_mux, приоритет 90), и Nav2 (приоритет 10)
// не слышен: цель принята, строка NAV пишет «ЕДЕТ», а робот стоит (замер на стенде 14.12, карточка #5761). Поэтому,
// как только цель ушла в Nav2 (`nav_goal_ack`), мостик сам снимает взвод и отдаёт руль — робот едет к цели, плитка
// «УПРАВЛЕНИЕ» пишет «автопилот: к цели». Взять руль снова (клик стика в шлеме, «Взять руль» на пульте) — значит
// отменить эту цель: иначе она проснулась бы, как только руль отпустят. «ОТМЕНА» и аварийный стоп — как прежде
// (`nav_cancel` консоль принимает и без руля).
//
// Чистая логика без DOM и сокета; `main.ts` применяет решения (руль отпускает `releaseFloorAndDisarm`).

import { isGoalLive, type NavState } from "../nav/nav_state";
import { isDockLive, type DockAction, type DockState } from "../state/dock";

/** Пояснение на плитке «УПРАВЛЕНИЕ», пока автопилот ведёт цель (две строки по 11 знаков, `armNoteLines`). */
export const AUTOPILOT_NOTE = "автопилот: к цели";

/** Тост на экране (в шлеме тостов не видно — там плитка). */
export const AUTOPILOT_TOAST = "Руль отдан автопилоту: робот едет к цели. Взять руль — значит отменить цель.";

/** Держит ли этот сеанс руль: взвод стоит, заявка ждёт ответа или руль взят на пульте без взвода. */
export interface FloorHold {
  armed: boolean;
  requested: boolean;
  floorMine: boolean;
}

/**
 * Отдать ли руль автопилоту по событию консоли. `nav` — состояние навигации уже после этого события. Возвращает
 * номер цели, которую повёл автопилот, или `null`: событие не «цель ушла в Nav2», подтверждена не наша живая цель
 * или руль и так не у нас.
 */
export function autopilotHandover(event: unknown, nav: NavState, hold: FloorHold): number | null {
  const ack = event as { type?: unknown; seq?: unknown } | null;
  if (ack?.type !== "nav_goal_ack" || typeof ack.seq !== "number") return null;
  if (!isGoalLive(nav) || nav.goal?.seq !== ack.seq) return null;
  return hold.armed || hold.requested || hold.floorMine ? ack.seq : null;
}

/** Цель, отданная автопилоту, ещё жива: плитка пишет «автопилот», а взять руль — значит её отменить. */
export function autopilotGoalLive(seq: number | null, nav: NavState): boolean {
  return seq !== null && isGoalLive(nav) && nav.goal?.seq === seq;
}

// ── Стыковка (#6302, плитка «СТАНЦИЯ») ─────────────────────────────────────
// Подъезд к станции — цель Nav2, заезд — контроллер сервера стыковки; оба слышны роботу только без замка руля.
// Поэтому после `dock_ack` мостик отдаёт руль так же, как после `nav_goal_ack`, а взять руль — значит отменить
// стыковку.

/** Пояснение на плитке «УПРАВЛЕНИЕ», пока автопилот ведёт стыковку или съезд. */
export const DOCK_AUTOPILOT_NOTES: Record<DockAction, string> = {
  dock: "автопилот: на станцию",
  undock: "автопилот: со станции"
};

export const DOCK_AUTOPILOT_TOAST = "Руль отдан автопилоту: робот идёт к станции. Взять руль — значит отменить стыковку.";

/**
 * Отдать ли руль автопилоту по событию консоли о стыковке. `dock` — состояние уже после события. Возвращает номер
 * команды, которую повёл автопилот, или `null`: не «команда ушла в сервер стыковки», не наша живая команда или руль
 * и так не у нас.
 */
export function dockHandover(event: unknown, dock: DockState, hold: FloorHold): number | null {
  const ack = event as { type?: unknown; seq?: unknown } | null;
  if (ack?.type !== "dock_ack" || typeof ack.seq !== "number") return null;
  if (!isDockLive(dock) || dock.seq !== ack.seq) return null;
  return hold.armed || hold.requested || hold.floorMine ? ack.seq : null;
}

/** Стыковка, отданная автопилоту, ещё идёт. */
export function dockAutopilotLive(seq: number | null, dock: DockState): boolean {
  return seq !== null && isDockLive(dock) && dock.seq === seq;
}
