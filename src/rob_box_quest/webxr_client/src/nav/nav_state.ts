// Состояние навигации на клиенте (issue #3151) — чистый редьюсер.
//
// Источники: наши команды (nav_goal / nav_cancel) и события сервера
// (nav_goal_ack / nav_goal_nack / nav_status / nav_cancel_ack). Из него
// рисуются пин цели, кнопка отмены и строка NAV на status-HUD.
//
// Честность строки (ADR-0018): `nav_goal_ack` — это «цель ушла в Nav2», а
// не «Nav2 принял». Пока нет nav_status{accepted} — пишем «ОТПРАВЛЕНО», не
// «ЕДЕТ». Разрыв связи — «нет связи», а не последнее известное «едет».

import type { StatusLine } from "../scene/status_hud";

export type NavPhase =
  | "idle"
  | "sending" // nav_goal отправлен, ждём ack/nack
  | "sent" // ack: цель ушла в Nav2, Nav2 ещё не ответил
  | "accepted"
  | "active"
  | "succeeded"
  | "aborted"
  | "canceled"
  | "rejected" // Nav2 отказал
  | "nacked" // мост отказал до Nav2
  | "unknown"; // связь потеряна посреди цели

export interface NavGoal {
  seq: number;
  /** Цель в `map`. */
  x: number;
  y: number;
  yaw: number;
}

export interface NavState {
  phase: NavPhase;
  goal: NavGoal | null;
  distanceM: number | null;
  reason: string | null;
}

export const INITIAL_NAV_STATE: NavState = { phase: "idle", goal: null, distanceM: null, reason: null };

export type NavAction =
  | { kind: "sent"; goal: NavGoal }
  | { kind: "ack"; seq: number }
  | { kind: "nack"; seq: number | null; reason: string }
  | {
      kind: "status";
      state: string;
      seq: number;
      x: number;
      y: number;
      yaw: number;
      distanceM: number | null;
      reason: string | null;
    }
  | { kind: "disconnected" };

const TERMINAL = new Set<NavPhase>(["succeeded", "aborted", "canceled", "rejected", "nacked"]);
const STATUS_PHASES = new Set<string>(["accepted", "rejected", "active", "succeeded", "aborted", "canceled"]);

export function isGoalLive(state: NavState): boolean {
  return state.goal !== null && !TERMINAL.has(state.phase) && state.phase !== "idle";
}

export function reduceNav(state: NavState, action: NavAction): NavState {
  switch (action.kind) {
    case "sent":
      return { phase: "sending", goal: action.goal, distanceM: null, reason: null };
    case "ack":
      if (state.phase !== "sending" || state.goal?.seq !== action.seq) return state;
      return { ...state, phase: "sent" };
    case "nack":
      if (state.phase !== "sending") return state;
      if (action.seq !== null && state.goal?.seq !== action.seq) return state;
      return { ...state, phase: "nacked", reason: action.reason };
    case "status":
      return reduceStatus(state, action);
    case "disconnected":
      return isGoalLive(state) ? { ...state, phase: "unknown", distanceM: null } : state;
  }
}

function reduceStatus(state: NavState, a: Extract<NavAction, { kind: "status" }>): NavState {
  if (!STATUS_PHASES.has(a.state)) return state;
  const phase = a.state as NavPhase;
  const sameGoal = state.goal?.seq === a.seq;
  // Терминальный статус чужой цели не гасит нашу живую (сервер не шлёт
  // статусы вытесненных целей, но и не доверяем этому вслепую).
  if (!sameGoal && TERMINAL.has(phase) && isGoalLive(state)) return state;
  return {
    phase,
    goal: { seq: a.seq, x: a.x, y: a.y, yaw: a.yaw },
    // Feedback без distance_remaining не затирает известное расстояние.
    distanceM: a.distanceM ?? (sameGoal && phase === "active" ? state.distanceM : null),
    reason: a.reason
  };
}

/**
 * Причина `nav_status{aborted}`: Nav2 ответил «доехал», а робот далеко от цели (issue #5741). Так Nav2
 * закрывает цель, чей `follow_path` отменили извне; сервер успеху не верит и шлёт расстояние до цели в
 * `distance_remaining`.
 */
export const REASON_FAR_FROM_GOAL = "far_from_goal";

/**
 * Начало причины отказа, которую назвал сам Nav2: `error_code` итога цели (Nav2 1.5, Lyrical; у Nav2 Humble
 * итог пуст и таких причин нет). Имя строит сервер из констант установленного nav2_msgs —
 * `nav2_error_<источник>_<константа>` (core/nav_goal.py: nav2_error_names); код, у которого имени нет, идёт
 * числом: `nav2_error_4242`.
 */
export const NAV2_ERROR_PREFIX = "nav2_error_";

const REASON_TEXT: Record<string, string> = {
  floor_held: "руль у другого",
  // Цель ждала свободный руль, а арбитр его не выдал (#5766, input/goal_floor.ts).
  floor_not_granted: "руль не выдан",
  emergency_active: "аварийный стоп",
  nav2_unavailable: "Nav2 недоступен",
  bad_frame: "не тот кадр",
  bad_payload: "битая цель",
  nav2_rejected: "Nav2 отказал",
  // Консоль сама закрыла цель: от Nav2 15 с нет ни обратной связи, ни итога (nav2_goal.py).
  nav2_timeout: "Nav2 молчит",

  // Дальше — причины самого Nav2. Текст есть у навигатора, планировщика и контроллера: это они отвечают
  // оператору на «почему не поехал». Остальные (сглаживание, манёвры восстановления, новые коды) идут как
  // есть — см. reasonText.
  nav2_error_navigator_unknown: "сбой Nav2",
  nav2_error_navigator_failed_to_load_behavior_tree: "дерево не загружено",
  nav2_error_navigator_tf_error: "нет TF",
  nav2_error_navigator_timeout: "таймаут Nav2",
  // Узел дерева не отдал работу серверу Nav2: тот отказал или не ответил.
  nav2_error_goal_rejected: "сервер Nav2 отказал",
  nav2_error_send_goal_failure: "сервер Nav2 молчит",
  nav2_error_planner_unknown: "сбой планировщика",
  nav2_error_planner_invalid_planner: "нет планировщика",
  nav2_error_planner_tf_error: "планировщик: нет TF",
  nav2_error_planner_start_outside_map: "робот вне карты",
  nav2_error_planner_goal_outside_map: "цель вне карты",
  nav2_error_planner_start_occupied: "робот в препятствии",
  nav2_error_planner_goal_occupied: "цель в препятствии",
  nav2_error_planner_timeout: "поиск пути: таймаут",
  nav2_error_planner_no_valid_path: "нет пути",
  nav2_error_controller_unknown: "сбой контроллера",
  nav2_error_controller_invalid_controller: "нет контроллера",
  nav2_error_controller_tf_error: "контроллер: нет TF",
  nav2_error_controller_invalid_path: "путь негоден",
  // Контроллер не находит допустимой команды: сразу (no_valid_control) или дольше своего терпения.
  nav2_error_controller_patience_exceeded: "нет манёвра",
  nav2_error_controller_no_valid_control: "нет манёвра",
  // Сторож продвижения: робот не сдвинулся на нужное расстояние за отведённое время.
  nav2_error_controller_failed_to_make_progress: "застрял",
  nav2_error_controller_controller_timed_out: "таймаут контроллера",
  nav2_error_controller_timeout: "таймаут контроллера"
};

/**
 * Причины, у которых есть русский текст: по ним тест раскладки проверяет, что строка влезает в ячейку «ЦЕЛЬ».
 * Отсюда и длина текста — не больше 19 знаков: в две колонки наименьшим кеглем входит 31 знак, 12 из них
 * занимает «НЕ ПРИНЯТО: ».
 */
export const REASONS_WITH_TEXT: readonly string[] = Object.keys(REASON_TEXT);

export function reasonText(reason: string | null): string {
  if (!reason) return "";
  const known = REASON_TEXT[reason];
  if (known !== undefined) return known;
  if (!reason.startsWith(NAV2_ERROR_PREFIX)) return reason;
  // Причина Nav2 без своего текста: слова самого Nav2 без служебного начала, код без имени — «код N».
  const rest = reason.slice(NAV2_ERROR_PREFIX.length);
  return /^\d+$/.test(rest) ? `код Nav2 ${rest}` : rest.replace(/_/g, " ");
}

/** Строка NAV для status-HUD. `null` — навигации нет, строку не показываем. */
export function navStatusLine(state: NavState, aiming: boolean): StatusLine | null {
  if (aiming) return { label: "NAV", value: "ПРИЦЕЛ: пол", level: "warn" };
  switch (state.phase) {
    case "idle":
      return null;
    case "sending":
      return { label: "NAV", value: "отправка…", level: "unknown" };
    case "sent":
      return { label: "NAV", value: "ОТПРАВЛЕНО", level: "unknown" };
    case "accepted":
      return { label: "NAV", value: "ПРИНЯТО", level: "ok" };
    case "active":
      return {
        label: "NAV",
        value: state.distanceM !== null ? `ЕДЕТ ${state.distanceM.toFixed(1)} м` : "ЕДЕТ",
        level: "ok"
      };
    case "succeeded":
      return { label: "NAV", value: "ПРИЕХАЛ", level: "ok" };
    case "canceled":
      return { label: "NAV", value: "ОТМЕНЕНО", level: "unknown" };
    case "aborted":
      if (state.reason === REASON_FAR_FROM_GOAL) {
        // Не «сдался»: Nav2 сам назвал это успехом. Оператору важно одно — робот не у цели и сколько до неё.
        return {
          label: "NAV",
          value: state.distanceM !== null ? `НЕ ДОЕХАЛ: ${state.distanceM.toFixed(1)} м` : "НЕ ДОЕХАЛ",
          level: "bad"
        };
      }
      return { label: "NAV", value: withReason("СДАЛСЯ", state.reason), level: "bad" };
    case "rejected":
      return { label: "NAV", value: withReason("ОТКАЗ", state.reason), level: "bad" };
    case "nacked":
      return { label: "NAV", value: withReason("НЕ ПРИНЯТО", state.reason), level: "bad" };
    case "unknown":
      return { label: "NAV", value: "нет связи", level: "warn" };
  }
}

function withReason(head: string, reason: string | null): string {
  const r = reasonText(reason);
  return r ? `${head}: ${r}` : head;
}
