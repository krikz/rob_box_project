// Плитка «СТАНЦИЯ» (#6302): докстанция с мостика — чистый редьюсер, как nav/nav_state.ts.
//
// Источники: наши команды (`dock {action}` / `dock_cancel`) и события консоли (`dock_ack` / `dock_nack` /
// `dock_status` / `dock_cancel_ack`; server/dock_cmd.py и dock_bridge.py). Из него рисуются плитка «СТАНЦИЯ» в
// шлеме и блок «Станция» на пульте.
//
// Честность строки (ADR-0018): `dock_ack` — это «команда ушла в сервер стыковки», а не «стыкуемся». Пока нет
// `dock_status{accepted}` — пишем «ОТПРАВЛЕНО». Разрыв связи — «нет связи», а не последнее известное «заезжаю».
// `dock_status` консоль рассылает всем сеансам: стыковку, начатую другим оператором, плитка тоже показывает.

import type { DockCancelCmd, DockCmd } from "../wire/protocol_generated";

/** Что сделать: встать на станцию или съехать с неё (поле `action` команды `dock`). */
export type DockAction = "dock" | "undock";

export type DockPhase =
  | "idle"
  | "sending" // dock отправлен, ждём ack/nack консоли
  | "sent" // ack: команда ушла в сервер стыковки, он ещё не ответил
  | "accepted"
  | "active"
  | "succeeded"
  | "aborted"
  | "canceled"
  | "rejected" // сервер стыковки отказал
  | "nacked" // консоль отказала до сервера стыковки
  | "unknown"; // связь потеряна посреди стыковки

export interface DockState {
  phase: DockPhase;
  seq: number | null;
  action: DockAction | null;
  /** Шаг стыковки из `DockRobot.Feedback.state` (`nav_to_staging_pose`, `controlling`, …). */
  step: string | null;
  retries: number | null;
  elapsedS: number | null;
  reason: string | null;
}

export const INITIAL_DOCK_STATE: DockState = {
  phase: "idle",
  seq: null,
  action: null,
  step: null,
  retries: null,
  elapsedS: null,
  reason: null
};

export type DockUpdate =
  | { kind: "sent"; seq: number; action: DockAction }
  | { kind: "ack"; seq: number }
  | { kind: "nack"; seq: number | null; reason: string }
  | {
      kind: "status";
      state: string;
      seq: number;
      action: DockAction;
      step: string | null;
      retries: number | null;
      elapsedS: number | null;
      reason: string | null;
    }
  | { kind: "disconnected" };

const TERMINAL = new Set<DockPhase>(["succeeded", "aborted", "canceled", "rejected", "nacked"]);
const STATUS_PHASES = new Set<string>(["accepted", "rejected", "active", "succeeded", "aborted", "canceled"]);
const DOCK_EVENT_TYPES = new Set<string>(["dock_ack", "dock_nack", "dock_status", "dock_cancel_ack"]);

export function isDockAction(value: unknown): value is DockAction {
  return value === "dock" || value === "undock";
}

/** Стыковка или съезд идут (или их судьба неизвестна после разрыва): вместо двух кнопок — «ОТМЕНА». */
export function isDockLive(state: DockState): boolean {
  return state.seq !== null && state.phase !== "idle" && !TERMINAL.has(state.phase);
}

export function reduceDock(state: DockState, update: DockUpdate): DockState {
  switch (update.kind) {
    case "sent":
      return { ...INITIAL_DOCK_STATE, phase: "sending", seq: update.seq, action: update.action };
    case "ack":
      if (state.phase !== "sending" || state.seq !== update.seq) return state;
      return { ...state, phase: "sent" };
    case "nack":
      if (state.phase !== "sending") return state;
      if (update.seq !== null && state.seq !== update.seq) return state;
      return { ...state, phase: "nacked", reason: update.reason };
    case "status":
      return reduceStatus(state, update);
    case "disconnected":
      return isDockLive(state) ? { ...state, phase: "unknown" } : state;
  }
}

function reduceStatus(state: DockState, update: Extract<DockUpdate, { kind: "status" }>): DockState {
  if (!STATUS_PHASES.has(update.state)) return state;
  const phase = update.state as DockPhase;
  const sameRun = state.seq === update.seq && state.action === update.action;
  // Итог чужой стыковки не гасит нашу живую (консоль ведёт одну за раз, но не доверяем этому вслепую).
  if (!sameRun && TERMINAL.has(phase) && isDockLive(state)) return state;
  const keep = sameRun && phase === "active";
  return {
    phase,
    seq: update.seq,
    action: update.action,
    // Обратная связь без шага (или итог) не затирает известное — но итог шаг не показывает.
    step: update.step ?? (keep ? state.step : null),
    retries: update.retries ?? (sameRun ? state.retries : null),
    elapsedS: update.elapsedS ?? (keep ? state.elapsedS : null),
    reason: update.reason
  };
}

function num(value: unknown): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

function str(value: unknown): string | null {
  return typeof value === "string" && value.length > 0 ? value : null;
}

/** Событие консоли о стыковке → обновление состояния. `null` — не про стыковку или ничего не меняет. */
export function dockUpdateFromEvent(event: unknown): DockUpdate | null {
  const ev = event as Record<string, unknown> | null;
  if (!ev || typeof ev !== "object") return null;
  switch (ev.type) {
    case "dock_ack": {
      const seq = num(ev.seq);
      return seq === null ? null : { kind: "ack", seq };
    }
    case "dock_nack":
      return { kind: "nack", seq: num(ev.seq), reason: str(ev.reason) ?? "bad_payload" };
    case "dock_status": {
      const seq = num(ev.seq);
      const state = str(ev.state);
      if (seq === null || state === null || !isDockAction(ev.action)) return null;
      return {
        kind: "status",
        state,
        seq,
        action: ev.action,
        step: str(ev.step),
        retries: num(ev.retries),
        elapsedS: num(ev.elapsed_s),
        reason: str(ev.reason)
      };
    }
    default:
      return null;
  }
}

/** Событие из семейства стыковки (включая `dock_cancel_ack`: итог отмены придёт отдельным `dock_status`). */
export function isDockEvent(event: unknown): boolean {
  const type = (event as { type?: unknown } | null)?.type;
  return typeof type === "string" && DOCK_EVENT_TYPES.has(type);
}

/** Команда «встать на станцию» / «съехать». */
export function dockCommand(seq: number, action: DockAction): DockCmd {
  return { cmd: "dock", ts_ms: Date.now(), seq, action };
}

/** Команда «отменить стыковку или съезд» (консоль принимает её и без руля, как `nav_cancel`). */
export function dockCancelCommand(): DockCancelCmd {
  return { cmd: "dock_cancel", ts_ms: Date.now() };
}

/** Команда, ждавшая руля, отменена оператором: на плитке «ОТМЕНЕНО» той же команды, как статус консоли. */
export function dockCanceledUpdate(cmd: DockCmd): DockUpdate {
  return {
    kind: "status",
    state: "canceled",
    seq: cmd.seq,
    action: cmd.action,
    step: null,
    retries: null,
    elapsedS: null,
    reason: null
  };
}

/** Причина отказа страницы: команда не ушла — связи нет. */
export const REASON_NO_LINK = "no_link";

/** Первый номер команд сеанса: `dock_status` уходит всем сеансам, номера разных страниц не должны совпадать. */
export function firstDockSeq(random: () => number = Math.random): number {
  return 1 + Math.floor(random() * 1_000_000);
}

// ── Слова плитки ─────────────────────────────────────────────────────────

/** Шаги стыковки (`DockRobot.Feedback.state` по имени константы nav2_msgs). */
const STEP_TEXT: Record<string, string> = {
  nav_to_staging_pose: "ЕДУ К СТАНЦИИ",
  initial_perception: "ИЩУ СТАНЦИЮ",
  controlling: "ЗАЕЗЖАЮ",
  wait_for_charge: "ЖДУ ЗАРЯД",
  retry: "ПОВТОР"
};

/**
 * Причины отказа: консоли (`dock_nack`), страницы (руль под команду не выдан) и самого сервера стыковки — имя
 * константы итога `DockRobot` / `UndockRobot` строчными (dock_bridge.py: dock_error_names). Не длиннее 15 знаков: на
 * плитке в шлеме «НЕ ВСТАЛ: …» идёт в две строки по 14 знаков (scene/dock_tile.ts, проверяет tests/dock.test.ts).
 */
const REASON_TEXT: Record<string, string> = {
  [REASON_NO_LINK]: "нет связи",
  bad_payload: "битая команда",
  floor_held: "руль у другого",
  floor_not_granted: "руль не выдан",
  emergency_active: "аварийный стоп",
  dock_unavailable: "нет стыковки",
  dock_busy: "уже идёт",
  dock_rejected: "сервер отказал",
  // Консоль сама закрыла стыковку: сервер дольше срока молчит (dock_bridge.py, DOCK_RESULT_TIMEOUT_S).
  dock_timeout: "сервер молчит",
  dock_not_in_db: "нет в базе",
  dock_not_valid: "не та станция",
  failed_to_stage: "не подъехал",
  failed_to_detect_dock: "не вижу станцию",
  failed_to_control: "не вышло",
  failed_to_charge: "нет заряда",
  timeout: "время вышло",
  unknown: "сбой стыковки",
  goal_rejected: "Nav2 отказал",
  send_goal_failure: "Nav2 молчит"
};

/** Причины с русским текстом — по ним тест проверяет длину строки плитки. */
export const DOCK_REASONS_WITH_TEXT: readonly string[] = Object.keys(REASON_TEXT);

export function dockReasonText(reason: string | null): string {
  if (!reason) return "";
  const known = REASON_TEXT[reason];
  if (known !== undefined) return known;
  if (reason.startsWith("send_failed") || reason.startsWith("result_failed")) return "сбой связи";
  const code = /^dock_error_(\d+)$/.exec(reason);
  return code ? `код ${code[1]}` : reason.replace(/_/g, " ");
}

export type DockLevel = "idle" | "ok" | "warn" | "bad" | "unknown";

/** Виден ли узлу консоли сервер стыковки робота (`robot_status.dock_service`); старый узел поля не шлёт — `unknown`. */
export type DockServer = "ok" | "missing" | "unknown";

/** Строка плитки, пока ничего не идёт, а сервера стыковки у робота нет (станции пока нет). */
export const DOCK_NO_SERVER_LINE = "НЕТ СТЫКОВКИ";

/** Что показать: строка состояния, её тон и какие кнопки доступны. */
export interface DockView {
  line: string;
  level: DockLevel;
  /** Идёт стыковка или съезд — показать «ОТМЕНА» вместо «НА СТАНЦИЮ» / «СО СТАНЦИИ». */
  live: boolean;
  /** «НА СТАНЦИЮ» / «СО СТАНЦИИ» можно нажать: связь есть, стопа нет, ничего не идёт, сервер стыковки не пропал. */
  canSend: boolean;
}

/** Подписи кнопок — общие у шлема и пульта. */
export const DOCK_BUTTON_WORDS = {
  dock: "НА СТАНЦИЮ",
  undock: "СО СТАНЦИИ",
  cancel: "ОТМЕНА"
} as const;

export const DOCK_TITLE = "СТАНЦИЯ";

/** Строка состояния плитки. */
export function dockLine(state: DockState): { line: string; level: DockLevel } {
  const undock = state.action === "undock";
  switch (state.phase) {
    case "idle":
      return { line: "", level: "idle" };
    case "sending":
      return { line: "отправка…", level: "unknown" };
    case "sent":
      return { line: "ОТПРАВЛЕНО", level: "unknown" };
    case "accepted":
      return { line: "ПРИНЯТО", level: "ok" };
    case "active": {
      const head = undock ? "СЪЕЗЖАЮ" : (state.step && STEP_TEXT[state.step]) || "СТЫКУЮСЬ";
      const retry = state.retries ? ` · ${state.retries}` : "";
      return { line: head + retry, level: "ok" };
    }
    case "succeeded":
      return { line: undock ? "СЪЕХАЛ" : "НА СТАНЦИИ", level: "ok" };
    case "canceled":
      return { line: "ОТМЕНЕНО", level: "unknown" };
    case "aborted":
      return { line: withReason(undock ? "НЕ СЪЕХАЛ" : "НЕ ВСТАЛ", state.reason), level: "bad" };
    case "rejected":
      return { line: withReason("ОТКАЗ", state.reason), level: "bad" };
    case "nacked":
      return { line: withReason("НЕ ПРИНЯТО", state.reason), level: "bad" };
    case "unknown":
      return { line: "нет связи", level: "warn" };
  }
}

export function dockView(
  state: DockState,
  link: { connected: boolean; stop: boolean; server?: DockServer }
): DockView {
  const live = isDockLive(state);
  // Сервера нет — нажимать незачем: консоль ответила бы «нет стыковки». «Неизвестно» кнопки не гасит: узел старше
  // или робот не слышен (о нём уже говорит таблица статуса).
  const noServer = link.server === "missing";
  const shown =
    noServer && state.phase === "idle"
      ? { line: DOCK_NO_SERVER_LINE, level: "unknown" as DockLevel }
      : dockLine(state);
  return { ...shown, live, canSend: link.connected && !link.stop && !live && !noServer };
}

function withReason(head: string, reason: string | null): string {
  const text = dockReasonText(reason);
  return text ? `${head}: ${text}` : head;
}
