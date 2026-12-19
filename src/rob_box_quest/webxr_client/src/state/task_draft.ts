// Задание личности от ТАРС на крыле ТАРС 2 (issue #5917, слово владельца 15.12: «оператор далеко, говорит только с
// ТАРС: найди шутки → выдай личности задание»).
//
// Источник — итог хода ТАРС `avatar_command_result` (quest_node: /avatar/command_result). У тула `personality_task`
// элемент `tool_calls` несёт черновик (operator_turns.TOOL_CALL_DATA, PR #5925):
//
//   вопрос:     {name, status: "rejected", reason: "needs_task_confirmation", task, chars, outcome: "asked", question}
//   отправлено: {name, status: "done", reason: "", task, chars, summary}
//   отказ:      {name, status: "rejected", reason: "task_empty" | "task_publish_failed", summary}
//
// Чистая логика без canvas/DOM: что показать и сколько держать. Черновик — то, что ТАРС предлагает отправить; правка
// оператора приходит новым черновиком целиком и заменяет прежний (номер правки растёт). Отправленное держится минуту —
// дальше личность строит план, его видно на «ГОЛОВЕ».

export type TaskDraftOutcome = "asked" | "sent" | "rejected";

export interface TaskDraft {
  outcome: TaskDraftOutcome;
  /** Текст задания (абзацы через `\n`); у отказа «пустое задание» — пусто. */
  task: string;
  /** Знаков в задании — как посчитал тул. */
  chars: number;
  /** Код отказа (`task_empty`, `task_publish_failed` …); у вопроса и отправки — пусто. */
  reason: string;
  /** Что ТАРС спросил вслух (у вопроса) или что сказал по факту (у отправки и отказа). */
  said: string;
  /** Уточнение к уже отправленному заданию (ядро #6040, `amend`): ушло сразу, без нового «да, отправляй». */
  amend: boolean;
}

export const TASK_DRAFT_TOOL = "personality_task";
const NEEDS_CONFIRMATION = "needs_task_confirmation";
/** Текст длиннее не показываем: тул режет до 2000, запас — на чужой издатель. */
export const TASK_TEXT_MAX = 4000;

/** Сколько держать на крыле: черновик ждёт ответа оператора, отправленное и отказ — чтобы успеть прочитать. */
export const TASK_DRAFT_HOLD_MS: Record<TaskDraftOutcome, number> = {
  asked: 600_000,
  sent: 60_000,
  rejected: 30_000
};

const REASON_WORDS: Record<string, string> = {
  task_empty: "задание пустое",
  task_publish_failed: "сбой связи с диалогом",
  timeout: "не успел",
  error: "ошибка"
};

export function reasonWords(reason: string): string {
  return REASON_WORDS[reason] ?? reason;
}

const isRecord = (value: unknown): value is Record<string, unknown> => typeof value === "object" && value !== null;
const text = (value: unknown): string => (typeof value === "string" ? value : "");

function outcomeOf(call: Record<string, unknown>): TaskDraftOutcome {
  if (call.status === "done") return "sent";
  if (call.reason === NEEDS_CONFIRMATION || call.outcome === "asked") return "asked";
  return "rejected";
}

/**
 * Итог хода ТАРС → черновик задания личности или null (не итог ТАРС, тула не было, данные битые). Если тул звали в
 * ходе несколько раз — берётся последний вызов. Вопрос без текста задания — не черновик: показывать нечего.
 */
export function parseTaskDraft(event: unknown): TaskDraft | null {
  if (!isRecord(event) || event.type !== "avatar_command_result" || !Array.isArray(event.tool_calls)) return null;
  const calls = event.tool_calls.filter((call): call is Record<string, unknown> => isRecord(call) && call.name === TASK_DRAFT_TOOL);
  const call = calls[calls.length - 1];
  if (call === undefined) return null;
  const outcome = outcomeOf(call);
  const task = text(call.task).slice(0, TASK_TEXT_MAX);
  if (outcome !== "rejected" && task.trim() === "") return null;
  const chars = typeof call.chars === "number" && Number.isFinite(call.chars) && call.chars >= 0 ? call.chars : task.length;
  return {
    outcome,
    task,
    chars,
    reason: outcome === "rejected" ? text(call.reason) || "error" : "",
    said: text(outcome === "asked" ? call.question : call.summary),
    amend: call.amend === true || (isRecord(call.data) && call.data.amend === true)
  };
}

export interface TaskDraftShown {
  draft: TaskDraft;
  /** Номер черновика подряд (правки до отправки или закрытия): 1, 2, … */
  revision: number;
  /** Когда пришёл, часы шлема. */
  atMs: number;
}

/** Что сейчас на крыле и когда уйти. `apply`, `dismiss`, `tick` возвращают, поменялся ли показ. */
export class TaskDraftState {
  private shown: TaskDraftShown | null = null;
  private closeAtMs = 0;

  get current(): TaskDraftShown | null {
    return this.shown;
  }

  apply(draft: TaskDraft, nowMs: number): boolean {
    const previous = this.shown;
    const revision = draft.outcome === "asked" && previous?.draft.outcome === "asked" ? previous.revision + 1 : 1;
    // Отправка и отказ — про тот же черновик: номер правки остаётся.
    const kept = draft.outcome !== "asked" && previous !== null ? previous.revision : revision;
    // Уточнение к отправленному заданию, пока задание на экране, — строкой под ним (ядро #6040).
    const base = draft.amend && previous?.draft.outcome === "sent" ? previous.draft.task : null;
    const shown = base !== null ? { ...draft, task: `${base}\n\nУТОЧНЕНИЕ: ${draft.task}` } : draft;
    this.shown = { draft: shown, revision: kept, atMs: nowMs };
    this.closeAtMs = nowMs + TASK_DRAFT_HOLD_MS[draft.outcome];
    return true;
  }

  dismiss(): boolean {
    if (this.shown === null) return false;
    this.shown = null;
    return true;
  }

  tick(nowMs: number): boolean {
    if (this.shown === null || nowMs < this.closeAtMs) return false;
    this.shown = null;
    return true;
  }
}
