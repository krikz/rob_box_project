// Мок-робот симулятора: задание личности от ТАРС (issue #5917) — итог хода ТАРС `avatar_command_result`, как его
// шлёт узел консоли (quest_node: /avatar/command_result), с элементом `tool_calls` тула `personality_task`
// (operator_turns.TOOL_CALL_DATA, PR #5925).
//
// В том же круге, что сценарий «ГОЛОВЫ» (sim_mind.ts, 60 с): на 52-й секунде ТАРС показывает черновик и спрашивает
// «Отправляю?», на 57-й — «Отправил». Экран задания на крыле ТАРС 2 виден с 52-й секунды до минуты после отправки.

import { SIM_MIND_CYCLE_S } from "./sim_mind";

export const SIM_TASK_TEXT = [
  "Проедь по порядку: аудитория 208, аудитория 209, деканат.",
  "В каждой точке поздоровайся и расскажи одну свежую шутку про программистов — разные, без повторов:",
  "1) «Программист ставит на тумбочку два стакана: с водой — если захочет пить, пустой — если не захочет».",
  "2) «Сколько программистов нужно, чтобы вкрутить лампочку? Ни одного — это аппаратная проблема».",
  "3) «Оптимист видит стакан наполовину полным, пессимист — наполовину пустым, программист — в два раза больше нужного».",
  "После шутки спроси, понравилась ли, подожди ответа 10 секунд и поезжай дальше. В деканате пожелай хорошего вечера."
].join("\n");

interface SimTaskDraftStep {
  /** Секунда круга. */
  at: number;
  call: Record<string, unknown>;
}

const QUESTION = `Отправляю личности задание: «${SIM_TASK_TEXT.split("\n")[0]}…»? Скажи «да, отправляй».`;
const SENT = `Отправил личности задание (${SIM_TASK_TEXT.length} знаков).`;

export const SIM_TASK_DRAFT_SCRIPT: readonly SimTaskDraftStep[] = [
  {
    at: 52,
    call: {
      name: "personality_task",
      status: "rejected",
      reason: "needs_task_confirmation",
      task: SIM_TASK_TEXT,
      chars: SIM_TASK_TEXT.length,
      outcome: "asked",
      question: QUESTION
    }
  },
  {
    at: 57,
    call: {
      name: "personality_task",
      status: "done",
      reason: "",
      task: SIM_TASK_TEXT,
      chars: SIM_TASK_TEXT.length,
      summary: SENT
    }
  }
];

export class SimTaskDraft {
  private cycle = 0;
  private index = 0;

  constructor(private readonly startMs: number) {}

  /** Итоги хода ТАРС, которым к `nowMs` пора уйти клиентам. */
  due(nowMs: number): Record<string, unknown>[] {
    const out: Record<string, unknown>[] = [];
    for (;;) {
      const step = SIM_TASK_DRAFT_SCRIPT[this.index];
      const atMs = this.startMs + (this.cycle * SIM_MIND_CYCLE_S + step.at) * 1000;
      if (atMs > nowMs) break;
      const asked = step.call.status !== "done";
      out.push({
        type: "avatar_command_result",
        request_id: `quest:sim:${atMs}`,
        ok: true,
        summary: asked ? QUESTION : SENT,
        tool_calls: [step.call],
        ts_ms: nowMs
      });
      this.index += 1;
      if (this.index >= SIM_TASK_DRAFT_SCRIPT.length) {
        this.index = 0;
        this.cycle += 1;
      }
    }
    return out;
  }
}
