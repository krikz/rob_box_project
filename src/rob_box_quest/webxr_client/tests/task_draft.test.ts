// Задание личности от ТАРС на крыле ТАРС 2 (issue #5917): разбор итога хода ТАРС, сколько держать, что на экране,
// экран поверх «ГОЛОВЫ», мок симулятора и проводка.

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { SIM_TASK_TEXT, SimTaskDraft } from "../src/dev/sim_task_draft";
import { SIM_MIND_CYCLE_S } from "../src/dev/sim_mind";
import { createMindPanel } from "../src/scene/mind_panel";
import {
  TASK_DRAFT_CLOSE_TARGET_ID,
  TASK_DRAFT_MAX_PAGES,
  TASK_DRAFT_NEXT_TARGET_ID,
  createTaskDraftPanel,
  layoutTaskDraftBody,
  taskDraftDisplayText,
  taskDraftHeading,
  taskDraftView
} from "../src/scene/task_draft_panel";
import { TASK_DRAFT_HOLD_MS, TaskDraftState, parseTaskDraft, type TaskDraft } from "../src/state/task_draft";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function () {
    const store: Record<string | symbol, unknown> = {};
    const noop = (): void => {};
    return new Proxy(store, {
      get(target, prop) {
        if (prop in target) return target[prop];
        if (prop === "measureText") return (text: string) => ({ width: String(text).length * 12 });
        return noop;
      },
      set(target, prop, value) {
        target[prop] = value;
        return true;
      }
    }) as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const TASK = "Проедь 208 и 209.\nВ каждой пошути про кофе.";
const SIZE = { width: 4.8, height: 2.7 };

/** Итог хода ТАРС, как его шлёт консоль (quest_node._on_avatar_command_result). */
function result(...calls: Record<string, unknown>[]): Record<string, unknown> {
  return { type: "avatar_command_result", request_id: "quest:abc:1", ok: true, summary: "", tool_calls: calls, ts_ms: 1 };
}

const asked = {
  name: "personality_task",
  status: "rejected",
  reason: "needs_task_confirmation",
  task: TASK,
  chars: TASK.length,
  outcome: "asked",
  question: "Отправляю личности задание: «Проедь 208 и 209. В каждой пошути про кофе.»? Скажи «да, отправляй»."
};
const sent = {
  name: "personality_task",
  status: "done",
  reason: "",
  task: TASK,
  chars: TASK.length,
  summary: `Отправил личности задание (${TASK.length} знаков).`
};

describe("parseTaskDraft", () => {
  it("вопрос, отправка и отказ тула personality_task", () => {
    expect(parseTaskDraft(result(asked))).toEqual({
      outcome: "asked",
      task: TASK,
      chars: TASK.length,
      reason: "",
      said: asked.question,
      amend: false
    });
    expect(parseTaskDraft(result(sent))).toMatchObject({ outcome: "sent", task: TASK, said: sent.summary });
    const empty = { name: "personality_task", status: "rejected", reason: "task_empty", summary: "Задание пустое — личности нечего отправить." };
    expect(parseTaskDraft(result(empty))).toEqual({
      outcome: "rejected",
      task: "",
      chars: 0,
      reason: "task_empty",
      said: empty.summary,
      amend: false
    });
  });

  it("в ходе несколько вызовов — последний; чужие тулы и чужие события — не черновик", () => {
    const other = { name: "show_metrics", status: "done", reason: "" };
    expect(parseTaskDraft(result(asked, other, sent))?.outcome).toBe("sent");
    expect(parseTaskDraft(result(other))).toBeNull();
    expect(parseTaskDraft({ ...result(asked), type: "tars_console" })).toBeNull();
    expect(parseTaskDraft({ type: "avatar_command_result", tool_calls: "personality_task" })).toBeNull();
    // Вопрос без текста задания показывать нечего.
    expect(parseTaskDraft(result({ ...asked, task: "  " }))).toBeNull();
  });
});

describe("TaskDraftState", () => {
  const draft = (outcome: TaskDraft["outcome"]): TaskDraft => ({
    outcome,
    task: TASK,
    chars: TASK.length,
    reason: "",
    said: "",
    amend: false
  });

  it("уточнение к отправленному заданию — строкой под ним; без задания на экране — само (ядро #6040)", () => {
    const state = new TaskDraftState();
    state.apply(draft("sent"), 1000);
    const amendment: TaskDraft = { ...draft("sent"), task: "Ещё пошути про примус.", chars: 22, amend: true };
    state.apply(amendment, 2000);
    expect(state.current?.draft.task).toBe(`${TASK}\n\nУТОЧНЕНИЕ: Ещё пошути про примус.`);
    expect(taskDraftView(state.current!).status).toBe("УТОЧНЕНИЕ ОТПРАВЛЕНО ЛИЧНОСТИ");
    expect(taskDraftView(state.current!).footer).toMatch(/^уточнение 22 знаков · .* без нового «да, отправляй»/);
    const fresh = new TaskDraftState();
    fresh.apply(amendment, 3000);
    expect(fresh.current?.draft.task).toBe("Ещё пошути про примус.");
  });

  it("поле amend итога тула — сверху или в data", () => {
    const top = parseTaskDraft(result({ ...sent, amend: true }));
    const nested = parseTaskDraft(result({ ...sent, data: { amend: true } }));
    expect([top?.amend, nested?.amend, parseTaskDraft(result(sent))?.amend]).toEqual([true, true, false]);
  });

  it("правки до отправки нумеруются; отправка — про тот же черновик; новый вопрос после отправки — снова первый", () => {
    const state = new TaskDraftState();
    state.apply(draft("asked"), 0);
    state.apply(draft("asked"), 1_000);
    expect(state.current?.revision).toBe(2);
    state.apply(draft("sent"), 2_000);
    expect(state.current?.revision).toBe(2);
    state.apply(draft("asked"), 3_000);
    expect(state.current?.revision).toBe(1);
  });

  it("держится по сроку своего исхода, закрытие — сразу", () => {
    const state = new TaskDraftState();
    state.apply(draft("sent"), 0);
    expect(state.tick(TASK_DRAFT_HOLD_MS.sent - 1)).toBe(false);
    expect(state.tick(TASK_DRAFT_HOLD_MS.sent)).toBe(true);
    expect(state.current).toBeNull();
    state.apply(draft("asked"), 0);
    expect(state.tick(TASK_DRAFT_HOLD_MS.sent)).toBe(false);
    expect(state.dismiss()).toBe(true);
    expect(state.dismiss()).toBe(false);
  });
});

describe("taskDraftView", () => {
  it("строка состояния и подвал по исходу", () => {
    const at = new Date(2026, 11, 16, 1, 2, 3).getTime();
    const view = (draftFields: Partial<TaskDraft>, revision = 1) =>
      taskDraftView({
        draft: { outcome: "asked", task: TASK, chars: 42, reason: "", said: "", amend: false, ...draftFields },
        revision,
        atMs: at
      });
    expect(view({})).toEqual({
      status: "ЧЕРНОВИК — ТАРС ждёт «да, отправляй»",
      tone: "asked",
      body: TASK,
      footer: "42 знаков · 01:02:03 · правку скажи ТАРС — придёт новый черновик"
    });
    expect(view({}, 3).status).toBe("ЧЕРНОВИК · ПРАВКА 3 — ТАРС ждёт «да, отправляй»");
    expect(view({ outcome: "sent" }).status).toBe("ОТПРАВЛЕНО ЛИЧНОСТИ");
    expect(view({ outcome: "sent" }).footer).toMatch(/смотри «ГОЛОВУ»$/);
    const failed = view({ outcome: "rejected", reason: "task_publish_failed", task: "", said: "Не отправил." });
    expect(failed).toMatchObject({ status: "НЕ ОТПРАВЛЕНО: сбой связи с диалогом", tone: "rejected", body: "Не отправил." });
  });
});

describe("createTaskDraftPanel", () => {
  it("закрыт, пока черновика нет; черновик открывает; вкладка «✕ К ГОЛОВЕ» и срок закрывают", () => {
    const panel = createTaskDraftPanel({ size: SIZE });
    expect(panel.isVisible()).toBe(false);
    panel.show(parseTaskDraft(result(asked))!);
    expect(panel.isVisible()).toBe(true);
    expect(panel.view()?.tone).toBe("asked");
    expect(panel.select("mind:toggle")).toBe(false);
    expect(panel.select(TASK_DRAFT_CLOSE_TARGET_ID)).toBe(true);
    expect(panel.isVisible()).toBe(false);
    panel.dispose();
  });

  it("лежит перед «ГОЛОВОЙ», а вкладка — ровно поверх её вкладки и ближе к оператору", () => {
    const panel = createTaskDraftPanel({ size: SIZE });
    const mind = createMindPanel({ size: SIZE, tabSide: "left" });
    expect(panel.mesh.position.z).toBeGreaterThan(mind.tab.position.z);
    expect(panel.tab.position.z).toBeGreaterThan(panel.mesh.position.z);
    expect(panel.tab.position.x).toBeCloseTo(mind.tab.position.x, 6);
    expect(panel.tab.position.y).toBeCloseTo(mind.tab.position.y, 6);
    const size = (mesh: THREE.Mesh) => (mesh.geometry as THREE.PlaneGeometry).parameters;
    expect(size(panel.tab)).toEqual(size(mind.tab));
    panel.dispose();
    mind.dispose();
  });
});

/** Сценарий роли, какой владелец ждёт от ТАРС 16.12: роль, фразы, поведение, звуки, анимации — 40 строк. */
const SCENARIO = Array.from({ length: 40 }, (_, i) => `${i + 1}. Кот Бегемот: строка сценария роли номер ${i + 1}.`).join("\n");

function draftOf(task: string): Record<string, unknown> {
  return { ...asked, task, chars: task.length };
}

describe("экран задания: страницы (16.12, сценарий роли не помещался и обрезался)", () => {
  it("короткое задание — одна страница, кнопки «ДАЛЕЕ» нет", () => {
    const panel = createTaskDraftPanel({ size: SIZE });
    panel.show(parseTaskDraft(result(asked))!);
    expect(panel.pages()).toEqual({ index: 0, count: 1 });
    expect(panel.next.visible).toBe(false);
    panel.dispose();
  });

  it("длинный сценарий — страницы; «ДАЛЕЕ ▶» листает, после последней — первая; новый черновик — с первой", () => {
    const panel = createTaskDraftPanel({ size: SIZE });
    panel.show(parseTaskDraft(result(draftOf(SCENARIO)))!);
    const { count } = panel.pages();
    expect(count).toBeGreaterThan(1);
    expect(panel.next.visible).toBe(true);
    expect(panel.targets().map((t) => t.id)).toContain(TASK_DRAFT_NEXT_TARGET_ID);
    for (let step = 1; step < count; step += 1) {
      expect(panel.select(TASK_DRAFT_NEXT_TARGET_ID)).toBe(true);
      expect(panel.pages().index).toBe(step);
    }
    panel.select(TASK_DRAFT_NEXT_TARGET_ID);
    expect(panel.pages().index).toBe(0);
    panel.select(TASK_DRAFT_NEXT_TARGET_ID);
    // Правка — новый черновик целиком: снова первая страница.
    panel.show(parseTaskDraft(result(draftOf(`${SCENARIO}\nПравка: громче мурлычь.`)))!);
    expect(panel.pages().index).toBe(0);
    panel.dispose();
  });

  it("раскладка: каждая строка сценария — на какой-то странице; сверх предела — «…» в конце последней", () => {
    const ctx = document.createElement("canvas").getContext("2d")!;
    const layout = layoutTaskDraftBody(ctx, SCENARIO, 1220, 504);
    const lines = layout.pages.flat();
    expect(lines).toHaveLength(40);
    expect(lines[39]).toContain("номер 40");
    const huge = Array.from({ length: 400 }, (_, i) => `строка ${i}`).join("\n");
    const capped = layoutTaskDraftBody(ctx, huge, 1220, 504);
    expect(capped.pages).toHaveLength(TASK_DRAFT_MAX_PAGES);
    expect(capped.pages[TASK_DRAFT_MAX_PAGES - 1].at(-1)?.endsWith("…")).toBe(true);
  });
});

describe("экран задания: разделы сценария (#6013: РОЛЬ / ШАГИ / РЕАКЦИИ / КОНЕЦ)", () => {
  it("заголовок раздела — прописными с двоеточием в начале строки; иначе строка обычная", () => {
    expect(taskDraftHeading("РОЛЬ: Кот Бегемот, шутник")).toEqual({ heading: "РОЛЬ:", rest: " Кот Бегемот, шутник" });
    expect(taskDraftHeading("ЭФФЕКТЫ ГЛАЗ: зелёные зрачки")).toEqual({ heading: "ЭФФЕКТЫ ГЛАЗ:", rest: " зелёные зрачки" });
    expect(taskDraftHeading("КОНЕЦ:")).toEqual({ heading: "КОНЕЦ:", rest: "" });
    expect(taskDraftHeading("Роль: со строчной — не заголовок")).toBeNull();
    expect(taskDraftHeading("ОК: две буквы — не заголовок")).toBeNull();
    expect(taskDraftHeading("• «Не шалю, никого не трогаю»")).toBeNull();
  });

  it("разметка жирного снимается только для экрана", () => {
    expect(taskDraftDisplayText("**РОЛЬ:** кот\n__ШАГИ:__ ехать")).toBe("РОЛЬ: кот\nШАГИ: ехать");
  });
});

describe("мок-робот симулятора", () => {
  it("за круг: черновик, потом «отправлено» — оба разбираются, текст целиком", () => {
    const sim = new SimTaskDraft(0);
    expect(sim.due(51_000)).toEqual([]);
    const drafts = sim.due(SIM_MIND_CYCLE_S * 1000 - 1).map(parseTaskDraft);
    expect(drafts.map((draft) => draft?.outcome)).toEqual(["asked", "sent"]);
    expect(drafts[0]?.task).toBe(SIM_TASK_TEXT);
    expect(drafts[1]?.chars).toBe(SIM_TASK_TEXT.length);
    expect(sim.due(SIM_MIND_CYCLE_S * 1000 + 52_000)).toHaveLength(1);
  });
});

describe("проводка", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const code = (file: string): string =>
    readFileSync(join(here, "..", "src", file), "utf-8")
      .replace(/\/\*[\s\S]*?\*\//g, "")
      .split("\n")
      .map((line) => line.replace(/\/\/.*$/, ""))
      .join("\n");
  const bridge = code(join("scene", "captain_bridge.ts"));
  const main = code("main.ts");

  it("сцена: экран на правом крыле, поднят над полом, с общей вкладкой вместо кнопки закрытия, тикает", () => {
    expect(bridge).toMatch(/taskDraftPanel\.object\.position\.set\(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z\);/);
    expect(bridge).toMatch(/taskDraftPanel\.object\.rotation\.y = -TARS_FLARE_RAD;/);
    expect(bridge).toMatch(/mindPanel\.object, taskDraftPanel\.object\]\) liftOverFloor\(wing\);/);
    expect(bridge).toContain("if (t.object === taskDraftPanel.tab) continue;");
    expect(bridge).toMatch(/taskDraftPanel\.tick\(now\);/);
    expect(bridge).toMatch(/taskDraft: taskDraftPanel,/);
  });

  it("страница: итог хода ТАРС — на экран, отправленное — как открытое событием; графики закрывают задание", () => {
    expect(main).toMatch(/const taskDraft = parseTaskDraft\(event\);\s*if \(taskDraft !== null\) \{\s*bridge\.taskDraft\.show\(taskDraft\);/);
    expect(main.match(/bridge\.taskDraft\.dismiss\(\);/g)).toHaveLength(1);
    expect(main).toContain("opts.simRooms.switchTo(index)");
    expect(main).toMatch(
      /if \(taskDraft\.outcome === "sent"\) bridge\.wing\.openAuto\("task"\);\s*else bridge\.wing\.open\("task"\);/
    );
  });
});
