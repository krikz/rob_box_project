// Мок-робот симулятора: события хода для экрана «ГОЛОВА» (issue #5895), как их шлёт узел консоли
// (quest_node: /dialog/mind, core/mind_feed.py — `mind_event` и `mind_snapshot` для вошедшего позже).
// Доска задач личности (`mind_tasks`, /dialog/tasks, core/mind_tasks.py) — по тем же событиям, как у ядра
// (task_board.TaskBoard): план открывает маршрут, шаг добавляет итог, конец закрывает; «start» тула открывает
// действие в работе, итог — закрывает.
//
// Сценарий по кругу раз в 60 с: личность везёт в аудиторию (тул идёт ~10 с), фраза мимо робота, ТАРС показывает
// задержки, маршрут из двух аудиторий (вереница ядра 0.7.77: план, шаги, итог) и вопрос посреди поездки. Только
// имена тулов, коды причин и имена точек — как у настоящего узла. Итог хода — как шлёт ядро (`turn.status`: `done`,
// не `ok`): «итог: готово», как на роботе.

import type { MindKind } from "../state/mind_feed";

interface SimMindStep {
  /** Секунда от начала круга. */
  at: number;
  kind: MindKind;
  agent: "personality" | "tars";
  /** Метка хода в круге; пусто — фраза не роботу. */
  turn: string;
  text?: string;
  data?: Record<string, unknown>;
}

export const SIM_MIND_CYCLE_S = 60;
const KEEP_EVENTS = 30;

interface SimBoardRoute {
  turn: string;
  task: string;
  steps: string[];
  statuses: string[];
  sinceMs: number;
}

export const SIM_MIND_SCRIPT: readonly SimMindStep[] = [
  { at: 2, kind: "user", agent: "personality", turn: "ride", text: "робот, отвези меня в 208-ю", data: { source: "voice" } },
  {
    at: 3.4,
    kind: "command",
    agent: "personality",
    turn: "ride",
    data: { valid: true, provider: "deepseek", tools: ["navigate_to_waypoint"] }
  },
  { at: 3.5, kind: "action", agent: "personality", turn: "ride", data: { tool: "navigate_to_waypoint", status: "start" } },
  { at: 4.1, kind: "speech", agent: "personality", turn: "ride", text: "Еду в двести восьмую — держитесь рядом." },
  { at: 14, kind: "action", agent: "personality", turn: "ride", data: { tool: "navigate_to_waypoint", status: "ok" } },
  {
    at: 14.1,
    kind: "turn",
    agent: "personality",
    turn: "ride",
    data: { latency_ms: 2100, llm_calls: 2, tokens: 812, status: "done", source: "voice" }
  },
  { at: 20, kind: "heard", agent: "personality", turn: "", text: "чай будешь?", data: { reason: "no_wake" } },
  { at: 26, kind: "user", agent: "tars", turn: "metrics", text: "тарс, выведи задержки ллм и синтеза", data: { source: "voice" } },
  { at: 27.2, kind: "command", agent: "tars", turn: "metrics", data: { valid: true, provider: "deepseek", tools: ["show_metrics"] } },
  { at: 27.3, kind: "action", agent: "tars", turn: "metrics", data: { tool: "show_metrics", status: "start" } },
  { at: 27.9, kind: "action", agent: "tars", turn: "metrics", data: { tool: "show_metrics", status: "ok" } },
  { at: 28.5, kind: "speech", agent: "tars", turn: "metrics", text: "Задержки — на экране ТАРС 2." },
  { at: 28.6, kind: "turn", agent: "tars", turn: "metrics", data: { latency_ms: 2600, llm_calls: 1, tokens: 540, status: "done" } },
  {
    at: 33,
    kind: "user",
    agent: "personality",
    turn: "route",
    text: "объедь двести восьмую и двести девятую, расскажи там про кофе",
    data: { source: "voice" }
  },
  {
    at: 34.6,
    kind: "command",
    agent: "personality",
    turn: "route",
    data: { valid: true, provider: "deepseek", tools: ["navigate_to_waypoint", "navigate_to_waypoint"] }
  },
  {
    at: 34.7,
    kind: "chain",
    agent: "personality",
    turn: "route",
    text: "Сначала двести восьмая, потом двести девятая.",
    data: { phase: "plan", task: "route", steps: ["208", "209"] }
  },
  { at: 34.8, kind: "speech", agent: "personality", turn: "route", text: "Сначала двести восьмая, потом двести девятая." },
  { at: 34.9, kind: "action", agent: "personality", turn: "route", data: { tool: "navigate_to_waypoint", status: "start" } },
  { at: 35, kind: "turn", agent: "personality", turn: "route", data: { latency_ms: 1900, llm_calls: 1, tokens: 702, status: "done" } },
  { at: 41, kind: "action", agent: "personality", turn: "route", data: { tool: "navigate_to_waypoint", status: "ok" } },
  {
    at: 41.1,
    kind: "chain",
    agent: "personality",
    turn: "route",
    data: { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "208", status: "done" }
  },
  { at: 41.2, kind: "action", agent: "personality", turn: "route", data: { tool: "navigate_to_waypoint", status: "start" } },
  { at: 44, kind: "user", agent: "personality", turn: "price", text: "а почём кофе?", data: { source: "stop_reply" } },
  { at: 45.3, kind: "command", agent: "personality", turn: "price", data: { valid: true, provider: "deepseek", tools: [] } },
  { at: 45.4, kind: "speech", agent: "personality", turn: "price", text: "Сто пятьдесят рублей." },
  { at: 45.5, kind: "turn", agent: "personality", turn: "price", data: { latency_ms: 1300, llm_calls: 1, tokens: 420, status: "done" } },
  { at: 50, kind: "action", agent: "personality", turn: "route", data: { tool: "navigate_to_waypoint", status: "ok" } },
  {
    at: 50.1,
    kind: "chain",
    agent: "personality",
    turn: "route",
    data: { phase: "step", n: 2, tool: "navigate_to_waypoint", place: "209", status: "done" }
  },
  {
    at: 50.2,
    kind: "chain",
    agent: "personality",
    turn: "route",
    text: "Объехал обе аудитории.",
    data: { phase: "end", statuses: ["done", "done"], stopped: false, timed_out: false }
  }
];

export class SimMind {
  private seq = 0;
  private cycle = 0;
  private index = 0;
  private readonly recent: Record<string, unknown>[] = [];
  private route: SimBoardRoute | null = null;
  private readonly acting = new Map<string, { tool: string; cls: string; sinceMs: number }>();
  private boardChanged = false;

  constructor(private readonly startMs: number) {}

  /** События, которым к `nowMs` пора уйти клиентам. */
  due(nowMs: number): Record<string, unknown>[] {
    const out: Record<string, unknown>[] = [];
    for (;;) {
      const step = SIM_MIND_SCRIPT[this.index];
      const atMs = this.startMs + (this.cycle * SIM_MIND_CYCLE_S + step.at) * 1000;
      if (atMs > nowMs) break;
      this.seq += 1;
      const event = {
        type: "mind_event",
        seq: this.seq,
        agent: step.agent,
        turn: step.turn ? `${step.turn}-${this.cycle}` : "",
        kind: step.kind,
        text: step.text ?? "",
        t: atMs / 1000,
        data: step.data ?? {},
        ts_ms: nowMs
      };
      out.push(event);
      this.recent.push(event);
      if (this.recent.length > KEEP_EVENTS) this.recent.shift();
      this.feedBoard(step, event.turn, atMs);
      this.index += 1;
      if (this.index >= SIM_MIND_SCRIPT.length) {
        this.index = 0;
        this.cycle += 1;
      }
    }
    return out;
  }

  /** Последние события одним сообщением — клиенту, вошедшему позже; событий не было — null. */
  snapshot(nowMs: number): Record<string, unknown> | null {
    if (this.recent.length === 0) return null;
    return { type: "mind_snapshot", seq: this.seq, events: [...this.recent], ts_ms: nowMs };
  }

  /** Доска задач, если она поменялась с прошлого раза (узел консоли шлёт её при перемене); нет — null. */
  takeTasks(nowMs: number): Record<string, unknown> | null {
    if (!this.boardChanged) return null;
    this.boardChanged = false;
    return this.tasks(nowMs);
  }

  /** Доска задач на сейчас — вошедшему позже (тема защёлкнутая: доска есть всегда, в покое — пустая). */
  tasks(nowMs: number): Record<string, unknown> {
    const age = (sinceMs: number): number => Math.round(Math.max(0, nowMs - sinceMs) / 100) / 10;
    const route = this.route;
    return {
      type: "mind_tasks",
      agent: "personality",
      route: route ? { task: route.task, steps: [...route.steps], statuses: [...route.statuses], age_s: age(route.sinceMs) } : null,
      acting: [...this.acting.values()].map((item) => ({ tool: item.tool, cls: item.cls, age_s: age(item.sinceMs) })),
      ts_ms: nowMs
    };
  }

  /** Доска — только у личности (на роботе её ведёт dialog_node), как у ядра. */
  private feedBoard(step: SimMindStep, turn: string, atMs: number): void {
    if (step.agent !== "personality") return;
    const data = step.data ?? {};
    if (step.kind === "chain") {
      if (data.phase === "plan") {
        const steps = Array.isArray(data.steps) ? data.steps.map(String) : [];
        this.route = { turn, task: String(data.task ?? ""), steps, statuses: [], sinceMs: atMs };
      } else if (data.phase === "step" && this.route?.turn === turn) {
        this.route.statuses.push(String(data.status ?? ""));
      } else if (data.phase === "end" && this.route?.turn === turn) {
        this.route = null;
      } else {
        return;
      }
      this.boardChanged = true;
    } else if (step.kind === "action" && typeof data.tool === "string") {
      const key = `${turn}|${data.tool}`;
      if (data.status === "start") this.acting.set(key, { tool: data.tool, cls: String(data.cls ?? ""), sinceMs: atMs });
      else if (!this.acting.delete(key)) return;
      this.boardChanged = true;
    }
  }
}
