// Мок-робот симулятора: события хода для экрана «ГОЛОВА» (issue #5895), как их шлёт узел консоли
// (quest_node: /dialog/mind, core/mind_feed.py — `mind_event` и `mind_snapshot` для вошедшего позже).
//
// Сценарий по кругу раз в 40 с: личность везёт в аудиторию (тул идёт ~10 с), фраза мимо робота, ТАРС показывает
// задержки. Только имена тулов и коды причин — как у настоящего узла.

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

export const SIM_MIND_CYCLE_S = 40;
const KEEP_EVENTS = 30;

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
    data: { latency_ms: 2100, llm_calls: 2, tokens: 812, status: "ok", source: "voice" }
  },
  { at: 20, kind: "heard", agent: "personality", turn: "", text: "чай будешь?", data: { reason: "no_wake" } },
  { at: 26, kind: "user", agent: "tars", turn: "metrics", text: "тарс, выведи задержки ллм и синтеза", data: { source: "voice" } },
  { at: 27.2, kind: "command", agent: "tars", turn: "metrics", data: { valid: true, provider: "deepseek", tools: ["show_metrics"] } },
  { at: 27.3, kind: "action", agent: "tars", turn: "metrics", data: { tool: "show_metrics", status: "start" } },
  { at: 27.9, kind: "action", agent: "tars", turn: "metrics", data: { tool: "show_metrics", status: "ok" } },
  { at: 28.5, kind: "speech", agent: "tars", turn: "metrics", text: "Задержки — на экране ТАРС 2." },
  { at: 28.6, kind: "turn", agent: "tars", turn: "metrics", data: { latency_ms: 2600, llm_calls: 1, tokens: 540, status: "ok" } }
];

export class SimMind {
  private seq = 0;
  private cycle = 0;
  private index = 0;
  private readonly recent: Record<string, unknown>[] = [];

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
}
