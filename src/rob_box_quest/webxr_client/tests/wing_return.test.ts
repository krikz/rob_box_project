// Открытая событием вкладка крыла уступает «ГОЛОВЕ», когда робот снова поехал (state/wing_return.ts).

import { describe, expect, it } from "vitest";
import { startsRobotMove } from "../src/state/wing_return";
import type { MindEvent, MindKind } from "../src/state/mind_feed";

function ev(kind: MindKind, data: Record<string, unknown>): MindEvent {
  return { seq: 1, agent: "personality", turn: "0dbcced1193e", kind, text: "", t: 1797595184.2, data };
}

describe("startsRobotMove", () => {
  it("старт тула-поездки и новая вереница — поехал", () => {
    expect(startsRobotMove(ev("action", { tool: "find_person", status: "start", cls: "action.motion" }))).toBe(true);
    expect(startsRobotMove(ev("action", { tool: "navigate_to_waypoint", status: "start", cls: "action.motion" }))).toBe(true);
    expect(startsRobotMove(ev("chain", { phase: "plan", task: "errand", steps: ["санузел", "Пётр Сергеевич"] }))).toBe(true);
  });

  it("итог поездки, не поездка, шаг и конец вереницы, речь — нет", () => {
    expect(startsRobotMove(ev("action", { tool: "find_person", status: "ok", cls: "action.motion" }))).toBe(false);
    expect(startsRobotMove(ev("action", { tool: "observe", status: "start", cls: "action.look" }))).toBe(false);
    expect(startsRobotMove(ev("action", { tool: "speak_text", status: "start" }))).toBe(false);
    expect(startsRobotMove(ev("chain", { phase: "step", n: 1, tool: "navigate_to_waypoint", status: "done" }))).toBe(false);
    expect(startsRobotMove(ev("chain", { phase: "end", statuses: ["done"] }))).toBe(false);
    expect(startsRobotMove(ev("speech", {}))).toBe(false);
  });
});
