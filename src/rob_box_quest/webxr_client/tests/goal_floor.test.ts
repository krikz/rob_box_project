// Цель с плана при свободном руле (#5766, «руль: три случая»): страница сама подаёт заявку, цель уходит после выдачи
// руля, после `nav_goal_ack` руль отдаёт автопилот. Чистая логика — input/goal_floor.ts; проводка main.ts проверяется
// по исходнику, как в nav_autopilot.test.ts.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import {
  GOAL_ACK_WAIT_MS,
  GOAL_FLOOR_WAIT_MS,
  GoalFloorGate,
  REASON_FLOOR_HELD,
  REASON_FLOOR_NOT_GRANTED,
  goalCanceled,
  goalRefusal,
  type GoalCommand
} from "../src/input/goal_floor";
import { INITIAL_NAV_STATE, navStatusLine, reduceNav, reasonText } from "../src/nav/nav_state";

const GOAL: GoalCommand = { cmd: "nav_goal", seq: 4, x: 6, y: -2.4, yaw: 1.2 };

describe("GoalFloorGate.submit: отправить сразу или ждать руль", () => {
  it("руль свободен — заявка, цель ждёт и руль держится heartbeat-ом", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    expect(gate.submit(GOAL, "free", 1000)).toBe("acquire");
    expect(gate.holding()).toBe(true);
  });

  it("руль наш, чужой или неизвестен — цель уходит сразу, как раньше; про чужой ответит консоль", () => {
    for (const claim of ["my", "other", "unknown"] as const) {
      const gate = new GoalFloorGate<GoalCommand>();
      expect(gate.submit(GOAL, claim, 1000)).toBe("send");
      expect(gate.holding()).toBe(false);
    }
  });

  it("новая цель при наш руле снимает прежнюю ждавшую", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    expect(gate.submit({ ...GOAL, seq: 5 }, "my", 1100)).toBe("send");
    expect(gate.tick("my", 1200)).toEqual({});
  });
});

describe("GoalFloorGate.tick: руль выдан, отдан другому или не выдан", () => {
  it("арбитр выдал руль — ждавшая цель уходит, руль держится до ответа консоли", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    expect(gate.tick("free", 1100)).toEqual({});
    expect(gate.tick("my", 1150)).toEqual({ send: GOAL });
    expect(gate.holding()).toBe(true);
    expect(gate.tick("my", 1200)).toEqual({});
  });

  it("пока цель ждала, руль взял другой сеанс — отказ «руль у другого», отпускать нечего", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    expect(gate.tick("other", 1100)).toEqual({ refuse: goalRefusal(GOAL.seq, REASON_FLOOR_HELD) });
    expect(gate.holding()).toBe(false);
  });

  it("руль не выдан за срок — отказ «руль не выдан» и отпускание поздней выдачи", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    expect(gate.tick("unknown", 1000 + GOAL_FLOOR_WAIT_MS)).toEqual({});
    expect(gate.tick("unknown", 1001 + GOAL_FLOOR_WAIT_MS)).toEqual({
      refuse: goalRefusal(GOAL.seq, REASON_FLOOR_NOT_GRANTED),
      release: true
    });
    expect(gate.holding()).toBe(false);
  });

  it("консоль молчит на отправленную цель — руль не держится дольше срока", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    gate.tick("my", 1100);
    expect(gate.tick("my", 1100 + GOAL_ACK_WAIT_MS)).toEqual({});
    expect(gate.tick("my", 1101 + GOAL_ACK_WAIT_MS)).toEqual({ release: true });
    expect(gate.holding()).toBe(false);
  });
});

describe("GoalFloorGate.settle: ответ консоли на цель, под которую брали руль", () => {
  function sentGate(): GoalFloorGate<GoalCommand> {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    gate.tick("my", 1100);
    return gate;
  }

  it("подтверждение — руль отдаст автопилот, гейт его больше не держит", () => {
    const gate = sentGate();
    expect(gate.settle({ type: "nav_goal_ack", seq: GOAL.seq })).toBe(false);
    expect(gate.holding()).toBe(false);
  });

  it("отказ консоли — руль отпустить", () => {
    const gate = sentGate();
    expect(gate.settle({ type: "nav_goal_nack", seq: GOAL.seq, reason: "nav2_unavailable" })).toBe(true);
    expect(gate.holding()).toBe(false);
  });

  it("чужие события и ответы на другие цели — мимо", () => {
    const gate = sentGate();
    expect(gate.settle({ type: "nav_goal_ack", seq: GOAL.seq + 1 })).toBe(false);
    expect(gate.settle({ type: "nav_status", seq: GOAL.seq, state: "active" })).toBe(false);
    expect(gate.settle(null)).toBe(false);
    expect(gate.holding()).toBe(true);
    expect(new GoalFloorGate<GoalCommand>().settle({ type: "nav_goal_nack", seq: GOAL.seq })).toBe(false);
  });
});

describe("GoalFloorGate.drop: отмена, стоп, обрыв связи", () => {
  it("ждавшая цель снимается и возвращается — её закрывают на плане; заявка была", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    expect(gate.drop()).toEqual({ waiting: GOAL, claimed: true });
    expect(gate.tick("my", 1100)).toEqual({});
    expect(gate.holding()).toBe(false);
  });

  it("цель уже отправлена — ждавшей нет, руль под неё держался", () => {
    const gate = new GoalFloorGate<GoalCommand>();
    gate.submit(GOAL, "free", 1000);
    gate.tick("my", 1100);
    expect(gate.drop()).toEqual({ waiting: null, claimed: true });
  });

  it("гейт ничего не держал — снимать нечего", () => {
    expect(new GoalFloorGate<GoalCommand>().drop()).toEqual({ waiting: null, claimed: false });
  });
});

describe("события гейта читает слой навигации, как ответы консоли", () => {
  const sending = reduceNav(INITIAL_NAV_STATE, { kind: "sent", goal: { seq: 4, x: 6, y: -2.4, yaw: 1.2 } });

  it("отказ ждавшей цели — «НЕ ПРИНЯТО: руль не выдан»", () => {
    const refusal = goalRefusal(GOAL.seq, REASON_FLOOR_NOT_GRANTED);
    const state = reduceNav(sending, { kind: "nack", seq: refusal.seq, reason: refusal.reason });
    expect(state.phase).toBe("nacked");
    expect(reasonText(state.reason)).toBe("руль не выдан");
    expect(reasonText(REASON_FLOOR_HELD)).toBe("руль у другого");
  });

  it("отмена ждавшей цели — «ОТМЕНЕНО» той же цели", () => {
    const event = goalCanceled(GOAL) as { state: string; seq: number; x: number; y: number; yaw: number };
    const state = reduceNav(sending, { kind: "status", ...event, distanceM: null, reason: null });
    expect(state.phase).toBe("canceled");
    expect(state.goal).toEqual({ seq: 4, x: 6, y: -2.4, yaw: 1.2 });
    expect(navStatusLine(state, false)?.value).toBe("ОТМЕНЕНО");
  });
});

const here = dirname(fileURLToPath(import.meta.url));
const source = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");

/** Тело `{ ... }` сразу после первого совпадения `openPattern` (оно обязано кончаться на `{`). */
function bracedBlock(src: string, openPattern: RegExp): string {
  const match = openPattern.exec(src);
  if (!match) throw new Error(`pattern not found in main.ts: ${openPattern}`);
  const start = match.index + match[0].length;
  let depth = 1;
  let index = start;
  for (; index < src.length && depth > 0; index += 1) {
    if (src[index] === "{") depth += 1;
    else if (src[index] === "}") depth -= 1;
  }
  if (depth !== 0) throw new Error(`unbalanced braces after: ${openPattern}`);
  return src.slice(start, index - 1);
}

/** Строки кода без комментариев и пустых. */
function codeLines(block: string): string[] {
  return block
    .split("\n")
    .map((line) => line.trim())
    .filter((line) => line.length > 0 && !line.startsWith("//") && !line.startsWith("*") && !line.startsWith("/*"));
}

describe("main.ts: проводка цели при свободном руле (#5766)", () => {
  it("команды слоя навигации идут через гейт, а не прямо в сокет", () => {
    expect(source).toContain("onNavCommand: (cmd) => submitNavCommand(cmd),");
    const block = codeLines(bracedBlock(source, /function submitNavCommand\(cmd: NavGoalCmd \| NavCancelCmd\): boolean \{/));
    expect(block).toContain("if (goalFloor.submit(cmd, claim, Date.now()) === \"send\") return sendCmd(cmd);");
    expect(block).toContain("if (sendCmd({ cmd: \"avatar_acquire_floor\", kind: \"teleop\", ts_ms: Date.now() })) return true;");
    expect(block).toContain("if (dropped.waiting) bridge.nav.handleEvent(goalCanceled(dropped.waiting));");
  });

  it("тик: ждавшая цель уходит или получает отказ; руль держится heartbeat-ом, пока цель ждёт", () => {
    const tick = codeLines(bracedBlock(source, /function tickTeleop\(\): void \{/));
    expect(tick).toContain("const goalStep = goalFloor.tick(currentClaim(), Date.now());");
    expect(tick).toContain("if (goalStep.send) sendCmd(goalStep.send);");
    expect(tick).toContain("if (goalStep.refuse) bridge.nav.handleEvent(goalStep.refuse);");
    expect(tick).toContain("if (goalStep.release) releaseGoalFloor();");
    expect(tick).toContain("const hb = fsm.heartbeatCmd(Date.now(), deskHoldsFloor() || goalFloor.holding() || dockFloor.holding());");
  });

  it("руль под цель отпускается, только если оператор не взвёл стик", () => {
    const release = codeLines(bracedBlock(source, /function releaseGoalFloor\(\): void \{/));
    expect(release).toEqual([
      "if (armed || armRequestedAtMs !== null) return;",
      "sendCmd({ cmd: \"avatar_release_floor\", ts_ms: Date.now(), kind: \"teleop\" });"
    ]);
  });

  it("стоп и обрыв связи снимают ждавшую цель", () => {
    const stop = codeLines(bracedBlock(source, /function emergencyStop\(source: "ui_button" \| "controller_b"\): void \{/));
    expect(stop).toContain("const droppedGoal = goalFloor.drop().waiting;");
    expect(source.match(/goalFloor\.drop\(\);(?: \/\/ #5766)?\n\s*bridge\.nav\.onDisconnected\(\);/g)?.length).toBe(2);
  });

  it("гейт создаётся до сокета: обрыв связи при входе его уже застаёт", () => {
    expect(source.indexOf("const goalFloor = new GoalFloorGate<NavGoalCmd>();")).toBeLessThan(source.indexOf("function sendCmd("));
  });
});
