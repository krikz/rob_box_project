// Автопилот цели с мостика (#5761, вариант 1): цель ушла в Nav2 — мостик сам отдаёт руль, взять руль снова — значит
// отменить цель. Чистая логика — input/nav_autopilot.ts; проводка main.ts проверяется по исходнику (как в
// main_service_missing_wiring.test.ts): main.ts — один bootstrap() без обвязки для запуска в тесте.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { AUTOPILOT_NOTE, autopilotGoalLive, autopilotHandover } from "../src/input/nav_autopilot";
import { INITIAL_NAV_STATE, reduceNav, type NavState } from "../src/nav/nav_state";
import { ARM_NOTE_LINE_CHARS, ARM_NOTE_MAX_LINES, armNoteLines } from "../src/state/supervisor_state";

const GOAL = { seq: 7, x: 4, y: 0, yaw: 0 };
const sent: NavState = reduceNav(INITIAL_NAV_STATE, { kind: "sent", goal: GOAL });
const acked: NavState = reduceNav(sent, { kind: "ack", seq: 7 });
const ack = { type: "nav_goal_ack", seq: 7 };
const NOBODY = { armed: false, requested: false, floorMine: false };

function status(state: string, seq = 7): NavState {
  return reduceNav(acked, { kind: "status", state, seq, x: 4, y: 0, yaw: 0, distanceM: 3.2, reason: null });
}

describe("autopilotHandover: когда мостик отдаёт руль автопилоту", () => {
  it("цель ушла в Nav2, руль у сеанса — взвод, заявка или руль на пульте — номер цели", () => {
    expect(autopilotHandover(ack, acked, { ...NOBODY, armed: true })).toBe(7);
    expect(autopilotHandover(ack, acked, { ...NOBODY, requested: true })).toBe(7);
    expect(autopilotHandover(ack, acked, { ...NOBODY, floorMine: true })).toBe(7);
  });

  it("руля у сеанса нет — отдавать нечего", () => {
    expect(autopilotHandover(ack, acked, NOBODY)).toBeNull();
  });

  it("не подтверждение нашей живой цели — руль не трогаем", () => {
    const armedHold = { ...NOBODY, armed: true };
    expect(autopilotHandover({ type: "nav_goal_ack", seq: 8 }, acked, armedHold)).toBeNull();
    expect(autopilotHandover({ type: "nav_goal_ack" }, acked, armedHold)).toBeNull();
    expect(autopilotHandover({ type: "nav_goal_nack", seq: 7, reason: "floor_held" }, acked, armedHold)).toBeNull();
    expect(autopilotHandover({ type: "nav_status", seq: 7, state: "active" }, status("active"), armedHold)).toBeNull();
    expect(autopilotHandover(null, acked, armedHold)).toBeNull();
    expect(autopilotHandover(ack, INITIAL_NAV_STATE, armedHold)).toBeNull();
    expect(autopilotHandover(ack, status("canceled"), armedHold)).toBeNull();
  });
});

describe("autopilotGoalLive: пока жива цель автопилота", () => {
  it("живая та же цель — да; кончилась, чужая или автопилота нет — нет", () => {
    expect(autopilotGoalLive(7, acked)).toBe(true);
    expect(autopilotGoalLive(7, status("active"))).toBe(true);
    for (const end of ["succeeded", "aborted", "canceled", "rejected"]) expect(autopilotGoalLive(7, status(end))).toBe(false);
    expect(autopilotGoalLive(6, acked)).toBe(false);
    expect(autopilotGoalLive(null, acked)).toBe(false);
    expect(autopilotGoalLive(7, reduceNav(acked, { kind: "disconnected" }))).toBe(true);
  });

  it("пояснение «автопилот» помещается на плитку «УПРАВЛЕНИЕ»", () => {
    const lines = armNoteLines(AUTOPILOT_NOTE);
    expect(lines.length).toBeLessThanOrEqual(ARM_NOTE_MAX_LINES);
    for (const line of lines) expect(line.length).toBeLessThanOrEqual(ARM_NOTE_LINE_CHARS);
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

describe("main.ts: проводка автопилота (#5761)", () => {
  it("событие навигации — сначала слою навигации, затем решение об автопилоте по его новому состоянию", () => {
    const block = codeLines(bracedBlock(source, /if \(bridge\.nav\.handleEvent\(event\)\) \{/));
    expect(block).toEqual(["if (goalFloor.settle(event)) releaseGoalFloor();", "handOverToAutopilot(event);", "return;"]);
  });

  it("автопилот отпускает руль тем же путём, что DISARM оператора, и сбрасывает пульт", () => {
    const block = codeLines(bracedBlock(source, /function handOverToAutopilot\(event: unknown\): void \{/));
    expect(block.slice(-4)).toEqual([
      "autopilotSeq = seq;",
      "resetDesktop();",
      "releaseFloorAndDisarm();",
      "toast.show(AUTOPILOT_TOAST, { level: \"info\", autoHideMs: ARM_NOTE_MS });"
    ]);
  });

  it("взять руль — клик стика, «Взять руль» на пульте и после чужого стопа — сначала отменяет цель автопилота", () => {
    const xr = codeLines(bracedBlock(source, /function pollXrControllers\(\): void \{/));
    const xrCancel = xr.indexOf("cancelAutopilotGoal();");
    expect(xrCancel).toBeGreaterThan(-1);
    expect(xr[xrCancel + 1]).toBe("if (decision.action === \"acquire_then_arm\") {");

    const desk = codeLines(bracedBlock(source, /else if \(currentClaim\(\) === "free" && !operatorStop\.active\) \{/));
    expect(desk).toEqual(["cancelAutopilotGoal();", "sendCmd({ cmd: \"avatar_acquire_floor\", kind: \"teleop\", ts_ms: Date.now() });"]);

    const stop = codeLines(bracedBlock(source, /function pressStopAction\(action: StopAction \| null\): void \{/));
    expect(stop.indexOf("if (action === \"acquire\") cancelAutopilotGoal();")).toBeLessThan(stop.indexOf("if (command) sendCmd(command);"));
  });

  it("плитка пишет «автопилот», пока его цель жива; СТОП — старше", () => {
    const block = codeLines(bracedBlock(source, /function syncArmHud\(\): void \{/));
    expect(block).toContain("if (!autopilotGoalLive(autopilotSeq, bridge.nav.state())) autopilotSeq = null;");
    expect(block).toContain(
      "autopilotSeq !== null ? AUTOPILOT_NOTE : dockAutopilotSeq !== null && dock.action ? DOCK_AUTOPILOT_NOTES[dock.action] : armNote;"
    );
    expect(block).toContain("bridge.setArmState(state, operatorStop.active ? \"СТОП\" : autopilotNote);");
    // Стыковка, отданная автопилоту (#6302), — та же плитка: «автопилот: на станцию».
    expect(block).toContain("if (!dockAutopilotLive(dockAutopilotSeq, dock)) dockAutopilotSeq = null;");
  });
});
