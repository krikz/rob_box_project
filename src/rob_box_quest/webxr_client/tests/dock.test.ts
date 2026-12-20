// Плитка «СТАНЦИЯ» (#6302): состояние стыковки (state/dock.ts), мини-пульт в шлеме (scene/dock_tile.ts), сервер
// стыковки симулятора (dev/sim_dock.ts), автопилот после `dock_ack` (input/nav_autopilot.ts) и проводка main.ts —
// по исходнику, как в goal_floor.test.ts.

import { afterEach, beforeEach, describe, expect, it } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import {
  DOCK_BUTTON_WORDS,
  DOCK_NO_SERVER_LINE,
  DOCK_REASONS_WITH_TEXT,
  DOCK_TITLE,
  INITIAL_DOCK_STATE,
  REASON_NO_LINK,
  dockCanceledUpdate,
  dockCommand,
  dockLine,
  dockReasonText,
  dockUpdateFromEvent,
  dockView,
  firstDockSeq,
  isDockEvent,
  isDockLive,
  reduceDock,
  type DockState,
  type DockUpdate
} from "../src/state/dock";
import { DOCK_REPLIES, GoalFloorGate, REASON_FLOOR_NOT_GRANTED } from "../src/input/goal_floor";
import { DOCK_AUTOPILOT_NOTES, dockAutopilotLive, dockHandover } from "../src/input/nav_autopilot";
import { ARM_NOTE_LINE_CHARS, ARM_NOTE_MAX_LINES, armNoteLines } from "../src/state/supervisor_state";
import {
  DOCK_TILE_AZIMUTH_DEG,
  DOCK_TILE_BUTTON_H,
  DOCK_TILE_BUTTON_PX,
  DOCK_TILE_CANVAS_H,
  DOCK_TILE_CANVAS_W,
  DOCK_TILE_H_M,
  DOCK_TILE_LAYOUT,
  DOCK_TILE_STATE_LINE_CHARS,
  DOCK_TILE_STATE_LINES,
  DOCK_TILE_STATE_PX,
  DOCK_TILE_TITLE_PX,
  DOCK_TILE_W_M,
  createDockTile,
  dockStateLines,
  dockTilePose
} from "../src/scene/dock_tile";
import { CONSOLE_HEIGHT_M, OPERATOR_EYE_HEIGHT_M, consolePoint, consolePose, dmm, sightAngles } from "../src/scene/console_layout";
import { STREAMS_PANEL_ANGLE_DEG, STREAMS_PANEL_H_M, STREAMS_PANEL_W_M } from "../src/scene/streams_panel";
import { SIM_DOCK_STEPS, SIM_UNDOCK_MS, SimDock } from "../src/dev/sim_dock";
import { encodeRobotStatus } from "../src/dev/sim_encoders";
import { parseRobotStatus } from "../src/scene/status_hud";

const sent = reduceDock(INITIAL_DOCK_STATE, { kind: "sent", seq: 7, action: "dock" });

function status(state: string, extra: Partial<Extract<DockUpdate, { kind: "status" }>> = {}): DockUpdate {
  return { kind: "status", state, seq: 7, action: "dock", step: null, retries: null, elapsedS: null, reason: null, ...extra };
}

describe("reduceDock: ход стыковки на клиенте", () => {
  it("отправлено → ушло в сервер → принято → идёт → на станции", () => {
    expect(sent.phase).toBe("sending");
    const acked = reduceDock(sent, { kind: "ack", seq: 7 });
    expect(acked.phase).toBe("sent");
    const accepted = reduceDock(acked, status("accepted"));
    const active = reduceDock(accepted, status("active", { step: "controlling", retries: 1, elapsedS: 12.5 }));
    expect(active).toMatchObject({ phase: "active", step: "controlling", retries: 1, elapsedS: 12.5 });
    // Обратная связь без шага не затирает известный.
    expect(reduceDock(active, status("active")).step).toBe("controlling");
    const done = reduceDock(active, status("succeeded"));
    expect(done.phase).toBe("succeeded");
    expect(isDockLive(done)).toBe(false);
  });

  it("ответы на чужую команду и запоздалые подтверждения — мимо", () => {
    expect(reduceDock(sent, { kind: "ack", seq: 8 })).toBe(sent);
    expect(reduceDock(sent, { kind: "nack", seq: 8, reason: "floor_held" })).toBe(sent);
    const accepted = reduceDock(sent, status("accepted"));
    expect(reduceDock(accepted, { kind: "ack", seq: 7 })).toBe(accepted);
  });

  it("отказ консоли до сервера — «НЕ ПРИНЯТО»", () => {
    const state = reduceDock(sent, { kind: "nack", seq: 7, reason: "floor_held" });
    expect(state.phase).toBe("nacked");
    expect(dockLine(state).line).toBe("НЕ ПРИНЯТО: руль у другого");
    expect(reduceDock(sent, { kind: "nack", seq: null, reason: "bad_payload" }).phase).toBe("nacked");
  });

  it("итог чужой стыковки не гасит нашу живую; её ход плитка показывает", () => {
    const live = reduceDock(sent, status("active"));
    expect(reduceDock(live, { ...(status("aborted") as object), seq: 99 } as DockUpdate)).toBe(live);
    const foreign = reduceDock(INITIAL_DOCK_STATE, { ...(status("active") as object), seq: 99 } as DockUpdate);
    expect(foreign).toMatchObject({ phase: "active", seq: 99 });
  });

  it("разрыв связи посреди стыковки — «нет связи», а не последнее «заезжаю»", () => {
    const live = reduceDock(sent, status("active", { step: "controlling" }));
    const lost = reduceDock(live, { kind: "disconnected" });
    expect(lost.phase).toBe("unknown");
    expect(dockLine(lost)).toEqual({ line: "нет связи", level: "warn" });
    expect(isDockLive(lost)).toBe(true);
    expect(reduceDock(INITIAL_DOCK_STATE, { kind: "disconnected" })).toBe(INITIAL_DOCK_STATE);
  });

  it("команда, ждавшая руля, отменена оператором — «ОТМЕНЕНО» той же команды", () => {
    const state = reduceDock(sent, dockCanceledUpdate(dockCommand(7, "dock")));
    expect(state.phase).toBe("canceled");
    expect(dockLine(state).line).toBe("ОТМЕНЕНО");
  });
});

describe("события консоли → обновления", () => {
  it("читает dock_ack / dock_nack / dock_status, dock_cancel_ack — своё семейство без перемены", () => {
    expect(dockUpdateFromEvent({ type: "dock_ack", seq: 3, action: "dock", ts_ms: 1 })).toEqual({ kind: "ack", seq: 3 });
    expect(dockUpdateFromEvent({ type: "dock_nack", reason: "dock_busy" })).toEqual({ kind: "nack", seq: null, reason: "dock_busy" });
    expect(
      dockUpdateFromEvent({ type: "dock_status", state: "active", seq: 3, action: "undock", elapsed_s: 2.5, ts_ms: 1 })
    ).toEqual({ kind: "status", state: "active", seq: 3, action: "undock", step: null, retries: null, elapsedS: 2.5, reason: null });
    expect(dockUpdateFromEvent({ type: "dock_status", state: "active", seq: 3, action: "park" })).toBeNull();
    expect(dockUpdateFromEvent({ type: "dock_cancel_ack", had_goal: true })).toBeNull();
    expect(isDockEvent({ type: "dock_cancel_ack", had_goal: true })).toBe(true);
    expect(isDockEvent({ type: "nav_status" })).toBe(false);
    expect(isDockEvent(null)).toBe(false);
  });

  it("команда несёт номер и действие каталога моста", () => {
    expect(dockCommand(5, "undock")).toMatchObject({ cmd: "dock", seq: 5, action: "undock" });
    const seq = firstDockSeq(() => 0.5);
    expect(Number.isInteger(seq) && seq > 0).toBe(true);
  });
});

describe("слова плитки", () => {
  function line(state: DockState) {
    return dockLine(state).line;
  }

  it("шаги стыковки и итоги — словами оператора", () => {
    expect(line(reduceDock(sent, status("active", { step: "nav_to_staging_pose" })))).toBe("ЕДУ К СТАНЦИИ");
    expect(line(reduceDock(sent, status("active", { step: "initial_perception" })))).toBe("ИЩУ СТАНЦИЮ");
    expect(line(reduceDock(sent, status("active", { step: "controlling", retries: 2 })))).toBe("ЗАЕЗЖАЮ · 2");
    expect(line(reduceDock(sent, status("succeeded")))).toBe("НА СТАНЦИИ");
    expect(line(reduceDock(sent, status("aborted", { reason: "failed_to_detect_dock" })))).toBe("НЕ ВСТАЛ: не вижу станцию");
    const undock = reduceDock(INITIAL_DOCK_STATE, { kind: "sent", seq: 8, action: "undock" });
    const undockStatus = (state: string, reason: string | null = null): DockUpdate => ({
      kind: "status", state, seq: 8, action: "undock", step: null, retries: null, elapsedS: null, reason
    });
    expect(line(reduceDock(undock, undockStatus("active")))).toBe("СЪЕЗЖАЮ");
    expect(line(reduceDock(undock, undockStatus("succeeded")))).toBe("СЪЕХАЛ");
    expect(line(reduceDock(undock, undockStatus("aborted", "failed_to_control")))).toBe("НЕ СЪЕХАЛ: не вышло");
  });

  it("причины без своего текста — кодом или словами, а не молча", () => {
    expect(dockReasonText("dock_error_1234")).toBe("код 1234");
    expect(dockReasonText("send_failed: boom")).toBe("сбой связи");
    expect(dockReasonText("brand_new_reason")).toBe("brand new reason");
    expect(dockReasonText(REASON_NO_LINK)).toBe("нет связи");
    expect(dockReasonText(REASON_FLOOR_NOT_GRANTED)).toBe("руль не выдан");
  });

  it("любая строка с причиной встаёт в две строки плитки", () => {
    for (const reason of DOCK_REASONS_WITH_TEXT) {
      for (const head of ["НЕ ВСТАЛ", "НЕ СЪЕХАЛ", "НЕ ПРИНЯТО", "ОТКАЗ"]) {
        const lines = dockStateLines(`${head}: ${dockReasonText(reason)}`);
        expect(lines.length, reason).toBeLessThanOrEqual(DOCK_TILE_STATE_LINES);
        for (const text of lines) expect(text.length, `${head}: ${reason}`).toBeLessThanOrEqual(DOCK_TILE_STATE_LINE_CHARS);
      }
    }
  });

  it("кнопки: обе — пока ничего не идёт, связь есть и стопа нет; во время стыковки — только «ОТМЕНА»", () => {
    expect(dockView(INITIAL_DOCK_STATE, { connected: true, stop: false })).toMatchObject({ live: false, canSend: true });
    expect(dockView(INITIAL_DOCK_STATE, { connected: false, stop: false }).canSend).toBe(false);
    expect(dockView(INITIAL_DOCK_STATE, { connected: true, stop: true }).canSend).toBe(false);
    const live = reduceDock(sent, status("active"));
    expect(dockView(live, { connected: true, stop: false })).toMatchObject({ live: true, canSend: false });
  });
});

describe("сервер стыковки у робота (robot_status.dock_service)", () => {
  const link = { connected: true, stop: false };

  it("сервера нет — кнопки гаснут, строка «НЕТ СТЫКОВКИ»; идущую стыковку можно отменить", () => {
    expect(dockView(INITIAL_DOCK_STATE, { ...link, server: "missing" })).toEqual({
      line: DOCK_NO_SERVER_LINE,
      level: "unknown",
      live: false,
      canSend: false
    });
    const live = reduceDock(sent, status("active"));
    expect(dockView(live, { ...link, server: "missing" })).toMatchObject({ live: true, canSend: false });
    // Итог прежней стыковки остаётся на плитке, а нажать снова нельзя.
    const done = reduceDock(sent, status("succeeded"));
    expect(dockView(done, { ...link, server: "missing" })).toMatchObject({ line: "НА СТАНЦИИ", canSend: false });
  });

  it("сервер виден или узел о нём не знает — кнопки как раньше", () => {
    for (const server of ["ok", "unknown", undefined] as const) {
      expect(dockView(INITIAL_DOCK_STATE, { ...link, server }).canSend, String(server)).toBe(true);
    }
  });

  it("поле разбирается из robot_status; у старого узла его нет", () => {
    const base = {
      batteryPct: 80, batteryV: null, wifiRssi: 0, mode: "idle", velLinear: 0, velAngular: 0, tsMs: 1, robotAgeMs: 0
    };
    expect(parseRobotStatus(encodeRobotStatus({ ...base, dockService: "missing" }))!.dock_service).toBe("missing");
    expect(parseRobotStatus(encodeRobotStatus({ ...base, dockService: "ok" }))!.dock_service).toBe("ok");
    expect("dock_service" in parseRobotStatus(encodeRobotStatus(base))!).toBe(false);
  });
});

describe("гейт руля под команду стыковки", () => {
  it("отвечает событиями стыковки: отказ — dock_nack, ответ консоли — dock_ack / dock_nack", () => {
    const gate = new GoalFloorGate<{ seq: number }>(DOCK_REPLIES);
    expect(gate.submit({ seq: 4 }, "free", 1000)).toBe("acquire");
    expect(gate.tick("other", 1100).refuse).toEqual({ type: "dock_nack", seq: 4, reason: "floor_held" });
    gate.submit({ seq: 5 }, "free", 2000);
    expect(gate.tick("my", 2100)).toEqual({ send: { seq: 5 } });
    expect(gate.settle({ type: "nav_goal_nack", seq: 5 })).toBe(false);
    expect(gate.settle({ type: "dock_nack", seq: 5, reason: "dock_unavailable" })).toBe(true);
    expect(gate.holding()).toBe(false);
  });
});

describe("автопилот после dock_ack", () => {
  const acked = reduceDock(sent, { kind: "ack", seq: 7 });
  const ack = { type: "dock_ack", seq: 7, action: "dock" };
  const nobody = { armed: false, requested: false, floorMine: false };

  it("команда ушла в сервер стыковки, руль у сеанса — номер команды; руля нет — отдавать нечего", () => {
    expect(dockHandover(ack, acked, { ...nobody, armed: true })).toBe(7);
    expect(dockHandover(ack, acked, { ...nobody, floorMine: true })).toBe(7);
    expect(dockHandover(ack, acked, nobody)).toBeNull();
    expect(dockHandover({ type: "nav_goal_ack", seq: 7 }, acked, { ...nobody, armed: true })).toBeNull();
    expect(dockHandover({ type: "dock_ack", seq: 8 }, acked, { ...nobody, armed: true })).toBeNull();
  });

  it("пока стыковка идёт — автопилот её ведёт; кончилась — нет", () => {
    expect(dockAutopilotLive(7, acked)).toBe(true);
    expect(dockAutopilotLive(7, reduceDock(acked, status("succeeded")))).toBe(false);
    expect(dockAutopilotLive(null, acked)).toBe(false);
  });

  it("пояснение «автопилот» помещается на плитку «УПРАВЛЕНИЕ»", () => {
    for (const note of Object.values(DOCK_AUTOPILOT_NOTES)) {
      const lines = armNoteLines(note);
      expect(lines.length).toBeLessThanOrEqual(ARM_NOTE_MAX_LINES);
      for (const text of lines) expect(text.length, note).toBeLessThanOrEqual(ARM_NOTE_LINE_CHARS);
    }
  });
});

describe("мини-пульт «СТАНЦИЯ» в шлеме", () => {
  const pose = dockTilePose();
  // Плитка висит от верхней кромки полосы пультов: её центр чуть дальше от глаз, чем центр пульта.
  const distance = Math.hypot(pose.position.x, pose.position.y - OPERATOR_EYE_HEIGHT_M, pose.position.z);
  const metresPerPx = DOCK_TILE_W_M / DOCK_TILE_CANVAS_W;

  function corners(): THREE.Vector3[] {
    const points: THREE.Vector3[] = [];
    for (const right of [-DOCK_TILE_W_M / 2, DOCK_TILE_W_M / 2]) {
      for (const up of [-DOCK_TILE_H_M / 2, DOCK_TILE_H_M / 2]) {
        const p = consolePoint(pose, right, up);
        points.push(new THREE.Vector3(p.x, p.y, p.z));
      }
    }
    return points;
  }

  it("канвас держит пропорции плитки, верхняя кромка — на верхней кромке полосы пультов", () => {
    expect(DOCK_TILE_CANVAS_W / DOCK_TILE_CANVAS_H).toBeCloseTo(DOCK_TILE_W_M / DOCK_TILE_H_M, 6);
    const band = consolePose(DOCK_TILE_AZIMUTH_DEG);
    const bandTop = consolePoint(band, 0, CONSOLE_HEIGHT_M / 2);
    const tileTop = consolePoint(pose, 0, DOCK_TILE_H_M / 2);
    expect(tileTop.y).toBeCloseTo(bandTop.y, 6);
  });

  it("текст читается с места оператора (от 20 dmm), кнопка — цель для луча (от 64 dmm)", () => {
    expect(dmm(DOCK_TILE_TITLE_PX * metresPerPx, distance)).toBeGreaterThanOrEqual(20);
    expect(dmm(DOCK_TILE_STATE_PX * metresPerPx, distance)).toBeGreaterThanOrEqual(20);
    expect(dmm(DOCK_TILE_BUTTON_PX * metresPerPx, distance)).toBeGreaterThanOrEqual(20);
    expect(dmm(DOCK_TILE_BUTTON_H * metresPerPx, distance)).toBeGreaterThanOrEqual(64);
    const room = DOCK_TILE_LAYOUT.first.w - 16;
    for (const word of Object.values(DOCK_BUTTON_WORDS)) {
      expect(word.length * 0.6 * DOCK_TILE_BUTTON_PX, word).toBeLessThanOrEqual(room);
    }
    expect(DOCK_TITLE.length * 0.6 * DOCK_TILE_TITLE_PX).toBeLessThanOrEqual(DOCK_TILE_CANVAS_W - 32);
    expect(DOCK_TILE_LAYOUT.second.y + DOCK_TILE_LAYOUT.second.h).toBeLessThanOrEqual(DOCK_TILE_CANVAS_H);
  });

  it("центр — полу перед роботом: углы плитки дальше 8° от «вперёд», ниже рамки экрана-стены", () => {
    for (const corner of corners()) {
      const sight = sightAngles(corner);
      expect(sight.azimuthDeg).toBeGreaterThan(8);
      expect(sight.elevationDeg).toBeLessThan(-21);
    }
  });

  it("не заходит на пульт «ПОТОКИ»: правая кромка левее его наклонной левой кромки на той же высоте взгляда", () => {
    const streams = consolePose(STREAMS_PANEL_ANGLE_DEG);
    const streamsTop = sightAngles(consolePoint(streams, -STREAMS_PANEL_W_M / 2, STREAMS_PANEL_H_M / 2));
    const streamsBottom = sightAngles(consolePoint(streams, -STREAMS_PANEL_W_M / 2, -STREAMS_PANEL_H_M / 2));
    for (const up of [-DOCK_TILE_H_M / 2, DOCK_TILE_H_M / 2]) {
      const p = consolePoint(pose, DOCK_TILE_W_M / 2, up);
      const edge = sightAngles(new THREE.Vector3(p.x, p.y, p.z));
      const t = (edge.elevationDeg - streamsTop.elevationDeg) / (streamsBottom.elevationDeg - streamsTop.elevationDeg);
      const streamsEdgeAz = streamsTop.azimuthDeg + t * (streamsBottom.azimuthDeg - streamsTop.azimuthDeg);
      expect(edge.azimuthDeg).toBeLessThan(streamsEdgeAz - 0.5);
    }
  });

  describe("кнопки", () => {
    let original: HTMLCanvasElement["getContext"];
    let drawn: string[];

    beforeEach(() => {
      drawn = [];
      original = HTMLCanvasElement.prototype.getContext;
      const recording = {
        fillRect: () => {},
        clearRect: () => {},
        strokeRect: () => {},
        fillText: (text: string) => {
          drawn.push(text);
        }
      } as unknown as CanvasRenderingContext2D;
      HTMLCanvasElement.prototype.getContext = function () {
        return recording;
      } as unknown as HTMLCanvasElement["getContext"];
    });

    afterEach(() => {
      HTMLCanvasElement.prototype.getContext = original;
    });

    it("без связи кнопки нарисованы, но не нажимаются; со связью — уходят команды; во время стыковки — только отмена", () => {
      const tile = createDockTile();
      expect(tile.targets().map((t) => t.id).sort()).toEqual(["dock:cancel", "dock:dock", "dock:undock"]);
      expect(drawn).toContain("НА СТАНЦИЮ");
      expect(tile.select("dock:dock")).toBeNull();

      tile.setView(dockView(INITIAL_DOCK_STATE, { connected: true, stop: false }));
      expect(tile.select("dock:dock")).toBe("dock");
      expect(tile.select("dock:undock")).toBe("undock");
      expect(tile.select("dock:cancel")).toBeNull();

      drawn = [];
      tile.setView(dockView(reduceDock(sent, status("active", { step: "controlling" })), { connected: true, stop: false }));
      expect(drawn).toContain("ЗАЕЗЖАЮ");
      expect(drawn).toContain("ОТМЕНА");
      expect(drawn).not.toContain("НА СТАНЦИЮ");
      expect(tile.select("dock:cancel")).toBe("cancel");
      expect(tile.select("dock:dock")).toBeNull();
      const visible = tile.targets().filter((t) => t.object.visible).map((t) => t.id);
      expect(visible).toEqual(["dock:cancel"]);
      tile.dispose();
    });
  });
});

describe("сервер стыковки симулятора", () => {
  it("принято → шаги по времени → на станции; съезд короче", () => {
    const events: Array<Record<string, unknown>> = [];
    const dock = new SimDock((event) => events.push(event));
    dock.start(3, "dock", 0);
    for (let t = 0; t <= SIM_DOCK_STEPS[SIM_DOCK_STEPS.length - 1].untilMs; t += 100) dock.step(t);
    const states = events.map((e) => e.state);
    expect(states[0]).toBe("accepted");
    expect(states.at(-1)).toBe("succeeded");
    const steps = new Set(events.map((e) => e.step).filter(Boolean));
    expect([...steps]).toEqual(SIM_DOCK_STEPS.map((s) => s.step));
    expect(dock.busy()).toBe(false);

    events.length = 0;
    dock.start(4, "undock", 0);
    dock.step(SIM_UNDOCK_MS);
    expect(events.map((e) => [e.action, e.state])).toEqual([["undock", "accepted"], ["undock", "succeeded"]]);
  });

  it("отмена — «отменено» той же команды; отменять нечего — false", () => {
    const events: Array<Record<string, unknown>> = [];
    const dock = new SimDock((event) => events.push(event));
    expect(dock.cancel(0)).toBe(false);
    dock.start(5, "dock", 0);
    expect(dock.cancel(100)).toBe(true);
    expect(events.at(-1)).toMatchObject({ type: "dock_status", state: "canceled", seq: 5, action: "dock" });
    expect(dock.busy()).toBe(false);
  });
});

const here = dirname(fileURLToPath(import.meta.url));
const source = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");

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

function codeLines(block: string): string[] {
  return block
    .split("\n")
    .map((line) => line.trim())
    .filter((line) => line.length > 0 && !line.startsWith("//") && !line.startsWith("*") && !line.startsWith("/*"));
}

describe("main.ts: проводка плитки «СТАНЦИЯ»", () => {
  it("кнопки плитки идут через гейт руля, отмена — без руля", () => {
    expect(source).toContain("onDockCommand: (command) => submitDockCommand(command),");
    const block = codeLines(bracedBlock(source, /function submitDockCommand\(command: DockTileCommand\): boolean \{/));
    expect(block).toContain("return sendCmd(dockCancelCommand());");
    expect(block).toContain("if (dockFloor.submit(cmd, claim, Date.now()) === \"send\") {");
    expect(block).toContain("} else if (sendCmd({ cmd: \"avatar_acquire_floor\", kind: \"teleop\", ts_ms: Date.now() })) {");
  });

  it("события стыковки — плитке, ответ под руль — гейту, dock_ack — автопилоту", () => {
    const block = codeLines(bracedBlock(source, /if \(isDockEvent\(event\)\) \{/));
    expect(block).toEqual([
      "const update = dockUpdateFromEvent(event);",
      "if (update) applyDock(update);",
      "if (dockFloor.settle(event)) releaseGoalFloor();",
      "handOverDockToAutopilot(event);",
      "return;"
    ]);
  });

  it("тик ведёт команду, ждущую руля; разрыв и стоп её снимают", () => {
    const tick = codeLines(bracedBlock(source, /function tickTeleop\(\): void \{/));
    expect(tick).toContain("const dockStep = dockFloor.tick(currentClaim(), Date.now());");
    expect(tick).toContain("if (dockStep.send) sendCmd(dockStep.send);");
    expect(tick).toContain("showDock();");
    expect(source.match(/dockFloor\.drop\(\);(?: \/\/ #6302)?\n\s*applyDock\(\{ kind: "disconnected" \}\);/g)?.length).toBe(2);
    const stop = codeLines(bracedBlock(source, /function emergencyStop\(source: "ui_button" \| "controller_b"\): void \{/));
    expect(stop).toContain("const droppedDock = dockFloor.drop().waiting;");
  });

  it("взять руль во время стыковки автопилотом — значит её отменить", () => {
    const block = codeLines(bracedBlock(source, /function cancelAutopilotGoal\(\): void \{/));
    expect(block.slice(0, 4)).toEqual([
      "if (dockAutopilotLive(dockAutopilotSeq, dock)) {",
      "dockAutopilotSeq = null;",
      "sendCmd(dockCancelCommand());",
      "}"
    ]);
  });

  it("сервер стыковки из robot_status доходит до плитки", () => {
    const note = codeLines(bracedBlock(source, /function noteRobotStatus\(status: RobotStatus \| null\): void \{/));
    expect(note).toContain("dockServer = status?.dock_service ?? \"unknown\";");
    expect(source).toContain(
      "bridge.setDock(dockView(dock, { connected: !disconnected, stop: operatorStop.active, server: dockServer }));"
    );
  });

  it("гейт стыковки создаётся до сокета", () => {
    expect(source.indexOf("const dockFloor = new GoalFloorGate<DockCmd>(DOCK_REPLIES);")).toBeLessThan(source.indexOf("function sendCmd("));
  });
});
