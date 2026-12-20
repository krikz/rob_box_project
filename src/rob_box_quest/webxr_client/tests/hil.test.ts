// «Замок HIL» на мостике (ADR-0178 §4, Э2): событие консоли, ячейка «РОБОТ», строка пульта, симулятор и проводка.

import { describe, expect, it, vi } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { HIL_RTF_STEP, HIL_STALE_MS, hilActive, hilText, hilWorldWords, parseHilState } from "../src/state/hil";
import { HIL_ROBOT_VALUE, formatStatusCells, robotLinkLevel, steadyShown } from "../src/scene/status_cells";
import type { RobotStatus } from "../src/scene/status_hud";
import { MockRobot } from "../src/dev/mock_robot";
import { createDesk } from "../src/desk";

const here = dirname(fileURLToPath(import.meta.url));

function status(ageMs: number): RobotStatus {
  return {
    battery_pct: 80,
    battery_v: null,
    wifi_rssi: 0,
    mode: "idle",
    vel_linear: 0,
    vel_angular: 0,
    ts_ms: 1,
    robot_age_ms: ageMs,
    supervisor_service: "ok",
    type_mismatch_count: 0
  } as RobotStatus;
}

function cells(ageMs: number, hil: boolean) {
  return formatStatusCells({
    status: status(ageMs),
    rttMs: 20,
    fps: 72,
    supervisorKnown: true,
    supervisorDegraded: false,
    teleopLabel: "free",
    navLine: null,
    pageStale: false,
    hil
  });
}

describe("событие hil_state", () => {
  it("включён держится 8 с по часам страницы; выключен и чужое — нет", () => {
    const on = parseHilState({ type: "hil_state", on: true, world: "building_recess", since: 1, rtf: 0.91 }, 1_000)!;
    expect(on).toEqual({ on: true, world: "building_recess", rtf: 0.91, atMs: 1_000 });
    expect(hilActive(on, 1_000 + HIL_STALE_MS)).toBe(true);
    expect(hilActive(on, 1_001 + HIL_STALE_MS)).toBe(false);
    expect(hilActive(parseHilState({ type: "hil_state", on: false }, 5), 5)).toBe(false);
    expect(parseHilState({ type: "nav_status", on: true }, 1)).toBeNull();
    expect(parseHilState({ type: "hil_state", on: "да" }, 1)).toBeNull();
  });

  it("пояснение: мир по-русски, темп сима — если заметно не 1", () => {
    const at = (patch: Record<string, unknown>) =>
      parseHilState({ type: "hil_state", on: true, world: "building_recess", ...patch }, 1)!;
    expect(hilWorldWords("building_recess")).toBe("Перемена");
    expect(hilWorldWords("depot")).toBe("depot");
    expect(hilText(at({ rtf: 0.91 }))).toBe("Стенд HIL «Перемена»: колёса стоят, руль и цели — в симуляторе · время ×0,91");
    expect(hilText(at({ rtf: 0.98 }))).toBe("Стенд HIL «Перемена»: колёса стоят, руль и цели — в симуляторе");
    expect(hilText(at({ world: null, rtf: null }))).toBe("Стенд HIL: колёса стоят, руль и цели — в симуляторе");
  });
});

describe("таблица статуса: ячейка «РОБОТ»", () => {
  it("на связи и на стенде — «СТЕНД HIL» янтарём; молчание робота важнее стенда", () => {
    expect(cells(200, false)[2]).toEqual({ label: "РОБОТ", value: "НА СВЯЗИ", level: "ok" });
    expect(cells(200, true)[2]).toEqual({ label: "РОБОТ", value: HIL_ROBOT_VALUE, level: "warn" });
    expect(cells(5_000, true)[2].value).toMatch(/^МОЛЧИТ/);
    expect(robotLinkLevel(status(200), true)).toBe("warn");
    expect(robotLinkLevel(status(200))).toBe("ok");
  });
});

describe("симулятор: стенд включается на ходу", () => {
  it("«включён» раз в 2 с, пока задан мир; сняли — одно «выключен»", () => {
    let clock = 1_000;
    const robot = new MockRobot({ now: () => clock });
    const sent: Array<Record<string, unknown>> = [];
    vi.spyOn(robot, "broadcastEvent").mockImplementation((event: Record<string, unknown>) => {
      if (event.type === "hil_state") sent.push(event);
    });
    robot.tick();
    expect(sent).toEqual([]);
    robot.hilWorld = "building_recess";
    for (let step = 0; step < 10; step += 1) {
      clock += 500;
      robot.tick();
    }
    expect(sent.map((event) => event.on)).toEqual([true, true, true]);
    expect(sent[0]).toMatchObject({ world: "building_recess", rtf: 0.91 });
    robot.hilWorld = null;
    clock += 500;
    robot.tick();
    clock += 500;
    robot.tick();
    expect(sent.map((event) => event.on)).toEqual([true, true, true, false]);
  });
});

describe("пульт ?desk=1: строка стенда в шапке", () => {
  it("пояснение со стенда — в шапке, стенда нет — строки нет", () => {
    const context = new Proxy({ measureText: () => ({ width: 10 }), drawImage: vi.fn() }, {
      get: (target, key) => Reflect.get(target, key) ?? (() => {})
    });
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(
      (() => context) as unknown as typeof HTMLCanvasElement.prototype.getContext
    );
    document.body.innerHTML = '<div id="hud"><span id="status"></span></div>';
    const state = { connected: true, floor: "my", stop: false, blocked: false, mic: false, wake: false };
    const desk = createDesk({ canvas: document.createElement("canvas") }, {
      state: () => state, drive: vi.fn(() => true), release: vi.fn(), floor: vi.fn(), microphone: async () => {},
      wake: vi.fn(), talk: () => true
    });
    desk.statusHud.setHil("Стенд HIL «Перемена»: колёса стоят, руль и цели — в симуляторе");
    expect(document.getElementById("d-hil")!.textContent).toContain("Стенд HIL «Перемена»");
    desk.statusHud.setHil(null);
    expect(document.getElementById("d-hil")!.textContent).toBe("");
    desk.dispose();
    vi.restoreAllMocks();
  });
});

describe("проводка «замка HIL» в main.ts", () => {
  const main = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");

  it("событие — в таблицу и пульт; замолчавший стенд гасит тикер 500 мс; другая комната — без стенда", () => {
    expect(main).toMatch(/const hil = parseHilState\(event, Date\.now\(\)\);\s*if \(hil !== null\) \{\s*applyHil\(hil\);/);
    expect(main).toContain("bridge.statusHud.setHil(now && hilState !== null ? hilText(hilState) : null);");
    expect(main).toContain("if (hilState !== null && !hilActive(hilState, Date.now())) applyHil(null);");
    expect(main).toMatch(/resetObserve\(\);\s*applyHil\(null\);\s*linkStatus\.reset\(\);/);
  });

  it("темп сима на пульте не дёргается: прежний, пока новый не ушёл на 0,05 (стенд 18.12: 0,84–0,89 каждые 2 с)", () => {
    expect(HIL_RTF_STEP).toBe(0.05);
    expect(main).toContain("const rtf = next !== null ? steadyShown(hilState?.rtf ?? null, next.rtf, HIL_RTF_STEP) : null;");
    let shown: number | null = null;
    const seen: Array<number | null> = [];
    for (const rtf of [0.89, 0.86, 0.85, 0.88, 0.84, 0.86, 0.9]) {
      shown = steadyShown(shown, rtf, HIL_RTF_STEP);
      seen.push(shown);
    }
    expect(seen).toEqual([0.89, 0.89, 0.89, 0.89, 0.84, 0.84, 0.9]);
  });
});
