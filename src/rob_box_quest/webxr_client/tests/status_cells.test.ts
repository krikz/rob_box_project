// Таблица статуса мостика: шесть крупных значений (issue #5762). Чистая логика — без Three.js и canvas:
// что в ячейках, какая из трёх занимает шестую, где ячейки лежат и каким кеглем влезает текст.

import { describe, it, expect } from "vitest";
import {
  INITIAL_NAV_STATE,
  REASON_FAR_FROM_GOAL,
  REASONS_WITH_TEXT,
  navStatusLine,
  type NavPhase
} from "../src/nav/nav_state";
import { HUD_STRIP_SLOTS, HUD_STRIP_Y, HUD_STRIP_Z } from "../src/scene/captain_bridge";
import { dmm } from "../src/scene/console_layout";
import {
  BATTERY_LOW_PCT,
  FPS_BAD,
  FPS_WARN,
  PAGE_STALE_LINE,
  ROBOT_AGE_BAD_MS,
  ROBOT_AGE_WARN_MS,
  RTT_BAD_MS,
  RTT_WARN_MS,
  STATUS_CELL_COLUMNS,
  STATUS_CELL_GAP,
  STATUS_HUD_CANVAS_H,
  STATUS_HUD_CANVAS_W,
  STATUS_LABEL_PX,
  STATUS_VALUE_MIN_PX,
  STATUS_VALUE_PX,
  FPS_SHOW_STEP,
  RTT_SHOW_STEP_MS,
  SPEED_DEADBAND_MPS,
  VERSIONS_LABEL,
  WARN_PLAQUE_MS,
  WHEEL_NO_ARBITER,
  WHEEL_NO_SERVICE,
  fitText,
  formatStatusCells,
  layoutStatusCells,
  monoTextWidth,
  plaqueCoversRow,
  robotLinkLevel,
  rttShowStep,
  serviceMissing,
  typeMismatchCount,
  steadyShown,
  valueRoomPx,
  type StatusCellsInput,
  type StatusLine
} from "../src/scene/status_cells";
import type { RobotStatus } from "../src/scene/status_hud";
import { ARBITER_SILENT_ALERT, SERVICE_MISSING_ALERT } from "../src/state/supervisor_state";
import { alertText } from "../src/scene/alert_toast";

const status = (over: Partial<RobotStatus> = {}): RobotStatus => ({
  battery_pct: 80,
  battery_v: null,
  wifi_rssi: -50,
  mode: "idle",
  vel_linear: 0,
  vel_angular: 0,
  ts_ms: 1_700_000_000_000,
  robot_age_ms: 40,
  supervisor_service: "ok",
  type_mismatch_count: 0,
  ...over
});

const input = (over: Partial<StatusCellsInput> = {}): StatusCellsInput => ({
  status: status(),
  rttMs: 40,
  fps: 72,
  supervisorKnown: true,
  supervisorDegraded: false,
  teleopLabel: "free",
  navLine: null,
  pageStale: false,
  ...over
});

const cell = (over: Partial<StatusCellsInput>, label: string): StatusLine => {
  const found = formatStatusCells(input(over)).find((line) => line.label === label);
  if (!found) throw new Error(`нет ячейки ${label}`);
  return found;
};

/** Миллиметров на метр расстояния в одном пикселе канваса таблицы — с места оператора (глаза 1,6 м). */
function dmmPerPx(): number {
  const slot = HUD_STRIP_SLOTS.status;
  const distance = Math.hypot(slot.x, HUD_STRIP_Y - 1.6, HUD_STRIP_Z);
  return dmm(slot.width / STATUS_HUD_CANVAS_W, distance);
}

describe("таблица статуса: состав", () => {
  it("ячеек шесть, порядок — руль, связь, робот; заряд, ход и шестая", () => {
    expect(formatStatusCells(input()).map((line) => line.label)).toEqual(["РУЛЬ", "СВЯЗЬ", "РОБОТ", "ЗАРЯД", "ХОД", "КАДРЫ"]);
  });

  it("уровня сигнала Wi-Fi в таблице нет: узел читает его у своей машины, а не у робота (#5768)", () => {
    const weak = formatStatusCells(input({ status: status({ wifi_rssi: -90 }) }));
    expect(weak).toEqual(formatStatusCells(input({ status: status({ wifi_rssi: 0 }) })));
    expect(JSON.stringify(weak)).not.toMatch(/WI-FI|дБм|-90/);
  });

  it("слов разработчика в таблице нет", () => {
    const text = JSON.stringify(formatStatusCells(input({ teleopLabel: "my", navLine: { label: "NAV", value: "ЕДЕТ 2.8 м", level: "ok" } })));
    expect(text).not.toMatch(/FLOOR|MODE|TELEOP|NAV|RTT|FPS|BAT|SPD|idle|free|my"|kbit|dBm|m\/s/);
  });

  it("без данных — прочерки и «?», а не нули", () => {
    const lines = formatStatusCells(input({ status: null, rttMs: null, fps: null, supervisorKnown: false, teleopLabel: "unknown" }));
    expect(lines.map((line) => line.value)).toEqual(["?", "—", "—", "—", "—", "—"]);
    expect(lines.every((line) => line.level === "unknown")).toBe(true);
  });
});

describe("таблица статуса: РУЛЬ", () => {
  it("мой, свободен, занят", () => {
    expect(cell({ teleopLabel: "my" }, "РУЛЬ")).toEqual({ label: "РУЛЬ", value: "МОЙ", level: "ok" });
    expect(cell({ teleopLabel: "free" }, "РУЛЬ")).toEqual({ label: "РУЛЬ", value: "СВОБОДЕН", level: "ok" });
    expect(cell({ teleopLabel: "other" }, "РУЛЬ")).toEqual({ label: "РУЛЬ", value: "ЗАНЯТ", level: "warn" });
  });

  it("снимка арбитра нет — «?», а не «свободен»", () => {
    expect(cell({ supervisorKnown: false, teleopLabel: "free" }, "РУЛЬ")).toEqual({ label: "РУЛЬ", value: "?", level: "unknown" });
    expect(cell({ teleopLabel: "unknown" }, "РУЛЬ").value).toBe("?");
  });

  it("сервер без арбитра — так и написано", () => {
    expect(cell({ supervisorDegraded: true, supervisorKnown: false }, "РУЛЬ")).toEqual({
      label: "РУЛЬ",
      value: WHEEL_NO_ARBITER,
      level: "warn"
    });
  });

  it("аварийный стоп старше всего", () => {
    const stop = { label: "РУЛЬ", value: "СТОП", level: "bad" };
    expect(cell({ status: status({ mode: "emergency" }), teleopLabel: "my" }, "РУЛЬ")).toEqual(stop);
    expect(cell({ status: status({ mode: "emergency" }), supervisorDegraded: true }, "РУЛЬ")).toEqual(stop);
    expect(cell({ status: status({ mode: "emergency" }), supervisorKnown: false }, "РУЛЬ")).toEqual(stop);
    expect(cell({ status: status({ mode: "emergency", supervisor_service: "missing" }) }, "РУЛЬ")).toEqual(stop);
  });

  describe("служба руля робота консоли не видна (#5817)", () => {
    const missing = status({ supervisor_service: "missing" });
    const noService = { label: "РУЛЬ", value: WHEEL_NO_SERVICE, level: "bad" };

    it("руль «свободен» или «занят» — взять его всё равно нельзя: так и написано, красным", () => {
      // 14.12.2026 в этом состоянии таблица шесть часов показывала зелёное «СВОБОДЕН».
      expect(cell({ status: missing, teleopLabel: "free" }, "РУЛЬ")).toEqual(noService);
      expect(cell({ status: missing, teleopLabel: "other" }, "РУЛЬ")).toEqual(noService);
      expect(cell({ status: missing, teleopLabel: "unknown" }, "РУЛЬ")).toEqual(noService);
    });

    it("руль уже наш — он держится темами: «МОЙ» остаётся", () => {
      expect(cell({ status: missing, teleopLabel: "my" }, "РУЛЬ")).toEqual({ label: "РУЛЬ", value: "МОЙ", level: "ok" });
    });

    it("снимка арбитра нет — «?»: о роботе, которого не слышно, говорит «робот не отвечает»", () => {
      expect(cell({ status: missing, supervisorKnown: false }, "РУЛЬ").value).toBe("?");
      expect(cell({ status: missing, supervisorDegraded: true, supervisorKnown: false }, "РУЛЬ").value).toBe(WHEEL_NO_ARBITER);
    });

    it("служба видна или узел не знает — ячейка как раньше", () => {
      for (const service of ["ok", "unknown"] as const) {
        expect(cell({ status: status({ supervisor_service: service }), teleopLabel: "free" }, "РУЛЬ").value).toBe("СВОБОДЕН");
      }
      expect(cell({ status: null, teleopLabel: "free" }, "РУЛЬ").value).toBe("СВОБОДЕН");
    });

    it("serviceMissing — только слово «missing» от узла", () => {
      expect(serviceMissing(missing)).toBe(true);
      expect(serviceMissing(status())).toBe(false);
      expect(serviceMissing(status({ supervisor_service: "unknown" }))).toBe(false);
      expect(serviceMissing(null)).toBe(false);
    });
  });
});

describe("таблица статуса: связь, робот, заряд, ход, кадры", () => {
  it("связь: миллисекунды и пороги", () => {
    expect(cell({ rttMs: 39.6 }, "СВЯЗЬ")).toEqual({ label: "СВЯЗЬ", value: "40 мс", level: "ok" });
    expect(cell({ rttMs: RTT_WARN_MS - 1 }, "СВЯЗЬ").level).toBe("ok");
    expect(cell({ rttMs: RTT_WARN_MS }, "СВЯЗЬ").level).toBe("warn");
    expect(cell({ rttMs: RTT_BAD_MS - 1 }, "СВЯЗЬ").level).toBe("warn");
    expect(cell({ rttMs: RTT_BAD_MS }, "СВЯЗЬ").level).toBe("bad");
    expect(cell({ rttMs: Number.NaN }, "СВЯЗЬ").value).toBe("—");
  });

  it("заряд: проценты, без них — вольты, без них — прочерк", () => {
    expect(cell({ status: status({ battery_pct: 76.4 }) }, "ЗАРЯД")).toEqual({ label: "ЗАРЯД", value: "76%", level: "ok" });
    expect(cell({ status: status({ battery_pct: BATTERY_LOW_PCT + 1 }) }, "ЗАРЯД").level).toBe("ok");
    expect(cell({ status: status({ battery_pct: BATTERY_LOW_PCT }) }, "ЗАРЯД").level).toBe("bad");
    expect(cell({ status: status({ battery_pct: 0 }) }, "ЗАРЯД").value).toBe("0%");
    expect(cell({ status: status({ battery_pct: -1, battery_v: 24.14 }) }, "ЗАРЯД")).toEqual({
      label: "ЗАРЯД",
      value: "24.1 В",
      level: "ok"
    });
    expect(cell({ status: status({ battery_pct: -1, battery_v: null }) }, "ЗАРЯД").value).toBe("—");
  });

  it("ход: метры в секунду с двумя знаками, задний ход со знаком", () => {
    expect(cell({ status: status({ vel_linear: 0.4242 }) }, "ХОД")).toEqual({ label: "ХОД", value: "0.42 м/с", level: "ok" });
    expect(cell({ status: status({ vel_linear: -0.15 }) }, "ХОД").value).toBe("-0.15 м/с");
  });

  it("ход: шум одометрии у стоящего робота — «0.00 м/с» без знака, а не «-0.02» (#5782)", () => {
    for (const noise of [0, 0.004, -0.004, 0.02, -0.02, SPEED_DEADBAND_MPS - 0.001, -(SPEED_DEADBAND_MPS - 0.001)]) {
      expect(cell({ status: status({ vel_linear: noise }) }, "ХОД").value, String(noise)).toBe("0.00 м/с");
    }
    expect(cell({ status: status({ vel_linear: SPEED_DEADBAND_MPS }) }, "ХОД").value).toBe("0.03 м/с");
    expect(cell({ status: status({ vel_linear: -SPEED_DEADBAND_MPS }) }, "ХОД").value).toBe("-0.03 м/с");
  });

  const robot = (ageMs: number): StatusLine => cell({ status: status({ robot_age_ms: ageMs }) }, "РОБОТ");

  it("робот: одометрия свежее секунды — «на связи»; нулевой возраст — тоже на связи, а не «нет данных»", () => {
    expect(robot(40)).toEqual({ label: "РОБОТ", value: "НА СВЯЗИ", level: "ok" });
    expect(robot(0)).toEqual({ label: "РОБОТ", value: "НА СВЯЗИ", level: "ok" });
    expect(robot(ROBOT_AGE_WARN_MS - 1)).toEqual({ label: "РОБОТ", value: "НА СВЯЗИ", level: "ok" });
  });

  it("робот: молчит секунду — жёлтый с числом секунд, три секунды — красный", () => {
    expect(robot(ROBOT_AGE_WARN_MS)).toEqual({ label: "РОБОТ", value: "МОЛЧИТ 1 с", level: "warn" });
    expect(robot(ROBOT_AGE_BAD_MS - 1)).toEqual({ label: "РОБОТ", value: "МОЛЧИТ 2 с", level: "warn" });
    expect(robot(ROBOT_AGE_BAD_MS)).toEqual({ label: "РОБОТ", value: "МОЛЧИТ 3 с", level: "bad" });
    expect(robot(59_999)).toEqual({ label: "РОБОТ", value: "МОЛЧИТ 59 с", level: "bad" });
    // Пороги стоят по порядку; красный — не позже срока плашки «робот не отвечает» у консоли (3,5 с без снимка
    // арбитра), жёлтый — заметно раньше её самого раннего появления (2,5 с тишины).
    expect(ROBOT_AGE_WARN_MS).toBeLessThan(ROBOT_AGE_BAD_MS);
    expect(ROBOT_AGE_BAD_MS).toBeLessThanOrEqual(3500);
    expect(ROBOT_AGE_WARN_MS).toBeLessThanOrEqual(1500);
  });

  it("робот: дольше ста секунд — «нет связи» без счёта", () => {
    expect(robot(99_999)).toEqual({ label: "РОБОТ", value: "МОЛЧИТ 99 с", level: "bad" });
    expect(robot(100_000)).toEqual({ label: "РОБОТ", value: "НЕТ СВЯЗИ", level: "bad" });
    expect(robot(86_400_000)).toEqual({ label: "РОБОТ", value: "НЕТ СВЯЗИ", level: "bad" });
  });

  it("робот: одометрии ещё не было или узел поля не шлёт — прочерк, а не «на связи»", () => {
    const unknown = { label: "РОБОТ", value: "—", level: "unknown" };
    expect(robot(-1)).toEqual(unknown);
    expect(robot(Number.NaN)).toEqual(unknown);
    expect(robot(Number.POSITIVE_INFINITY)).toEqual(unknown);
    expect(cell({ status: null }, "РОБОТ")).toEqual(unknown);
  });

  it("кадры: целое число и пороги; ноль и не-число — прочерк", () => {
    expect(cell({ fps: 89.6 }, "КАДРЫ")).toEqual({ label: "КАДРЫ", value: "90", level: "ok" });
    expect(cell({ fps: FPS_WARN }, "КАДРЫ").level).toBe("ok");
    expect(cell({ fps: FPS_WARN - 1 }, "КАДРЫ").level).toBe("warn");
    expect(cell({ fps: FPS_BAD }, "КАДРЫ").level).toBe("warn");
    expect(cell({ fps: FPS_BAD - 1 }, "КАДРЫ").level).toBe("bad");
    for (const none of [null, 0, -1, Number.NaN, Number.POSITIVE_INFINITY]) {
      expect(cell({ fps: none }, "КАДРЫ")).toEqual({ label: "КАДРЫ", value: "—", level: "unknown" });
    }
  });
});

describe("таблица статуса: показ без дрожания (#5782)", () => {
  it("число на экране держится, пока новое не ушло от него на шаг", () => {
    expect(steadyShown(90, 89, FPS_SHOW_STEP)).toBe(90);
    expect(steadyShown(90, 91.9, FPS_SHOW_STEP)).toBe(90);
    expect(steadyShown(90, 88, FPS_SHOW_STEP)).toBe(88);
    expect(steadyShown(90, 92, FPS_SHOW_STEP)).toBe(92);
  });

  it("первое значение и «данных нет» показываются сразу", () => {
    expect(steadyShown(null, 72, FPS_SHOW_STEP)).toBe(72);
    expect(steadyShown(Number.NaN, 72, FPS_SHOW_STEP)).toBe(72);
    expect(steadyShown(72, null, FPS_SHOW_STEP)).toBeNull();
    expect(steadyShown(72, Number.NaN, FPS_SHOW_STEP)).toBeNull();
    expect(steadyShown(72, Number.POSITIVE_INFINITY, FPS_SHOW_STEP)).toBeNull();
  });

  it("шаг «СВЯЗЬ»: 3 мс у быстрой связи, 15 % — у медленной", () => {
    expect(rttShowStep(null)).toBe(RTT_SHOW_STEP_MS);
    expect(rttShowStep(6)).toBe(RTT_SHOW_STEP_MS);
    expect(rttShowStep(20)).toBe(RTT_SHOW_STEP_MS);
    expect(rttShowStep(100)).toBeCloseTo(15, 6);
    expect(rttShowStep(400)).toBeCloseTo(60, 6);
    // 5 ↔ 7 мс — не перемена; 6 → 9 мс — перемена.
    expect(steadyShown(6, 7, rttShowStep(6))).toBe(6);
    expect(steadyShown(6, 5, rttShowStep(6))).toBe(6);
    expect(steadyShown(6, 9, rttShowStep(6))).toBe(9);
  });

  it("уровень ячейки «РОБОТ» — тот же, что у самой ячейки", () => {
    expect(robotLinkLevel(null)).toBe("unknown");
    expect(robotLinkLevel(status({ robot_age_ms: -1 }))).toBe("unknown");
    expect(robotLinkLevel(status({ robot_age_ms: 40 }))).toBe("ok");
    expect(robotLinkLevel(status({ robot_age_ms: ROBOT_AGE_WARN_MS }))).toBe("warn");
    expect(robotLinkLevel(status({ robot_age_ms: ROBOT_AGE_BAD_MS }))).toBe("bad");
  });
});

describe("таблица статуса: шестая ячейка — по важности", () => {
  const nav: StatusLine = { label: "NAV", value: "ЕДЕТ 2.8 м", level: "ok" };
  const sixth = (over: Partial<StatusCellsInput>): StatusLine => formatStatusCells(input(over))[5];

  it("цель навигации — под подписью «ЦЕЛЬ», текст и цвет строки навигации как есть", () => {
    expect(sixth({ navLine: nav })).toEqual({ label: "ЦЕЛЬ", value: "ЕДЕТ 2.8 м", level: "ok" });
    expect(sixth({ navLine: { label: "NAV", value: "НЕ ДОЕХАЛ: 5.4 м", level: "bad" } })).toEqual({
      label: "ЦЕЛЬ",
      value: "НЕ ДОЕХАЛ: 5.4 м",
      level: "bad"
    });
  });

  it("цель важнее устаревшей страницы, устаревшая страница важнее кадров", () => {
    expect(sixth({ navLine: nav, pageStale: true }).label).toBe("ЦЕЛЬ");
    expect(sixth({ pageStale: true })).toEqual(PAGE_STALE_LINE);
    expect(sixth({}).label).toBe("КАДРЫ");
  });

  it("остальные пять ячеек от шестой не зависят", () => {
    const plain = formatStatusCells(input()).slice(0, 5);
    expect(formatStatusCells(input({ navLine: nav, pageStale: true })).slice(0, 5)).toEqual(plain);
  });

  // #6302: у консоли и робота разные версии сообщений. На Lyrical такие темы и службы молча не работают: робот
  // «на связи», а часть данных не идёт. Узел консоли считает их сам (robot_status.type_mismatch_count).
  it("версии сообщений разные — ячейка «ВЕРСИИ» с числом тем, красным", () => {
    expect(sixth({ status: status({ type_mismatch_count: 3 }) })).toEqual({ label: "ВЕРСИИ", value: "разные: 3", level: "bad" });
    expect(sixth({ status: status({ type_mismatch_count: 1 }) }).value).toBe("разные: 1");
    expect(VERSIONS_LABEL).toBe("ВЕРСИИ");
  });

  it("цель важнее версий, версии важнее устаревшей страницы и кадров", () => {
    const mismatched = status({ type_mismatch_count: 2 });
    expect(sixth({ status: mismatched, navLine: nav, pageStale: true }).label).toBe("ЦЕЛЬ");
    expect(sixth({ status: mismatched, pageStale: true }).label).toBe(VERSIONS_LABEL);
    expect(sixth({ status: mismatched }).label).toBe(VERSIONS_LABEL);
  });

  it("расхождений нет, статуса нет или в поле не число — ячейки «ВЕРСИИ» нет", () => {
    expect(sixth({ status: null }).label).toBe("КАДРЫ");
    for (const count of [0, -1, Number.NaN, 0.4]) {
      expect(sixth({ status: status({ type_mismatch_count: count }) }).label, String(count)).toBe("КАДРЫ");
    }
    expect(typeMismatchCount(status({ type_mismatch_count: 2.9 }))).toBe(2);
    expect(typeMismatchCount(null)).toBe(0);
  });

  it("ячейка «ВЕРСИИ» с версиями не трогает остальные пять и влезает целиком не мельче 20 dmm", () => {
    const plain = formatStatusCells(input()).slice(0, 5);
    expect(formatStatusCells(input({ status: status({ type_mismatch_count: 4 }) })).slice(0, 5)).toEqual(plain);
    for (const count of [1, 9, 12, 99]) {
      const lines = formatStatusCells(input({ status: status({ type_mismatch_count: count }) }));
      const placed = layoutStatusCells(lines, false).cells;
      const last = placed[placed.length - 1];
      expect(last.line.label).toBe(VERSIONS_LABEL);
      const fitted = fitText(last.line.value, valueRoomPx(last.w, VERSIONS_LABEL));
      expect(fitted.text, String(count)).toBe(`разные: ${count}`);
      expect(fitted.px * dmmPerPx(), String(count)).toBeGreaterThanOrEqual(20);
    }
  });
});

describe("таблица статуса: раскладка", () => {
  const lines = formatStatusCells(input());

  it("три колонки, два ряда, всё внутри канваса, ячейки не пересекаются", () => {
    const { cells, plaque } = layoutStatusCells(lines, false);
    expect(plaque).toBeNull();
    expect(cells.map((placed) => placed.line.label)).toEqual(lines.map((line) => line.label));
    expect(new Set(cells.map((placed) => placed.x)).size).toBe(STATUS_CELL_COLUMNS);
    expect(new Set(cells.map((placed) => placed.y)).size).toBe(2);
    for (const placed of cells) {
      expect(placed.x).toBeGreaterThanOrEqual(STATUS_CELL_GAP);
      expect(placed.y).toBeGreaterThanOrEqual(STATUS_CELL_GAP);
      expect(placed.x + placed.w).toBeLessThanOrEqual(STATUS_HUD_CANVAS_W - STATUS_CELL_GAP + 1e-6);
      expect(placed.y + placed.h).toBeLessThanOrEqual(STATUS_HUD_CANVAS_H - STATUS_CELL_GAP + 1e-6);
    }
    for (let first = 0; first < cells.length; first += 1) {
      for (let second = first + 1; second < cells.length; second += 1) {
        const a = cells[first];
        const b = cells[second];
        const apart = a.x + a.w <= b.x || b.x + b.w <= a.x || a.y + a.h <= b.y || b.y + b.h <= a.y;
        expect(apart).toBe(true);
      }
    }
  });

  it("ряд вмещает значение полным кеглем", () => {
    const rowHeight = layoutStatusCells(lines, false).cells[0].h;
    expect(rowHeight).toBeGreaterThanOrEqual(STATUS_VALUE_PX * 1.5);
  });

  it("длинная цель занимает две колонки, ход уступает место; короткая — одну, ход на месте", () => {
    const long = formatStatusCells(input({ navLine: { label: "NAV", value: "НЕ ПРИНЯТО: руль у другого", level: "bad" } }));
    const wide = layoutStatusCells(long, false).cells;
    expect(wide.map((placed) => placed.line.label)).toEqual(["РУЛЬ", "СВЯЗЬ", "РОБОТ", "ЗАРЯД", "ЦЕЛЬ"]);
    const column = wide[0].w;
    expect(wide[4].w).toBeCloseTo(column * 2 + STATUS_CELL_GAP, 6);
    expect(wide[4].x).toBeCloseTo(wide[1].x, 6);
    expect(wide[4].x + wide[4].w).toBeLessThanOrEqual(STATUS_HUD_CANVAS_W - STATUS_CELL_GAP + 1e-6);
    // И в двух колонках текст стоит не мельче наименьшего кегля и не обрезан.
    const fitted = fitText(long[5].value, valueRoomPx(wide[4].w, "ЦЕЛЬ"));
    expect(fitted.text).toBe("НЕ ПРИНЯТО: руль у другого");
    expect(fitted.px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);

    const short = formatStatusCells(input({ navLine: { label: "NAV", value: "ЕДЕТ 12.8 м", level: "ok" } }));
    expect(layoutStatusCells(short, false).cells.map((placed) => placed.line.label)).toEqual([
      "РУЛЬ", "СВЯЗЬ", "РОБОТ", "ЗАРЯД", "ХОД", "ЦЕЛЬ"
    ]);
  });

  it("строки навигации мостика: каждая влезает целиком — в одну колонку или в две", () => {
    // Строки берём у самого мостика: все фазы цели и все причины отказа с русским текстом — список причин
    // отдаёт сам nav_state.ts, новая причина попадёт сюда без правки теста. К ним — код Nav2 без имени.
    const phases: NavPhase[] = ["sending", "sent", "accepted", "active", "succeeded", "aborted", "canceled", "rejected", "nacked", "unknown"];
    expect(REASONS_WITH_TEXT).toContain("floor_held");
    expect(REASONS_WITH_TEXT).toContain("nav2_error_planner_no_valid_path");
    expect(REASONS_WITH_TEXT.length).toBeGreaterThanOrEqual(30);
    const reasons = [null, ...REASONS_WITH_TEXT, "nav2_error_65535", REASON_FAR_FROM_GOAL];
    const navLines: StatusLine[] = [navStatusLine(INITIAL_NAV_STATE, true)!];
    for (const phase of phases) {
      for (const reason of reasons) {
        for (const distanceM of [null, 5.4, 19.9]) {
          navLines.push(navStatusLine({ phase, goal: { seq: 1, x: 0, y: 0, yaw: 0 }, distanceM, reason }, false)!);
        }
      }
    }
    const values = [...new Set(navLines.map((line) => line.value))];
    expect(values).toContain("НЕ ДОЕХАЛ: 5.4 м");
    expect(values).toContain("НЕ ПРИНЯТО: руль у другого");
    expect(values.length).toBeGreaterThan(25);
    for (const value of values) {
      const placed = layoutStatusCells(formatStatusCells(input({ navLine: { label: "NAV", value, level: "ok" } })), false).cells;
      const goal = placed[placed.length - 1];
      expect(goal.line.label).toBe("ЦЕЛЬ");
      const fitted = fitText(value, valueRoomPx(goal.w, "ЦЕЛЬ"));
      expect(fitted.text, value).toBe(value);
      expect(fitted.px, value).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);
    }
  });

  it("с плашкой: первый ряд в полный размер, второй отдан плашке во всю ширину", () => {
    const plain = layoutStatusCells(lines, false);
    const { cells, plaque } = layoutStatusCells(lines, true);
    // Под плашкой остаётся ряд «кто рулит и жива ли связь»: с тревогой «робот не отвечает» рядом стоит счёт тишины.
    expect(cells.map((placed) => placed.line.label)).toEqual(["РУЛЬ", "СВЯЗЬ", "РОБОТ"]);
    expect(cells).toEqual(plain.cells.slice(0, 3));
    expect(plaque).not.toBeNull();
    expect(plaque!.y).toBeCloseTo(plain.cells[3].y, 6);
    expect(plaque!.h).toBeCloseTo(plain.cells[3].h, 6);
    expect(plaque!.x).toBe(STATUS_CELL_GAP);
    expect(plaque!.w).toBe(STATUS_HUD_CANVAS_W - STATUS_CELL_GAP * 2);
  });
});

describe("таблица статуса: кегль", () => {
  it("подписи и значения с места оператора не мельче 20 dmm (норма текста в VR, #5550)", () => {
    const perPx = dmmPerPx();
    expect(perPx).toBeGreaterThan(0.44);
    expect(perPx).toBeLessThan(0.46);
    expect(STATUS_LABEL_PX * perPx).toBeGreaterThanOrEqual(20);
    expect(STATUS_VALUE_MIN_PX * perPx).toBeGreaterThanOrEqual(20);
    expect(STATUS_VALUE_PX * perPx).toBeGreaterThanOrEqual(24);
    expect(STATUS_VALUE_PX).toBeGreaterThan(STATUS_VALUE_MIN_PX);
  });

  it("обычные значения стоят полным кеглем в одной колонке", () => {
    const column = layoutStatusCells(formatStatusCells(input()), false).cells[0].w;
    const samples: Array<[string, string]> = [
      ["РУЛЬ", "СВОБОДЕН"], ["РУЛЬ", "ЗАНЯТ"], ["СВЯЗЬ", "1234 мс"], ["ЗАРЯД", "100%"], ["ЗАРЯД", "24.1 В"],
      ["ХОД", "-0.15 м/с"], ["РОБОТ", "НА СВЯЗИ"], ["РОБОТ", "НЕТ СВЯЗИ"], ["КАДРЫ", "120"], ["СБОРКА", "старая"],
      ["ЦЕЛЬ", "ПРИЕХАЛ"]
    ];
    for (const [label, value] of samples) {
      expect(fitText(value, valueRoomPx(column, label)), `${label} ${value}`).toEqual({ text: value, px: STATUS_VALUE_PX });
    }
    // Счёт тишины робота длиннее: кегль чуть меньше полного, но текст целый и не мельче 20 dmm.
    for (const value of ["МОЛЧИТ 1 с", "МОЛЧИТ 99 с"]) {
      const silent = fitText(value, valueRoomPx(column, "РОБОТ"));
      expect(silent.text).toBe(value);
      expect(silent.px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);
      expect(silent.px * dmmPerPx()).toBeGreaterThanOrEqual(20);
    }
    // «НЕТ СЛУЖБЫ» (#5817) — тоже десять знаков: текст целый, кегль почти полный.
    const noService = fitText(WHEEL_NO_SERVICE, valueRoomPx(column, "РУЛЬ"));
    expect(noService.text).toBe(WHEEL_NO_SERVICE);
    expect(noService.px).toBeGreaterThanOrEqual(STATUS_VALUE_PX - 2);
    // «ЕДЕТ 2.8 м» — десять знаков: на пиксель кегля меньше полного, это 25 dmm.
    const driving = fitText("ЕДЕТ 2.8 м", valueRoomPx(column, "ЦЕЛЬ"));
    expect(driving.text).toBe("ЕДЕТ 2.8 м");
    expect(driving.px).toBeGreaterThanOrEqual(STATUS_VALUE_PX - 2);
  });

  it("длинное значение ужимается, но не ниже наименьшего кегля", () => {
    const column = layoutStatusCells(formatStatusCells(input()), false).cells[0].w;
    const fitted = fitText(WHEEL_NO_ARBITER, valueRoomPx(column, "РУЛЬ"));
    expect(fitted.text).toBe(WHEEL_NO_ARBITER);
    expect(fitted.px).toBeLessThan(STATUS_VALUE_PX);
    expect(fitted.px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);
    expect(monoTextWidth(fitted.text, fitted.px)).toBeLessThanOrEqual(valueRoomPx(column, "РУЛЬ"));
  });

  it("не влезло и на наименьшем кегле — хвост обрезан многоточием, кегль не меньше", () => {
    const room = 300;
    const fitted = fitText("очень длинное значение, которому места нет", room);
    expect(fitted.px).toBe(STATUS_VALUE_MIN_PX);
    expect(fitted.text.endsWith("…")).toBe(true);
    expect(monoTextWidth(fitted.text, fitted.px)).toBeLessThanOrEqual(room);
    expect(fitText("", room)).toEqual({ text: "", px: STATUS_VALUE_PX });
  });

  it("граница: ровно влезло на наименьшем кегле — целиком; на пиксель теснее — обрезано", () => {
    const text = "0123456789";
    const exact = monoTextWidth(text, STATUS_VALUE_MIN_PX);
    expect(fitText(text, exact)).toEqual({ text, px: STATUS_VALUE_MIN_PX });
    const tight = fitText(text, exact - 1);
    expect(tight).toEqual({ text: "01234567…", px: STATUS_VALUE_MIN_PX });
    expect(monoTextWidth(tight.text, tight.px)).toBeLessThanOrEqual(exact - 1);
  });

  it("тексты тревог: короткие — полным кеглем, длинные — не мельче 20 dmm", () => {
    const room = STATUS_HUD_CANVAS_W - STATUS_CELL_GAP * 2 - 40;
    const full = [ARBITER_SILENT_ALERT, SERVICE_MISSING_ALERT, alertText({ code: "BATTERY_LOW", args: { pct: 18 } })];
    for (const text of full) expect(fitText(text, room), text).toEqual({ text, px: STATUS_VALUE_PX });
    const weak = fitText(alertText({ code: "WIFI_WEAK" }), room);
    expect(weak.text).toBe(alertText({ code: "WIFI_WEAK" }));
    expect(weak.px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);
    const stuck = fitText(alertText({ code: "ROBOT_STUCK", args: { cmd_linear: 0.15, cmd_angular: 0 } }), room);
    expect(stuck.px).toBe(STATUS_VALUE_MIN_PX);
    expect(stuck.text.startsWith("Робот не едет")).toBe(true);
  });
});

describe("таблица статуса: плашка тревоги и второй ряд", () => {
  it("тревога закрывает второй ряд, пока активна", () => {
    expect(plaqueCoversRow({ level: "error" }, 0)).toBe(true);
    expect(plaqueCoversRow({ level: "error" }, WARN_PLAQUE_MS * 100)).toBe(true);
  });

  it("предупреждение — только первые секунды: под плашкой живые значения", () => {
    expect(plaqueCoversRow({ level: "warn" }, 0)).toBe(true);
    expect(plaqueCoversRow({ level: "warn" }, WARN_PLAQUE_MS - 1)).toBe(true);
    expect(plaqueCoversRow({ level: "warn" }, WARN_PLAQUE_MS)).toBe(false);
  });

  it("без тревоги плашки нет", () => {
    expect(plaqueCoversRow(null, 0)).toBe(false);
  });
});
