// Таблица статуса мостика: разбор robot_status и то, что таблица рисует (issue #5762).
// Состав ячеек, раскладка и кегли — чистая логика, её тесты в status_cells.test.ts.

import { describe, it, expect, beforeAll, beforeEach, afterEach, vi } from "vitest";
import {
  STATUS_HUD_CANVAS_H,
  STATUS_HUD_CANVAS_W,
  STATUS_LABEL_PX,
  STATUS_VALUE_MIN_PX,
  STATUS_VALUE_PX,
  WARN_PLAQUE_MS
} from "../src/scene/status_cells";
import { createStatusHud, parseRobotStatus, STATUS_HUD_SIZE_M, type RobotStatus } from "../src/scene/status_hud";
import { parseSupervisorState } from "../src/state/supervisor_state";

const hex = (s: string) => new Uint8Array(s.match(/../g)!.map((b) => parseInt(b, 16)));

// Реальный payload сервера до #5768 (поля robot_age_ms ещё нет):
// msgpack.packb({'battery_pct': -1, 'battery_v': None, 'wifi_rssi': -48,
//                'mode': 'idle', 'vel_linear': 0.42, 'vel_angular': 0.0,
//                'ts_ms': 1700000000123}, use_bin_type=True)
const STATUS_PAYLOAD = hex(
  "87ab626174746572795f706374ffa9626174746572795f76c0a9776966695f72737369d0d0" +
    "a46d6f6465a469646c65aa76656c5f6c696e656172cb3fdae147ae147ae1ab76656c5f616e" +
    "67756c6172cb0000000000000000a574735f6d73cf0000018bcfe5687b"
);

// Реальный payload сервера с #5768 — вывод rob_box_quest.protocol.topics.encode_robot_status(
//   battery_pct=-1, wifi_rssi=0, mode="idle", vel_linear=0.42, vel_angular=0.0,
//   ts_ms=1700000000123, battery_v=24.1, robot_age_ms=47).hex()
const STATUS_PAYLOAD_WITH_AGE = hex(
  "88ab626174746572795f706374ffa9626174746572795f76cb403819999999999aa9776966695f7273736900" +
    "a46d6f6465a469646c65aa76656c5f6c696e656172cb3fdae147ae147ae1ab76656c5f616e67756c6172cb" +
    "0000000000000000a574735f6d73cf0000018bcfe5687bac726f626f745f6167655f6d732f"
);

// Реальный payload сервера с #5817 — вывод rob_box_quest.protocol.topics.encode_robot_status(
//   battery_pct=-1, wifi_rssi=0, mode="idle", vel_linear=0.42, vel_angular=0.0, ts_ms=1700000000123,
//   battery_v=24.1, robot_age_ms=47, supervisor_service="missing").hex()
// Реальный payload сервера с #6302 — вывод rob_box_quest.protocol.topics.encode_robot_status(
//   battery_pct=-1, wifi_rssi=0, mode="idle", vel_linear=0.42, vel_angular=0.0, ts_ms=1700000000123,
//   battery_v=24.1, robot_age_ms=47, supervisor_service="ok", type_mismatch_count=3).hex()
const STATUS_PAYLOAD_TYPE_MISMATCH = hex(
  "8aab626174746572795f706374ffa9626174746572795f76cb403819999999999aa9776966695f7273736900" +
    "a46d6f6465a469646c65aa76656c5f6c696e656172cb3fdae147ae147ae1ab76656c5f616e67756c6172cb00" +
    "00000000000000a574735f6d73cf0000018bcfe5687bac726f626f745f6167655f6d732fb273757065727669" +
    "736f725f73657276696365a26f6bb3747970655f6d69736d617463685f636f756e7403"
);

const STATUS_PAYLOAD_SERVICE_MISSING = hex(
  "89ab626174746572795f706374ffa9626174746572795f76cb403819999999999aa9776966695f7273736900" +
    "a46d6f6465a469646c65aa76656c5f6c696e656172cb3fdae147ae147ae1ab76656c5f616e67756c6172cb00" +
    "00000000000000a574735f6d73cf0000018bcfe5687bac726f626f745f6167655f6d732fb273757065727669" +
    "736f725f73657276696365a76d697373696e67"
);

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

describe("parseRobotStatus", () => {
  it("decodes a real server payload", () => {
    const s = parseRobotStatus(STATUS_PAYLOAD)!;
    expect(s.battery_pct).toBe(-1);
    expect(s.battery_v).toBeNull();
    expect(s.wifi_rssi).toBe(-48);
    expect(s.mode).toBe("idle");
    expect(s.vel_linear).toBeCloseTo(0.42, 5);
    expect(s.ts_ms).toBe(1_700_000_000_123);
  });

  it("узел старше #5768 поля robot_age_ms не шлёт — возраст «неизвестен», а не ноль", () => {
    expect(parseRobotStatus(STATUS_PAYLOAD)!.robot_age_ms).toBe(-1);
  });

  it("payload с robot_age_ms: возраст одометрии робота читается как есть", () => {
    const s = parseRobotStatus(STATUS_PAYLOAD_WITH_AGE)!;
    expect(s.robot_age_ms).toBe(47);
    expect(s.wifi_rssi).toBe(0);
    expect(s.battery_v).toBeCloseTo(24.1, 5);
    expect(s.vel_linear).toBeCloseTo(0.42, 5);
    expect(s.ts_ms).toBe(1_700_000_000_123);
  });

  it("узел старше #5817 поля supervisor_service не шлёт — «неизвестно», а не «служба видна»", () => {
    expect(parseRobotStatus(STATUS_PAYLOAD)!.supervisor_service).toBe("unknown");
    expect(parseRobotStatus(STATUS_PAYLOAD_WITH_AGE)!.supervisor_service).toBe("unknown");
  });

  it("payload с supervisor_service: «служба не видна» читается как есть, остальные поля на месте", () => {
    const s = parseRobotStatus(STATUS_PAYLOAD_SERVICE_MISSING)!;
    expect(s.supervisor_service).toBe("missing");
    expect(s.robot_age_ms).toBe(47);
    expect(s.battery_v).toBeCloseTo(24.1, 5);
  });

  it("payload с type_mismatch_count: число тем с другой версией сообщения читается как есть (#6302)", () => {
    const s = parseRobotStatus(STATUS_PAYLOAD_TYPE_MISMATCH)!;
    expect(s.type_mismatch_count).toBe(3);
    expect(s.supervisor_service).toBe("ok");
    expect(s.robot_age_ms).toBe(47);
  });

  it("узел старше #6302 поля type_mismatch_count не шлёт — расхождений не показываем", () => {
    for (const payload of [STATUS_PAYLOAD, STATUS_PAYLOAD_WITH_AGE, STATUS_PAYLOAD_SERVICE_MISSING]) {
      expect(parseRobotStatus(payload)!.type_mismatch_count).toBe(0);
    }
  });

  it("returns null on a broken payload", () => {
    expect(parseRobotStatus(new Uint8Array([0xcd, 0x30]))).toBeNull();
  });

  it("falls back to sentinels for missing fields", () => {
    // {"mode": "idle"} — остальных ключей нет.
    const s = parseRobotStatus(hex("81a46d6f6465a469646c65"))!;
    expect(s.battery_pct).toBe(-1);
    expect(s.wifi_rssi).toBe(0);
    expect(s.vel_linear).toBe(0);
    expect(s.robot_age_ms).toBe(-1);
  });
});

describe("таблица статуса: канвас", () => {
  it("пропорции канваса равны пропорциям спрайта — текст не растянут", () => {
    expect(STATUS_HUD_CANVAS_W / STATUS_HUD_CANVAS_H).toBeCloseTo(STATUS_HUD_SIZE_M.x / STATUS_HUD_SIZE_M.y, 5);
  });
});

interface DrawnText {
  text: string;
  px: number;
  align: string;
  fill: string;
  x: number;
  y: number;
  maxWidth: number | undefined;
}

describe("таблица статуса: что нарисовано", () => {
  const drawn: DrawnText[] = [];
  const frames: Array<{ stroke: string; lineWidth: number }> = [];
  const texts = (): string[] => drawn.map((item) => item.text);

  beforeAll(() => {
    const stubContext = {
      fillStyle: "",
      strokeStyle: "",
      lineWidth: 1,
      font: "",
      textAlign: "left",
      textBaseline: "",
      fillRect: () => {},
      fillText(this: { font: string; textAlign: string; fillStyle: string }, text: string, x: number, y: number, maxWidth?: number) {
        drawn.push({ text, px: Number(/(\d+)px/.exec(this.font)?.[1]), align: this.textAlign, fill: this.fillStyle, x, y, maxWidth });
      },
      clearRect: () => {
        drawn.length = 0;
        frames.length = 0;
      },
      strokeRect(this: { strokeStyle: string; lineWidth: number }) {
        frames.push({ stroke: this.strokeStyle, lineWidth: this.lineWidth });
      },
      // Шрифт шлема: знак 0,6 кегля, как в расчёте раскладки.
      measureText(this: { font: string }, text: string) {
        return { width: [...text].length * Number(/(\d+)px/.exec(this.font)?.[1]) * 0.6 };
      }
    } as unknown as CanvasRenderingContext2D;
    HTMLCanvasElement.prototype.getContext = function () {
      return stubContext;
    } as unknown as typeof HTMLCanvasElement.prototype.getContext;
  });

  beforeEach(() => {
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout", "performance"] });
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  const supervisor = parseSupervisorState({
    mode: "avatar_present",
    teleop_floor: { client_id: "quest:me", since_ms: 1 },
    voice_floor: null,
    since_ms: 1
  })!;

  it("без данных: шесть подписей, шесть прочерков, подпись слева, значение у правого края", () => {
    const hud = createStatusHud();
    expect(texts()).toEqual(["РУЛЬ", "?", "СВЯЗЬ", "—", "РОБОТ", "—", "ЗАРЯД", "—", "ХОД", "—", "КАДРЫ", "—"]);
    drawn.forEach((item, index) => {
      const isLabel = index % 2 === 0;
      expect(item.px, item.text).toBe(isLabel ? STATUS_LABEL_PX : STATUS_VALUE_PX);
      expect(item.align, item.text).toBe(isLabel ? "left" : "right");
    });
    // Два ряда: первые три ячейки на одной высоте, остальные три — на другой.
    const rows = drawn.map((item) => item.y);
    expect(new Set(rows.slice(0, 6)).size).toBe(1);
    expect(new Set(rows.slice(6)).size).toBe(1);
    expect(rows[6]).toBeGreaterThan(rows[0]);
    hud.dispose();
  });

  it("с данными: значения по-русски и в цвете своего уровня", () => {
    const hud = createStatusHud();
    hud.setSupervisor(supervisor, "quest:me");
    hud.setStatus(status({ battery_pct: 18, vel_linear: 0.15, robot_age_ms: 1500 }));
    vi.advanceTimersByTime(1000);
    hud.setRtt(35);
    vi.advanceTimersByTime(1000);
    hud.setFps(72);
    vi.advanceTimersByTime(1000);

    expect(texts()).toEqual([
      "РУЛЬ", "МОЙ", "СВЯЗЬ", "35 мс", "РОБОТ", "МОЛЧИТ 1 с", "ЗАРЯД", "18%", "ХОД", "0.15 м/с", "КАДРЫ", "72"
    ]);
    const fillOf = (text: string): string => drawn.find((item) => item.text === text)!.fill;
    expect(fillOf("МОЙ")).toBe("#2ec27e");
    expect(fillOf("18%")).toBe("#e01b24");
    expect(fillOf("МОЛЧИТ 1 с")).toBe("#f5c211");
    hud.dispose();
  });

  it("робот замолчал: счёт тишины в первом ряду растёт и краснеет, вернулся — снова «на связи»", () => {
    const hud = createStatusHud();
    const robotCell = (): DrawnText => drawn[drawn.findIndex((item) => item.text === "РОБОТ") + 1];
    hud.setStatus(status({ robot_age_ms: 60 }));
    expect(robotCell().text).toBe("НА СВЯЗИ");
    expect(robotCell().fill).toBe("#2ec27e");
    expect(robotCell().px).toBe(STATUS_VALUE_PX);

    vi.advanceTimersByTime(1000);
    hud.setStatus(status({ robot_age_ms: 3400 }));
    vi.advanceTimersByTime(1000);
    expect(robotCell().text).toBe("МОЛЧИТ 3 с");
    expect(robotCell().fill).toBe("#e01b24");
    expect(robotCell().px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);
    // Ячейка стоит в первом ряду — на одной высоте с рулём.
    expect(robotCell().y).toBeCloseTo(drawn.find((item) => item.text === "РУЛЬ")!.y, 6);

    hud.setStatus(status({ robot_age_ms: 30 }));
    vi.advanceTimersByTime(1000);
    expect(robotCell().text).toBe("НА СВЯЗИ");
    hud.dispose();
  });

  it("служба руля пропала: «НЕТ СЛУЖБЫ» красным сразу, не дожидаясь секунды; вернулась — сразу «СВОБОДЕН» (#5817)", () => {
    const hud = createStatusHud();
    const wheelCell = (): DrawnText => drawn[drawn.findIndex((item) => item.text === "РУЛЬ") + 1];
    const free = parseSupervisorState({ mode: "avatar_present", teleop_floor: null, voice_floor: null, since_ms: 1 })!;
    hud.setSupervisor(free, "quest:me");
    hud.setStatus(status());
    vi.advanceTimersByTime(1000);
    expect(wheelCell().text).toBe("СВОБОДЕН");
    const before = hud.redrawCount();

    // Следующий robot_status приходит через секунду после прежнего; перерисовка — в том же вызове.
    hud.setStatus(status({ supervisor_service: "missing" }));
    expect(hud.redrawCount()).toBe(before + 1);
    expect(wheelCell().text).toBe("НЕТ СЛУЖБЫ");
    expect(wheelCell().fill).toBe("#e01b24");
    expect(wheelCell().px).toBeGreaterThanOrEqual(STATUS_VALUE_PX - 2);

    // Тот же статус ещё раз — картинка та же, перерисовки нет.
    hud.setStatus(status({ supervisor_service: "missing" }));
    expect(hud.redrawCount()).toBe(before + 1);

    hud.setStatus(status({ supervisor_service: "ok" }));
    expect(hud.redrawCount()).toBe(before + 2);
    expect(wheelCell().text).toBe("СВОБОДЕН");
    hud.dispose();
  });

  it("версии сообщений разошлись: «ВЕРСИИ — разные: 2» красным сразу; сошлись — сразу кадры (#6302)", () => {
    const hud = createStatusHud();
    const sixthLabel = (): string =>
      drawn
        .filter((item) => ["ВЕРСИИ", "КАДРЫ"].includes(item.text))
        .map((item) => item.text)
        .join();
    const versions = (): DrawnText => drawn[drawn.findIndex((item) => item.text === "ВЕРСИИ") + 1];
    hud.setStatus(status());
    vi.advanceTimersByTime(1000);
    expect(sixthLabel()).toBe("КАДРЫ");
    const before = hud.redrawCount();

    hud.setStatus(status({ type_mismatch_count: 2 }));
    expect(hud.redrawCount()).toBe(before + 1);
    expect(sixthLabel()).toBe("ВЕРСИИ");
    expect(versions().text).toBe("разные: 2");
    expect(versions().fill).toBe("#e01b24");
    expect(versions().px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);

    // Тот же статус ещё раз — картинка та же, перерисовки нет.
    hud.setStatus(status({ type_mismatch_count: 2 }));
    expect(hud.redrawCount()).toBe(before + 1);

    hud.setStatus(status({ type_mismatch_count: 0 }));
    expect(hud.redrawCount()).toBe(before + 2);
    expect(sixthLabel()).toBe("КАДРЫ");
    hud.dispose();
  });

  it("значение не вылезает из ячейки: ширина ограничена, кегль не ниже наименьшего", () => {
    const hud = createStatusHud();
    hud.setSupervisor(null, null, { degraded: true });
    const wheel = drawn.find((item) => item.text === "БЕЗ АРБИТРА")!;
    expect(wheel.px).toBeLessThan(STATUS_VALUE_PX);
    expect(wheel.px).toBeGreaterThanOrEqual(STATUS_VALUE_MIN_PX);
    expect([...wheel.text].length * wheel.px * 0.6).toBeLessThanOrEqual(wheel.maxWidth!);
    for (const item of drawn.filter((_, index) => index % 2 === 1)) expect(item.maxWidth, item.text).toBeGreaterThan(0);
    hud.dispose();
  });

  it("тревога: плашка на месте второго ряда, первый ряд остаётся полным кеглем", () => {
    const hud = createStatusHud();
    hud.setStatus(status());
    const rowY = drawn.find((item) => item.text === "ХОД")!.y;
    hud.setAlert({ text: "Робот не отвечает — руль недоступен", level: "error" });

    expect(texts()).toEqual(["РУЛЬ", "?", "СВЯЗЬ", "—", "РОБОТ", "НА СВЯЗИ", "Робот не отвечает — руль недоступен"]);
    const plaque = drawn[drawn.length - 1];
    expect(plaque.y).toBeCloseTo(rowY, 6);
    expect(plaque.px).toBe(STATUS_VALUE_PX);
    expect(drawn.slice(0, 6).map((item) => item.px)).toEqual([
      STATUS_LABEL_PX, STATUS_VALUE_PX, STATUS_LABEL_PX, STATUS_VALUE_PX, STATUS_LABEL_PX, STATUS_VALUE_PX
    ]);

    // Тревога стоит, пока активна.
    vi.advanceTimersByTime(WARN_PLAQUE_MS * 3);
    hud.setRtt(20);
    vi.advanceTimersByTime(1000);
    expect(texts()).toContain("Робот не отвечает — руль недоступен");
    expect(texts()).not.toContain("ХОД");

    hud.setAlert(null);
    expect(texts()).toEqual([
      "РУЛЬ", "?", "СВЯЗЬ", "20 мс", "РОБОТ", "НА СВЯЗИ", "ЗАРЯД", "80%", "ХОД", "0.00 м/с", "КАДРЫ", "—"
    ]);
    hud.dispose();
  });

  it("предупреждение: плашка на несколько секунд, потом второй ряд возвращается, а кант остаётся жёлтым", () => {
    const hud = createStatusHud();
    hud.setStatus(status());
    const calm = frames[frames.length - 1];
    hud.setAlert({ text: "Слабый Wi-Fi — связь с роботом нестабильна", level: "warn" });
    expect(texts()).toContain("Слабый Wi-Fi — связь с роботом нестабильна");
    expect(texts()).not.toContain("ХОД");
    expect(texts()).toContain("РОБОТ");
    expect(frames[frames.length - 1]).toEqual(calm);

    vi.advanceTimersByTime(WARN_PLAQUE_MS - 1);
    expect(texts()).not.toContain("ХОД");

    const before = hud.redrawCount();
    vi.advanceTimersByTime(1);
    expect(hud.redrawCount()).toBe(before + 1);
    expect(texts()).not.toContain("Слабый Wi-Fi — связь с роботом нестабильна");
    expect(texts()).toContain("ХОД");
    const reminder = frames[frames.length - 1];
    expect(reminder.stroke).toBe("#f5c211");
    expect(reminder.lineWidth).toBeGreaterThan(calm.lineWidth);

    // Предупреждение снято — кант прежний.
    hud.setAlert(null);
    expect(frames[frames.length - 1]).toEqual(calm);
    hud.dispose();
  });

  it("то же предупреждение, присланное ещё раз, отсчёт не начинает заново; другое — начинает", () => {
    const hud = createStatusHud();
    hud.setAlert({ text: "Батарея 19% — пора на зарядку", level: "warn" });
    vi.advanceTimersByTime(WARN_PLAQUE_MS - 1000);
    hud.setAlert({ text: "Батарея 19% — пора на зарядку", level: "warn" });
    vi.advanceTimersByTime(1000);
    expect(texts()).not.toContain("Батарея 19% — пора на зарядку");
    expect(texts()).toContain("ХОД");

    hud.setAlert({ text: "Батарея 18% — пора на зарядку", level: "warn" });
    expect(texts()).toContain("Батарея 18% — пора на зарядку");
    expect(texts()).not.toContain("ХОД");
    vi.advanceTimersByTime(WARN_PLAQUE_MS);
    expect(texts()).toContain("ХОД");
    hud.dispose();
  });

  it("таймер плашки один: тревога поверх предупреждения его снимает — ей он не нужен", () => {
    const hud = createStatusHud();
    hud.setAlert({ text: "Слабый Wi-Fi", level: "warn" });
    expect(vi.getTimerCount()).toBe(1);
    hud.setAlert({ text: "Батарея 18% — пора на зарядку", level: "warn" });
    expect(vi.getTimerCount()).toBe(1);
    hud.setAlert({ text: "Робот не отвечает — руль недоступен", level: "error" });
    expect(vi.getTimerCount()).toBe(0);
    hud.dispose();
  });

  it("длинная тревога: текст не мельче наименьшего кегля и не шире плашки", () => {
    const hud = createStatusHud();
    hud.setAlert({ text: "Робот не едет (команда 0.15 м/с, 0.00 рад/с) — возможно застрял", level: "error" });
    const plaque = drawn[drawn.length - 1];
    expect(plaque.px).toBe(STATUS_VALUE_MIN_PX);
    expect(plaque.text.startsWith("Робот не едет")).toBe(true);
    expect([...plaque.text].length * plaque.px * 0.6).toBeLessThanOrEqual(plaque.maxWidth!);
    expect(plaque.maxWidth!).toBeLessThan(STATUS_HUD_CANVAS_W);
    hud.dispose();
  });

  it("цель навигации занимает шестую ячейку; длинная — две колонки вместо хода", () => {
    const hud = createStatusHud();
    hud.setStatus(status());
    hud.setNav({ label: "NAV", value: "ЕДЕТ 2.8 м", level: "ok" });
    expect(texts().slice(-4)).toEqual(["ХОД", "0.00 м/с", "ЦЕЛЬ", "ЕДЕТ 2.8 м"]);

    hud.setNav({ label: "NAV", value: "НЕ ДОЕХАЛ: 5.4 м", level: "bad" });
    expect(texts().slice(-4)).toEqual(["ЗАРЯД", "80%", "ЦЕЛЬ", "НЕ ДОЕХАЛ: 5.4 м"]);
    expect(texts()).not.toContain("ХОД");
    // Первый ряд — руль, связь, робот — длинная цель не трогает.
    expect(texts().slice(0, 6)).toEqual(["РУЛЬ", "?", "СВЯЗЬ", "—", "РОБОТ", "НА СВЯЗИ"]);
    expect(drawn[drawn.length - 1].px).toBe(STATUS_VALUE_PX);

    hud.setNav(null);
    expect(texts().slice(-4)).toEqual(["ХОД", "0.00 м/с", "КАДРЫ", "—"]);
    hud.dispose();
  });

  it("после dispose таймер плашки таблицу не трогает", () => {
    const hud = createStatusHud();
    hud.setAlert({ text: "Слабый Wi-Fi", level: "warn" });
    const count = hud.redrawCount();
    hud.dispose();
    expect(vi.getTimerCount()).toBe(0);
    vi.advanceTimersByTime(WARN_PLAQUE_MS * 2);
    expect(hud.redrawCount()).toBe(count);
  });
});
