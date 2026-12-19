// Экран «ГОЛОВА» (issue #5895): разбор событий узла консоли и схема хода — чистая логика state/mind_feed.ts.

import { describe, expect, it } from "vitest";
import {
  CHAIN_SHOW_MS,
  FINISHED_SHOW_MS,
  MIND_DASH,
  MIND_NO_CHAIN,
  MindFeed,
  PERSON_TOOLS,
  TURN_ACTIVE_MS,
  bindUnits,
  formatDelay,
  formatDuration,
  formatSeconds,
  parseMindEvent,
  parseMindSnapshot,
  parseMindTasks,
  stopNoteText,
  toolWord,
  toolsSummary,
  wrapText,
  type MindEvent,
  type MindKind
} from "../src/state/mind_feed";

const T0 = 1_797_353_562.5;
let seq = 0;

function ev(kind: MindKind, fields: Partial<MindEvent> = {}): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn: "1fe9e2130048", kind, text: "", t: T0, data: {}, ...fields };
}

function wire(event: MindEvent): Record<string, unknown> {
  return { type: "mind_event", ts_ms: 1, ...event };
}

/** Ход личности: фраза, решение, тул (начал и кончил), речь, итог. */
function fullTurn(feed: MindFeed, now: number, turn = "1fe9e2130048"): void {
  feed.apply(ev("user", { turn, text: "отвези меня в 208-ю", data: { source: "voice" } }), now);
  feed.apply(ev("command", { turn, t: T0 + 1.2, data: { valid: true, provider: "deepseek", tools: ["navigate_to_waypoint"] } }), now);
  feed.apply(ev("action", { turn, t: T0 + 1.3, data: { tool: "navigate_to_waypoint", status: "start" } }), now);
  feed.apply(ev("speech", { turn, t: T0 + 1.9, text: "Еду в двести восьмую." }), now);
  feed.apply(ev("action", { turn, t: T0 + 14, data: { tool: "navigate_to_waypoint", status: "ok" } }), now + 12_000);
  feed.apply(ev("turn", { turn, t: T0 + 14.1, data: { latency_ms: 1834, llm_calls: 2, tokens: 640, status: "ok" } }), now + 12_000);
}

describe("parseMindEvent / parseMindSnapshot", () => {
  it("принимает событие узла и отбрасывает чужое", () => {
    const event = ev("user", { text: "привет" });
    expect(parseMindEvent(wire(event))).toEqual(event);
    expect(parseMindEvent({ ...wire(event), type: "tars_console" })).toBeNull();
    expect(parseMindEvent({ ...wire(event), kind: "plan" })).toBeNull();
    expect(parseMindEvent({ ...wire(event), seq: 0 })).toBeNull();
    expect(parseMindEvent({ ...wire(event), t: "вчера" })).toBeNull();
    expect(parseMindEvent(null)).toBeNull();
    expect(parseMindEvent({ ...wire(event), data: "x" })?.data).toEqual({});
  });

  it("снимок — события по порядку номеров, битые пропущены", () => {
    const a = ev("user", { text: "раз" });
    const b = ev("speech", { text: "два" });
    const snapshot = parseMindSnapshot({ type: "mind_snapshot", seq: b.seq, events: [wire(b), { bad: 1 }, wire(a)], ts_ms: 1 });
    expect(snapshot?.events.map((e) => e.text)).toEqual(["раз", "два"]);
    expect(parseMindSnapshot({ type: "mind_snapshot", seq: 1, events: "нет" })).toBeNull();
  });
});

describe("MindFeed: схема хода", () => {
  it("до первого события — прочерки и честные «ЗАДАЧИ»", () => {
    const view = new MindFeed().view(0);
    expect(view.blocks.heard.text).toBe(MIND_DASH);
    expect(view.current).toBeNull();
    expect(view.summary).toMatch(/ходов ещё не было/);
    expect(view.tasks).toEqual([MIND_NO_CHAIN]);
    expect(view.running).toEqual([MIND_DASH]);
  });

  it("ход личности раскладывается по блокам с задержками", () => {
    const feed = new MindFeed();
    const now = 1_000_000;
    feed.apply(ev("user", { text: "отвези меня в 208-ю", data: { source: "voice" } }), now);
    let view = feed.view(now);
    expect(view.blocks.heard.text).toBe("отвези меня в 208-ю");
    expect(view.blocks.heard.note).toMatch(/^\d\d:\d\d:\d\d$/);
    expect(view.blocks.addressee.text).toBe("ЛИЧНОСТЬ\nголосом");
    expect(view.current).toBe("heard");
    expect(view.summary).toMatch(/^ход 1fe9e213 · личность · идёт$/);

    feed.apply(ev("command", { t: T0 + 1.2, data: { valid: true, provider: "deepseek", tools: ["navigate_to_waypoint"] } }), now);
    view = feed.view(now);
    expect(view.blocks.decided.text).toBe("✓ ПРИНЯТО\nпоездка\nмодель: deepseek");
    expect(view.blocks.decided.note).toBe("+1,2 с");
    expect(view.blocks.decided.tone).toBe("ok");
    expect(view.current).toBe("decided");

    feed.apply(ev("action", { t: T0 + 1.3, data: { tool: "navigate_to_waypoint", status: "start" } }), now);
    feed.apply(ev("speech", { t: T0 + 1.9, text: "Еду в двести восьмую." }), now);
    view = feed.view(now + 3_000);
    expect(view.blocks.doing.text).toBe("поездка\nидёт…");
    expect(view.blocks.says.text).toBe("Еду в двести восьмую.");
    expect(view.blocks.says.note).toBe("+0,6 с");
    // Тул ещё идёт — ход «в ДЕЛАЕТ», даже если последней была речь.
    expect(view.current).toBe("doing");
    expect(view.running).toEqual(["▶ поездка · 3 с"]);
  });

  it("итог хода гасит подсветку и пишет цифры", () => {
    const feed = new MindFeed();
    fullTurn(feed, 0);
    const view = feed.view(12_500);
    expect(view.current).toBeNull();
    expect(view.summary).toBe("ход 1fe9e213 · личность · 1,8 с · вызовов модели: 2 · токенов: 640 · итог: ок");
    expect(view.blocks.doing.text).toBe("поездка\nготово");
    expect(view.running).toEqual(["✓ поездка · 12 с"]);
    feed.expire(12_000 + FINISHED_SHOW_MS + 1);
    expect(feed.view(12_000 + FINISHED_SHOW_MS + 1).running).toEqual([MIND_DASH]);
    expect(feed.needsClock()).toBe(false);
  });

  it("отказ и ошибка тула — словом, длительность с десятыми", () => {
    const feed = new MindFeed();
    feed.apply(ev("action", { turn: "t9", data: { tool: "navigate_to_waypoint", status: "start" } }), 1_000);
    feed.apply(ev("action", { turn: "t9", data: { tool: "navigate_to_waypoint", status: "error", reason: "timeout" } }), 3_500);
    const view = feed.view(3_600);
    expect(view.running).toEqual(["✗ ошибка: поездка · 2,5 с"]);
    expect(view.blocks.doing.text).toBe("поездка\nошибка: timeout");
    expect(view.blocks.doing.tone).toBe("bad");
  });

  it("нарушение — красным, с кодом причины", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { text: "сделай что-нибудь" }), 0);
    feed.apply(ev("command", { t: T0 + 0.8, data: { valid: false, reason: "tool_not_allowed" } }), 0);
    const block = feed.view(0).blocks.decided;
    expect(block.text).toBe("✗ НАРУШЕНИЕ\ntool_not_allowed");
    expect(block.tone).toBe("bad");
  });

  it("фраза не роботу без хода — «НИКОМУ», во время хода — строкой «фоном»", () => {
    const feed = new MindFeed();
    feed.apply(ev("heard", { turn: "", text: "какая погода", data: { reason: "no_wake" } }), 0);
    let view = feed.view(0);
    expect(view.blocks.heard.text).toBe("какая погода");
    expect(view.blocks.heard.tone).toBe("dim");
    expect(view.blocks.addressee).toEqual({ text: "НИКОМУ", note: "нет слова вызова", tone: "dim" });
    expect(view.summary).toBe("фраза не роботу — хода нет");

    feed.apply(ev("user", { turn: "t2", agent: "tars", text: "тарс, статус" }), 1_000);
    feed.apply(ev("heard", { turn: "", text: "чай будешь?" }), 2_000);
    view = feed.view(2_000);
    expect(view.blocks.addressee.text).toBe("ТАРС");
    expect(view.blocks.heard.text).toBe("тарс, статус\n(фоном: чай будешь?)");

    // Ход заброшен (нет событий дольше TURN_ACTIVE_MS) — новая фраза мимо робота занимает схему.
    feed.apply(ev("heard", { turn: "", text: "алло" }), 1_000 + TURN_ACTIVE_MS + 1);
    expect(feed.view(1_000 + TURN_ACTIVE_MS + 1).blocks.addressee.text).toBe("НИКОМУ");
  });

  it("новый ход сменяет старый; речь старого хода — в ГОВОРИТ с пометкой, остальное от него схему не трогает", () => {
    const feed = new MindFeed();
    fullTurn(feed, 0, "turn-a");
    feed.apply(ev("user", { turn: "turn-b", text: "а теперь в 209-ю" }), 20_000);
    let view = feed.view(20_000);
    expect(view.blocks.says.text).toBe(MIND_DASH);
    // Что робот говорит сейчас — это «сейчас», даже если реплика из прежнего хода (речь на остановке маршрута).
    expect(feed.apply(ev("speech", { turn: "turn-a", text: "опоздал" }), 20_100)).toBe(true);
    // Решение прежнего хода схему нового не трогает.
    expect(feed.apply(ev("command", { turn: "turn-a", data: { valid: false } }), 20_200)).toBe(false);
    view = feed.view(20_200);
    expect(view.blocks.heard.text).toBe("а теперь в 209-ю");
    expect(view.blocks.says.text).toBe("опоздал");
    expect(view.blocks.says.note).toMatch(/^\d\d:\d\d:\d\d · прежний ход$/);
    expect(view.blocks.decided.text).toBe(MIND_DASH);
  });

  it("узел консоли перезапущен (номер меньше) — прежнее сброшено", () => {
    const feed = new MindFeed();
    fullTurn(feed, 0);
    feed.apply({ seq: 1, agent: "tars", turn: "x1", kind: "user", text: "заново", t: T0, data: {} }, 30_000);
    const view = feed.view(30_000);
    expect(feed.seq).toBe(1);
    expect(view.blocks.heard.text).toBe("заново");
    expect(view.running).toEqual([MIND_DASH]);
  });

  it("снимок дополняет только недостающее; снимок с меньшим номером собирает экран заново", () => {
    const feed = new MindFeed();
    const a = ev("user", { text: "раз" });
    const b = ev("speech", { text: "два" });
    expect(feed.applySnapshot({ seq: b.seq, events: [a, b] }, 0)).toBe(true);
    expect(feed.applySnapshot({ seq: b.seq, events: [a, b] }, 0)).toBe(false);
    expect(feed.view(0).blocks.says.text).toBe("два");
    const restarted = { seq: 2, agent: "personality", turn: "n1", kind: "user" as const, text: "после перезапуска", t: T0, data: {} };
    expect(feed.applySnapshot({ seq: 2, events: [restarted] }, 0)).toBe(true);
    expect(feed.view(0).blocks.heard.text).toBe("после перезапуска");
  });
});

describe("MindFeed: вереница в «ЗАДАЧАХ»", () => {
  it("план, шаги и итог; вереница живёт дольше своего хода", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "r1", text: "объедь 208 и деканат" }), 0);
    feed.apply(ev("chain", { turn: "r1", text: "Сначала 208-я.", data: { phase: "plan", task: "route", steps: ["208", "деканат"] } }), 0);
    feed.apply(ev("turn", { turn: "r1", data: { status: "ok" } }), 500);
    expect(feed.view(600).tasks).toEqual(["МАРШРУТ · личность · шаг 1 из 2", "▶ 208", "· деканат"]);
    // Новый ход посреди поездки — вереница остаётся.
    feed.apply(ev("user", { turn: "q1", text: "а почём?" }), 5_000);
    feed.apply(ev("chain", { turn: "r1", data: { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "208", status: "done" } }), 9_000);
    expect(feed.view(9_000).tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 2", "✓ 208", "▶ деканат"]);
    expect(feed.view(9_000).blocks.heard.text).toBe("а почём?");
    feed.apply(ev("chain", { turn: "r1", data: { phase: "end", statuses: ["done", "timeout"], stopped: false, timed_out: true } }), 20_000);
    expect(feed.view(20_000).tasks).toEqual(["МАРШРУТ · итог: сделано 1 из 2 · вышел срок", "✓ 208", "✗ деканат — не успел"]);
    expect(feed.needsClock()).toBe(true);
    feed.expire(20_000 + CHAIN_SHOW_MS + 1);
    expect(feed.view(20_000 + CHAIN_SHOW_MS + 1).tasks).toEqual([MIND_NO_CHAIN]);
  });

  it("шаг без плана (вошли посреди вереницы) и длинная вереница окном", () => {
    const feed = new MindFeed();
    feed.apply(ev("chain", { turn: "r2", data: { phase: "step", n: 2, tool: "say_aloud", status: "pending" } }), 0);
    expect(feed.view(0).tasks).toEqual(["ВЕРЕНИЦА · личность · шаг 2 из 2", "▶ шаг 1", "… речь"]);
    const steps = ["a1", "a2", "a3", "a4", "a5", "a6", "a7", "a8"];
    feed.apply(ev("chain", { turn: "r3", data: { phase: "plan", task: "errand", steps } }), 1_000);
    feed.apply(ev("chain", { turn: "r3", data: { phase: "step", n: 1, status: "done" } }), 1_001);
    expect(feed.view(2_000).tasks).toEqual([
      "ПОРУЧЕНИЕ · личность · шаг 2 из 8",
      "✓ a1",
      "▶ a2",
      "· a3",
      "· a4",
      "… ещё шагов: 4"
    ]);
    for (let n = 2; n <= 4; n += 1) {
      feed.apply(ev("chain", { turn: "r3", data: { phase: "step", n, status: "done" } }), 1_000 + n);
    }
    // Окно доехало до конца — счётчик не нужен.
    expect(feed.view(2_000).tasks).toEqual(["ПОРУЧЕНИЕ · личность · шаг 5 из 8", "✓ a4", "▶ a5", "· a6", "· a7", "· a8"]);
  });
});

describe("MindFeed: «ИСПОЛНЯЕТСЯ» без закрывающего события", () => {
  it("снимок считает время по часам робота, а не по приходу", () => {
    const feed = new MindFeed();
    const start = ev("action", { turn: "a1", t: T0, data: { tool: "navigate_to_waypoint", status: "start" } });
    const later = ev("speech", { turn: "a1", t: T0 + 60, text: "Еду." });
    feed.applySnapshot({ seq: later.seq, events: [start, later] }, 500_000);
    expect(feed.view(500_000).running).toEqual(["▶ поездка · 1 мин 00 с"]);
  });

  it("новый запуск того же тула вытесняет прежний; шаг вереницы закрывает свой тул", () => {
    const feed = new MindFeed();
    feed.apply(ev("action", { turn: "b1", data: { tool: "navigate_to_waypoint", status: "start" } }), 0);
    feed.apply(ev("action", { turn: "b2", data: { tool: "navigate_to_waypoint", status: "start" } }), 5_000);
    expect(feed.view(6_000).running).toEqual([
      "▶ поездка · 1 с",
      "✗ вытеснен: поездка · 5,0 с"
    ]);
    feed.apply(ev("chain", { turn: "b2", data: { phase: "plan", task: "route", steps: ["208"] } }), 5_000);
    feed.apply(ev("chain", { turn: "b2", data: { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "208", status: "done" } }), 9_000);
    expect(feed.view(9_000).running[0]).toBe("✓ поездка · 4,0 с");
    expect(feed.hasRunning()).toBe(false);
  });
});

describe("тексты", () => {
  const measure = (s: string): number => s.length * 10;

  it("formatDelay / formatSeconds", () => {
    expect(formatDelay(null, 5)).toBe("");
    expect(formatDelay(10, 10.44)).toBe("+0,4 с");
    expect(formatDelay(10, 22.6)).toBe("+13 с");
    expect(formatDelay(10, 9)).toBe("");
    expect(formatDelay(10, 10_000)).toBe("");
    expect(formatSeconds(3_999)).toBe("3 с");
    expect(formatSeconds(125_000)).toBe("2 мин 05 с");
    expect(formatDuration(600)).toBe("0,6 с");
    expect(formatDuration(12_400)).toBe("12 с");
  });

  it("wrapText: по словам, длинное слово режется, лишнее — «…»", () => {
    expect(wrapText("раз два три", 70, 3, measure)).toEqual(["раз два", "три"]);
    expect(wrapText("абвгдежзийклмн", 50, 5, measure)).toEqual(["абвгд", "ежзий", "клмн"]);
    const cut = wrapText("один два три четыре пять шесть", 90, 2, measure);
    expect(cut).toHaveLength(2);
    expect(cut[1].endsWith("…")).toBe(true);
    for (const line of cut) expect(measure(line)).toBeLessThanOrEqual(90);
    expect(wrapText("верх\nниз", 200, 3, measure)).toEqual(["верх", "низ"]);
    // Имя тула переносится по «_», а не посреди слова.
    expect(wrapText("navigate_to_waypoint", 160, 3, measure)).toEqual(["navigate_to_", "waypoint"]);
    expect(wrapText("что угодно", 200, 0, measure)).toEqual([]);
  });

  it("bindUnits: число не отрывается от единицы и «·» перед ним; перенос не рвёт неразрывный пробел", () => {
    const nb = "\u00a0";
    expect(bindUnits("▶ find_person: Пётр Сергеевич · 4 с")).toBe(`▶ find_person: Пётр Сергеевич${nb}·${nb}4${nb}с`);
    expect(bindUnits("✓ find_person · 2 мин 05 с")).toBe(`✓ find_person${nb}·${nb}2${nb}мин${nb}05${nb}с`);
    expect(bindUnits("▶ едет → холл · 4,2 м · 35 с · от диалога")).toBe(
      `▶ едет → холл${nb}·${nb}4,2${nb}м${nb}·${nb}35${nb}с · от диалога`
    );
    // Слово на ту же букву — не единица; «·» в начале строки (шаг вереницы) не трогается.
    expect(bindUnits("через 5 мостов")).toBe("через 5 мостов");
    expect(bindUnits("· 208")).toBe("· 208");
    // Запись шлема в симуляторе 18.12.2026: «· 4» в конце строки, «с» — одна на следующей.
    const lines = wrapText(bindUnits("▶ find_person: Пётр Сергеевич · 4 с"), 300, 2, measure);
    expect(lines).toHaveLength(2);
    expect(lines[1]).toBe(`Сергеевич${nb}·${nb}4${nb}с`);
  });
});

describe("MindFeed: ход по приезде и адресат вереницы (запись шлема 18.12.2026, разбор bridgeqa)", () => {
  it("«КОМУ» у хода по приезде — «по приезде», а не «стоп» (его путали с кнопкой СТОП)", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "arrive", text: "[приехал: санузел]", data: { source: "stop" } }), 1_000);
    expect(feed.view(1_000).blocks.addressee.text).toBe("ЛИЧНОСТЬ\nпо приезде");
  });

  it("«УСЛЫШАЛ» у хода по приезде — без скобок: куда приехал и что поручил себе (стенд HIL 18.12.2026)", () => {
    const feed = new MindFeed();
    const note = "[приехал: санузел. Поручение себе по приезде: посмотри камерой, есть ли в санузле люди]";
    feed.apply(ev("user", { turn: "arrive", text: note, data: { source: "stop" } }), 1_000);
    const heard = feed.view(1_000).blocks.heard;
    expect(heard.text).toBe("приехал: санузел\nпоручение себе: посмотри камерой, есть ли в санузле люди");
    expect(heard.tone).toBe("normal");
  });

  it("поручение, обрезанное лентой (300 знаков, без скобки), кончается «…»; без поручения — одно место", () => {
    const long = `[приехал: каб. 208. Поручение себе по приезде: ${"посмотри, кто там; ".repeat(30)}`.slice(0, 300);
    const shown = stopNoteText(long);
    expect(shown.startsWith("приехал: каб. 208\nпоручение себе: посмотри, кто там;")).toBe(true);
    expect(shown.endsWith("…")).toBe(true);
    expect(stopNoteText("[приехал: санузел]")).toBe("приехал: санузел");
    expect(stopNoteText("иди сюда")).toBe("иди сюда");
  });

  it("реплика человека в скобках — как есть: пометку разбирает только ход по приезде", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "voice", text: "[приехал: санузел]", data: { source: "voice" } }), 1_000);
    expect(feed.view(1_000).blocks.heard.text).toBe("[приехал: санузел]");
  });

  it("поиск человека в работе (доска) — адресат: подпись идущего шага", () => {
    const feed = new MindFeed();
    expect(PERSON_TOOLS.has("find_person")).toBe(true);
    feed.apply(ev("chain", { turn: "report", data: { phase: "plan", task: "errand", steps: ["Пётр Сергеевич", "speak_text"] } }), 1_000);
    expect(feed.addressee()).toBeNull(); // какой тул у шага — ещё неизвестно: «холл» адресатом не станет
    feed.applyTasks(
      {
        agent: "personality",
        route: { task: "errand", steps: ["Пётр Сергеевич", "speak_text"], statuses: [], ageS: 2 },
        acting: [{ tool: "find_person", cls: "action.motion", ageS: 2 }]
      },
      1_500
    );
    expect(feed.addressee()).toBe("Пётр Сергеевич");
  });

  it("человек найден, идёт доклад — адресат тот же; вереница кончилась — держится, пока видна", () => {
    const feed = new MindFeed();
    feed.apply(ev("chain", { turn: "report", data: { phase: "plan", task: "errand", steps: ["Пётр Сергеевич", "speak_text"] } }), 1_000);
    feed.apply(
      ev("chain", { turn: "report", data: { phase: "step", n: 1, tool: "find_person", place: "Пётр Сергеевич", status: "done" } }),
      30_000
    );
    expect(feed.addressee()).toBe("Пётр Сергеевич");
    feed.apply(ev("chain", { turn: "report", data: { phase: "end", statuses: ["done", "done"], stopped: false, timed_out: false } }), 40_000);
    expect(feed.addressee()).toBe("Пётр Сергеевич");
    feed.expire(40_000 + CHAIN_SHOW_MS + 1);
    expect(feed.addressee()).toBeNull();
  });

  it("поиск человека без вереницы — адресат из подписи тула, строка «▶ find_person: имя»; доложил — держится, пока виден", () => {
    // Стенд 18.12.2026: «доложи Петру Сергеевичу…» → «Поехать: Пётр Сергеевич?» → «да» → один find_person на 3 минуты.
    const feed = new MindFeed();
    const data = { tool: "find_person", cls: "action.motion", label: "Пётр Сергеевич" };
    feed.apply(ev("action", { turn: "yes", data: { ...data, status: "start" } }), 1_000);
    expect(feed.addressee()).toBe("Пётр Сергеевич");
    expect(feed.view(13_000).running[0]).toBe("▶ поиск: Пётр Сергеевич · 12 с");
    feed.apply(ev("action", { turn: "yes", data: { ...data, status: "ok" } }), 160_000);
    expect(feed.addressee()).toBe("Пётр Сергеевич"); // идёт доклад — адресат тот же
    expect(feed.view(161_000).running[0]).toBe("✓ поиск: Пётр Сергеевич · 2 мин 39 с"); // кого нашёл — и в итоге
    feed.expire(160_000 + FINISHED_SHOW_MS + 1);
    expect(feed.addressee()).toBe("Пётр Сергеевич"); // строка «✓ поиск человека» ушла, адресат ещё нужен карточке
    feed.expire(160_000 + CHAIN_SHOW_MS + 1);
    expect(feed.addressee()).toBeNull();
  });

  it("подпись есть только у тулов встречи; новая поездка снимает адресата законченного поиска", () => {
    const feed = new MindFeed();
    feed.apply(ev("action", { turn: "go", data: { tool: "navigate_to_waypoint", cls: "action.motion", status: "start", label: "деканат" } }), 1_000);
    expect(feed.addressee()).toBeNull();
    expect(feed.view(1_000).running[0]).toBe("▶ поездка · 0 с");
    feed.apply(ev("action", { turn: "find", data: { tool: "approach_person", cls: "action.motion", status: "start", label: "Маша" } }), 2_000);
    feed.apply(ev("action", { turn: "find", data: { tool: "approach_person", cls: "action.motion", status: "ok" } }), 9_000);
    expect(feed.addressee()).toBe("Маша"); // подпись — со старта, итог её не несёт
    expect(feed.view(9_000).running).toContain("✓ подъезд: Маша · 7,0 с");
    feed.apply(ev("action", { turn: "back", data: { tool: "navigate_to_waypoint", cls: "action.motion", status: "start" } }), 12_000);
    expect(feed.addressee()).toBeNull();
  });

  it("шлем вошёл посреди поиска — адресат и строка с доски; подпись не тула встречи доска не берёт", () => {
    const board = parseMindTasks({
      type: "mind_tasks",
      agent: "personality",
      route: null,
      acting: [
        { tool: "find_person", cls: "action.motion", age_s: 20, label: "Пётр Сергеевич" },
        { tool: "observe", cls: "action.look", age_s: 1, label: "кухня" }
      ]
    });
    expect(board?.acting).toEqual([
      { tool: "find_person", cls: "action.motion", ageS: 20, label: "Пётр Сергеевич" },
      { tool: "observe", cls: "action.look", ageS: 1 }
    ]);
    const feed = new MindFeed();
    feed.applyTasks(board!, 5_000);
    expect(feed.addressee()).toBe("Пётр Сергеевич");
    expect(feed.view(5_000).running).toContain("▶ поиск: Пётр Сергеевич · 20 с");
  });

  it("маршрут по точкам — адресата нет", () => {
    const feed = new MindFeed();
    feed.apply(ev("chain", { turn: "route", data: { phase: "plan", task: "route", steps: ["холл", "деканат"] } }), 1_000);
    feed.apply(ev("chain", { turn: "route", data: { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "холл", status: "done" } }), 9_000);
    feed.applyTasks(
      {
        agent: "personality",
        route: { task: "route", steps: ["холл", "деканат"], statuses: ["done"], ageS: 9 },
        acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 1 }]
      },
      9_500
    );
    expect(feed.addressee()).toBeNull();
  });
});

describe("MindFeed: «ДЕЛАЕТ» хода, запустившего вереницу (запись шлема 18.12.2026)", () => {
  /** «съезди в санузел, проверь, курит ли там кто-нибудь, и доложи Петру Сергеевичу» — ход кончился, вереница пошла. */
  function chainTurn(feed: MindFeed, turn = "c3fe37902454"): void {
    feed.apply(ev("user", { turn, text: "съезди в санузел… и доложи Петру Сергеевичу", data: { source: "voice" } }), 1_000);
    feed.apply(
      ev("command", { turn, data: { valid: true, provider: "deepseek", tools: ["navigate_to_waypoint", "find_person"] } }),
      1_100
    );
    feed.apply(ev("chain", { turn, data: { phase: "plan", task: "route", steps: ["санузел", "Пётр Сергеевич"] } }), 1_200);
    feed.apply(ev("turn", { turn, data: { latency_ms: 2300, llm_calls: 1, status: "ok", source: "voice" } }), 1_300);
  }

  it("действий в ходе нет — не «без действий», а вереница: сколько шагов и какой идёт", () => {
    const feed = new MindFeed();
    chainTurn(feed);
    expect(feed.view(2_000).blocks.doing).toEqual({ text: "маршрут: 2 шага\n▶ санузел", note: "", tone: "normal" });
    feed.apply(
      ev("chain", { turn: "c3fe37902454", data: { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "санузел", status: "done" } }),
      260_000
    );
    expect(feed.view(260_000).blocks.doing.text).toBe("маршрут: 2 шага\n▶ Пётр Сергеевич");
  });

  it("вереница кончилась — сколько сделано; не всё — тоном ошибки", () => {
    const feed = new MindFeed();
    chainTurn(feed);
    feed.apply(
      ev("chain", { turn: "c3fe37902454", data: { phase: "end", statuses: ["done", "done"], stopped: false, timed_out: false } }),
      540_000
    );
    expect(feed.view(540_000).blocks.doing).toEqual({ text: "маршрут: 2 шага\nсделано 2 из 2", note: "", tone: "ok" });

    const other = new MindFeed();
    chainTurn(other, "stopped01");
    other.apply(ev("chain", { turn: "stopped01", data: { phase: "end", statuses: ["done", "cancelled"], stopped: true } }), 9_000);
    expect(other.view(9_000).blocks.doing.tone).toBe("bad");
  });

  it("ход без вереницы и без действий — по-прежнему «без действий»", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "chat", text: "как дела?", data: { source: "voice" } }), 1_000);
    feed.apply(ev("turn", { turn: "chat", data: { latency_ms: 900, llm_calls: 1, status: "ok" } }), 1_500);
    expect(feed.view(2_000).blocks.doing).toEqual({ text: "без действий", note: "", tone: "dim" });
  });
});

describe("MindFeed: итог хода словами (стенд HIL 18.12.2026: «итог: done»)", () => {
  function summaryOf(data: Record<string, unknown>): string {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "t1", text: "привет", data: { source: "voice" } }), 0);
    feed.apply(ev("turn", { turn: "t1", data: { llm_calls: 1, ...data } }), 0);
    return feed.view(0).summary;
  }

  it("готово, обещано и не исполнено, провал и отмена — с причиной; незнакомое — кодом", () => {
    expect(summaryOf({ status: "done" })).toBe("ход t1 · личность · вызовов модели: 1 · итог: готово");
    expect(summaryOf({ status: "finished" })).toMatch(/ · итог: готово$/);
    expect(summaryOf({ status: "unkept" })).toMatch(/ · итог: обещано, не исполнено$/);
    expect(summaryOf({ status: "failed", reason: "provider" })).toMatch(/ · итог: не вышло — модель не ответила$/);
    expect(summaryOf({ status: "cancelled", reason: "interrupt" })).toMatch(/ · итог: отменён — перебили$/);
    expect(summaryOf({ status: "failed", reason: "budget" })).toMatch(/ · итог: не вышло — budget$/);
    // Причина у удачного хода — не итог: её не пишем.
    expect(summaryOf({ status: "done", reason: "provider" })).toMatch(/ · итог: готово$/);
    expect(summaryOf({ status: "weird" })).toMatch(/ · итог: weird$/);
  });
});

describe("toolsSummary: тулы решения в «РЕШИЛ»", () => {
  it("повтор одного тула — счётчиком через неразрывный пробел, по порядку первых появлений", () => {
    expect(toolsSummary([])).toBe("");
    expect(toolsSummary(["поездка"])).toBe("поездка");
    expect(toolsSummary(["поездка", "поездка", "say", "поездка"])).toBe(
      "поездка\u00a0×3, say"
    );
  });

  it("маршрут из четырёх поездок умещается в блок вместе с моделью", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "r9", text: "объедь четыре точки" }), 0);
    feed.apply(ev("command", { turn: "r9", data: { valid: true, provider: "deepseek", tools: Array(4).fill("navigate_to_waypoint") } }), 0);
    const text = feed.view(0).blocks.decided.text;
    expect(text).toBe("✓ ПРИНЯТО\nпоездка\u00a0×4\nмодель: deepseek");
    // Ширина блока шлема — около 14 знаков: счётчик остаётся со словом.
    const lines = wrapText(text, 14, 7, (s) => s.length);
    expect(lines).toEqual(["✓ ПРИНЯТО", "поездка\u00a0×4", "модель:", "deepseek"]);
  });
});

describe("toolWord: частые тулы словами на «ГОЛОВЕ»", () => {
  it("частый тул — словом, редкий — кодом; встреча с именем — коротко", () => {
    expect(toolWord("navigate_to_waypoint")).toBe("поездка");
    expect(toolWord("face_group")).toBe("поворот к людям");
    expect(toolWord("observe")).toBe("наблюдение");
    expect(toolWord("topic_echo")).toBe("topic_echo");
    const feed = new MindFeed();
    feed.apply(ev("action", { turn: "w1", data: { tool: "find_person", cls: "action.motion", status: "start", label: "Пётр Сергеевич" } }), 0);
    expect(feed.view(3_000).running).toEqual(["▶ поиск: Пётр Сергеевич · 3 с"]);
  });

  it("шаг вереницы без точки (подпись — имя тула) — словом в «ЗАДАЧАХ», «ИСПОЛНЯЕТСЯ» и «ДЕЛАЕТ»", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { turn: "w2", text: "проведи гостей" }), 0);
    feed.apply(ev("chain", { turn: "w2", data: { phase: "plan", task: "route", steps: ["столовая", "face_group", "холл"] } }), 0);
    feed.apply(ev("chain", { turn: "w2", data: { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "столовая", status: "done" } }), 10_000);
    const view = feed.view(12_000);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 3", "✓ столовая", "▶ поворот к людям", "· холл"]);
    expect(view.running[0]).toBe("▶ шаг 2 из 3: поворот к людям · 2 с");
    expect(view.blocks.doing.text).toBe("маршрут: 3 шага\n▶ поворот к людям");
  });
});
