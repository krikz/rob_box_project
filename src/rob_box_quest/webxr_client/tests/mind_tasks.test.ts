// Экран «ГОЛОВА» (issue #5895): доска задач /dialog/tasks (`mind_tasks`, core/mind_tasks.py) поправляет
// «ЗАДАЧИ» и «ИСПОЛНЯЕТСЯ», собранные из событий хода.

import { describe, expect, it } from "vitest";
import { SIM_MIND_CYCLE_S, SimMind } from "../src/dev/sim_mind";
import {
  BOARD_GRACE_MS,
  MIND_DASH,
  MIND_NO_CHAIN,
  MindFeed,
  parseMindEvent,
  parseMindSnapshot,
  parseMindTasks,
  type MindEvent,
  type MindKind,
  type MindTasks
} from "../src/state/mind_feed";

const T0 = 1_797_364_700;
const NOW = 5_000_000;
let seq = 0;

function ev(kind: MindKind, fields: Partial<MindEvent> = {}): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn: "route-1", kind, text: "", t: T0, data: {}, ...fields };
}

function board(fields: Partial<MindTasks> = {}): MindTasks {
  return {
    agent: "personality",
    route: { task: "route", steps: ["208", "деканат", "холл"], statuses: ["done"], ageS: 300 },
    acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 40 }],
    ...fields
  };
}

function plan(feed: MindFeed, nowMs: number, steps = ["208", "деканат", "холл"]): void {
  feed.apply(ev("chain", { data: { phase: "plan", task: "route", steps } }), nowMs);
}

describe("parseMindTasks", () => {
  it("принимает доску узла: возраст вместо времени робота, негодное — пустым на своём месте", () => {
    const wire = {
      type: "mind_tasks",
      agent: "personality",
      route: { task: "route", steps: ["208", 7, "холл"], statuses: ["done"], age_s: 300 },
      acting: [
        { tool: "navigate_to_waypoint", cls: "action.motion", age_s: 40 },
        { tool: "", age_s: 1 },
        { tool: "say", age_s: -1 },
        "мусор"
      ],
      ts_ms: 1
    };
    expect(parseMindTasks(wire)).toEqual({
      agent: "personality",
      route: { task: "route", steps: ["208", "", "холл"], statuses: ["done"], ageS: 300 },
      acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 40 }]
    });
    expect(parseMindTasks({ ...wire, route: null, acting: [] })).toEqual({ agent: "personality", route: null, acting: [] });
  });

  it("отбрасывает чужое и битое", () => {
    const ok = { type: "mind_tasks", agent: "personality", route: null, acting: [] };
    expect(parseMindTasks(ok)).not.toBeNull();
    expect(parseMindTasks({ ...ok, type: "mind_event" })).toBeNull();
    expect(parseMindTasks({ ...ok, agent: "" })).toBeNull();
    expect(parseMindTasks({ ...ok, acting: {} })).toBeNull();
    expect(parseMindTasks({ ...ok, route: { task: "route", steps: [], statuses: [] } })).toBeNull();
    expect(parseMindTasks({ ...ok, route: "208" })).toBeNull();
  });
});

describe("доска задач на экране", () => {
  it("шлем вошёл посреди маршрута: плана в событиях нет — маршрут и действие с доски, начало шага не выдумано", () => {
    const feed = new MindFeed();
    expect(feed.needsClock()).toBe(false);
    feed.applyTasks(board(), NOW);
    expect(feed.needsClock()).toBe(true);
    const view = feed.view(NOW + 5_000);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 3", "✓ 208", "▶ деканат", "· холл"]);
    expect(view.running).toEqual(["▶ шаг 2 из 3: деканат", "▶ navigate_to_waypoint · 45 с"]);
  });

  it("маршрут из событий совпал с доской — шаг считается от событий; чего события не донесли — берётся с доски", () => {
    const feed = new MindFeed();
    plan(feed, NOW);
    feed.applyTasks(board({ route: { task: "route", steps: ["208", "деканат", "холл"], statuses: [], ageS: 0 }, acting: [] }), NOW);
    expect(feed.view(NOW + 12_000).running).toEqual(["▶ шаг 1 из 3: 208 · 12 с"]);
    // Событие шага 1 потерялось, доска знает: шаг 2 идёт, а с какого момента — неизвестно.
    feed.applyTasks(board({ acting: [] }), NOW + 20_000);
    const view = feed.view(NOW + 25_000);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 3", "✓ 208", "▶ деканат", "· холл"]);
    expect(view.running).toEqual(["▶ шаг 2 из 3: деканат"]);
  });

  it("конец вереницы потерялся: доска без маршрута — вереница не висит идущей", () => {
    const feed = new MindFeed();
    plan(feed, NOW);
    expect(feed.view(NOW + 1_000).tasks[0]).toBe("МАРШРУТ · личность · шаг 1 из 3");
    feed.applyTasks(board({ route: null, acting: [] }), NOW + 60_000);
    const view = feed.view(NOW + 61_000);
    expect(view.tasks).toEqual([MIND_NO_CHAIN]);
    expect(view.running).toEqual([MIND_DASH]);
  });

  it("законченная вереница видна итогом и при пустой доске", () => {
    const feed = new MindFeed();
    plan(feed, NOW, ["208"]);
    feed.apply(ev("chain", { data: { phase: "end", statuses: ["done"] } }), NOW + 10_000);
    feed.applyTasks(board({ route: null, acting: [] }), NOW + 10_001);
    expect(feed.view(NOW + 11_000).tasks).toEqual(["МАРШРУТ · итог: сделано 1 из 1", "✓ 208"]);
  });

  it("итог тула потерялся: доска, пришедшая позже запуска, его не держит — тул не висит идущим", () => {
    const feed = new MindFeed();
    feed.apply(ev("action", { turn: "ride", data: { tool: "navigate_to_waypoint", status: "start" } }), NOW);
    // Доска сразу после запуска ещё может не знать о туле — не судит.
    feed.applyTasks(board({ route: null, acting: [] }), NOW + BOARD_GRACE_MS - 1);
    expect(feed.view(NOW + 4_000).running).toEqual(["▶ navigate_to_waypoint · 4 с"]);
    feed.applyTasks(board({ route: null, acting: [] }), NOW + 30_000);
    expect(feed.view(NOW + 31_000).running).toEqual([MIND_DASH]);
  });

  it("тулы другого агента доска личности не трогает", () => {
    const feed = new MindFeed();
    feed.apply(ev("action", { agent: "tars", turn: "metrics", data: { tool: "show_metrics", status: "start" } }), NOW);
    feed.applyTasks(board({ route: null, acting: [] }), NOW + 30_000);
    expect(feed.view(NOW + 31_000).running).toEqual(["▶ show_metrics · 31 с"]);
  });

  it("тул из событий и он же на доске — одна строка; итог пришёл позже доски — доска его не воскрешает", () => {
    const feed = new MindFeed();
    feed.apply(ev("action", { turn: "ride", data: { tool: "navigate_to_waypoint", status: "start" } }), NOW);
    feed.applyTasks(board({ route: null }), NOW + 100);
    expect(feed.view(NOW + 10_000).running).toEqual(["▶ navigate_to_waypoint · 10 с"]);
    feed.apply(ev("action", { turn: "ride", data: { tool: "navigate_to_waypoint", status: "ok" } }), NOW + 12_000);
    expect(feed.view(NOW + 13_000).running).toEqual(["✓ navigate_to_waypoint · 12 с"]);
  });

  it("сброс узла консоли (номера событий сначала) доску не стирает", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", { text: "привет" }), NOW);
    feed.applyTasks(board(), NOW);
    seq = 0;
    feed.apply(ev("user", { turn: "other", text: "снова привет" }), NOW + 1_000);
    expect(feed.view(NOW + 2_000).tasks[0]).toBe("МАРШРУТ · личность · шаг 2 из 3");
  });
});

describe("мок-робот симулятора: доска как у ядра", () => {
  it("вошедший посреди маршрута видит его по доске, хотя события плана тоже есть", () => {
    const mind = new SimMind(0);
    const changes: Record<string, unknown>[] = [];
    for (let ms = 0; ms <= 45_000; ms += 100) {
      mind.due(ms);
      const tasks = mind.takeTasks(ms);
      if (tasks) changes.push(tasks);
    }
    for (const change of changes) expect(parseMindTasks(change), JSON.stringify(change)).not.toBeNull();
    // Поездка «ride» (start, ok), затем маршрут: план, тул, итог тула, шаг 1, тул шага 2.
    expect(changes.map((change) => parseMindTasks(change)!.route?.statuses.length ?? null)).toEqual([
      null,
      null,
      0,
      0,
      0,
      1,
      1
    ]);
    const feed = new MindFeed();
    const snapshot = parseMindSnapshot(mind.snapshot(45_000));
    feed.applySnapshot(snapshot!, 45_000);
    feed.applyTasks(parseMindTasks(mind.tasks(45_000))!, 45_000);
    const view = feed.view(45_000);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 2", "✓ 208", "▶ 209"]);
    // Начало шага — из событий снимка (по часам робота относительно последнего события).
    expect(view.running[0]).toMatch(/^▶ шаг 2 из 2: 209 · \d+ с$/);
  });

  it("за круг доска возвращается в покой", () => {
    const mind = new SimMind(0);
    mind.due(SIM_MIND_CYCLE_S * 1000 - 1);
    const idle = parseMindTasks(mind.tasks(SIM_MIND_CYCLE_S * 1000 - 1));
    expect(idle).toEqual({ agent: "personality", route: null, acting: [] });
    for (const event of mind.due(SIM_MIND_CYCLE_S * 1000 + 40_000)) expect(parseMindEvent(event)).not.toBeNull();
  });
});
