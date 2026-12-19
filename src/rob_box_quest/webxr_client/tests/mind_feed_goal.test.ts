// Цель маршрута на «ГОЛОВЕ» (#6270; ядро 0.7.163 — цель и счёт, 0.7.165 — ход «куда ещё»): «продай три газеты» —
// строка «ЦЕЛЬ · продано N из M (газета)» в «ЗАДАЧАХ», остановки, куда робот не поехал из-за цели, — не провалы,
// ход «куда ещё» — без скобок пометки ядра, новая вереница продолжает счёт прежней. Порядок событий — как у ядра
// (`turn.run_chain`, `more_goal`, `hand_goal`, `close_chain`): план новой вереницы приходит раньше конца прежней.

import { describe, expect, it } from "vitest";
import {
  MindFeed,
  goalCountText,
  goalMoreText,
  parseGoal,
  parseMindTasks,
  type MindEvent,
  type MindKind
} from "../src/state/mind_feed";

const T0 = 1_797_353_562.5;
let seq = 0;

function ev(kind: MindKind, turn: string, data: Record<string, unknown> = {}, text = ""): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn, kind, text, t: T0 + seq * 0.1, data };
}

const GOAL = { kind: "sell", target: 3, item: "газета" };
/** Пометка хода «куда ещё» (ядро: `GOAL_MORE_NOTE`), как её режет лента консоли — до 300 знаков. */
const MORE_NOTE = (
  "[цель маршрута не выполнена: продать 3 (газета), сделано 1. Уже был: столовая, аудитория 101. Ещё не был: " +
  "библиотека, аудитория 102, деканат. Поезжай туда, где ещё не был и где бывают люди: поездки с поручением по " +
  "приезде, последняя - обратно (холл). Цель уже идёт со счётом - поле goal не нужно. Больше ехать некуда - passed]"
).slice(0, 299) + "…";

function plan(feed: MindFeed, turn: string, steps: string[], nowMs: number, goal: Record<string, unknown> = GOAL): void {
  feed.apply(ev("chain", turn, { phase: "plan", task: "route", steps, goal }, "Пошёл продавать газеты."), nowMs);
}

function step(feed: MindFeed, turn: string, n: number, place: string, status: string, nowMs: number): void {
  feed.apply(ev("chain", turn, { phase: "step", n, tool: "navigate_to_waypoint", place, status }), nowMs);
}

function sold(feed: MindFeed, turn: string, done: number, nowMs: number, goal: Record<string, unknown> = GOAL): void {
  feed.apply(ev("chain", turn, { phase: "goal", goal: { ...goal, done } }), nowMs);
}

describe("parseGoal / goalCountText / goalMoreText", () => {
  it("цель — вид и число больше нуля; предмет и счёт — по желанию, негодный счёт — «не сказан»", () => {
    expect(parseGoal({ kind: "sell", target: 5, item: "газета", done: 2 })).toEqual({ kind: "sell", target: 5, item: "газета", done: 2 });
    expect(parseGoal({ kind: "ask", target: 4 })).toEqual({ kind: "ask", target: 4, item: "", done: null });
    expect(parseGoal({ kind: "give", target: 2, done: -1 })?.done).toBeNull();
    expect(parseGoal({ kind: "give", target: 2, done: 1.5 })?.done).toBeNull();
    for (const bad of [null, "продай", { target: 3 }, { kind: "sell" }, { kind: "sell", target: 0 }, { kind: "sell", target: "3" }]) {
      expect(parseGoal(bad)).toBeNull();
    }
  });

  it("счёт словами вида цели; незнакомый вид — кодом", () => {
    expect(goalCountText({ kind: "sell", target: 5, item: "газета", done: null }, 2)).toBe("продано 2 из 5 (газета)");
    expect(goalCountText({ kind: "give", target: 3, item: "", done: null }, 3)).toBe("раздано 3 из 3");
    expect(goalCountText({ kind: "ask", target: 4, item: "студенты", done: null }, 1)).toBe("опрошено 1 из 4 (студенты)");
    expect(goalCountText({ kind: "collect", target: 2, item: "", done: null }, 1)).toBe("collect: 1 из 2");
  });

  it("пометка «куда ещё» — счёт и где уже был, без скобок и наставлений модели", () => {
    expect(goalMoreText(MORE_NOTE)).toBe("куда ещё: продано 1 из 3 (газета)\nуже был: столовая, аудитория 101");
    expect(goalMoreText("[цель маршрута не выполнена: раздать 5, сделано 0. Уже был: нигде. Поезжай туда…")).toBe(
      "куда ещё: раздано 0 из 5\nуже был: нигде"
    );
    // Лента обрезала пометку посреди мест — без строки мест.
    expect(goalMoreText("[цель маршрута не выполнена: опросить 4 (люди), сделано 2. Уже был: столовая, ауди…")).toBe(
      "куда ещё: опрошено 2 из 4 (люди)"
    );
    expect(goalMoreText("[цель маршрута не выполнена: собрать 2, сделано 1. Уже был: холл. Поезжай")).toBe(
      "куда ещё: собрать 2, сделано 1\nуже был: холл"
    );
    expect(goalMoreText("просто фраза")).toBe("просто фраза");
  });
});

describe("MindFeed: маршрут с целью", () => {
  it("цель выполнена раньше конца плана: счёт растёт, остановку робот проезжает — это не провал", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "r1", { source: "voice" }, "продай две газеты и вернись в холл"), 0);
    const two = { ...GOAL, target: 2 };
    plan(feed, "r1", ["столовая", "аудитория 101", "аудитория 102", "холл"], 100, two);
    expect(feed.view(200).tasks).toEqual([
      "МАРШРУТ · личность · шаг 1 из 4",
      "ЦЕЛЬ · продано 0 из 2 (газета)",
      "▶ столовая",
      "· аудитория 101",
      "· аудитория 102",
      "· холл"
    ]);
    // «ДЕЛАЕТ» хода, что запустил маршрут, — со счётом цели.
    expect(feed.view(200).blocks.doing.text).toBe("маршрут: 4 шага\nпродано 0 из 2\n▶ столовая");
    sold(feed, "r1", 1, 9_000, two);
    step(feed, "r1", 1, "столовая", "done", 10_000);
    sold(feed, "r1", 2, 19_000, two);
    step(feed, "r1", 2, "аудитория 101", "done", 20_000);
    step(feed, "r1", 3, "аудитория 102", "goal_met", 20_100);
    expect(feed.view(20_200).tasks).toEqual([
      "МАРШРУТ · личность · шаг 4 из 4",
      "ЦЕЛЬ · продано 2 из 2 (газета)",
      "✓ столовая",
      "✓ аудитория 101",
      "– аудитория 102 — цель уже выполнена",
      "▶ холл"
    ]);
    step(feed, "r1", 4, "холл", "done", 40_000);
    // Итоги ядра — по шагам, что ехали: остановки «мимо» в них нет.
    feed.apply(
      ev("chain", "r1", { phase: "end", statuses: ["done", "done", "done"], stopped: false, timed_out: false, goal: { ...two, done: 2 } }, "Продано 2 из 2."),
      40_100
    );
    expect(feed.view(40_200).tasks).toEqual([
      "МАРШРУТ · итог: цель выполнена",
      "ЦЕЛЬ · продано 2 из 2 (газета)",
      "✓ столовая",
      "✓ аудитория 101",
      "– аудитория 102 — цель уже выполнена",
      "✓ холл"
    ]);
    expect(feed.view(40_200).blocks.doing.text).toBe("маршрут: 4 шага\nпродано 2 из 2");
    expect(feed.view(40_200).blocks.doing.tone).toBe("ok");
  });

  it("итог без шагов в событиях (вошли к концу) не съезжает: итоги ложатся на шаги по порядку", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая", "холл"], 0);
    feed.apply(
      ev("chain", "r1", { phase: "end", statuses: ["done", "timeout"], stopped: false, timed_out: true, goal: { ...GOAL, done: 1 } }),
      1_000
    );
    expect(feed.view(1_000).tasks).toEqual([
      "МАРШРУТ · итог: цель не выполнена · вышел срок",
      "ЦЕЛЬ · продано 1 из 3 (газета)",
      "✓ столовая",
      "✗ холл — не успел"
    ]);
  });

  it("места кончились, а цель нет: «куда ещё», новая вереница продолжает счёт, прежняя отдаёт дорогу обратно", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая", "аудитория 101", "холл"], 0);
    step(feed, "r1", 1, "столовая", "done", 10_000);
    sold(feed, "r1", 1, 15_000);
    step(feed, "r1", 2, "аудитория 101", "done", 20_000);
    // Ход «куда ещё»: реплика — пометка ядра себе, а не слова человека.
    feed.apply(ev("user", "g1", { source: "goal" }, MORE_NOTE), 20_100);
    let view = feed.view(22_100);
    expect(view.blocks.heard.text).toBe("куда ещё: продано 1 из 3 (газета)\nуже был: столовая, аудитория 101");
    expect(view.blocks.addressee.text).toBe("ЛИЧНОСТЬ\nпо цели маршрута");
    expect(view.tasks).toEqual([
      "МАРШРУТ · личность · куда ещё?",
      "ЦЕЛЬ · продано 1 из 3 (газета)",
      "✓ столовая",
      "✓ аудитория 101",
      "· холл"
    ]);
    expect(view.running).toEqual(["▶ решает, куда ещё · 2 с"]);
    // Ход «куда ещё» поехал: план новой вереницы — раньше конца прежней, счёт в нём не сказан.
    feed.apply(ev("command", "g1", { valid: true, tools: ["navigate_to_waypoint", "navigate_to_waypoint"] }), 24_000);
    plan(feed, "g1", ["библиотека", "холл"], 24_100);
    view = feed.view(24_200);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 1 из 2", "ЦЕЛЬ · продано 1 из 3 (газета)", "▶ библиотека", "· холл"]);
    feed.apply(ev("turn", "g1", { status: "done" }), 24_300);
    step(feed, "r1", 3, "холл", "goal_more", 24_400);
    feed.apply(
      ev("chain", "r1", { phase: "end", statuses: ["done", "done"], stopped: false, timed_out: false, handed: true, goal: { ...GOAL, done: 1 } }),
      24_500
    );
    view = feed.view(24_600);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 1 из 2", "ЦЕЛЬ · продано 1 из 3 (газета)", "▶ библиотека", "· холл"]);
    expect(view.running.some((line) => line.includes("куда ещё"))).toBe(false);
    // Счёт новой вереницы ядро шлёт целиком — с проданным прежней.
    sold(feed, "g1", 3, 40_000);
    step(feed, "g1", 1, "библиотека", "done", 41_000);
    step(feed, "g1", 2, "холл", "done", 60_000);
    feed.apply(
      ev("chain", "g1", { phase: "end", statuses: ["done", "done"], stopped: false, timed_out: false, goal: { ...GOAL, done: 3 } }, "Продано 3 из 3."),
      60_100
    );
    expect(feed.view(60_200).tasks).toEqual(["МАРШРУТ · итог: цель выполнена", "ЦЕЛЬ · продано 3 из 3 (газета)", "✓ библиотека", "✓ холл"]);
  });

  it("вереница, отдавшая цель: «передан новому маршруту», её дорога обратно — не провал", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "r1", { source: "voice" }, "продай три газеты"), 0);
    plan(feed, "r1", ["столовая", "холл"], 0);
    step(feed, "r1", 1, "столовая", "done", 10_000);
    sold(feed, "r1", 1, 12_000);
    step(feed, "r1", 2, "холл", "goal_more", 20_000);
    feed.apply(
      ev("chain", "r1", { phase: "end", statuses: ["done"], stopped: false, timed_out: false, handed: true, goal: { ...GOAL, done: 1 } }),
      20_100
    );
    expect(feed.view(20_200).tasks).toEqual([
      "МАРШРУТ · передан новому маршруту",
      "ЦЕЛЬ · продано 1 из 3 (газета)",
      "✓ столовая",
      "– холл — перенесён в новый маршрут"
    ]);
    expect(feed.view(20_200).blocks.doing.text).toBe("маршрут: 2 шага\nпродано 1 из 3\nпередан новому маршруту");
  });

  it("«куда ещё» промолчал (больше некуда): прежняя вереница едет обратно — отметка снимается", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая", "холл"], 0);
    step(feed, "r1", 1, "столовая", "done", 10_000);
    feed.apply(ev("user", "g1", { source: "goal" }, MORE_NOTE), 10_100);
    expect(feed.view(11_000).tasks[0]).toBe("МАРШРУТ · личность · куда ещё?");
    feed.apply(ev("turn", "g1", { status: "done", reason: "passed" }), 13_000);
    feed.apply(ev("action", "r1", { tool: "navigate_to_waypoint", status: "start", cls: "action.motion" }), 13_100);
    const view = feed.view(14_000);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 2", "ЦЕЛЬ · продано 0 из 3 (газета)", "✓ столовая", "▶ холл"]);
    expect(view.running[0]).toMatch(/^▶ шаг 2 из 2: холл/);
  });

  it("отметка «куда ещё» без итога хода не висит дольше срока хода", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая", "холл"], 0);
    step(feed, "r1", 1, "столовая", "done", 10_000);
    feed.apply(ev("user", "g1", { source: "goal" }, MORE_NOTE), 10_100);
    expect(feed.view(10_100 + 29_000).tasks[0]).toBe("МАРШРУТ · личность · куда ещё?");
    expect(feed.view(10_100 + 31_000).tasks[0]).toBe("МАРШРУТ · личность · шаг 2 из 2");
  });

  it("новая цель после законченной такой же — счёт с нуля, а не прежний", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая"], 0);
    feed.apply(ev("chain", "r1", { phase: "end", statuses: ["done"], stopped: false, timed_out: false, goal: { ...GOAL, done: 3 } }), 10_000);
    plan(feed, "r2", ["аудитория 101", "холл"], 20_000);
    expect(feed.view(20_100).tasks[1]).toBe("ЦЕЛЬ · продано 0 из 3 (газета)");
  });

  it("доска задач поверх событий: маршрут доски несёт цель своей вереницы", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая", "аудитория 101", "холл"], 0);
    sold(feed, "r1", 2, 9_000);
    step(feed, "r1", 1, "столовая", "done", 10_000);
    feed.applyTasks(
      {
        agent: "personality",
        route: { task: "route", steps: ["столовая", "аудитория 101", "холл"], statuses: ["done"], ageS: 10 },
        acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 1 }]
      },
      11_000
    );
    expect(feed.view(11_000).tasks).toEqual([
      "МАРШРУТ · личность · шаг 2 из 3",
      "ЦЕЛЬ · продано 2 из 3 (газета)",
      "✓ столовая",
      "▶ аудитория 101",
      "· холл"
    ]);
  });

  it("длинный маршрут с целью: строка цели занимает место шага, список не длиннее, чем без цели", () => {
    const feed = new MindFeed();
    const steps = ["a1", "a2", "a3", "a4", "a5", "a6", "холл"];
    plan(feed, "r1", steps, 0);
    step(feed, "r1", 1, "a1", "done", 1_000);
    step(feed, "r1", 2, "a2", "done", 2_000);
    const lines = feed.view(2_100).tasks;
    expect(lines).toEqual(["МАРШРУТ · личность · шаг 3 из 7", "ЦЕЛЬ · продано 0 из 3 (газета)", "✓ a2", "▶ a3", "· a4", "… ещё шагов: 3"]);
  });
});

describe("MindFeed: цель маршрута на доске задач", () => {
  it("шлем вошёл посреди маршрута: плана и счёта в событиях нет — цель и счёт с доски", () => {
    const tasks = parseMindTasks({
      type: "mind_tasks",
      agent: "personality",
      route: {
        task: "route",
        steps: ["столовая", "аудитория 101", "холл"],
        statuses: ["done"],
        age_s: 90,
        goal: { kind: "sell", target: 3, item: "газета", done: 2 }
      },
      acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", age_s: 4 }]
    });
    expect(tasks?.route?.goal).toEqual({ kind: "sell", target: 3, item: "газета", done: 2 });
    const feed = new MindFeed();
    feed.applyTasks(tasks!, 1_000);
    expect(feed.view(1_000).tasks).toEqual([
      "МАРШРУТ · личность · шаг 2 из 3",
      "ЦЕЛЬ · продано 2 из 3 (газета)",
      "✓ столовая",
      "▶ аудитория 101",
      "· холл"
    ]);
  });

  it("негодная цель доски — маршрут без цели, а не без маршрута", () => {
    const tasks = parseMindTasks({
      type: "mind_tasks",
      agent: "personality",
      route: { task: "route", steps: ["столовая"], statuses: [], age_s: 3, goal: { kind: "sell", target: 0 } },
      acting: []
    });
    expect(tasks?.route).toEqual({ task: "route", steps: ["столовая"], statuses: [], ageS: 3 });
  });

  it("план хода «куда ещё» без счёта, а доска счёт уже продолжила — счёт доски", () => {
    const feed = new MindFeed();
    plan(feed, "g1", ["библиотека", "холл"], 0);
    feed.applyTasks(
      {
        agent: "personality",
        route: { task: "route", steps: ["библиотека", "холл"], statuses: [], ageS: 1, goal: { ...GOAL, done: 1 } },
        acting: []
      },
      1_000
    );
    expect(feed.view(1_000).tasks[1]).toBe("ЦЕЛЬ · продано 1 из 3 (газета)");
    // Счёт из событий свежее — он и показывается.
    sold(feed, "g1", 2, 2_000);
    expect(feed.view(2_000).tasks[1]).toBe("ЦЕЛЬ · продано 2 из 3 (газета)");
  });
});

describe("MindFeed: цель маршрута, ядро 0.7.177 (rob_box_dialog_core#215)", () => {
  it("итоги по порядку плана с `goal_met` на своих местах — по номерам, без лишнего шага", () => {
    const feed = new MindFeed();
    const two = { ...GOAL, target: 2 };
    plan(feed, "r1", ["столовая", "аудитория 101", "аудитория 102", "холл"], 0, { ...two, done: 0 });
    step(feed, "r1", 1, "столовая", "done", 10_000);
    sold(feed, "r1", 2, 15_000, two);
    step(feed, "r1", 2, "аудитория 101", "done", 20_000);
    step(feed, "r1", 3, "аудитория 102", "goal_met", 20_100);
    step(feed, "r1", 4, "холл", "done", 40_000);
    feed.apply(
      ev("chain", "r1", {
        phase: "end",
        statuses: ["done", "done", "goal_met", "done"],
        stopped: false,
        timed_out: false,
        goal: { ...two, done: 2 }
      }),
      40_100
    );
    expect(feed.view(40_200).tasks).toEqual([
      "МАРШРУТ · итог: цель выполнена",
      "ЦЕЛЬ · продано 2 из 2 (газета)",
      "✓ столовая",
      "✓ аудитория 101",
      "– аудитория 102 — цель уже выполнена",
      "✓ холл"
    ]);
  });

  it("вошли к концу (шагов в событиях нет): `goal_met` из итогов ложится на свою остановку", () => {
    const feed = new MindFeed();
    plan(feed, "r1", ["столовая", "аудитория 102", "холл"], 0, { ...GOAL, done: 0 });
    feed.apply(
      ev("chain", "r1", {
        phase: "end",
        statuses: ["done", "goal_met", "done"],
        stopped: false,
        timed_out: false,
        goal: { ...GOAL, done: 3 }
      }),
      1_000
    );
    expect(feed.view(1_000).tasks.slice(2)).toEqual(["✓ столовая", "– аудитория 102 — цель уже выполнена", "✓ холл"]);
  });

  it("план вереницы хода «куда ещё» со счётом — счёт плана, прежнюю вереницу искать не нужно", () => {
    const feed = new MindFeed();
    plan(feed, "g1", ["библиотека", "холл"], 0, { ...GOAL, done: 1 });
    expect(feed.view(100).tasks[1]).toBe("ЦЕЛЬ · продано 1 из 3 (газета)");
  });
});
