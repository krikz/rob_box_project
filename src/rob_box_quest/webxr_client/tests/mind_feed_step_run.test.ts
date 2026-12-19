// «ИСПОЛНЯЕТСЯ»: строка шага вереницы и тул шага (#6245, ядро 0.7.156) — одно действие — одна строка.
//
// Стенд 18.12.2026 18:14Z (пульт консоли площадки): ядро 0.7.156 начинает шаг вереницы событием тула, и поездка в
// санузел заняла три строки из четырёх: «▶ едет → санузел», «▶ шаг 1 из 2: санузел», «▶ navigate_to_waypoint». Тул
// шага — это и есть шаг: отдельной строкой не повторяется, а тул встречи с именем идёт в строку шага.

import { describe, expect, it } from "vitest";
import {
  MindFeed,
  STEP_RUN_SLACK_MS,
  formatDuration,
  formatSeconds,
  type MindEvent,
  type MindKind
} from "../src/state/mind_feed";

const T0 = 1_797_360_848.0;
const ROUTE = "65eac38646e2";
let seq = 0;

function ev(kind: MindKind, fields: Partial<MindEvent> = {}): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn: ROUTE, kind, text: "", t: T0, data: {}, ...fields };
}

const plan = (steps: string[]): MindEvent => ev("chain", { data: { phase: "plan", task: "route", steps } });
const start = (tool: string, extra: Record<string, unknown> = {}): MindEvent =>
  ev("action", { data: { tool, status: "start", ...extra } });
const ok = (tool: string, extra: Record<string, unknown> = {}): MindEvent =>
  ev("action", { data: { tool, status: "ok", ...extra } });
const step = (n: number, tool: string, place: string): MindEvent =>
  ev("chain", { data: { phase: "step", n, tool, place, status: "done" } });

describe("«ИСПОЛНЯЕТСЯ»: шаг вереницы и его тул (#6245)", () => {
  it("шаг начался тулом — одна строка шага, без «▶ navigate_to_waypoint»", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "холл"]), 0);
    feed.apply(start("navigate_to_waypoint", { cls: "action.motion" }), 0);

    expect(feed.view(15_000).running).toEqual(["▶ шаг 1 из 2: санузел · 15 с"]);
  });

  it("осмотр на месте внутри шага — своей строкой; приехавший тул шага — в истории", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "холл"]), 0);
    feed.apply(start("navigate_to_waypoint"), 0);
    feed.apply(ok("navigate_to_waypoint"), 224_000);
    feed.apply(start("observe"), 225_000);

    expect(feed.view(226_000).running).toEqual([
      `▶ шаг 1 из 2: санузел · ${formatSeconds(226_000)}`,
      "▶ observe · 1 с",
      `✓ navigate_to_waypoint · ${formatDuration(224_000)}`
    ]);
  });

  it("шаг встречи — «▶ шаг 2 из 2: find_person: Пётр Сергеевич»; отдельной строки тула нет; адресат — он", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "Пётр Сергеевич"]), 0);
    feed.apply(start("navigate_to_waypoint"), 0);
    feed.apply(ok("navigate_to_waypoint"), 200_000);
    feed.apply(step(1, "navigate_to_waypoint", "санузел"), 240_000);
    feed.apply(start("find_person", { label: "Пётр Сергеевич", cls: "action.motion" }), 240_000);

    const view = feed.view(270_000);
    expect(view.running[0]).toBe("▶ шаг 2 из 2: find_person: Пётр Сергеевич · 30 с");
    expect(view.running.filter((line) => line.startsWith("▶ find_person"))).toEqual([]);
    expect(feed.addressee()).toBe("Пётр Сергеевич");
  });

  it("тул пришёл чуть раньше итога прошлого шага — всё равно тул шага (запас STEP_RUN_SLACK_MS)", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "Пётр Сергеевич"]), 0);
    feed.apply(start("navigate_to_waypoint"), 0);
    feed.apply(ok("navigate_to_waypoint"), 100_000);
    feed.apply(start("find_person", { label: "Пётр Сергеевич" }), 140_000 - STEP_RUN_SLACK_MS);
    feed.apply(step(1, "navigate_to_waypoint", "санузел"), 140_000);

    expect(feed.view(150_000).running[0]).toBe("▶ шаг 2 из 2: find_person: Пётр Сергеевич · 10 с");
    expect(feed.view(150_000).running.filter((line) => line.startsWith("▶ find_person"))).toEqual([]);
  });

  it("ядро до 0.7.156: начала шага в событиях нет — строка шага, как была", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "холл"]), 0);

    expect(feed.view(12_000).running).toEqual(["▶ шаг 1 из 2: санузел · 12 с"]);
  });

  it("вошедший посреди маршрута (плана в снимке уже нет) — тул шага в строке шага, а не отдельно (стенд HIL 18.12.2026)", () => {
    const route = ["столовая", "аудитория 101", "аудитория 102", "деканат", "кафедра"];
    const feed = new MindFeed();
    // Последние события: итоги шагов 1–4 и старт тула шага 5; доска — весь маршрут.
    route.slice(0, 4).forEach((place, index) => feed.apply(step(index + 1, "navigate_to_waypoint", place), 0));
    feed.apply(start("navigate_to_waypoint", { cls: "action.motion" }), 0);
    feed.applyTasks(
      {
        agent: "personality",
        route: { task: "route", steps: route, statuses: ["done", "done", "done", "done"], ageS: 380 },
        acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 0 }]
      },
      0
    );

    expect(feed.view(9_000).running).toEqual(["▶ шаг 5 из 5: кафедра · 9 с"]);
    expect(feed.view(9_000).tasks[0]).toBe("МАРШРУТ · личность · шаг 5 из 5");
  });

  it("известные шаги не совпадают с доской — это другая вереница, доска сама по себе", () => {
    const feed = new MindFeed();
    feed.apply(step(1, "navigate_to_waypoint", "холл"), 0);
    feed.apply(start("navigate_to_waypoint"), 0);
    feed.applyTasks(
      {
        agent: "personality",
        route: { task: "route", steps: ["столовая", "кафедра"], statuses: ["done"], ageS: 60 },
        acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 0 }]
      },
      0
    );

    const running = feed.view(5_000).running;
    expect(running[0]).toBe("▶ шаг 2 из 2: кафедра");
    expect(running).toContain("▶ navigate_to_waypoint · 5 с");
  });

  it("тул другого хода во время шага — своей строкой", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "холл"]), 0);
    feed.apply(start("navigate_to_waypoint"), 0);
    feed.apply(ev("action", { agent: "tars", turn: "metrics", data: { tool: "show_metrics", status: "start" } }), 5_000);

    expect(feed.view(6_000).running).toEqual(["▶ шаг 1 из 2: санузел · 6 с", "▶ show_metrics · 1 с"]);
  });
});
