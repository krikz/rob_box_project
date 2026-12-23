// Куда робот едет на самом деле — «ИСПОЛНЯЕТСЯ» на «ГОЛОВЕ» показывает цель Nav2 от любого источника (событие
// `nav_activity`, core/nav_activity.py). Замечание владельца 18.12.2026: робот ещё ехал в холл, а в целях было пусто.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { MindFeed, NAV_SOURCE_GRACE_MS, type MindEvent } from "../src/state/mind_feed";
import { NAV_ACTIVITY_STALE_MS, navActivityLine, parseNavActivity, rideText } from "../src/state/nav_activity";

const RIDE = { type: "nav_activity", active: true, target: "холл", x: 0.1, y: 0, distance_m: 4.24, recoveries: 0, age_s: 35 };

/** План вереницы (событие `chain`) — шаги по подписям ядра. */
function plan(steps: string[]): MindEvent {
  return { seq: 1, agent: "personality", turn: "r1", kind: "chain", text: "", t: 1, data: { phase: "plan", task: "route", steps } };
}

describe("parseNavActivity: событие консоли", () => {
  it("цель в работе: имя точки, остаток, выручки, сколько идёт", () => {
    expect(parseNavActivity(RIDE)).toEqual({
      active: true,
      target: "холл",
      distanceM: 4.24,
      recoveries: 0,
      ageS: 35,
      fromConsole: false
    });
  });

  it("цель консоли — `source: \"console\"`; иное значение — не консоль", () => {
    expect(parseNavActivity({ ...RIDE, source: "console" })?.fromConsole).toBe(true);
    expect(parseNavActivity({ ...RIDE, source: "dialog" })?.fromConsole).toBe(false);
  });

  it("целей нет — одно «не едет»", () => {
    expect(parseNavActivity({ type: "nav_activity", active: false })).toEqual({
      active: false,
      target: null,
      distanceM: null,
      recoveries: null,
      ageS: 0,
      fromConsole: false
    });
  });

  it("чужое и битое — null; негодные поля — пустые, а не враньё", () => {
    expect(parseNavActivity({ type: "nav_status", active: true })).toBeNull();
    expect(parseNavActivity({ type: "nav_activity" })).toBeNull();
    expect(parseNavActivity(null)).toBeNull();
    expect(
      parseNavActivity({ type: "nav_activity", active: true, target: "  ", distance_m: -1, recoveries: "2", age_s: -5 })
    ).toEqual({ active: true, target: null, distanceM: null, recoveries: null, ageS: 0, fromConsole: false });
  });
});

describe("navActivityLine: строка «ИСПОЛНЯЕТСЯ»", () => {
  it("с именем точки и остатком пути; чья цель — после длительности", () => {
    expect(navActivityLine(parseNavActivity(RIDE), "35 с")).toBe("▶ едет → холл · 4,2 м · 35 с");
    expect(navActivityLine(parseNavActivity(RIDE), "35 с", "с пульта")).toBe("▶ едет → холл · 4,2 м · 35 с · с пульта");
  });

  it("без имени — «к точке на карте»; выручки — словом", () => {
    const activity = parseNavActivity({ ...RIDE, target: null, distance_m: undefined, recoveries: 2 });
    expect(navActivityLine(activity, "1 мин 05 с")).toBe("▶ едет к точке на карте · 1 мин 05 с · выручался ×2");
  });

  it("не едет — строки нет", () => {
    expect(navActivityLine(parseNavActivity({ type: "nav_activity", active: false }), "0 с")).toBeNull();
    expect(navActivityLine(null, "0 с")).toBeNull();
  });
});

describe("rideText: поездка на панели «КАРТА»", () => {
  it("имя точки и остаток; чего нет — того не пишем", () => {
    expect(rideText(parseNavActivity(RIDE)!)).toBe("ЕДЕТ → холл · 4,2 м");
    expect(rideText(parseNavActivity({ ...RIDE, distance_m: undefined })!)).toBe("ЕДЕТ → холл");
    expect(rideText(parseNavActivity({ ...RIDE, target: null })!)).toBe("ЕДЕТ к точке на карте · 4,2 м");
  });
});

describe("MindFeed: поездка — первой строкой «ИСПОЛНЯЕТСЯ», кто бы ни дал цель", () => {
  it("без диалога: доски задач нет, а робот едет — строка есть и тикает", () => {
    const feed = new MindFeed();
    expect(feed.applyNavActivity(parseNavActivity(RIDE)!, 1_000)).toBe(true);
    expect(feed.needsClock()).toBe(true);
    expect(feed.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 35 с · не от диалога");
    expect(feed.view(3_500).running[0]).toBe("▶ едет → холл · 4,2 м · 37 с · не от диалога");
  });

  it("новая цель без диалога: первые 4 с источника нет (событие хода может прийти позже), потом «не от диалога»", () => {
    expect(NAV_SOURCE_GRACE_MS).toBe(4000);
    const feed = new MindFeed();
    feed.applyNavActivity(parseNavActivity({ ...RIDE, age_s: 1 })!, 1_000);
    expect(feed.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 1 с");
    expect(feed.view(3_999).running[0]).toBe("▶ едет → холл · 4,2 м · 3 с");
    expect(feed.view(4_000).running[0]).toBe("▶ едет → холл · 4,2 м · 4 с · не от диалога");
    const own = new MindFeed();
    own.applyNavActivity(parseNavActivity({ ...RIDE, age_s: 0, source: "console" })!, 1_000);
    expect(own.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 0 с · с пульта");
  });

  it("чья цель: консоли — «с пульта»; у диалога поездка на доске или вереница — «от диалога»", () => {
    const own = new MindFeed();
    own.applyNavActivity(parseNavActivity({ ...RIDE, source: "console" })!, 1_000);
    expect(own.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 35 с · с пульта");

    const byBoard = new MindFeed();
    byBoard.applyTasks(
      { agent: "personality", route: null, acting: [{ tool: "navigate_to_waypoint", cls: "action.motion", ageS: 3 }] },
      1_000
    );
    byBoard.applyNavActivity(parseNavActivity(RIDE)!, 1_000);
    expect(byBoard.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 35 с · от диалога");

    // Шаг вереницы — встреча с человеком, а Nav2 везёт к холлу: не точка шага, источник — словом.
    const byChain = new MindFeed();
    byChain.apply(
      {
        seq: 1,
        agent: "personality",
        turn: "t1",
        kind: "chain",
        text: "",
        t: 1,
        data: { phase: "plan", task: "errand", steps: ["Пётр Сергеевич"] }
      },
      1_000
    );
    byChain.applyNavActivity(parseNavActivity(RIDE)!, 1_000);
    expect(byChain.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 35 с · от диалога");

    const byTool = new MindFeed();
    byTool.apply(
      {
        seq: 1,
        agent: "personality",
        turn: "t2",
        kind: "action",
        text: "",
        t: 1,
        data: { tool: "navigate_to_waypoint", status: "start", cls: "action.motion" }
      },
      1_000
    );
    byTool.applyNavActivity(parseNavActivity(RIDE)!, 1_000);
    expect(byTool.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 35 с · от диалога");
  });

  it("цели не стало — строка уходит; повторное «не едет» перерисовки не просит", () => {
    const feed = new MindFeed();
    feed.applyNavActivity(parseNavActivity(RIDE)!, 1_000);
    const off = parseNavActivity({ type: "nav_activity", active: false })!;
    expect(feed.applyNavActivity(off, 2_000)).toBe(true);
    expect(feed.view(2_000).running).not.toContain("▶ едет → холл · 4,2 м · 36 с");
    expect(feed.view(2_000).running.some((line) => line.startsWith("▶ едет"))).toBe(false);
    expect(feed.applyNavActivity(off, 3_000)).toBe(false);
    expect(feed.needsClock()).toBe(false);
  });

  it("едет в точку идущего шага — одна строка «▶ шаг N из M: едет → …», отдельной строки шага нет (стенд HIL 18.12.2026)", () => {
    const feed = new MindFeed();
    feed.apply(plan(["санузел", "Пётр Сергеевич"]), 1_000);
    feed.applyNavActivity(parseNavActivity({ ...RIDE, target: "Санузел", recoveries: 2 })!, 1_000);
    expect(feed.view(1_000).running).toEqual(["▶ шаг 1 из 2: едет → Санузел · 4,2 м · 35 с · выручался ×2"]);
  });

  it("путь ещё не пришёл (имени точки нет), шаг начат поездкой к точке — сразу одна строка с точкой шага", () => {
    const feed = new MindFeed();
    feed.apply(plan(["столовая", "аудитория 101"]), 1_000);
    feed.apply(
      {
        seq: 2,
        agent: "personality",
        turn: "r1",
        kind: "action",
        text: "",
        t: 1,
        data: { tool: "navigate_to_waypoint", status: "start", cls: "action.motion" }
      },
      1_000
    );
    feed.applyNavActivity(parseNavActivity({ ...RIDE, target: null, age_s: 1 })!, 1_000);
    expect(feed.view(1_000).running).toEqual(["▶ шаг 1 из 2: едет → столовая · 4,2 м · 1 с"]);
    // Nav2 назвал точку — та же строка.
    feed.applyNavActivity(parseNavActivity({ ...RIDE, target: "столовая", age_s: 3 })!, 3_000);
    expect(feed.view(3_000).running).toEqual(["▶ шаг 1 из 2: едет → столовая · 4,2 м · 3 с"]);
  });

  it("имени точки нет и шаг не начат поездкой (ядро до 0.7.156) — две строки, как было", () => {
    const feed = new MindFeed();
    feed.apply(plan(["столовая"]), 1_000);
    feed.applyNavActivity(parseNavActivity({ ...RIDE, target: null })!, 1_000);
    const lines = feed.view(1_000).running;
    expect(lines[0]).toBe("▶ едет к точке на карте · 4,2 м · 35 с · от диалога");
    expect(lines[1]).toMatch(/^▶ шаг 1 из 1: столовая/);
  });

  it("не в точку шага или цель с пульта — две строки, как было", () => {
    const meeting = new MindFeed();
    meeting.apply(plan(["Пётр Сергеевич"]), 1_000);
    meeting.applyNavActivity(parseNavActivity(RIDE)!, 1_000);
    const lines = meeting.view(1_000).running;
    expect(lines[0]).toBe("▶ едет → холл · 4,2 м · 35 с · от диалога");
    expect(lines[1]).toMatch(/^▶ шаг 1 из 1: Пётр Сергеевич/);

    const own = new MindFeed();
    own.apply(plan(["холл"]), 1_000);
    own.applyNavActivity(parseNavActivity({ ...RIDE, source: "console" })!, 1_000);
    const ownLines = own.view(1_000).running;
    expect(ownLines[0]).toBe("▶ едет → холл · 4,2 м · 35 с · с пульта");
    expect(ownLines[1]).toMatch(/^▶ шаг 1 из 1: холл/);
  });

  it("консоль замолчала — старую поездку не показываем", () => {
    const feed = new MindFeed();
    feed.applyNavActivity(parseNavActivity(RIDE)!, 1_000);
    expect(feed.view(1_000 + NAV_ACTIVITY_STALE_MS).running[0]).toMatch(/^▶ едет/);
    expect(feed.view(1_001 + NAV_ACTIVITY_STALE_MS).running.some((line) => line.startsWith("▶ едет"))).toBe(false);
  });
});

describe("проводка: событие консоли — в «ГОЛОВУ» шлема и пульта", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const read = (file: string): string => readFileSync(join(here, "..", "src", file), "utf-8");

  it("main.ts отдаёт nav_activity экрану «ГОЛОВА»", () => {
    const main = read("main.ts");
    expect(main).toContain("const navActivity = parseNavActivity(event);");
    expect(main).toContain("bridge.mind.pushNavActivity(navActivity);");
  });

  it("у пульта и у шлема один и тот же вход", () => {
    expect(read("desk/panels.ts")).toContain("pushNavActivity(activity: NavActivity) { feed.applyNavActivity(activity, Date.now()); },");
    expect(read("scene/mind_panel.ts")).toContain("if (feed.applyNavActivity(activity, Date.now())) dirty = true;");
  });
});
