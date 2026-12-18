// Куда робот едет на самом деле — «ИСПОЛНЯЕТСЯ» на «ГОЛОВЕ» показывает цель Nav2 от любого источника (событие
// `nav_activity`, core/nav_activity.py). Замечание владельца 18.12.2026: робот ещё ехал в холл, а в целях было пусто.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { MindFeed, NAV_ACTIVITY_STALE_MS } from "../src/state/mind_feed";
import { navActivityLine, parseNavActivity } from "../src/state/nav_activity";

const RIDE = { type: "nav_activity", active: true, target: "холл", x: 0.1, y: 0, distance_m: 4.24, recoveries: 0, age_s: 35 };

describe("parseNavActivity: событие консоли", () => {
  it("цель в работе: имя точки, остаток, выручки, сколько идёт", () => {
    expect(parseNavActivity(RIDE)).toEqual({ active: true, target: "холл", distanceM: 4.24, recoveries: 0, ageS: 35 });
  });

  it("целей нет — одно «не едет»", () => {
    expect(parseNavActivity({ type: "nav_activity", active: false })).toEqual({
      active: false,
      target: null,
      distanceM: null,
      recoveries: null,
      ageS: 0
    });
  });

  it("чужое и битое — null; негодные поля — пустые, а не враньё", () => {
    expect(parseNavActivity({ type: "nav_status", active: true })).toBeNull();
    expect(parseNavActivity({ type: "nav_activity" })).toBeNull();
    expect(parseNavActivity(null)).toBeNull();
    expect(
      parseNavActivity({ type: "nav_activity", active: true, target: "  ", distance_m: -1, recoveries: "2", age_s: -5 })
    ).toEqual({ active: true, target: null, distanceM: null, recoveries: null, ageS: 0 });
  });
});

describe("navActivityLine: строка «ИСПОЛНЯЕТСЯ»", () => {
  it("с именем точки и остатком пути", () => {
    expect(navActivityLine(parseNavActivity(RIDE), "35 с")).toBe("▶ едет → холл · 4,2 м · 35 с");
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

describe("MindFeed: поездка — первой строкой «ИСПОЛНЯЕТСЯ», кто бы ни дал цель", () => {
  it("без диалога: доски задач нет, а робот едет — строка есть и тикает", () => {
    const feed = new MindFeed();
    expect(feed.applyNavActivity(parseNavActivity(RIDE)!, 1_000)).toBe(true);
    expect(feed.needsClock()).toBe(true);
    expect(feed.view(1_000).running[0]).toBe("▶ едет → холл · 4,2 м · 35 с");
    expect(feed.view(3_500).running[0]).toBe("▶ едет → холл · 4,2 м · 37 с");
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
