// Счёт гостей у разворота к людям на «ГОЛОВЕ» (#6270 шаг 3, экскурсия; ядро 0.7.183: у итога `face_group` поле
// `group: {seen, expected}`): «дошли ли все» видно в «ДЕЛАЕТ», «ИСПОЛНЯЕТСЯ» и у шага в «ЗАДАЧАХ».

import { describe, expect, it } from "vitest";
import { MindFeed, groupCountText, parseGroup, type MindEvent, type MindKind } from "../src/state/mind_feed";

let seq = 0;
function ev(kind: MindKind, turn: string, data: Record<string, unknown> = {}, text = ""): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn, kind, text, t: 1_797_700_000 + seq, data };
}

describe("parseGroup / groupCountText", () => {
  it("счёт — целые: сколько в группе и сколько ждали; не ждали — «вижу N»", () => {
    expect(parseGroup({ seen: 1, expected: 2 })).toEqual({ seen: 1, expected: 2 });
    expect(parseGroup({ seen: 2, expected: null })).toEqual({ seen: 2, expected: null });
    expect(parseGroup({ seen: 3 })).toEqual({ seen: 3, expected: null });
    for (const bad of [null, "2", { expected: 2 }, { seen: -1 }, { seen: 1.5 }, { seen: 1, expected: 0 }, { seen: 1, expected: "2" }]) {
      expect(parseGroup(bad)).toBeNull();
    }
    expect(groupCountText({ seen: 1, expected: 2 })).toBe("1 из 2");
    expect(groupCountText({ seen: 2, expected: null })).toBe("вижу 2");
  });
});

describe("MindFeed: разворот к людям со счётом гостей", () => {
  it("шаг экскурсии: счёт у шага в «ЗАДАЧАХ», в «ИСПОЛНЯЕТСЯ» и в «ДЕЛАЕТ»", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "t1", { source: "voice" }, "проведи этих двух гостей"), 0);
    feed.apply(ev("chain", "t1", { phase: "plan", task: "route", steps: ["столовая", "face_group", "холл"] }), 0);
    feed.apply(ev("chain", "t1", { phase: "step", n: 1, tool: "navigate_to_waypoint", place: "столовая", status: "done" }), 30_000);
    feed.apply(ev("action", "t1", { tool: "face_group", status: "start", cls: "action.motion" }), 30_100);
    feed.apply(ev("action", "t1", { tool: "face_group", status: "ok", cls: "action.motion", group: { seen: 1, expected: 2 } }), 34_100);
    feed.apply(ev("chain", "t1", { phase: "step", n: 2, tool: "face_group", status: "done" }), 40_000);
    const view = feed.view(41_000);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 3 из 3", "✓ столовая", "✓ поворот к людям — 1 из 2", "▶ холл"]);
    expect(view.running).toContain("✓ поворот к людям: 1 из 2 · 4,0 с");
    expect(view.blocks.doing.text).toBe("поворот к людям\nготово\nгостей: 1 из 2");
  });

  it("одиночный разворот без числа гостей — «людей рядом: N»; отказ без счёта — как было", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "t2", { source: "voice" }, "повернись к людям"), 0);
    feed.apply(ev("action", "t2", { tool: "face_group", status: "start", cls: "action.motion" }), 0);
    feed.apply(ev("action", "t2", { tool: "face_group", status: "ok", cls: "action.motion", group: { seen: 2, expected: null } }), 3_000);
    expect(feed.view(3_100).blocks.doing.text).toBe("поворот к людям\nготово\nлюдей рядом: 2");
    expect(feed.view(3_100).running).toEqual(["✓ поворот к людям: вижу 2 · 3,0 с"]);
    feed.apply(ev("user", "t3", { source: "voice" }, "повернись ещё"), 5_000);
    feed.apply(ev("action", "t3", { tool: "face_group", status: "error", cls: "action.motion", reason: "blocked" }), 6_000);
    expect(feed.view(6_100).blocks.doing.text).toBe("поворот к людям\nошибка: blocked");
  });
});
