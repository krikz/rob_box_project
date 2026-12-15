// Мок-робот симулятора кормит экран «ГОЛОВА» тем же, что узел консоли (issue #5895).

import { describe, expect, it } from "vitest";
import { SIM_MIND_CYCLE_S, SIM_MIND_SCRIPT, SimMind } from "../src/dev/sim_mind";
import { MindFeed, parseMindEvent, parseMindSnapshot } from "../src/state/mind_feed";

describe("SimMind", () => {
  it("события идут по сценарию, номера растут, круг повторяется с новыми ходами", () => {
    const mind = new SimMind(0);
    expect(mind.snapshot(0)).toBeNull();
    expect(mind.due(1_000)).toEqual([]);
    const firstCycle = mind.due(SIM_MIND_CYCLE_S * 1000 - 1);
    expect(firstCycle).toHaveLength(SIM_MIND_SCRIPT.length);
    expect(firstCycle.map((event) => event.seq)).toEqual(SIM_MIND_SCRIPT.map((_, index) => index + 1));
    const second = mind.due(SIM_MIND_CYCLE_S * 1000 + 2_500);
    expect(second).toHaveLength(1);
    expect(second[0].turn).toBe("ride-1");
    expect(firstCycle[0].turn).toBe("ride-0");
  });

  it("всё, что шлёт мок, клиент разбирает; снимок собирает экран", () => {
    const mind = new SimMind(0);
    const events = mind.due(SIM_MIND_CYCLE_S * 1000 - 1);
    for (const event of events) expect(parseMindEvent(event), JSON.stringify(event)).not.toBeNull();
    const snapshot = parseMindSnapshot(mind.snapshot(60_000));
    // Снимок — последние 30 событий, как у узла консоли.
    expect(snapshot?.events).toHaveLength(Math.min(30, SIM_MIND_SCRIPT.length));
    const feed = new MindFeed();
    expect(feed.applySnapshot(snapshot!, 60_000)).toBe(true);
    const view = feed.view(60_000);
    expect(view.blocks.heard.text).toBe("а почём кофе?");
    expect(view.blocks.says.text).toBe("Сто пятьдесят рублей.");
    expect(view.summary).toMatch(/вызовов модели: 1/);
    expect(view.tasks).toEqual(["МАРШРУТ · итог: сделано 2 из 2", "✓ 208", "✓ 209"]);
  });
});
