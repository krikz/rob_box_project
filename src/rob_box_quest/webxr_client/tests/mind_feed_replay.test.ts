// Экран «ГОЛОВА» на настоящей ленте робота (issue #5895): прогон коммивояжёра на стенде HIL 15.12.2026 19:57–20:02Z.
//
// tests/fixtures/mind_feed_demo_20261215.jsonl — 21 сообщение `/dialog/mind` как есть (запись `vector3`): время приёма
// и JSON ленты. Здесь их делает событиями консоли (как core/mind_feed.py: пустые поля data не идут) и проигрывает с
// настоящими паузами. Проверяется то, что видел владелец: маршрут из трёх точек, ответ «А почём?» новым ходом посреди
// маршрута, речь на остановках и итог.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { MindFeed, parseMindEvent, type MindEvent } from "../src/state/mind_feed";

const here = dirname(fileURLToPath(import.meta.url));
const rows = readFileSync(join(here, "fixtures", "mind_feed_demo_20261215.jsonl"), "utf-8")
  .split("\n")
  .filter(Boolean)
  .map((line) => JSON.parse(line) as { received: number; message: Record<string, unknown> });

/** Сообщение ленты → событие консоли (`mind_event`): номер, пустые поля data отброшены. */
function toEvent(message: Record<string, unknown>, seq: number): MindEvent {
  const data = Object.fromEntries(
    Object.entries((message.data ?? {}) as Record<string, unknown>).filter(([, value]) => value !== null && value !== "")
  );
  const event = parseMindEvent({ ...message, type: "mind_event", seq, data, ts_ms: 0 });
  if (event === null) throw new Error(`не разобрано: ${JSON.stringify(message)}`);
  return event;
}

const events = rows.map((row, index) => ({ at: row.received * 1000, event: toEvent(row.message, index + 1) }));

/** Проиграть ленту до момента `untilS` от первого сообщения; вернуть ленту и «сейчас». */
function playUntil(untilS: number): { feed: MindFeed; now: number } {
  const feed = new MindFeed();
  const start = events[0].at;
  for (const { at, event } of events) {
    if (at - start > untilS * 1000) break;
    feed.apply(event, at);
  }
  return { feed, now: start + untilS * 1000 };
}

describe("«ГОЛОВА» на прогоне коммивояжёра 15.12.2026", () => {
  it("в ленте 21 событие, все разбираются", () => {
    expect(events).toHaveLength(21);
  });

  it("план маршрута: три точки, шаг 1 идёт, итог хода — 3 вызова модели", () => {
    const { feed, now } = playUntil(30);
    const view = feed.view(now);
    expect(view.blocks.heard.text).toMatch(/^ты коммивояжёр/);
    expect(view.blocks.decided.text).toBe("✓ ПРИНЯТО\nnavigate_to_waypoint, navigate_to_waypoint, navigate_to_waypoint\nмодель: deepseek");
    expect(view.blocks.says.text).toBe("Еду: столовая, аудитория 101, холл.");
    expect(view.summary).toBe("ход ffe19ca3 · личность · 4,8 с · вызовов модели: 3 · токенов: 19119 · итог: готово");
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 1 из 3", "▶ столовая", "· аудитория 101", "· холл"]);
    expect(view.running[0]).toMatch(/^▶ шаг 1 из 3: столовая · 2\d с$/);
  });

  it("«А почём?» на остановке — новый ход, а речь маршрута дальше идёт в ГОВОРИТ с пометкой", () => {
    let { feed, now } = playUntil(78);
    let view = feed.view(now);
    expect(view.blocks.heard.text).toBe("А почём?");
    expect(view.blocks.addressee.text).toBe("ЛИЧНОСТЬ\nответ на остановке");
    expect(view.blocks.says.text).toMatch(/^Всего сто рублей/);
    // Вереница пережила новый ход.
    expect(view.tasks[0]).toBe("МАРШРУТ · личность · шаг 1 из 3");
    ({ feed, now } = playUntil(141));
    view = feed.view(now);
    expect(view.blocks.heard.text).toBe("А почём?");
    expect(view.blocks.says.text).toMatch(/^Здравствуйте, студенты!/);
    expect(view.blocks.says.note).toMatch(/^\d\d:\d\d:\d\d · маршрут$/);
    expect(view.tasks).toEqual(["МАРШРУТ · личность · шаг 2 из 3", "✓ столовая", "▶ аудитория 101", "· холл"]);
  });

  it("итог: сделано 3 из 3, ничего не «идёт», у поездок без «start» нет выдуманной длительности", () => {
    const { feed, now } = playUntil(240);
    const view = feed.view(now);
    expect(view.tasks).toEqual(["МАРШРУТ · итог: сделано 3 из 3", "✓ столовая", "✓ аудитория 101", "✓ холл"]);
    expect(view.blocks.says.text).toBe("Вернулся в холл. Спасибо за внимание!");
    expect(view.running.some((line) => line.startsWith("▶"))).toBe(false);
    expect(view.running).toContain("✓ navigate_to_waypoint");
    expect(feed.hasRunning()).toBe(false);
  });
});
