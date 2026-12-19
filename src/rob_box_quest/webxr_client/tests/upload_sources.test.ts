// Строка журнала о плохом окне: долгие кадры и источники заливок текстур (#5977).

import { describe, it, expect } from "vitest";
import { JOURNAL_MAX_TEXT } from "../src/diag/client_journal";
import { SLOW_WINDOW_LONG_FRAMES, SLOW_WINDOW_TOP_SOURCES, slowWindowLine } from "../src/diag/upload_sources";

function report(longFrames: number) {
  return { frames: 650, long_frames: longFrames, uploads: 144, upload_bytes: 69_100_000 };
}

describe("slowWindowLine", () => {
  it("спокойное окно — строки нет", () => {
    const sources = [{ name: "video", uploads: 93, bytes: 63_000_000 }];
    expect(slowWindowLine(report(SLOW_WINDOW_LONG_FRAMES - 1), sources)).toBeNull();
  });

  it("плохое окно — долгие кадры и источники в порядке планировщика", () => {
    const sources = [
      { name: "video", uploads: 93, bytes: 63_000_000 },
      { name: "tars1-row", uploads: 30, bytes: 1_200_000 }
    ];
    expect(slowWindowLine(report(SLOW_WINDOW_LONG_FRAMES), sources)).toBe(
      "долгие кадры 10/650; заливки 144, 69.1 МБ: video 93/63.0, tars1-row 30/1.2"
    );
  });

  it("источников больше лимита — остальные числом", () => {
    const sources = Array.from({ length: SLOW_WINDOW_TOP_SOURCES + 2 }, (_, i) => ({
      name: `s${i}`,
      uploads: 20 - i,
      bytes: 1_000_000
    }));
    const line = slowWindowLine(report(12), sources) ?? "";
    expect(line).toContain(`s${SLOW_WINDOW_TOP_SOURCES - 1} `);
    expect(line).not.toContain(`s${SLOW_WINDOW_TOP_SOURCES} `);
    expect(line.endsWith(" +2")).toBe(true);
  });

  it("со временем кадра — самый долгий flush, медленные кадры и работа до render()", () => {
    const sources = [{ name: "video", uploads: 93, bytes: 63_000_000 }];
    const timing = { maxMs: 9.84, totalMs: 120, slow: 12, prepMaxMs: 14.21 };
    expect(slowWindowLine(report(23), sources, timing)).toBe(
      "долгие кадры 23/650; заливки 144, 69.1 МБ; заливка ≤9.8 мс ×12; до кадра ≤14.2 мс: video 93/63.0"
    );
  });

  it("главный поток вне кадра: разбор сообщений и длинные задачи; браузер без задач — поля нет", () => {
    const sources = [{ name: "video:rear", uploads: 93, bytes: 63_000_000 }];
    const timing = { maxMs: 1.2, totalMs: 20, slow: 0, prepMaxMs: 7.04 };
    expect(
      slowWindowLine(report(14), sources, timing, {
        messages: { maxMs: 3.14, totalMs: 40.2 },
        longTasks: { count: 2, maxMs: 81 }
      })
    ).toBe(
      "долгие кадры 14/650; заливки 144, 69.1 МБ; заливка ≤1.2 мс ×0; до кадра ≤7.0 мс; разбор ≤3.1 мс Σ40.2; " +
        "задачи>50 мс: 2 ≤81.0: video:rear 93/63.0"
    );
    const withSource = slowWindowLine(report(14), sources, timing, {
      messages: { maxMs: 56.5, totalMs: 271.3, maxSource: "map" },
      longTasks: { count: 1, maxMs: 56 }
    });
    expect(withSource).toContain("разбор ≤56.5 мс (map) Σ271.3; задачи>50 мс: 1 ≤56.0");
    const longName = slowWindowLine(report(14), sources, timing, {
      messages: { maxMs: 2, totalMs: 3, maxSource: "personality_task_draft" }
    });
    expect(longName).toContain("разбор ≤2.0 мс (personality_tas…) Σ3.0");
    const withoutTasks = slowWindowLine(report(14), sources, timing, { messages: { maxMs: 1, totalMs: 2 }, longTasks: null });
    expect(withoutTasks).not.toContain("задачи");
    const zeroTasks = slowWindowLine(report(14), sources, timing, { longTasks: { count: 0, maxMs: 0 } });
    expect(zeroTasks).toContain("задачи>50 мс: 0:");
  });

  it("заливок не было — только долгие кадры и итог", () => {
    expect(slowWindowLine(report(40), [])).toBe("долгие кадры 40/650; заливки 144, 69.1 МБ");
  });

  it("строка с самыми длинными именами панелей влезает в запись журнала", () => {
    const names = ["mind-block-doing", "voice-pipeline", "wall-plan-tab", "console-fold", "tars1-badge", "video-label"];
    const sources = names.map((name) => ({ name, uploads: 999, bytes: 999_900_000 }));
    const timing = { maxMs: 999.9, totalMs: 9_999, slow: 999, prepMaxMs: 999.9 };
    const line = slowWindowLine(
      { frames: 9_999, long_frames: 9_999, uploads: 99_999, upload_bytes: 9_999_900_000 },
      sources,
      timing,
      { messages: { maxMs: 99.9, totalMs: 999.9, maxSource: "camera_oak_depth_x" }, longTasks: { count: 99, maxMs: 999.9 } }
    );
    expect((line ?? "").length).toBeLessThanOrEqual(JOURNAL_MAX_TEXT);
  });
});
