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
      timing
    );
    expect((line ?? "").length).toBeLessThanOrEqual(JOURNAL_MAX_TEXT);
  });
});
