// Режим «наедине» на мостике (#5972): разбор поля tars_status, строка «зовут» на ТАРС 1, тост на смену режима.

import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import {
  ALONE_EXPIRY_SLACK_MS,
  ALONE_OFF,
  aloneNearbyText,
  aloneTransitionText,
  aloneWakeText,
  parseAloneMode
} from "../src/state/alone_mode";

const clock = (ms: number): string => `T${ms}`;

describe("parseAloneMode", () => {
  it("включён — с моментом, до которого держится; без поля — выключен", () => {
    expect(parseAloneMode({ type: "tars_status", alone: true, alone_until_ms: 1_797_400_000_000 })).toEqual({
      on: true,
      untilMs: 1_797_400_000_000
    });
    expect(parseAloneMode({ type: "tars_status", alone: true })).toEqual({ on: true, untilMs: null });
    expect(parseAloneMode({ type: "tars_status", wake: "тарс" })).toEqual(ALONE_OFF);
    expect(parseAloneMode({ type: "tars_status", alone: "да" })).toEqual(ALONE_OFF);
  });

  it("чужое событие и мусор — null; кривой срок — «не сказали»", () => {
    expect(parseAloneMode({ type: "tars_state", alone: true })).toBeNull();
    expect(parseAloneMode(null)).toBeNull();
    expect(parseAloneMode("tars_status")).toBeNull();
    expect(parseAloneMode({ type: "tars_status", alone: true, alone_until_ms: "скоро" })).toEqual({
      on: true,
      untilMs: null
    });
  });
});

describe("строка «зовут» на ТАРС 1", () => {
  it("пока режим включён, позывной не нужен — и до какого времени", () => {
    expect(aloneWakeText({ on: true, untilMs: 42 }, clock)).toBe("без позывного (наедине) до T42");
    expect(aloneWakeText({ on: true, untilMs: null }, clock)).toBe("без позывного (наедине)");
  });

  it("выключен — строка как была (слова вызова от робота)", () => {
    expect(aloneWakeText(ALONE_OFF, clock)).toBeNull();
  });
});

describe("тост на смену режима", () => {
  const on = { on: true, untilMs: 1_000_000 };

  it("вход — ТАРС слушает без позывного", () => {
    expect(aloneTransitionText(ALONE_OFF, on, 0)).toBe("Наедине: ТАРС слушает без позывного");
  });

  it("выход раньше срока — фразой; около срока и после — по тишине", () => {
    expect(aloneTransitionText(on, ALONE_OFF, 500_000)).toBe("Наедине выключено — ТАРС снова по позывному");
    expect(aloneTransitionText(on, ALONE_OFF, 1_000_000 - ALONE_EXPIRY_SLACK_MS)).toContain("долго не было фраз");
    expect(aloneTransitionText(on, ALONE_OFF, 1_005_000)).toContain("долго не было фраз");
  });

  it("без смены — тоста нет (продление срока тоже не смена)", () => {
    expect(aloneTransitionText(ALONE_OFF, ALONE_OFF, 0)).toBeNull();
    expect(aloneTransitionText(on, { on: true, untilMs: 2_000_000 }, 0)).toBeNull();
  });
});

describe("проводка main.ts", () => {
  const main = readFileSync(resolve(__dirname, "../src/main.ts"), "utf-8");

  it("tars_status несёт режим: тост на смену и строка «зовут» на ТАРС 1", () => {
    expect(main).toContain("noteAloneMode(parseAloneMode(event) ?? ALONE_OFF);");
    expect(main).toContain("wake: aloneWakeText(aloneMode, formatClock) ?? tarsStatus.wake,");
  });

  it("режим Личности — строка «рядом», без тоста", () => {
    expect(main).toContain('personalityAlone = parseAloneMode(event, "personality_alone") ?? ALONE_OFF;');
    expect(main).toContain("nearby: aloneNearbyText(tarsStatus.nearby, personalityAlone, formatClock),");
  });
});

describe("«наедине» Личности — строка «рядом» (#5972)", () => {
  it("поле Личности читается отдельно от поля ТАРС", () => {
    const event = { type: "tars_status", alone: true, personality_alone: true, personality_alone_until_ms: 7 };
    expect(parseAloneMode(event, "personality_alone")).toEqual({ on: true, untilMs: 7 });
    expect(parseAloneMode({ type: "tars_status", alone: true }, "personality_alone")).toEqual(ALONE_OFF);
  });

  it("узнанный по голосу и срок режима; без узнанного — только срок; режим выключен — как было", () => {
    expect(aloneNearbyText("Борис", { on: true, untilMs: 5 }, clock)).toBe("Борис · наедине до T5");
    expect(aloneNearbyText(undefined, { on: true, untilMs: 5 }, clock)).toBe("наедине до T5");
    expect(aloneNearbyText("Борис", { on: true, untilMs: null }, clock)).toBe("Борис · наедине");
    expect(aloneNearbyText("Борис", ALONE_OFF, clock)).toBe("Борис");
    expect(aloneNearbyText(undefined, ALONE_OFF, clock)).toBeUndefined();
  });
});
