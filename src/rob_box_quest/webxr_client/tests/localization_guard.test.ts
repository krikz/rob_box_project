// «НЕТ КАРТЫ» (issue #5379): сторож локализации робота → тревога LOCALIZATION_LOST в тост и HUD.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { alertText } from "../src/scene/alert_toast";
import {
  LOCALIZATION_LOST_CODE,
  LocalizationGuardTracker,
  parseLocalizationGuard
} from "../src/state/localization_guard";

const NOW = new Date(2026, 11, 16, 3, 52, 30).getTime();

describe("parseLocalizationGuard", () => {
  it("принимает событие консоли и отбрасывает чужое", () => {
    expect(parseLocalizationGuard({ type: "localization_guard", state: "lost", reason: "odom", age_s: 12, ts_ms: 1 })).toEqual({
      lost: true,
      reason: "odom",
      ageS: 12
    });
    expect(parseLocalizationGuard({ type: "localization_guard", state: "alive", reason: "", age_s: 0 })?.lost).toBe(false);
    expect(parseLocalizationGuard({ type: "localization_guard", state: "maybe" })).toBeNull();
    expect(parseLocalizationGuard({ type: "robot_alert", state: "lost" })).toBeNull();
  });
});

describe("LocalizationGuardTracker", () => {
  it("карта была — молчим; потеряна — тревога с причиной и временем; повтор — тихо; вернулась — снята", () => {
    const tracker = new LocalizationGuardTracker();
    expect(tracker.apply({ lost: false, reason: "", ageS: 100 }, NOW)).toBeNull();
    const lost = tracker.apply({ lost: true, reason: "odom", ageS: 12 }, NOW);
    expect(lost).toEqual({
      code: LOCALIZATION_LOST_CODE,
      active: true,
      level: "error",
      args: { reason: "odom", since_ms: NOW - 12_000 },
      ts_ms: NOW
    });
    expect(alertText(lost!)).toBe("НЕТ КАРТЫ — нет одометрии · с 03:52:18");
    expect(tracker.apply({ lost: true, reason: "odom", ageS: 17 }, NOW + 5_000)).toBeNull();
    // Причина сменилась — тревога обновляется.
    expect(tracker.apply({ lost: true, reason: "localization_pose", ageS: 1 }, NOW + 6_000)?.active).toBe(true);
    const back = tracker.apply({ lost: false, reason: "", ageS: 0 }, NOW + 9_000);
    expect(back).toMatchObject({ code: LOCALIZATION_LOST_CODE, active: false, level: "info" });
  });

  it("разрыв связи: следующее событие поднимет тревогу заново", () => {
    const tracker = new LocalizationGuardTracker();
    tracker.apply({ lost: true, reason: "start", ageS: 3 }, NOW);
    tracker.reset();
    expect(tracker.apply({ lost: true, reason: "start", ageS: 8 }, NOW + 5_000)?.active).toBe(true);
  });

  it("незнакомая причина — кодом, без причины — «робот не знает, где он»", () => {
    expect(alertText({ code: LOCALIZATION_LOST_CODE, args: { reason: "unknown" } })).toBe("НЕТ КАРТЫ — unknown");
    expect(alertText({ code: LOCALIZATION_LOST_CODE, args: {} })).toBe("НЕТ КАРТЫ — робот не знает, где он");
  });

  // На плашке тревоги HUD помещается ~52 знака (консоль 16.12 02:41Z: длиннее — время срезалось «· с…»); с запасом — 48.
  it("плашка HUD: строка тревоги с причиной и временем — не длиннее 48 знаков", () => {
    for (const reason of ["start", "odom", "localization_pose"]) {
      const text = alertText({ code: LOCALIZATION_LOST_CODE, args: { reason, since_ms: NOW } });
      expect(text.length, text).toBeLessThanOrEqual(48);
    }
  });
});

describe("проводка main.ts", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const main = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");

  it("событие сторожа — в тот же тост и HUD, что тревоги робота; разрыв связи сбрасывает", () => {
    expect(main).toMatch(/const guard = parseLocalizationGuard\(event\);/);
    expect(main).toMatch(/const guardAlert = localizationGuard\.apply\(guard, Date\.now\(\)\);/);
    expect(main).toMatch(/alertToast\.ingest\(guardAlert\);\s*syncHudAlert\(\);/);
    expect(main).toMatch(/alertToast\.clear\(\);\s*localizationGuard\.reset\(\);/);
  });
});
