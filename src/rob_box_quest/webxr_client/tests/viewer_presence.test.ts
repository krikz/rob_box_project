// Смотрит ли оператор на мостик (issue #5718): правило и задержка ожидания.

import { describe, it, expect } from "vitest";
import {
  FLAT_IDLE_MS,
  FlatActivity,
  OPERATOR_INPUT_EVENTS,
  STANDBY_AFTER_MS,
  ViewerPresence,
  isWatching,
  standbyNote
} from "../src/state/viewer_presence";
import { PARK_AFTER_STANDBY_MS, StandbyParking } from "../src/state/standby_parking";

describe("смотрит ли оператор", () => {
  it("в сеансе XR решает видимость сеанса: снятый шлем — не смотрит, системное меню поверх сцены — смотрит", () => {
    expect(isWatching({ documentHidden: false, xr: "visible", flatIdle: false })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "visible-blurred", flatIdle: false })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "hidden", flatIdle: false })).toBe(false);
  });

  it("в сеансе XR состояние плоской страницы не спрашиваем", () => {
    expect(isWatching({ documentHidden: true, xr: "visible", flatIdle: false })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "hidden", flatIdle: false })).toBe(false);
  });

  it("без сеанса XR плоскую страницу давно не трогали — не смотрит, даже видимую (#6221)", () => {
    expect(isWatching({ documentHidden: false, xr: null, flatIdle: true })).toBe(false);
    expect(isWatching({ documentHidden: true, xr: null, flatIdle: true })).toBe(false);
  });

  it("в сеансе XR простой плоской страницы не спрашиваем: указка там — не DOM", () => {
    expect(isWatching({ documentHidden: false, xr: "visible", flatIdle: true })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "visible-blurred", flatIdle: true })).toBe(true);
  });

  it("без сеанса XR решает вкладка: в фоне — не смотрит", () => {
    expect(isWatching({ documentHidden: false, xr: null, flatIdle: false })).toBe(true);
    expect(isWatching({ documentHidden: true, xr: null, flatIdle: false })).toBe(false);
  });
});

describe("ожидание", () => {
  const away = { documentHidden: false, xr: "hidden", flatIdle: false } as const;
  const watching = { documentHidden: false, xr: "visible", flatIdle: false } as const;

  it("наступает через 15 секунд без взгляда, не раньше", () => {
    const presence = new ViewerPresence();
    expect(presence.update(away, 1_000)).toBe(false);
    expect(presence.update(away, 1_000 + STANDBY_AFTER_MS - 1)).toBe(false);
    expect(presence.update(away, 1_000 + STANDBY_AFTER_MS)).toBe(true);
    expect(presence.isStandby()).toBe(true);
  });

  it("шлем приподняли на десять секунд и вернули — потоки не дёргаются", () => {
    const presence = new ViewerPresence();
    presence.update(away, 0);
    expect(presence.update(away, 10_000)).toBe(false);
    expect(presence.update(watching, 10_500)).toBe(false);
    // Новый уход отсчитывается заново, а не от первого.
    expect(presence.update(away, 11_000)).toBe(false);
    expect(presence.update(away, 11_000 + STANDBY_AFTER_MS - 1)).toBe(false);
    expect(presence.update(away, 11_000 + STANDBY_AFTER_MS)).toBe(true);
  });

  it("кончается сразу, как оператор вернулся", () => {
    const presence = new ViewerPresence();
    presence.update(away, 0);
    expect(presence.update(away, 60_000)).toBe(true);
    expect(presence.update(watching, 60_001)).toBe(false);
    expect(presence.isStandby()).toBe(false);
  });

  it("сеанс XR кончился при видимой вкладке — оператор смотрит плоскую страницу, ожидания нет", () => {
    const presence = new ViewerPresence();
    presence.update(away, 0);
    presence.update(away, 20_000);
    expect(presence.update({ documentHidden: false, xr: null, flatIdle: false }, 20_500)).toBe(false);
  });
});

describe("плоскую страницу давно не трогали (#6221)", () => {
  it("простой наступает через FLAT_IDLE_MS (5 мин) без указки и клавиш, не раньше; указка — отсчёт заново", () => {
    expect(FLAT_IDLE_MS).toBe(5 * 60_000);
    const activity = new FlatActivity(0);
    const flat = { xr: null, armed: false } as const;
    expect(activity.update(flat, FLAT_IDLE_MS - 1)).toBe(false);
    expect(activity.update(flat, FLAT_IDLE_MS)).toBe(true);
    activity.touch(FLAT_IDLE_MS + 1_000);
    expect(activity.update(flat, FLAT_IDLE_MS + 1_000)).toBe(false);
    expect(activity.update(flat, 2 * FLAT_IDLE_MS + 999)).toBe(false);
    expect(activity.update(flat, 2 * FLAT_IDLE_MS + 1_000)).toBe(true);
  });

  it("сцена XR на глазах и взведённый стик — оператор здесь; снятый шлем в XR — нет", () => {
    const activity = new FlatActivity(0);
    expect(activity.update({ xr: "visible", armed: false }, 10 * 60_000)).toBe(false);
    expect(activity.update({ xr: "visible-blurred", armed: false }, 20 * 60_000)).toBe(false);
    expect(activity.update({ xr: null, armed: true }, 30 * 60_000)).toBe(false);
    // Шлем сняли в XR в 30 мин: дальше отсчёт идёт от этой минуты.
    expect(activity.update({ xr: "hidden", armed: false }, 30 * 60_000 + FLAT_IDLE_MS - 1)).toBe(false);
    expect(activity.update({ xr: null, armed: false }, 30 * 60_000 + FLAT_IDLE_MS)).toBe(true);
  });

  it("запоздалое событие указки время назад не отводит", () => {
    const activity = new FlatActivity(10_000);
    activity.touch(5_000);
    expect(activity.update({ xr: null, armed: false }, 10_000 + FLAT_IDLE_MS - 1)).toBe(false);
    expect(activity.update({ xr: null, armed: false }, 10_000 + FLAT_IDLE_MS)).toBe(true);
  });

  it("указку и клавиши слушаем: pointer*, keydown, wheel, touchstart", () => {
    expect([...OPERATOR_INPUT_EVENTS]).toEqual(["pointerdown", "pointermove", "keydown", "wheel", "touchstart"]);
  });

  it("строка журнала называет причину ожидания", () => {
    expect(standbyNote({ documentHidden: false, xr: null, flatIdle: true })).toBe(
      "ожидание: плоскую страницу не трогали 5 мин — потоки сняты"
    );
    expect(standbyNote({ documentHidden: true, xr: null, flatIdle: true })).toBe(
      "ожидание: оператор не смотрит 15 с — потоки сняты"
    );
    expect(standbyNote({ documentHidden: false, xr: "hidden", flatIdle: true })).toBe(
      "ожидание: оператор не смотрит 15 с — потоки сняты"
    );
  });

  it("случай 18.12.2026: спящий шлем с «видимой» плоской страницей отпускает связь через 5 мин 35 с", () => {
    const activity = new FlatActivity(0); // последнее касание указкой
    const presence = new ViewerPresence();
    const parking = new StandbyParking();
    let parkedAtMs: number | null = null;
    for (let nowMs = 0; nowMs <= 10 * 60_000 && parkedAtMs === null; nowMs += 1_000) {
      const signals = { documentHidden: false, xr: null, flatIdle: activity.update({ xr: null, armed: false }, nowMs) };
      const standby = presence.update(signals, nowMs);
      if (parking.update({ standby, armed: false }, nowMs)) parkedAtMs = nowMs;
    }
    expect(parkedAtMs).toBe(FLAT_IDLE_MS + STANDBY_AFTER_MS + PARK_AFTER_STANDBY_MS);
  });
});
