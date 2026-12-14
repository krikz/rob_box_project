// Смотрит ли оператор на мостик (issue #5718): правило и задержка ожидания.

import { describe, it, expect } from "vitest";
import { STANDBY_AFTER_MS, ViewerPresence, isWatching } from "../src/state/viewer_presence";

describe("смотрит ли оператор", () => {
  it("в сеансе XR решает видимость сеанса: снятый шлем — не смотрит, системное меню поверх сцены — смотрит", () => {
    expect(isWatching({ documentHidden: false, xr: "visible" })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "visible-blurred" })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "hidden" })).toBe(false);
  });

  it("в сеансе XR состояние плоской страницы не спрашиваем", () => {
    expect(isWatching({ documentHidden: true, xr: "visible" })).toBe(true);
    expect(isWatching({ documentHidden: false, xr: "hidden" })).toBe(false);
  });

  it("без сеанса XR решает вкладка: в фоне — не смотрит", () => {
    expect(isWatching({ documentHidden: false, xr: null })).toBe(true);
    expect(isWatching({ documentHidden: true, xr: null })).toBe(false);
  });
});

describe("ожидание", () => {
  const away = { documentHidden: false, xr: "hidden" } as const;
  const watching = { documentHidden: false, xr: "visible" } as const;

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
    expect(presence.update({ documentHidden: false, xr: null }, 20_500)).toBe(false);
  });
});
