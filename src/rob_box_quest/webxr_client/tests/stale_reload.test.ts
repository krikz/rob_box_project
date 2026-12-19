// Устаревшая страница перезагружается сама, пока оператор не смотрит (issue #5735).
//
// Владелец, 14.12.2026: «пусть перегрузится при обновлении». Страница в шлеме живёт сутками и без этого получала
// правки только после перезагрузки руками. Перезагрузка необратима и стоит оператору ввода PIN, поэтому здесь
// закреплено, когда она происходит и когда — ни в коем случае.

import { describe, expect, it } from "vitest";

import { readBuildFromHtml } from "../src/diag/page_build";
import { simPageHtml } from "../src/dev/sim_entry";
import {
  PARKED_CHECK_MS,
  RELOAD_MARK_KEY,
  RELOAD_RETRY_MS,
  StaleReloader,
  shouldReload,
  type ParkedSignals,
  type ReloadSignals
} from "../src/state/stale_reload";

const PAGE = "aaaaaaaaaaaa";
const CONSOLE = "bbbbbbbbbbbb";

/** Всё сошлось: страница устарела, шлем лежит, связь есть, стик не взведён. */
const ready = (over: Partial<ReloadSignals> = {}): ReloadSignals => ({
  stale: true,
  standby: true,
  connected: true,
  armed: false,
  pageBuild: PAGE,
  consoleBuild: CONSOLE,
  ...over
});

const pageNaming = (build: string | null): string => simPageHtml(build);

describe("когда страница перезагружается", () => {
  it("устарела, оператор не смотрит, связь есть, стик не взведён — пора", () => {
    expect(shouldReload(ready(), null)).toBe(true);
  });

  it("надетый шлем страницу не перезагружает", () => {
    expect(shouldReload(ready({ standby: false }), null)).toBe(false);
  });

  it("не устарела — незачем", () => {
    expect(shouldReload(ready({ stale: false }), null)).toBe(false);
  });

  it("без связи с консолью — нет: новую страницу отдать некому", () => {
    expect(shouldReload(ready({ connected: false }), null)).toBe(false);
  });

  it("взведённый стик — нет", () => {
    expect(shouldReload(ready({ armed: true }), null)).toBe(false);
  });

  it("одна из сборок неизвестна — нет", () => {
    expect(shouldReload(ready({ pageBuild: null }), null)).toBe(false);
    expect(shouldReload(ready({ consoleBuild: null }), null)).toBe(false);
  });

  it("на эту сборку консоли уже перезагружалась — второй раз нет; на другую — да", () => {
    expect(shouldReload(ready(), CONSOLE)).toBe(false);
    expect(shouldReload(ready(), "cccccccccccc")).toBe(true);
  });
});

describe("сборка в тексте страницы, которую отдаёт консоль", () => {
  it("читается из мета-тега — того же, что пишет vite", () => {
    expect(readBuildFromHtml('<head>\n    <meta name="rob-box-build" content="f4b1b6e6a675" />\n  </head>')).toBe(
      "f4b1b6e6a675"
    );
    expect(readBuildFromHtml(pageNaming(CONSOLE))).toBe(CONSOLE);
  });

  it("тега нет, в нём не имя, это вообще не страница — null", () => {
    expect(readBuildFromHtml("<html><head></head></html>")).toBeNull();
    expect(readBuildFromHtml('<meta name="rob-box-build" content="a b <script>" />')).toBeNull();
    expect(readBuildFromHtml("502 Bad Gateway")).toBeNull();
    expect(readBuildFromHtml(pageNaming(null))).toBeNull();
  });
});

interface Rig {
  reloader: StaleReloader;
  /** Что произошло, по порядку: запросы страницы, записи журнала, запись журнала на диск, перезагрузка. */
  log: string[];
  store: Map<string, string>;
  notes(): string[];
}

function rig(
  fetchPage: () => Promise<string | null>,
  options: { storage?: "ok" | "none" | "broken"; reloadedFor?: string } = {}
): Rig {
  const log: string[] = [];
  const store = new Map<string, string>();
  if (options.reloadedFor !== undefined) store.set(RELOAD_MARK_KEY, options.reloadedFor);
  const storage =
    options.storage === "none"
      ? null
      : options.storage === "broken"
        ? {
            getItem: (): string | null => {
              throw new Error("storage denied");
            },
            setItem: (): void => {
              throw new Error("storage denied");
            }
          }
        : {
            getItem: (key: string): string | null => store.get(key) ?? null,
            setItem: (key: string, value: string): void => {
              store.set(key, value);
              log.push(`mark ${value}`);
            }
          };
  const reloader = new StaleReloader({
    fetchPage: async () => {
      log.push("fetch");
      return fetchPage();
    },
    reload: () => log.push("reload"),
    storage,
    note: (text) => log.push(`note ${text}`),
    flushJournal: () => log.push("flush")
  });
  return { reloader, log, store, notes: () => log.filter((line) => line.startsWith("note ")) };
}

describe("проверка консоли и перезагрузка", () => {
  it("сверять нечего — ни запроса, ни записи", async () => {
    const r = rig(async () => pageNaming(CONSOLE));

    expect(await r.reloader.consider(() => ready({ standby: false }), 0)).toBeNull();

    expect(r.log).toEqual([]);
  });

  it("консоль отдаёт названную сборку — отметка, запись в журнал, журнал на диск, перезагрузка; именно в этом порядке", async () => {
    const r = rig(async () => pageNaming(CONSOLE));

    expect(await r.reloader.consider(() => ready(), 0)).toBe("reloaded");

    expect(r.log).toEqual([
      "fetch",
      `mark ${CONSOLE}`,
      `note страница перезагружается: оператор не смотрит, консоль отдаёт сборку ${CONSOLE} (открыта ${PAGE})`,
      "flush",
      "reload"
    ]);
    expect(r.store.get(RELOAD_MARK_KEY)).toBe(CONSOLE);
  });

  it("консоль не ответила — перезагрузки нет: в шлеме осталась бы страница ошибки браузера", async () => {
    for (const fetchPage of [
      async (): Promise<string | null> => null,
      async (): Promise<string | null> => {
        throw new TypeError("Failed to fetch");
      }
    ]) {
      const r = rig(fetchPage);

      expect(await r.reloader.consider(() => ready(), 0)).toBe("unreachable");

      expect(r.log).not.toContain("reload");
      expect(r.store.has(RELOAD_MARK_KEY)).toBe(false);
      expect(r.notes()).toEqual(["note перезагрузка отложена: консоль не отдала страницу"]);
    }
  });

  it("консоль отдаёт прежнюю, третью или безымянную страницу — перезагрузки нет", async () => {
    for (const served of [PAGE, "cccccccccccc", null]) {
      const r = rig(async () => pageNaming(served));

      expect(await r.reloader.consider(() => ready(), 0)).toBe("not_served_yet");

      expect(r.log).not.toContain("reload");
      expect(r.store.has(RELOAD_MARK_KEY)).toBe(false);
      expect(r.notes()).toEqual([
        `note перезагрузка отложена: консоль называет сборку ${CONSOLE}, а отдаёт ${served ?? "без имени"}`
      ]);
    }
  });

  it("после отказа консоль спрашивают не чаще раза в полминуты, а одна причина пишется один раз", async () => {
    let served: string | null = null;
    const r = rig(async () => (served === null ? null : pageNaming(served)));

    expect(await r.reloader.consider(() => ready(), 1_000)).toBe("unreachable");
    expect(await r.reloader.consider(() => ready(), 2_000)).toBeNull();
    expect(await r.reloader.consider(() => ready(), 1_000 + RELOAD_RETRY_MS - 1)).toBeNull();
    expect(r.log.filter((line) => line === "fetch")).toHaveLength(1);

    expect(await r.reloader.consider(() => ready(), 1_000 + RELOAD_RETRY_MS)).toBe("unreachable");
    expect(r.log.filter((line) => line === "fetch")).toHaveLength(2);
    expect(r.notes()).toHaveLength(1);

    // Консоль поднялась — следующая проверка перезагружает.
    served = CONSOLE;
    expect(await r.reloader.consider(() => ready(), 1_000 + 2 * RELOAD_RETRY_MS)).toBe("reloaded");
    expect(r.log.filter((line) => line === "reload")).toHaveLength(1);
  });

  it("оператор надел шлем, пока шёл запрос, — перезагрузки нет", async () => {
    let signals = ready();
    const r = rig(async () => {
      signals = ready({ standby: false });
      return pageNaming(CONSOLE);
    });

    expect(await r.reloader.consider(() => signals, 0)).toBe("operator_returned");

    expect(r.log).toEqual(["fetch"]);
    expect(r.store.has(RELOAD_MARK_KEY)).toBe(false);
  });

  it("стик взвели или связь пропала, пока шёл запрос, — перезагрузки нет", async () => {
    for (const change of [{ armed: true }, { connected: false }, { stale: false }]) {
      let signals = ready();
      const r = rig(async () => {
        signals = ready(change);
        return pageNaming(CONSOLE);
      });

      expect(await r.reloader.consider(() => signals, 0)).toBe("operator_returned");
      expect(r.log).toEqual(["fetch"]);
    }
  });

  it("консоль сменили ещё раз, пока шёл запрос, — на проверенную сборку не перезагружаемся", async () => {
    let signals = ready();
    const r = rig(async () => {
      signals = ready({ consoleBuild: "cccccccccccc" });
      return pageNaming(CONSOLE);
    });

    expect(await r.reloader.consider(() => signals, 0)).toBe("operator_returned");
    expect(r.log).toEqual(["fetch"]);
  });

  it("пока идёт запрос, второй не начинается", async () => {
    let release: (html: string) => void = () => undefined;
    const r = rig(() => new Promise<string>((resolve) => (release = resolve)));

    const first = r.reloader.consider(() => ready(), 0);
    expect(await r.reloader.consider(() => ready(), 10)).toBeNull();
    release(pageNaming(CONSOLE));

    expect(await first).toBe("reloaded");
    expect(r.log.filter((line) => line === "fetch")).toHaveLength(1);
    expect(r.log.filter((line) => line === "reload")).toHaveLength(1);
  });

  it("на эту сборку вкладка уже перезагружалась, а страница осталась прежней — по кругу не ходим, запись одна", async () => {
    const r = rig(async () => pageNaming(CONSOLE), { reloadedFor: CONSOLE });

    expect(await r.reloader.consider(() => ready(), 0)).toBeNull();
    expect(await r.reloader.consider(() => ready(), 60_000)).toBeNull();

    expect(r.log).toEqual([
      `note перезагрузка на сборку ${CONSOLE} уже была, страница осталась ${PAGE}: больше не перезагружаюсь`
    ]);
  });

  it("консоль сменили после прошлой перезагрузки — на новую сборку перезагружается снова", async () => {
    const r = rig(async () => pageNaming(CONSOLE), { reloadedFor: "000000000000" });

    expect(await r.reloader.consider(() => ready(), 0)).toBe("reloaded");
    expect(r.store.get(RELOAD_MARK_KEY)).toBe(CONSOLE);
  });

  it("хранилища вкладки нет или оно отказывает — перезагрузка всё равно одна и состоится", async () => {
    for (const storage of ["none", "broken"] as const) {
      const r = rig(async () => pageNaming(CONSOLE), { storage });

      expect(await r.reloader.consider(() => ready(), 0)).toBe("reloaded");
      expect(r.log.filter((line) => line === "reload")).toHaveLength(1);
      expect(r.reloader.reloadedFor()).toBeNull();
    }
  });
});

describe("связь отпущена в ожидании (#6221): консоль спрашивается без WELCOME", () => {
  const parked = (over: Partial<ParkedSignals> = {}): ParkedSignals => ({
    standby: true,
    armed: false,
    pageBuild: PAGE,
    ...over
  });

  it("консоль отдаёт другую сборку — отметка, запись, журнал на диск, перезагрузка", async () => {
    const r = rig(async () => pageNaming(CONSOLE));

    expect(await r.reloader.considerParked(() => parked(), 0)).toBe("reloaded");

    expect(r.log).toEqual([
      "fetch",
      `mark ${CONSOLE}`,
      `note страница перезагружается: связь отпущена в ожидании, консоль отдаёт сборку ${CONSOLE} (открыта ${PAGE})`,
      "flush",
      "reload"
    ]);
  });

  it("та же сборка — ничего; следующий вопрос — через PARKED_CHECK_MS", async () => {
    const r = rig(async () => pageNaming(PAGE));

    expect(await r.reloader.considerParked(() => parked(), 0)).toBeNull();
    expect(await r.reloader.considerParked(() => parked(), PARKED_CHECK_MS - 1)).toBeNull();
    expect(await r.reloader.considerParked(() => parked(), PARKED_CHECK_MS)).toBeNull();

    expect(r.log).toEqual(["fetch", "fetch"]);
  });

  it("консоль не ответила или отдала не страницу — без перезагрузки и без записи (её как раз меняют)", async () => {
    for (const answer of [null, "502 Bad Gateway"]) {
      const r = rig(async () => answer);

      expect(await r.reloader.considerParked(() => parked(), 0)).toBe(answer === null ? "unreachable" : null);
      expect(r.log).toEqual(["fetch"]);
    }
  });

  it("оператор смотрит, стик взведён, сборка страницы неизвестна — не спрашивает", async () => {
    const r = rig(async () => pageNaming(CONSOLE));

    expect(await r.reloader.considerParked(() => parked({ standby: false }), 0)).toBeNull();
    expect(await r.reloader.considerParked(() => parked({ armed: true }), 0)).toBeNull();
    expect(await r.reloader.considerParked(() => parked({ pageBuild: null }), 0)).toBeNull();
    expect(r.log).toEqual([]);
  });

  it("пока шёл запрос, оператор вернулся — перезагрузки нет", async () => {
    let watching = false;
    const r = rig(async () => {
      watching = true;
      return pageNaming(CONSOLE);
    });

    expect(await r.reloader.considerParked(() => parked({ standby: !watching }), 0)).toBe("operator_returned");
    expect(r.log).toEqual(["fetch"]);
  });

  it("на эту сборку уже перезагружалась — по кругу не ходит", async () => {
    const r = rig(async () => pageNaming(CONSOLE), { reloadedFor: CONSOLE });

    expect(await r.reloader.considerParked(() => parked(), 0)).toBeNull();
    expect(r.log.filter((line) => line === "reload")).toHaveLength(0);
    expect(r.notes()).toEqual([
      `note перезагрузка на сборку ${CONSOLE} уже была, страница осталась ${PAGE}: больше не перезагружаюсь`
    ]);
  });
});
