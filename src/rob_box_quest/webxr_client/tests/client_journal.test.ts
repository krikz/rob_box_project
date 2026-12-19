// «Чёрный ящик» страницы (issue #5672): журнал событий клиента, переживающий перезагрузку.

import { describe, expect, it } from "vitest";
import {
  JOURNAL_BATCH,
  JOURNAL_MAX_ENTRIES,
  JOURNAL_MAX_TEXT,
  JOURNAL_REPEAT_SAVE_MS,
  JOURNAL_STORAGE_KEY,
  createClientJournal,
  journalLine,
  journalText,
  type JournalStorage
} from "../src/diag/client_journal";

class MemoryStorage implements JournalStorage {
  values = new Map<string, string>();
  writes = 0;
  failWrites = false;

  getItem(key: string): string | null {
    return this.values.get(key) ?? null;
  }

  setItem(key: string, value: string): void {
    if (this.failWrites) throw new Error("QuotaExceededError");
    this.writes += 1;
    this.values.set(key, value);
  }
}

/** 13.12.2026 11:04:36.000Z — закрытие сеанса владельца сторожем. */
const T0 = Date.UTC(2026, 11, 13, 11, 4, 36);

function clock(start = T0): { now: () => number; advance: (ms: number) => void } {
  let current = start;
  return { now: () => current, advance: (ms) => (current += ms) };
}

describe("journal line", () => {
  it("is time, page load number and text; repeats are counted at the end", () => {
    expect(journalLine({ t: T0 + 912, b: 3, s: "связь: reconnecting" })).toBe(
      "2026-12-13T11:04:36.912Z b3 связь: reconnecting"
    );
    expect(journalLine({ t: T0, b: 3, s: "сбой в шаге «руль и кнопки»: boom", n: 90 })).toBe(
      "2026-12-13T11:04:36.000Z b3 сбой в шаге «руль и кнопки»: boom ×90"
    );
  });

  it("text is flattened to one line and cut to the limit", () => {
    expect(journalText("  TypeError: x is undefined\n    at foo (main.js:1:2)\r\n\tat bar  ")).toBe(
      "TypeError: x is undefined at foo (main.js:1:2) at bar"
    );
    const long = journalText("я".repeat(JOURNAL_MAX_TEXT + 50));
    expect(long).toHaveLength(JOURNAL_MAX_TEXT);
    expect(long.endsWith("…")).toBe(true);
    expect(journalText(" \n ")).toBe("");
  });
});

describe("client journal: what the server gets", () => {
  it("entries are handed over in order, once", () => {
    const { now, advance } = clock();
    const journal = createClientJournal({ storage: new MemoryStorage(), now });
    journal.note("связь: connected");
    advance(1500);
    journal.note("связь: reconnecting — socket closed: watchdog");

    const batch = journal.takeBatch();

    expect(batch?.lines).toEqual([
      "2026-12-13T11:04:36.000Z b1 связь: connected",
      "2026-12-13T11:04:37.500Z b1 связь: reconnecting — socket closed: watchdog"
    ]);
    journal.confirm(batch!.through);
    expect(journal.takeBatch()).toBeNull();
  });

  it("a batch that did not reach the socket is offered again", () => {
    const journal = createClientJournal({ storage: new MemoryStorage(), now: clock().now });
    journal.note("ошибка: boom");

    const first = journal.takeBatch();
    const second = journal.takeBatch(); // связи не было — confirm не вызывали

    expect(second).toEqual(first);
  });

  it("a long backlog goes out in batches", () => {
    const journal = createClientJournal({ storage: new MemoryStorage(), now: clock().now });
    for (let index = 0; index < JOURNAL_BATCH + 5; index += 1) journal.note(`событие ${index}`);

    const first = journal.takeBatch();
    expect(first?.lines).toHaveLength(JOURNAL_BATCH);
    journal.confirm(first!.through);
    const second = journal.takeBatch();

    expect(second?.lines).toHaveLength(5);
    expect(second?.lines[0]).toContain(`событие ${JOURNAL_BATCH}`);
  });

  it("empty text is not an entry", () => {
    const journal = createClientJournal({ storage: new MemoryStorage(), now: clock().now });
    journal.note("  \n ");
    expect(journal.takeBatch()).toBeNull();
  });
});

describe("client journal: survives a page reload", () => {
  it("entries the old page could not send come from the new one, with the old page number", () => {
    // Случай 13.12: сеанс закрыт, страница не вошла заново, оператор её перезагрузил.
    const storage = new MemoryStorage();
    const { now, advance } = clock();
    const oldPage = createClientJournal({ storage, now });
    oldPage.note("связь: connected");
    const sent = oldPage.takeBatch();
    oldPage.confirm(sent!.through);
    advance(152_000);
    oldPage.note("связь: reconnecting — socket closed: watchdog (attempt 1, next 1000ms)");
    advance(1800);
    oldPage.note("связь: reconnecting — socket not open in 10000 ms (attempt 2, next 2000ms)");

    advance(60_000);
    const newPage = createClientJournal({ storage, now });
    newPage.note("страница открыта");

    expect(newPage.boot).toBe(2);
    expect(newPage.takeBatch()?.lines).toEqual([
      "2026-12-13T11:07:08.000Z b1 связь: reconnecting — socket closed: watchdog (attempt 1, next 1000ms)",
      "2026-12-13T11:07:09.800Z b1 связь: reconnecting — socket not open in 10000 ms (attempt 2, next 2000ms)",
      "2026-12-13T11:08:09.800Z b2 страница открыта"
    ]);
  });

  it("what was confirmed before the reload is not sent again", () => {
    const storage = new MemoryStorage();
    const oldPage = createClientJournal({ storage, now: clock().now });
    oldPage.note("связь: connected");
    oldPage.confirm(oldPage.takeBatch()!.through);

    const newPage = createClientJournal({ storage, now: clock().now });

    expect(newPage.takeBatch()).toBeNull();
  });

  it("a broken or foreign value in storage starts an empty journal", () => {
    const storage = new MemoryStorage();
    storage.values.set(JOURNAL_STORAGE_KEY, "{не json");
    const journal = createClientJournal({ storage, now: clock().now });
    journal.note("страница открыта");

    expect(journal.boot).toBe(1);
    expect(journal.takeBatch()?.lines).toEqual(["2026-12-13T11:04:36.000Z b1 страница открыта"]);

    storage.values.set(JOURNAL_STORAGE_KEY, JSON.stringify({ boot: 7, entries: [{ i: "x" }, null, 5] }));
    const next = createClientJournal({ storage, now: clock().now });
    expect(next.boot).toBe(8);
    expect(next.takeBatch()).toBeNull();
  });
});

describe("client journal: a fault on every frame does not flood it", () => {
  it("identical entries in a row fold into one with a counter", () => {
    const { now, advance } = clock();
    const journal = createClientJournal({ storage: new MemoryStorage(), now });
    for (let frame = 0; frame < 90; frame += 1) {
      journal.note("сбой в шаге «руль и кнопки»: boom");
      advance(11);
    }
    journal.note("связь: connected");

    expect(journal.takeBatch()?.lines).toEqual([
      "2026-12-13T11:04:36.000Z b1 сбой в шаге «руль и кнопки»: boom ×90",
      "2026-12-13T11:04:36.990Z b1 связь: connected"
    ]);
  });

  it("a repeat after the entry was sent starts a new entry — the server sees that it goes on", () => {
    const journal = createClientJournal({ storage: new MemoryStorage(), now: clock().now });
    journal.note("ошибка: boom");
    journal.confirm(journal.takeBatch()!.through);

    journal.note("ошибка: boom");
    journal.note("ошибка: boom");

    expect(journal.takeBatch()?.lines).toEqual(["2026-12-13T11:04:36.000Z b1 ошибка: boom ×2"]);
  });

  it("the repeat counter is written to storage at most once a second, and on flush", () => {
    const storage = new MemoryStorage();
    const { now, advance } = clock();
    const journal = createClientJournal({ storage, now });
    journal.note("ошибка: boom");
    const writesAfterFirst = storage.writes;

    for (let frame = 0; frame < 50; frame += 1) {
      advance(11);
      journal.note("ошибка: boom");
    }
    expect(storage.writes).toBe(writesAfterFirst);

    advance(JOURNAL_REPEAT_SAVE_MS);
    journal.note("ошибка: boom");
    expect(storage.writes).toBe(writesAfterFirst + 1);

    journal.note("ошибка: boom");
    journal.flush();
    expect(storage.writes).toBe(writesAfterFirst + 2);
    expect(createClientJournal({ storage, now }).takeBatch()?.lines[0]).toContain("ошибка: boom ×53");
  });
});

describe("client journal: bounded", () => {
  it("keeps the newest entries and tells the server how many unsent ones were pushed out", () => {
    const journal = createClientJournal({ storage: new MemoryStorage(), now: clock().now });
    for (let index = 0; index < JOURNAL_MAX_ENTRIES + 7; index += 1) journal.note(`событие ${index}`);

    const batch = journal.takeBatch();

    expect(batch?.lines[0]).toBe("2026-12-13T11:04:36.000Z b1 журнал: вытеснено неотправленных записей: 7");
    expect(batch?.lines[1]).toContain("событие 7");
    journal.confirm(batch!.through);
    expect(journal.takeBatch()?.lines[0]).not.toContain("вытеснено");
  });

  it("works in memory when there is no storage or it refuses writes", () => {
    const none = createClientJournal({ storage: null, now: clock().now });
    none.note("страница открыта");
    expect(none.takeBatch()?.lines).toHaveLength(1);

    const storage = new MemoryStorage();
    storage.failWrites = true;
    const refused = createClientJournal({ storage, now: clock().now });
    expect(() => refused.note("страница открыта")).not.toThrow();
    expect(refused.takeBatch()?.lines).toHaveLength(1);
  });
});
