// Длинные задачи главного потока для строки журнала о плохом окне (#5977).

import { describe, expect, it } from "vitest";
import { watchLongTasks } from "../src/diag/long_tasks";

describe("watchLongTasks", () => {
  it("считает задачи и самую долгую за окно, потом с нуля", () => {
    let deliver: ((entries: Array<{ duration: number }>) => void) | null = null;
    const observed: string[] = [];
    const watch = watchLongTasks((callback) => {
      deliver = callback;
      return { observe: (options) => observed.push(options.type) };
    });
    expect(watch.supported).toBe(true);
    expect(observed).toEqual(["longtask"]);
    deliver!([{ duration: 62 }, { duration: 140 }]);
    deliver!([{ duration: 55 }]);
    expect(watch.take()).toEqual({ count: 3, maxMs: 140 });
    expect(watch.take()).toEqual({ count: 0, maxMs: 0 });
  });

  it("браузер без «longtask» — не поддерживается, счёт пустой", () => {
    const watch = watchLongTasks(() => ({
      observe: () => {
        throw new TypeError("type longtask is not supported");
      }
    }));
    expect(watch.supported).toBe(false);
    expect(watch.take()).toEqual({ count: 0, maxMs: 0 });
  });
});
