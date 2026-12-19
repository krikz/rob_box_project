// Страж шага цикла (issue #5672): исключение в шаге не останавливает цикл ввода.

import { describe, expect, it } from "vitest";
import { LOOP_FAULT_LOG_EVERY_MS, createLoopGuard } from "../src/diag/loop_guard";

function harness(): { guard: ReturnType<typeof createLoopGuard>; lines: string[]; clock: { ms: number } } {
  const lines: string[] = [];
  const clock = { ms: 1000 };
  const guard = createLoopGuard("руль и кнопки", {
    now: () => clock.ms,
    log: (line) => lines.push(line)
  });
  return { guard, lines, clock };
}

describe("loop guard", () => {
  it("runs a healthy step and reports nothing", () => {
    const { guard, lines } = harness();
    let ran = 0;

    expect(guard.run(() => (ran += 1))).toBe(true);

    expect(ran).toBe(1);
    expect(guard.faults).toBe(0);
    expect(guard.lastFault).toBeNull();
    expect(lines).toEqual([]);
  });

  it("a throwing step does not escape; the next step runs", () => {
    const { guard } = harness();
    let ran = 0;

    expect(() =>
      guard.run(() => {
        throw new Error("connection not open");
      })
    ).not.toThrow();
    expect(guard.run(() => (ran += 1))).toBe(true);

    expect(ran).toBe(1);
    expect(guard.faults).toBe(1);
    expect(guard.lastFault).toBe("connection not open");
  });

  it("logs the first fault at once, naming the step", () => {
    const { guard, lines } = harness();

    guard.run(() => {
      throw new Error("boom");
    });

    expect(lines).toEqual(["[quest] сбой в шаге «руль и кнопки»: boom (всего 1)"]);
  });

  it("a fault on every frame is logged once per interval, with the count it kept silent", () => {
    // Цикл идёт 90 раз в секунду: строка на каждый кадр утопила бы консоль и удалённую отладку.
    const { guard, lines, clock } = harness();
    const failing = (): void => {
      throw new Error("boom");
    };

    for (let frame = 0; frame < 90; frame += 1) {
      guard.run(failing);
      clock.ms += 11;
    }
    expect(lines).toHaveLength(1);

    clock.ms = 1000 + LOOP_FAULT_LOG_EVERY_MS;
    guard.run(failing);

    expect(lines).toHaveLength(2);
    expect(lines[1]).toBe("[quest] сбой в шаге «руль и кнопки»: boom (всего 91, без записи ещё 89)");
    expect(guard.faults).toBe(91);
  });

  it("keeps the text of a non-Error throw", () => {
    const { guard } = harness();

    guard.run(() => {
      throw "plain string"; // eslint-disable-line no-throw-literal
    });

    expect(guard.lastFault).toBe("plain string");
  });

  it("tells the fault counter about every fault, logged or not", () => {
    let counted = 0;
    const guard = createLoopGuard("луч указателя", { now: () => 1000, log: () => undefined, onFault: () => (counted += 1) });
    const failing = (): void => {
      throw new Error("boom");
    };

    for (let frame = 0; frame < 30; frame += 1) guard.run(failing);

    expect(counted).toBe(30);
  });

  it("a failure in the accounting itself does not escape either", () => {
    const guard = createLoopGuard("прицел цели", {
      log: () => {
        throw new Error("journal is full");
      },
      onFault: () => {
        throw new Error("counter fell over");
      }
    });

    expect(() =>
      guard.run(() => {
        throw new Error("boom");
      })
    ).not.toThrow();
    expect(guard.faults).toBe(1);
  });
});
