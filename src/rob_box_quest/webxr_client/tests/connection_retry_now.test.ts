// Вход заново сразу, когда оператор вернулся к шлему или вернулась сеть (#6086): не ждать паузы до 30 с.

import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { Connection, RETURN_RETRY_MS, RETURN_RETRY_WINDOW_MS } from "../src/wire/connection";

/** Сокет, который никогда не открывается: `fail()` закрывает его, как спящий Wi-Fi шлема (код 1006). */
class DeadSocket {
  static made: DeadSocket[] = [];
  readyState = 0;
  private listeners: Record<string, Array<(ev: unknown) => void>> = {};

  constructor() {
    DeadSocket.made.push(this);
  }

  addEventListener(name: string, fn: (ev: unknown) => void): void {
    (this.listeners[name] ??= []).push(fn);
  }

  removeEventListener(name: string, fn: (ev: unknown) => void): void {
    this.listeners[name] = (this.listeners[name] ?? []).filter((f) => f !== fn);
  }

  send(): void {}

  close(code = 1000, reason = ""): void {
    if (this.readyState === 3) return;
    this.readyState = 3;
    for (const fn of this.listeners["close"] ?? []) fn({ code, reason });
  }

  fail(): void {
    this.close(1006, "");
  }
}

function makeConnection(errors: string[]): Connection {
  return new Connection(
    {
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: true,
      pingIntervalMs: 100_000,
      WebSocketCtor: DeadSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    },
    { onError: (code, message) => errors.push(`${code} ${message}`) }
  );
}

const lastSocket = (): DeadSocket => DeadSocket.made[DeadSocket.made.length - 1];

describe("Connection.retryNow (#6086)", () => {
  beforeEach(() => {
    vi.useFakeTimers();
    DeadSocket.made = [];
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  it("после шести падений пауза 30 с — «вернулся» входит сразу, а следующая пауза снова короткая", async () => {
    const errors: string[] = [];
    const conn = makeConnection(errors);
    expect(conn.retryNow("оператор вернулся")).toBe(false); // первая попытка ещё идёт — нечего ускорять
    conn.connect();
    for (const pauseMs of [1000, 2000, 4000, 8000, 16000]) {
      lastSocket().fail();
      expect(errors.at(-1)).toContain(`next ${pauseMs}ms`);
      await vi.advanceTimersByTimeAsync(pauseMs);
    }
    lastSocket().fail();
    expect(errors.at(-1)).toContain("next 30000ms");
    const before = DeadSocket.made.length;

    expect(conn.retryNow("оператор вернулся")).toBe(true);
    expect(DeadSocket.made.length).toBe(before + 1); // сокет открыт сразу, без паузы
    expect(conn.getState()).toBe("reconnecting");
    expect(errors.at(-1)).toBe("RECONNECT оператор вернулся: вход сейчас, без паузы (была попытка 6)");
    expect(conn.retryNow("сеть вернулась")).toBe(false); // попытка уже идёт — второй сокет не открываем

    lastSocket().fail();
    expect(errors.at(-1)).toContain("next 2000ms");
    // Отменённая пауза в 30 с лишнего сокета не открывает.
    await vi.advanceTimersByTimeAsync(1999);
    expect(DeadSocket.made.length).toBe(before + 1);
    await vi.advanceTimersByTimeAsync(1);
    expect(DeadSocket.made.length).toBe(before + 2);
    conn.close();
  });

  it("минуту после возвращения пауза не растёт: разбуженный шлем поднимает Wi-Fi не сразу (сеанс 17.12)", async () => {
    const errors: string[] = [];
    const conn = makeConnection(errors);
    conn.connect();
    for (const pauseMs of [1000, 2000, 4000, 8000, 16000]) {
      lastSocket().fail();
      await vi.advanceTimersByTimeAsync(pauseMs);
    }
    lastSocket().fail();
    expect(errors.at(-1)).toContain("next 30000ms");

    expect(conn.retryNow("оператор вернулся")).toBe(true);
    // Сети ещё нет: попытки падают сразу, а следующая каждый раз — через RETURN_RETRY_MS, а не 4, 8, 16, 30 с.
    let elapsed = 0;
    while (elapsed + RETURN_RETRY_MS < RETURN_RETRY_WINDOW_MS) {
      lastSocket().fail();
      expect(errors.at(-1)).toContain(`next ${RETURN_RETRY_MS}ms`);
      await vi.advanceTimersByTimeAsync(RETURN_RETRY_MS);
      elapsed += RETURN_RETRY_MS;
    }
    // Минута прошла — паузы снова растут, как без возвращения.
    await vi.advanceTimersByTimeAsync(RETURN_RETRY_WINDOW_MS - elapsed);
    lastSocket().fail();
    expect(errors.at(-1)).toContain("next 30000ms");
    conn.close();
  });

  it("закрытое оператором соединение не оживает", () => {
    const errors: string[] = [];
    const conn = makeConnection(errors);
    conn.connect();
    lastSocket().fail();
    conn.close();
    expect(conn.retryNow("сеть вернулась")).toBe(false);
    expect(conn.getState()).toBe("closed");
  });
});

describe("проводка (#6086)", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const main = readFileSync(join(here, "../src/main.ts"), "utf8");

  it("выход из ожидания и событие online — вход сразу", () => {
    // #6221: связь, отпущенная в ожидании, возвращается resume; оборвавшаяся сама — retryNow, как раньше.
    expect(main).toContain('if (!standby && !conn?.resume("оператор вернулся")) conn?.retryNow("оператор вернулся");');
    expect(main).toContain('conn?.retryNow("сеть вернулась");');
    expect(main).toContain('window.addEventListener("online", onOnline);');
    expect(main).toContain('window.removeEventListener("online", onOnline);');
  });
});
