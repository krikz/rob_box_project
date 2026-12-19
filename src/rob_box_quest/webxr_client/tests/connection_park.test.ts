// Шлем в ожидании отпускает связь с консолью и возвращает её, когда оператор вернулся (issue #6221).
//
// Спящий шлем держал сеанс консоли часами: сторож моста закрывал сеанс по заторможенным таймерам, страница входила
// заново раз в 30–60 с, а выкатка и замена консоли ждали 0 сеансов. Здесь — что связь отпускается штатно, сама не
// возвращается и возвращается сразу по `resume`.

import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { Connection, PARKED_INFO, RETURN_RETRY_MS, type ConnectionState } from "../src/wire/connection";
import { PARK_AFTER_STANDBY_MS, StandbyParking } from "../src/state/standby_parking";

/** Сокет, который не открывается: `fail()` закрывает его, как спящий Wi-Fi (1006); `closed` — как закрыли его мы. */
class DeadSocket {
  static made: DeadSocket[] = [];
  readyState = 0;
  closed: { code: number; reason: string } | null = null;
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
    this.closed = { code, reason };
    for (const fn of this.listeners["close"] ?? []) fn({ code, reason });
  }

  fail(): void {
    this.close(1006, "");
  }
}

interface Rig {
  conn: Connection;
  errors: string[];
  states: string[];
}

function rig(): Rig {
  const errors: string[] = [];
  const states: string[] = [];
  const conn = new Connection(
    {
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: true,
      pingIntervalMs: 100_000,
      WebSocketCtor: DeadSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    },
    {
      onError: (code, message) => errors.push(`${code} ${message}`),
      onStateChange: (state: ConnectionState, info?: string) => states.push(info ? `${state}:${info}` : state)
    }
  );
  return { conn, errors, states };
}

const lastSocket = (): DeadSocket => DeadSocket.made[DeadSocket.made.length - 1];

describe("Connection.park / resume (#6221)", () => {
  beforeEach(() => {
    vi.useFakeTimers();
    DeadSocket.made = [];
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  it("отпустить: сокет закрыт штатно, состояние «reconnecting» с пометкой, входа заново нет сколько угодно долго", async () => {
    const r = rig();
    r.conn.connect();
    const socket = lastSocket();

    expect(r.conn.park("оператор не смотрит")).toBe(true);

    expect(socket.closed).toEqual({ code: 1000, reason: "standby" });
    expect(r.conn.isParked()).toBe(true);
    expect(r.conn.getState()).toBe("reconnecting");
    expect(r.states.at(-1)).toBe(`reconnecting:${PARKED_INFO}`);
    expect(r.errors.at(-1)).toBe("PARKED оператор не смотрит: связь отпущена до возвращения оператора");
    await vi.advanceTimersByTimeAsync(10 * 60_000);
    expect(DeadSocket.made).toHaveLength(1);
    expect(r.conn.retryNow("сеть вернулась")).toBe(false); // попытки не назначено — ускорять нечего
    expect(r.conn.park("ещё раз")).toBe(false);
  });

  it("отпустить посреди паузы между попытками: назначенная попытка отменяется", async () => {
    const r = rig();
    r.conn.connect();
    lastSocket().fail(); // попытка через 1 с назначена
    expect(r.conn.park("оператор не смотрит")).toBe(true);

    await vi.advanceTimersByTimeAsync(60_000);
    expect(DeadSocket.made).toHaveLength(1);
  });

  it("вернуть: вход сейчас, без строки «попытка»; не вышло — следующая через RETURN_RETRY_MS, а не по растущей паузе", async () => {
    const r = rig();
    r.conn.connect();
    r.conn.park("оператор не смотрит");

    expect(r.conn.resume("оператор вернулся")).toBe(true);

    expect(DeadSocket.made).toHaveLength(2);
    expect(r.conn.isParked()).toBe(false);
    expect(r.errors.at(-1)).toBe("RESUME оператор вернулся: вход после ожидания");
    expect(r.errors.some((line) => line.startsWith("RECONNECT"))).toBe(false);
    lastSocket().fail();
    expect(r.errors.at(-1)).toContain(`next ${RETURN_RETRY_MS}ms`);
    expect(r.conn.resume("ещё раз")).toBe(false); // связь уже не отпущена
    r.conn.close();
  });

  it("до первого входа и после закрытия оператором отпускать нечего; закрытие снимает пометку", () => {
    const r = rig();
    expect(r.conn.park("рано")).toBe(false);

    r.conn.connect();
    r.conn.park("оператор не смотрит");
    r.conn.close();

    expect(r.conn.isParked()).toBe(false);
    expect(r.conn.resume("оператор вернулся")).toBe(false);
    expect(r.conn.park("поздно")).toBe(false);
    expect(DeadSocket.made).toHaveLength(1);
  });
});

describe("StandbyParking: когда отпускать связь (#6221)", () => {
  it("ожидание длится PARK_AFTER_STANDBY_MS — пора; раньше — нет", () => {
    const parking = new StandbyParking();
    expect(parking.update({ standby: true, armed: false }, 0)).toBe(false);
    expect(parking.update({ standby: true, armed: false }, PARK_AFTER_STANDBY_MS - 1)).toBe(false);
    expect(parking.update({ standby: true, armed: false }, PARK_AFTER_STANDBY_MS)).toBe(true);
  });

  it("оператор вернулся — отсчёт заново", () => {
    const parking = new StandbyParking();
    parking.update({ standby: true, armed: false }, 0);
    expect(parking.update({ standby: false, armed: false }, 15_000)).toBe(false);
    expect(parking.update({ standby: true, armed: false }, 16_000)).toBe(false);
    expect(parking.update({ standby: true, armed: false }, 16_000 + PARK_AFTER_STANDBY_MS)).toBe(true);
  });

  it("взведённый стик связь не отпускает; сняли взвод — отпускает без нового отсчёта", () => {
    const parking = new StandbyParking();
    parking.update({ standby: true, armed: true }, 0);
    expect(parking.update({ standby: true, armed: true }, PARK_AFTER_STANDBY_MS * 3)).toBe(false);
    expect(parking.update({ standby: true, armed: false }, PARK_AFTER_STANDBY_MS * 3 + 1)).toBe(true);
  });
});
