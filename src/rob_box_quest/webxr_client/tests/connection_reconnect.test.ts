// Переподключение: один сокет и одна пауза на один разрыв (issue #5579).
//
// 12.12.2026, вход в консоль робота в 17:54Z: после заминки сети на 0,8 с
// клиент назначил переподключение, но сокет не закрыл. Сервер закрыл его
// своим сторожем, запоздалое `close` назначило второе переподключение —
// открылись два сокета, под брошенный сервер держал сеанс и рвал его
// сторожем, каждое такое закрытие обнуляло живой сокет и удваивало паузу:
// 1, 2, 4, 8, 16 с. Оператор ждал связи 16 секунд после заминки в 0,8 с.
//
// Здесь сокет — сценарный: события ему шлёт тест, время — подставное.

import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { CONNECT_TIMEOUT_MS, Connection, RX_WATCHDOG_MS, SESSION_WATCHDOG_MS } from "../src/wire/connection";
import { FrameType, decodeFrame, encodeJsonFrame } from "../src/wire/protocol";

class ScriptedSocket {
  static created: ScriptedSocket[] = [];
  readyState = 0;
  binaryType = "";
  protocol = "robbox-quest-v2";
  sent: Uint8Array[] = [];
  closeCalls: Array<{ code?: number; reason?: string }> = [];
  private handlers: Record<string, Array<(ev: unknown) => void>> = {};

  constructor(
    public url: string,
    public protocols?: string | string[]
  ) {
    ScriptedSocket.created.push(this);
  }

  addEventListener(name: string, fn: (ev: unknown) => void): void {
    (this.handlers[name] ??= []).push(fn);
  }

  send(data: ArrayBuffer | Uint8Array): void {
    this.sent.push(data instanceof Uint8Array ? data : new Uint8Array(data));
  }

  /** Клиент закрывает сокет. Событие `close` придёт позже — его шлёт тест. */
  close(code?: number, reason?: string): void {
    this.closeCalls.push({ code, reason });
    this.readyState = 3;
  }

  private emit(name: string, ev: unknown = {}): void {
    for (const fn of this.handlers[name] ?? []) fn(ev);
  }

  open(): void {
    this.readyState = 1;
    this.emit("open");
  }

  welcome(sessionId = "s"): void {
    const frame = encodeJsonFrame(FrameType.WELCOME, 0, {
      server_version: "0.1.0",
      session_id: sessionId,
      server_time_ms: 1
    });
    this.emit("message", { data: frame.buffer.slice(frame.byteOffset, frame.byteOffset + frame.byteLength) });
  }

  /** Сокет закрылся: сервер прислал close либо соединение оборвалось. */
  closed(code: number, reason: string): void {
    this.readyState = 3;
    this.emit("close", { code, reason });
  }

  frameTypes(): number[] {
    return this.sent.map((bytes) => decodeFrame(bytes).type);
  }
}

interface Harness {
  conn: Connection;
  states: string[];
  errors: Array<{ code: string; message: string }>;
  welcomes: string[];
}

function connect(
  listeners: {
    onWelcome?: (sessionId: string) => void;
    onStateChange?: (state: string, info?: string) => void;
    onError?: (code: string, message: string) => void;
  } = {}
): Harness {
  const states: string[] = [];
  const errors: Array<{ code: string; message: string }> = [];
  const welcomes: string[] = [];
  const conn = new Connection(
    {
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      WebSocketCtor: ScriptedSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    },
    {
      onStateChange: (state, info) => {
        states.push(state);
        listeners.onStateChange?.(state, info);
      },
      onError: (code, message) => {
        errors.push({ code, message });
        listeners.onError?.(code, message);
      },
      onWelcome: (sessionId) => {
        welcomes.push(sessionId);
        listeners.onWelcome?.(sessionId);
      }
    }
  );
  conn.connect();
  return { conn, states, errors, welcomes };
}

/** Интервал ping клиента по умолчанию, мс. */
const PING_INTERVAL_MS = 200;
/** Тишина сервера, после которой сторож приёма клиента бросает сокет: его срок + интервал ping. */
const CLIENT_WATCHDOG_MS = RX_WATCHDOG_MS + PING_INTERVAL_MS;

beforeEach(() => {
  ScriptedSocket.created = [];
  vi.useFakeTimers();
  vi.spyOn(console, "log").mockImplementation(() => undefined);
});

afterEach(() => {
  vi.useRealTimers();
  vi.restoreAllMocks();
});

describe("client watchdog", () => {
  it("the server session watchdog is 1.5 s, the operator's receive watchdog stays 0.6 s (#5579)", () => {
    // Оба числа — пороги безопасности, менять только по слову владельца. 14.12.2026 он поднял срок сеанса на
    // сервере (session.py WATCHDOG_TIMEOUT_S, закреплён в test_session_watchdog_threshold.py). Сторож приёма в
    // шлеме — предохранитель оператора: картинка замерла на 0,8 с — взвод снят. О нём слова не было.
    expect(SESSION_WATCHDOG_MS).toBe(1500);
    expect(RX_WATCHDOG_MS).toBe(600);
    expect(CLIENT_WATCHDOG_MS).toBe(800);
  });

  it("drops the silent socket only after the receive watchdog plus one ping interval", async () => {
    const { conn } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();

    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS - 1);
    expect(first.closeCalls).toEqual([]);
    expect(conn.getState()).toBe("connected");

    await vi.advanceTimersByTimeAsync(2);
    expect(first.closeCalls).toEqual([{ code: 4000, reason: "client_watchdog" }]);
    expect(conn.getState()).toBe("reconnecting");
  });

  it("drops the silent socket itself and opens one new socket after one second", async () => {
    const { conn, states } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    expect(conn.getState()).toBe("connected");

    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);

    expect(first.closeCalls).toEqual([{ code: 4000, reason: "client_watchdog" }]);
    expect(conn.getState()).toBe("reconnecting");
    expect(conn._peekWs()).toBeNull();
    expect(ScriptedSocket.created).toHaveLength(1);

    await vi.advanceTimersByTimeAsync(998);
    expect(ScriptedSocket.created).toHaveLength(1);
    await vi.advanceTimersByTimeAsync(2);
    expect(ScriptedSocket.created).toHaveLength(2);
    expect(states.filter((state) => state === "reconnecting")).toHaveLength(1);
  });

  it("stops pinging on the dropped socket", async () => {
    connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);
    const sentAtDrop = first.sent.length;

    await vi.advanceTimersByTimeAsync(900);

    expect(first.sent).toHaveLength(sentAtDrop);
  });
});

describe("one outage — one reconnect", () => {
  it("a late close of the dropped socket neither opens a second socket nor lengthens the pause", async () => {
    const { conn, errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);

    // Сервер закрыл брошенный сокет своим сторожем — событие дошло позже.
    first.closed(4002, "watchdog_timeout");
    await vi.advanceTimersByTimeAsync(1000);

    expect(ScriptedSocket.created).toHaveLength(2);
    const reconnects = errors.filter((error) => error.code === "RECONNECT");
    expect(reconnects).toHaveLength(1);
    expect(reconnects[0].message).toContain("attempt 1, next 1000ms");
    expect(conn._peekWs()).toBe(ScriptedSocket.created[1]);
  });

  it("when the server closes first, the reconnect is still scheduled once", async () => {
    const { errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();

    first.closed(4002, "watchdog_timeout");
    // Сторож клиента для этого сокета уже снят: второго повода не будет.
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);
    expect(ScriptedSocket.created).toHaveLength(1);
    await vi.advanceTimersByTimeAsync(200);

    expect(ScriptedSocket.created).toHaveLength(2);
    expect(errors.filter((error) => error.code === "RECONNECT")).toHaveLength(1);
  });

  it("after a successful reconnect the next outage waits one second again", async () => {
    const { conn, errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);
    first.closed(4002, "watchdog_timeout");
    await vi.advanceTimersByTimeAsync(1000);
    const second = ScriptedSocket.created[1];
    second.open();
    second.welcome("s2");
    expect(conn.getState()).toBe("connected");

    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);

    const reconnects = errors.filter((error) => error.code === "RECONNECT");
    expect(reconnects).toHaveLength(2);
    expect(reconnects[1].message).toContain("attempt 1, next 1000ms");
  });
});

describe("a dropped socket does not touch the live one", () => {
  async function reconnected(): Promise<Harness & { first: ScriptedSocket; second: ScriptedSocket }> {
    const harness = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome("old");
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);
    await vi.advanceTimersByTimeAsync(1000);
    const second = ScriptedSocket.created[1];
    second.open();
    second.welcome("new");
    return { ...harness, first, second };
  }

  it("its frames are ignored", async () => {
    const { conn, welcomes, first } = await reconnected();
    expect(welcomes).toEqual(["old", "new"]);

    first.welcome("ghost");

    expect(welcomes).toEqual(["old", "new"]);
    expect(conn.getState()).toBe("connected");
  });

  it("its close keeps the live socket, its timers and the state", async () => {
    const { conn, errors, first, second } = await reconnected();
    const reconnectsBefore = errors.filter((error) => error.code === "RECONNECT").length;
    const pingsBefore = second.sent.length;

    first.closed(4002, "watchdog_timeout");
    await vi.advanceTimersByTimeAsync(400);

    expect(conn.getState()).toBe("connected");
    expect(conn._peekWs()).toBe(second);
    expect(errors.filter((error) => error.code === "RECONNECT")).toHaveLength(reconnectsBefore);
    // Ping живого сокета идёт дальше: таймеры закрытие чужого сокета не сняло.
    expect(second.sent.length).toBeGreaterThan(pingsBefore);
    expect(ScriptedSocket.created).toHaveLength(2);
  });

  it("if it opens late, it is closed without HELLO", async () => {
    connect();
    const first = ScriptedSocket.created[0];
    // Сокет не открылся за срок входа — брошен; новый назначен.
    await vi.advanceTimersByTimeAsync(CONNECT_TIMEOUT_MS + 1);
    expect(first.closeCalls).toEqual([{ code: 4000, reason: "client_connect_timeout" }]);
    await vi.advanceTimersByTimeAsync(1000);
    expect(ScriptedSocket.created).toHaveLength(2);

    first.open();

    expect(first.frameTypes()).toEqual([]);
    expect(first.closeCalls[1]).toEqual({ code: 1000, reason: "stale" });
  });
});

// issue #5672. 13.12.2026 сеанс в шлеме закрыл сторож сервера (заминка точки Wi-Fi, 0,66 с тишины), и шлем не
// вернулся: за 15 минут ни одного HELLO, хотя с точки он не уходил. Ниже — три дефекта клиента, каждый из которых
// оставлял оператора без связи после одного разрыва.

describe("connecting has its own deadline, not the silence watchdog", () => {
  it("a socket that opens slower than the silence watchdog still gets its HELLO", async () => {
    // Имя консоли `*.local` резолвер Android ищет по mDNS до двух секунд на адрес рассылки и только потом идёт в
    // DNS: открытие сокета дольше 0,8 с — обычное дело, а не повод бросать сокет.
    const { conn, errors } = connect();
    const first = ScriptedSocket.created[0];

    await vi.advanceTimersByTimeAsync(4100);

    expect(first.closeCalls).toEqual([]);
    expect(ScriptedSocket.created).toHaveLength(1);
    expect(errors).toEqual([]);

    first.open();
    first.welcome();

    expect(first.frameTypes()[0]).toBe(FrameType.HELLO);
    expect(conn.getState()).toBe("connected");
  });

  it("after the socket opens, a silent server is dropped by the silence watchdog as before", async () => {
    const { conn } = connect();
    const first = ScriptedSocket.created[0];
    await vi.advanceTimersByTimeAsync(4100);
    first.open(); // HELLO ушёл, WELCOME не приходит

    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);

    expect(first.closeCalls).toEqual([{ code: 4000, reason: "client_watchdog" }]);
    expect(conn.getState()).toBe("reconnecting");
  });

  it("a socket that never opens is dropped at the connect deadline and retried", async () => {
    const { conn, errors } = connect();
    const first = ScriptedSocket.created[0];

    await vi.advanceTimersByTimeAsync(CONNECT_TIMEOUT_MS - 1);
    expect(first.closeCalls).toEqual([]);
    await vi.advanceTimersByTimeAsync(2);

    expect(first.closeCalls).toEqual([{ code: 4000, reason: "client_connect_timeout" }]);
    expect(conn.getState()).toBe("reconnecting");
    expect(errors.map((error) => error.code)).toEqual(["RECONNECT"]);
    await vi.advanceTimersByTimeAsync(1000);
    expect(ScriptedSocket.created).toHaveLength(2);
  });

  it("tells the state listener how long the socket took to open", async () => {
    const infos: Array<string | undefined> = [];
    connect({
      onStateChange: (state, info) => {
        if (state === "authenticating") infos.push(info);
      }
    });
    await vi.advanceTimersByTimeAsync(2300);

    ScriptedSocket.created[0].open();

    expect(infos).toEqual(["socket opened in 2300 ms"]);
  });
});

describe("a failing listener does not change what the connection does", () => {
  it("`reconnecting` listener throws — the reconnect is still scheduled and happens", async () => {
    // Слушатель состояния — весь мостик. Раньше таймер попытки ставился после него: исключение в слушателе
    // (снятие взвода стика слало twist в закрытый сокет) — и попытки не было вовсе.
    vi.spyOn(console, "error").mockImplementation(() => undefined);
    const { conn, errors } = connect({
      onStateChange: (state) => {
        if (state === "reconnecting") throw new Error("bridge fell over");
      }
    });
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();

    expect(() => first.closed(1000, "watchdog")).not.toThrow();
    expect(conn.getState()).toBe("reconnecting");
    await vi.advanceTimersByTimeAsync(1000);

    expect(ScriptedSocket.created).toHaveLength(2);
    expect(errors).toContainEqual({ code: "INTERNAL", message: "listener state reconnecting: bridge fell over" });
  });

  it("the error listener throws on RECONNECT — the reconnect is still scheduled and happens", async () => {
    vi.spyOn(console, "error").mockImplementation(() => undefined);
    const { conn } = connect({
      onError: (code) => {
        if (code === "RECONNECT") throw new Error("hud fell over");
      }
    });
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();

    expect(() => first.closed(1000, "watchdog")).not.toThrow();
    await vi.advanceTimersByTimeAsync(1000);

    expect(ScriptedSocket.created).toHaveLength(2);
    expect(conn.getState()).toBe("reconnecting");
  });

  it("`connected` listener throws — the session still gets its ping", () => {
    // Без ping сторож сервера закрывает сеанс через 1,5 с: слушатель, падающий на каждом входе, давал бы
    // бесконечную череду сеансов по полторы секунды.
    vi.spyOn(console, "error").mockImplementation(() => undefined);
    const { conn, errors } = connect({
      onStateChange: (state) => {
        if (state === "connected") throw new Error("panel fell over");
      }
    });
    const first = ScriptedSocket.created[0];
    first.open();

    first.welcome();

    expect(conn.getState()).toBe("connected");
    const commands = first.sent
      .map((bytes) => decodeFrame(bytes))
      .filter((frame) => frame.type === FrameType.JSON_CMD)
      .map((frame) => JSON.parse(new TextDecoder().decode(frame.payload)) as { cmd?: string });
    expect(commands.filter((cmd) => cmd.cmd === "ping")).toHaveLength(1);
    expect(errors).toContainEqual({ code: "INTERNAL", message: "listener state connected: panel fell over" });
  });

  it("`authenticating` listener throws — HELLO still goes out", () => {
    vi.spyOn(console, "error").mockImplementation(() => undefined);
    connect({
      onStateChange: (state) => {
        if (state === "authenticating") throw new Error("status fell over");
      }
    });
    const first = ScriptedSocket.created[0];

    first.open();

    expect(first.frameTypes()).toEqual([FrameType.HELLO]);
  });
});

describe("send() without an open socket", () => {
  const ping = { cmd: "ping", ts_ms: 1 } as const;

  it("returns false instead of throwing: before open, while closing, after close, while reconnecting", async () => {
    // Исключение отсюда летело в цикл ввода XR (отпустили грипп, пока сокет закрывается) и останавливало его
    // до перезагрузки страницы: «лучи зависли».
    const { conn } = connect();
    const first = ScriptedSocket.created[0];
    expect(conn.send(ping)).toBe(false); // CONNECTING

    first.open();
    first.welcome();
    const sentBefore = first.sent.length;
    expect(conn.send(ping)).toBe(true);
    expect(first.sent).toHaveLength(sentBefore + 1);

    first.readyState = 2; // CLOSING: сервер закрывает сеанс, события close ещё нет
    expect(conn.send(ping)).toBe(false);

    first.closed(1000, "watchdog");
    expect(conn.getState()).toBe("reconnecting");
    expect(conn.send(ping)).toBe(false);
    expect(first.sent).toHaveLength(sentBefore + 1);

    await vi.advanceTimersByTimeAsync(1000);
    expect(conn.send(ping)).toBe(false); // новый сокет ещё не открыт
  });
});

describe("close() by the user", () => {
  it("closes the socket, ends in `closed` and does not reconnect", async () => {
    const { conn } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();

    conn.close();
    first.closed(1000, "client_close");
    await vi.advanceTimersByTimeAsync(5000);

    expect(first.closeCalls).toEqual([{ code: 1000, reason: "client_close" }]);
    expect(conn.getState()).toBe("closed");
    expect(ScriptedSocket.created).toHaveLength(1);
  });
});

describe("WELCOME", () => {
  it("a failing listener is not reported as a parse error and does not leave the session without ping", async () => {
    const { conn, errors } = connect({
      onWelcome: () => {
        throw new Error("boom");
      }
    });
    const first = ScriptedSocket.created[0];
    first.open();

    first.welcome();

    expect(conn.getState()).toBe("connected");
    expect(errors).toEqual([{ code: "INTERNAL", message: "welcome handler: boom" }]);
    const pings = first.sent
      .map((bytes) => decodeFrame(bytes))
      .filter((frame) => frame.type === FrameType.JSON_CMD)
      .map((frame) => JSON.parse(new TextDecoder().decode(frame.payload)) as { cmd?: string })
      .filter((cmd) => cmd.cmd === "ping");
    expect(pings).toHaveLength(1);
  });
});

describe("the reconnect line says what the link looked like before it (#5708)", () => {
  const AGES = /приём (\d+) мс назад, ping тикал (\d+) мс назад, шаг ping до (\d+) мс/;
  const reconnectMessages = (errors: Harness["errors"]): string[] =>
    errors.filter((error) => error.code === "RECONNECT").map((error) => error.message);

  it("network pause: the ping timer kept ticking every 200 ms, only the receive is old", async () => {
    const { errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();

    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);

    const [message] = reconnectMessages(errors);
    expect(message).toContain("watchdog trip (no RX) (attempt 1, next 1000ms; ");
    const ages = message.match(AGES);
    expect(ages).not.toBeNull();
    expect(Number(ages![1])).toBe(CLIENT_WATCHDOG_MS);
    expect(Number(ages![2])).toBeLessThanOrEqual(200);
    expect(Number(ages![3])).toBe(200);
  });

  it("page pause: the timer stood as long as the receive did — the longest step shows it", async () => {
    const { errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    await vi.advanceTimersByTimeAsync(400);

    // Поток страницы стоит полторы секунды: часы идут, таймеры не срабатывают.
    vi.setSystemTime(Date.now() + 1500);
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS - 400 + 1);

    const ages = reconnectMessages(errors)[0].match(AGES);
    expect(ages).not.toBeNull();
    expect(Number(ages![1])).toBe(CLIENT_WATCHDOG_MS + 1500);
    expect(Number(ages![3])).toBe(1700);
  });

  it("server closes first: the line still carries the numbers", async () => {
    const { errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    await vi.advanceTimersByTimeAsync(650);

    first.closed(1000, "watchdog_timeout");

    const [message] = reconnectMessages(errors);
    expect(message).toContain("socket closed: ");
    const ages = message.match(AGES);
    expect(ages).not.toBeNull();
    expect(Number(ages![1])).toBe(650);
    expect(Number(ages![2])).toBe(50);
  });

  it("the numbers are given once: the next attempt of the same outage does not repeat them", async () => {
    const { errors } = connect();
    const first = ScriptedSocket.created[0];
    first.open();
    first.welcome();
    await vi.advanceTimersByTimeAsync(CLIENT_WATCHDOG_MS + 1);
    // Вторая попытка: сокет так и не открылся за срок входа.
    await vi.advanceTimersByTimeAsync(1000 + 10_000 + 1);

    const messages = reconnectMessages(errors);
    expect(messages).toHaveLength(2);
    expect(messages[0]).toMatch(AGES);
    expect(messages[1]).toContain("attempt 2, next 2000ms)");
    expect(messages[1]).not.toContain("приём");
  });

  it("before the first session there is nothing to tell", async () => {
    const { errors } = connect();
    await vi.advanceTimersByTimeAsync(10_000 + 1);

    const [message] = reconnectMessages(errors);
    expect(message).toContain("(attempt 1, next 1000ms)");
  });
});
