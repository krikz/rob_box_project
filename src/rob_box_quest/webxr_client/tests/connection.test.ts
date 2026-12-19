// Smoke-тест connection.ts без реального WebSocket:
// проверяем encode/decode HELLO/WELCOME/SUBSCRIBE handshake через loopback.
//
// Используем `FakeWebSocket.reserveClient()` чтобы подменить конструктор,
// который дёрнет `Connection` — `new FakeWebSocket()` вернёт наш заранее
// подготовленный client-сокет (см. FakeWebSocket constructor).

import { afterEach, describe, it, expect, beforeEach, vi } from "vitest";
import {
  encodeFrame,
  encodeJsonFrame,
  FrameType,
  decodeFrame
} from "../src/wire/protocol";

// jsdom не предоставляет WebSocket, поэтому делаем in-memory loopback.
class FakeWebSocket {
  static instances: FakeWebSocket[] = [];
  /** Следующий new FakeWebSocket() вернёт этот объект (через Object.assign). */
  static nextInstance: FakeWebSocket | null = null;

  static makeServer(): FakeWebSocket {
    const ws = Object.create(FakeWebSocket.prototype) as FakeWebSocket;
    ws.readyState = 0;
    ws.peer = null;
    ws.sentFrames = [];
    ws.listeners = {};
    FakeWebSocket.instances.push(ws);
    return ws;
  }

  /** Pre-create a "client" socket and queue it as the next instance returned by `new FakeWebSocket()`. */
  static reserveClient(): FakeWebSocket {
    const ws = Object.create(FakeWebSocket.prototype) as FakeWebSocket;
    ws.readyState = 0;
    ws.peer = null;
    ws.sentFrames = [];
    ws.listeners = {};
    FakeWebSocket.instances.push(ws);
    FakeWebSocket.nextInstance = ws;
    return ws;
  }

  static link(a: FakeWebSocket, b: FakeWebSocket): void {
    a.peer = b;
    b.peer = a;
  }

  readyState = 0; // CONNECTING
  peer: FakeWebSocket | null = null;
  sentFrames: Uint8Array[] = [];
  listeners: Record<string, Array<(ev: unknown) => void>> = {};

  constructor() {
    if (FakeWebSocket.nextInstance) {
      const inst = FakeWebSocket.nextInstance;
      FakeWebSocket.nextInstance = null;
      Object.assign(this, inst);
      return;
    }
    FakeWebSocket.instances.push(this);
  }

  addEventListener(name: string, fn: (ev: unknown) => void): void {
    (this.listeners[name] ??= []).push(fn);
  }

  removeEventListener(name: string, fn: (ev: unknown) => void): void {
    const arr = this.listeners[name];
    if (!arr) return;
    const i = arr.indexOf(fn);
    if (i >= 0) arr.splice(i, 1);
  }

  send(data: ArrayBuffer | Uint8Array): void {
    const bytes = data instanceof Uint8Array ? data : new Uint8Array(data);
    this.sentFrames.push(bytes);
    // Simulate async loopback: dispatch message event on peer.
    queueMicrotask(() => {
      if (this.peer) {
        const listeners = this.peer.listeners["message"] ?? [];
        for (const fn of listeners) {
          fn({ data: bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) });
        }
      }
    });
  }

  close(code = 1000, reason = ""): void {
    this.readyState = 3;
    for (const fn of this.listeners["close"] ?? []) fn({ code, reason });
    if (this.peer) {
      for (const fn of this.peer.listeners["close"] ?? []) fn({ code, reason });
    }
  }

  dispatchOpen(): void {
    this.readyState = 1;
    for (const fn of this.listeners["open"] ?? []) fn({});
  }
}

(globalThis as unknown as { WebSocket: unknown }).WebSocket = FakeWebSocket;

import { Connection, SESSION_WATCHDOG_MS } from "../src/wire/connection";

describe("Connection handshake (loopback)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
  });

  it("FakeWebSocket.dispatchOpen actually calls listeners", () => {
    const [a, b] = [FakeWebSocket.makeServer(), FakeWebSocket.makeServer()];
    FakeWebSocket.link(a, b);
    let called = 0;
    a.addEventListener("open", () => (called += 1));
    a.dispatchOpen();
    expect(called).toBe(1);
  });

  it("sends HELLO on open and parses WELCOME", () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);

    const states: string[] = [];
    let welcome: { sessionId: string; serverTimeMs: number } | null = null;
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "123456",
        autoReconnect: false,
        pingIntervalMs: 100_000, // не триггерить ping в тесте
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      {
        onStateChange: (s) => states.push(s),
        onWelcome: (sid, ts) => (welcome = { sessionId: sid, serverTimeMs: ts })
      }
    );
    conn.connect();
    // Connection создал FakeWebSocket через reserveClient() — наш `client`.
    expect(client.listeners["open"]?.length).toBeGreaterThanOrEqual(1);

    // Симулируем открытие сокета: client.open + server.open.
    client.dispatchOpen();
    server.dispatchOpen();

    // Клиент должен отправить HELLO синхронно при open.
    expect(client.sentFrames.length).toBeGreaterThanOrEqual(1);
    const helloFrame = client.sentFrames[0];
    const dec = decodeFrame(helloFrame);
    expect(dec.type).toBe(FrameType.HELLO);
    expect(JSON.parse(new TextDecoder().decode(dec.payload)).session_pin).toBe("123456");

    // Сервер отвечает WELCOME.
    const welcomeBytes = encodeJsonFrame(FrameType.WELCOME, 0, {
      server_version: "0.1.0",
      session_id: "test-session",
      server_time_ms: 12345
    });
    server.send(welcomeBytes as unknown as ArrayBuffer);
    return new Promise<void>((r) =>
      queueMicrotask(() =>
        queueMicrotask(() => {
          expect(states).toContain("connected");
          expect(welcome).toEqual({ sessionId: "test-session", serverTimeMs: 12345 });
          r();
        })
      )
    );
  });

  it("passes WELCOME.arbiter_silent to the listener; a missing field means the arbiter is heard (#5621)", async () => {
    async function welcomeSeenBy(welcome: Record<string, unknown>): Promise<unknown[]> {
      const server = FakeWebSocket.makeServer();
      const client = FakeWebSocket.reserveClient();
      FakeWebSocket.link(client, server);
      let seen: unknown[] = [];
      const conn = new Connection(
        {
          url: "ws://test",
          clientVersion: "0.1.0",
          pin: "123456",
          autoReconnect: false,
          pingIntervalMs: 100_000,
          WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
        },
        { onWelcome: (...args) => (seen = args) }
      );
      conn.connect();
      client.dispatchOpen();
      server.dispatchOpen();
      server.send(
        encodeJsonFrame(FrameType.WELCOME, 0, {
          server_version: "0.1.0",
          session_id: "s",
          server_time_ms: 7,
          ...welcome
        }) as unknown as ArrayBuffer
      );
      await new Promise<void>((r) => setTimeout(r, 0));
      conn.close();
      return seen;
    }

    // Пятым слушатель получает имя сборки консоли (#5721, page_build.test.ts); здесь сервер его не называет.
    // Консоль площадки без связи с роботом: держателя нет, но это не «руль свободен».
    expect(await welcomeSeenBy({ teleop_floor_held_by: null, arbiter_silent: true })).toEqual([
      "s",
      7,
      null,
      true,
      null
    ]);
    expect(await welcomeSeenBy({ teleop_floor_held_by: "quest:s", arbiter_silent: false })).toEqual([
      "s",
      7,
      "quest:s",
      false,
      null
    ]);
    // Сервер до #5621 поля не шлёт.
    expect(await welcomeSeenBy({ teleop_floor_held_by: null })).toEqual(["s", 7, null, false, null]);
  });

  it("does not write a console line per received frame (issue #5579)", async () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    let binaryFrames = 0;
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "123456",
        autoReconnect: false,
        pingIntervalMs: 100_000,
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      { onBinaryFrame: () => (binaryFrames += 1) }
    );
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    server.send(
      encodeJsonFrame(FrameType.WELCOME, 0, {
        server_version: "0.1.0",
        session_id: "test-session",
        server_time_ms: 1
      }) as unknown as ArrayBuffer
    );
    await new Promise<void>((r) => setTimeout(r, 0));

    const logged = vi.spyOn(console, "log").mockImplementation(() => undefined);
    try {
      // Сотня кадров потока, как от камеры за три секунды.
      for (let i = 0; i < 100; i += 1) {
        server.send(encodeFrame(FrameType.BINARY_FRAME, 0x1001, new Uint8Array([1, 2, 3])) as unknown as ArrayBuffer);
      }
      await new Promise<void>((r) => setTimeout(r, 0));
      expect(binaryFrames).toBe(100);
      expect(logged).not.toHaveBeenCalled();
    } finally {
      logged.mockRestore();
      conn.close();
    }
  });

  it("on AUTH_FAIL → state auth_failed and no reconnect", () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);

    const states: string[] = [];
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "000000",
        autoReconnect: true,
        pingIntervalMs: 100_000,
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      { onStateChange: (s) => states.push(s) }
    );
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    // сервер шлёт ERROR{AUTH_FAIL}
    const errBytes = encodeJsonFrame(FrameType.ERROR, 0, {
      code: "AUTH_FAIL",
      message: "wrong PIN"
    });
    server.send(errBytes as unknown as ArrayBuffer);
    return new Promise<void>((r) =>
      queueMicrotask(() =>
        queueMicrotask(() => {
          expect(states).toContain("auth_failed");
          expect(conn.getState()).toBe("auth_failed");
          r();
        })
      )
    );
  });

  it("subscribe_ack populates streamId → topic map", () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);

    const conn = new Connection({
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: false,
      pingIntervalMs: 100_000,
      WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    });
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    // WELCOME
    server.send(
      encodeJsonFrame(FrameType.WELCOME, 0, { server_version: "0.1.0", session_id: "s", server_time_ms: 1 }) as unknown as ArrayBuffer
    );
    return new Promise<void>((r) =>
      queueMicrotask(() => {
        // subscribe
        conn.subscribe("camera_rear", "med");
        queueMicrotask(() => {
          // сервер отвечает ack с stream_id
          server.send(
            encodeJsonFrame(FrameType.JSON_EVENT, 0, {
              type: "subscribe_ack",
              topic: "camera_rear",
              stream_id: 0x1001,
              quality: "med"
            }) as unknown as ArrayBuffer
          );
          queueMicrotask(() =>
            queueMicrotask(() => {
              expect(conn.getTopicForStream(0x1001)).toBe("camera_rear");
              expect(conn.listSubscribed()).toEqual([
                { topic: "camera_rear", stream_id: 0x1001, quality: "med" }
              ]);
              r();
            })
          );
        });
      })
    );
  });

  it("close() switches to closed and prevents reconnect", () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const states: string[] = [];
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "123456",
        autoReconnect: true,
        pingIntervalMs: 100_000,
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      { onStateChange: (s) => states.push(s) }
    );
    conn.connect();
    client.dispatchOpen();
    conn.close();
    expect(conn.getState()).toBe("closed");
    expect(states).toContain("closed");
  });
});
describe("Connection RTT (ping → pong)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
  });

  function connect(onRtt: (ms: number) => void) {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "123456",
        autoReconnect: false,
        pingIntervalMs: 100_000,
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      { onRtt }
    );
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    return { conn, server };
  }

  it("measures RTT from the echoed ts_ms", async () => {
    const seen: number[] = [];
    const { conn, server } = connect((ms) => seen.push(ms));
    expect(conn.getRttMs()).toBeNull();

    // Сервер эхом возвращает наш ts_ms (meta-quest-api.md §6/§7).
    const sentTs = Date.now() - 42;
    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, {
        type: "pong",
        ts_ms: sentTs,
        server_ts_ms: Date.now()
      }) as unknown as ArrayBuffer
    );

    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(() => r())));
    expect(seen.length).toBe(1);
    expect(seen[0]).toBeGreaterThanOrEqual(42);
    expect(seen[0]).toBeLessThan(2000);
    expect(conn.getRttMs()).toBe(seen[0]);
  });

  it("ignores a pong without a usable ts_ms", async () => {
    const seen: number[] = [];
    const { conn, server } = connect((ms) => seen.push(ms));
    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, { type: "pong" }) as unknown as ArrayBuffer
    );
    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(() => r())));
    expect(seen).toEqual([]);
    expect(conn.getRttMs()).toBeNull();
  });
});

// Сервер закрывает сессию, если нет JSON_CMD{cmd:ping} дольше
// WATCHDOG_TIMEOUT_S (session.py, 1,5 с). setInterval первый кадр не
// шлёт — keepalive обязан уйти в том же тике, что WELCOME, и дальше
// строго чаще порога.
function pingFrames(frames: Uint8Array[]): Array<{ cmd?: string }> {
  return frames
    .map((frame) => decodeFrame(frame))
    .filter((dec) => dec.type === FrameType.JSON_CMD)
    .map((dec) => JSON.parse(new TextDecoder().decode(dec.payload)) as { cmd?: string })
    .filter((ev) => ev.cmd === "ping");
}

describe("Connection session keepalive (#4763)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
    vi.useFakeTimers();
  });

  afterEach(() => {
    vi.useRealTimers();
  });

  async function welcome(intervalMs?: number): Promise<{ conn: Connection; client: FakeWebSocket }> {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const conn = new Connection({
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: false,
      ...(intervalMs === undefined ? {} : { pingIntervalMs: intervalMs }),
      WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    });
    conn.connect();
    client.dispatchOpen();
    const ws = conn._peekWs() as unknown as { readyState: number } | null;
    if (ws) ws.readyState = 1;
    server.send(
      encodeJsonFrame(FrameType.WELCOME, 0, {
        server_version: "0.1.0",
        session_id: "s",
        server_time_ms: 1
      }) as unknown as ArrayBuffer
    );
    await vi.runAllTicks();
    return { conn, client };
  }

  it("sends JSON_CMD ping in the same turn as WELCOME", async () => {
    const { client } = await welcome();
    expect(pingFrames(client.sentFrames)).toHaveLength(1);
  });

  it("keeps pinging faster than the session watchdog", async () => {
    const { client } = await welcome();
    const before = client.sentFrames.length;
    await vi.advanceTimersByTimeAsync(SESSION_WATCHDOG_MS - 1);
    expect(pingFrames(client.sentFrames.slice(before)).length).toBeGreaterThanOrEqual(2);
  });

  it("clamps a ping interval that would outlive the watchdog", async () => {
    const { client } = await welcome(SESSION_WATCHDOG_MS);
    const before = client.sentFrames.length;
    await vi.advanceTimersByTimeAsync(SESSION_WATCHDOG_MS - 1);
    expect(pingFrames(client.sentFrames.slice(before)).length).toBeGreaterThanOrEqual(2);
  });

  it("measures the longest pause of the ping timer and starts over on read (#5579)", async () => {
    const { conn } = await welcome();
    // Первый ping ушёл на WELCOME: паузы ещё нет.
    expect(conn.takePingGapMaxMs()).toBe(0);
    await vi.advanceTimersByTimeAsync(400);
    // Таймер шёл ровно: пауза равна периоду ping.
    expect(conn.takePingGapMaxMs()).toBe(200);
    // Главный поток встал: часы ушли на 300 мс вперёд, а таймеры не шли.
    vi.setSystemTime(Date.now() + 300);
    await vi.advanceTimersByTimeAsync(200);
    expect(conn.takePingGapMaxMs()).toBe(500);
    // Прочитали — отсчёт пошёл заново.
    expect(conn.takePingGapMaxMs()).toBe(0);
  });

  it("считает разбор кадров сервера и начинает заново при чтении (#5977)", async () => {
    const { conn } = await welcome();
    const first = conn.takeMessageTiming();
    // WELCOME уже разобран: хотя бы один кадр, время не отрицательное.
    expect(first.count).toBeGreaterThanOrEqual(1);
    expect(first.maxMs).toBeGreaterThanOrEqual(0);
    expect(first.totalMs).toBeGreaterThanOrEqual(first.maxMs);
    expect(first.maxSource).not.toBe("");
    expect(conn.takeMessageTiming()).toEqual({ maxMs: 0, maxSource: "", totalMs: 0, count: 0 });
  });
});

describe("Connection: чей разбор кадра был самым долгим (#5977)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
  });

  afterEach(() => {
    vi.restoreAllMocks();
  });

  it("называет поток по stream_id из subscribe_ack и тип события", async () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    let now = 1000;
    let binaryCostMs = 0;
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "123456",
        autoReconnect: false,
        pingIntervalMs: 100_000,
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      {
        // Разбор кадра потока «стоит» binaryCostMs по подменённым часам страницы.
        onBinaryFrame: () => {
          now += binaryCostMs;
        }
      }
    );
    vi.spyOn(performance, "now").mockImplementation(() => now);
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    const flush = (): Promise<void> => new Promise<void>((r) => setTimeout(r, 0));
    server.send(
      encodeJsonFrame(FrameType.WELCOME, 0, { server_version: "0.1.0", session_id: "s", server_time_ms: 1 }) as unknown as ArrayBuffer
    );
    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, { type: "subscribe_ack", topic: "map", stream_id: 7 }) as unknown as ArrayBuffer
    );
    await flush();
    conn.takeMessageTiming();

    binaryCostMs = 56.5;
    server.send(encodeFrame(FrameType.BINARY_FRAME, 7, new Uint8Array([1, 2, 3])) as unknown as ArrayBuffer);
    server.send(encodeJsonFrame(FrameType.JSON_EVENT, 0, { type: "tars_state", state: "idle" }) as unknown as ArrayBuffer);
    await flush();
    const mapWindow = conn.takeMessageTiming();
    expect(mapWindow).toEqual({ maxMs: 56.5, maxSource: "map", totalMs: 56.5, count: 2 });

    // Поток без subscribe_ack — по номеру; событие без разбора дешевле — не перебивает.
    binaryCostMs = 3;
    server.send(encodeFrame(FrameType.BINARY_FRAME, 9, new Uint8Array([1])) as unknown as ArrayBuffer);
    await flush();
    expect(conn.takeMessageTiming().maxSource).toBe("stream 9");
    conn.close();
  });
});

// ─── ADR-0071 step 5a: sendVoiceAudio streamId (1|2) ─────────────────────
//
// Один VOICE_AUDIO frame type, два stream_id: 1 = ptt (default, текущее
// поведение), 2 = wake (новое — always-on поток через VAD-gate).

describe("Connection.sendVoiceAudio streamId (ADR-0071)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
  });

  /**
   * Открыть сокет И завершить HELLO/WELCOME (state=connected), чтобы
   * клиент реально мог слать фреймы. После WELCOME state становится
   * 'connected', и `this.ws.readyState` всё ещё 0 (FakeWebSocket не
   * синхронизирует primitive readyState между экземплярами) — поэтому
   * дополнительно форсим `readyState=1` на сокете, который Connection
   * реально хранит (`_peekWs()`).
   */
  async function connect(): Promise<{ conn: Connection; client: FakeWebSocket }> {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const conn = new Connection({
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: false,
      pingIntervalMs: 100_000,
      WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    });
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    // Сервер отвечает WELCOME → state=connected.
    const welcomeBytes = encodeJsonFrame(FrameType.WELCOME, 0, {
      server_version: "0.1.0",
      session_id: "test-session",
      server_time_ms: 12345
    });
    server.send(welcomeBytes as unknown as ArrayBuffer);
    // Дать микротаскам отработать: server.send() асинхронно доставляет
    // WELCOME → connection обрабатывает → startPing.
    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(r)));
    // Форсим readyState=1 на сокете, который Connection реально хранит
    // (loopback не синхронизирует это автоматически, см. FakeWebSocket).
    const ws = conn._peekWs() as unknown as { readyState: number } | null;
    if (ws) ws.readyState = 1;
    return { conn, client };
  }

  it("default streamId=1 (back-compat with current PTT behavior)", async () => {
    const { conn, client } = await connect();
    const pcm = new Uint8Array([0x00, 0x00, 0xff, 0x7f]);
    const sent = conn.sendVoiceAudio(pcm); // no streamId arg → default = 1
    expect(sent).toBe(true);
    expect(client.sentFrames.length).toBeGreaterThanOrEqual(1);
    const last = client.sentFrames[client.sentFrames.length - 1];
    const dec = decodeFrame(last);
    expect(dec.type).toBe(FrameType.VOICE_AUDIO);
    expect(dec.streamId).toBe(1);
    expect(Array.from(dec.payload)).toEqual([0x00, 0x00, 0xff, 0x7f]);
  });

  it("streamId=2 marks the chunk as wake (ADR-0071 §2.1)", async () => {
    const { conn, client } = await connect();
    const pcm = new Uint8Array([0x01, 0x02, 0x03, 0x04]);
    conn.sendVoiceAudio(pcm, 2);
    const last = client.sentFrames[client.sentFrames.length - 1];
    const dec = decodeFrame(last);
    expect(dec.type).toBe(FrameType.VOICE_AUDIO);
    expect(dec.streamId).toBe(2);
    expect(Array.from(dec.payload)).toEqual([0x01, 0x02, 0x03, 0x04]);
  });

  it("returns false when socket is not open (no spurious send)", () => {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const conn = new Connection({
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: false,
      pingIntervalMs: 100_000,
      WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    });
    conn.connect();
    // НЕ дёргаем dispatchOpen — сокет в CONNECTING.
    const sent = conn.sendVoiceAudio(new Uint8Array([0]), 2);
    expect(sent).toBe(false);
  });
});

// ─── issue #2113 (quest #2112, Captain Bridge): TARS1/TARS2 transport шов ──
//
// quest_node.py релеит /tars1/text и /avatar/tars/panel_url в
// JSON_EVENT(type="tars1_text"|"tars_panel_url") — см.
// QuestNode._on_tars1_text / _on_tars_panel_url и их unit-тесты
// (src/rob_box_quest/test/unit/test_quest_tars_transport.py). Этот блок
// проверяет вторую половину того же шва: что декодер клиента
// (wire/connection.ts) корректно доносит эти события до `onJsonEvent`
// колбэка нетронутыми — именно оттуда main.ts зовёт
// `bridge.tars1Panel.append()` / `bridge.tars2Panel.setPanelUrl()`
// (см. main.ts, ветки `type === "tars1_text"` / `type === "tars_panel_url"`).
describe("Connection JSON_EVENT relay: TARS1/TARS2 (issue #2113)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
  });

  function connectWithJsonEvents(onJsonEvent: (event: unknown) => void) {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const conn = new Connection(
      {
        url: "ws://test",
        clientVersion: "0.1.0",
        pin: "123456",
        autoReconnect: false,
        pingIntervalMs: 100_000,
        WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
      },
      { onJsonEvent: onJsonEvent as (event: import("../src/wire/messages").JsonEvent) => void }
    );
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    return { conn, server };
  }

  it("delivers tars1_text payload unchanged to onJsonEvent", async () => {
    const seen: unknown[] = [];
    const { server } = connectWithJsonEvents((ev) => seen.push(ev));

    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, {
        type: "tars1_text",
        request_id: "abc123",
        text: "Привет, оператор",
        streaming: true,
        done: false,
        ts_ms: 1234
      }) as unknown as ArrayBuffer
    );

    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(() => r())));
    expect(seen.length).toBe(1);
    expect(seen[0]).toMatchObject({
      type: "tars1_text",
      request_id: "abc123",
      text: "Привет, оператор",
      streaming: true,
      done: false
    });
  });

  it("delivers tars_panel_url ok status unchanged to onJsonEvent", async () => {
    const seen: unknown[] = [];
    const { server } = connectWithJsonEvents((ev) => seen.push(ev));

    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, {
        type: "tars_panel_url",
        request_id: "req1",
        url: "http://prometheus.lan/grafana/d/prometheus-overview?query=cpu",
        status: "ok",
        error: "",
        ts_ms: 5678
      }) as unknown as ArrayBuffer
    );

    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(() => r())));
    expect(seen.length).toBe(1);
    expect(seen[0]).toMatchObject({
      type: "tars_panel_url",
      request_id: "req1",
      url: "http://prometheus.lan/grafana/d/prometheus-overview?query=cpu",
      status: "ok"
    });
  });

  it("delivers tars_panel_url error status with empty url unchanged", async () => {
    const seen: unknown[] = [];
    const { server } = connectWithJsonEvents((ev) => seen.push(ev));

    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, {
        type: "tars_panel_url",
        request_id: "req2",
        url: "",
        status: "error",
        error: "empty query",
        ts_ms: 9999
      }) as unknown as ArrayBuffer
    );

    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(() => r())));
    expect(seen.length).toBe(1);
    expect(seen[0]).toMatchObject({
      type: "tars_panel_url",
      status: "error",
      url: "",
      error: "empty query"
    });
  });
});

describe("Connection subscribe max_hz (issue #3150)", () => {
  beforeEach(() => {
    FakeWebSocket.instances = [];
    FakeWebSocket.nextInstance = null;
  });

  async function connectPair(): Promise<{ conn: Connection; client: FakeWebSocket; server: FakeWebSocket }> {
    const server = FakeWebSocket.makeServer();
    const client = FakeWebSocket.reserveClient();
    FakeWebSocket.link(client, server);
    const conn = new Connection({
      url: "ws://test",
      clientVersion: "0.1.0",
      pin: "123456",
      autoReconnect: false,
      pingIntervalMs: 100_000,
      WebSocketCtor: FakeWebSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket
    });
    conn.connect();
    client.dispatchOpen();
    server.dispatchOpen();
    server.send(
      encodeJsonFrame(FrameType.WELCOME, 0, { server_version: "0.1.0", session_id: "s", server_time_ms: 1 }) as unknown as ArrayBuffer
    );
    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(r)));
    const ws = conn._peekWs() as unknown as { readyState: number } | null;
    if (ws) ws.readyState = 1;
    return { conn, client, server };
  }

  function subscribeFrames(client: FakeWebSocket): Array<Record<string, unknown>> {
    return client.sentFrames
      .map((b) => decodeFrame(b))
      .filter((f) => f.type === FrameType.SUBSCRIBE)
      .map((f) => JSON.parse(new TextDecoder().decode(f.payload)) as Record<string, unknown>);
  }

  async function ack(server: FakeWebSocket, topic: string, streamId: number): Promise<void> {
    server.send(
      encodeJsonFrame(FrameType.JSON_EVENT, 0, { type: "subscribe_ack", topic, stream_id: streamId, quality: "med" }) as unknown as ArrayBuffer
    );
    await new Promise<void>((r) => queueMicrotask(() => queueMicrotask(r)));
  }

  it("sends max_hz, resends only when the rate changes", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("lidar_2d", undefined, { maxHz: 5 });
    await ack(server, "lidar_2d", 0x1001);
    conn.subscribe("lidar_2d", undefined, { maxHz: 5 }); // та же частота — тишина
    conn.subscribe("lidar_2d"); // частота не важна — тишина
    conn.subscribe("lidar_2d", undefined, { maxHz: 2 });
    conn.subscribe("lidar_2d", undefined, { maxHz: null }); // снять лимит
    expect(subscribeFrames(client)).toEqual([
      { topic: "lidar_2d", max_hz: 5 },
      { topic: "lidar_2d", max_hz: 2 },
      { topic: "lidar_2d" }
    ]);
  });

  function unsubscribeFrames(client: FakeWebSocket): Array<{ sid: number; topic: unknown }> {
    return client.sentFrames
      .map((b) => decodeFrame(b))
      .filter((f) => f.type === FrameType.UNSUBSCRIBE)
      .map((f) => ({ sid: f.streamId, topic: JSON.parse(new TextDecoder().decode(f.payload)).topic }));
  }

  it("toggle-off before subscribe_ack → UNSUBSCRIBE as soon as the ack arrives", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("camera_oak_depth", undefined, { maxHz: 5 });
    conn.unsubscribe("camera_oak_depth"); // ack ещё не пришёл — stream_id неизвестен
    expect(unsubscribeFrames(client)).toEqual([]);
    await ack(server, "camera_oak_depth", 0x1004);
    expect(unsubscribeFrames(client)).toEqual([{ sid: 0x1004, topic: "camera_oak_depth" }]);
    expect(conn.getTopicForStream(0x1004)).toBeUndefined();
    // Отписка прошла — повторный subscribe снова шлёт SUBSCRIBE.
    conn.subscribe("camera_oak_depth", undefined, { maxHz: 5 });
    expect(subscribeFrames(client)).toHaveLength(2);
  });

  it("off → on before the ack cancels the deferred UNSUBSCRIBE", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("camera_oak_depth", undefined, { maxHz: 5 });
    conn.unsubscribe("camera_oak_depth");
    conn.subscribe("camera_oak_depth", undefined, { maxHz: 5 });
    await ack(server, "camera_oak_depth", 0x1004);
    await ack(server, "camera_oak_depth", 0x1004);
    expect(unsubscribeFrames(client)).toEqual([]);
    expect(conn.getTopicForStream(0x1004)).toBe("camera_oak_depth");
  });

  it("ack of a rate change that was followed by UNSUBSCRIBE does not resurrect the topic", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("lidar_2d", undefined, { maxHz: 5 });
    await ack(server, "lidar_2d", 0x1001);
    conn.subscribe("lidar_2d", undefined, { maxHz: 2 }); // SUBSCRIBE в полёте
    conn.unsubscribe("lidar_2d"); // stream_id известен — UNSUBSCRIBE сразу
    expect(unsubscribeFrames(client)).toEqual([{ sid: 0x1001, topic: "lidar_2d" }]);
    await ack(server, "lidar_2d", 0x1001); // запоздалый ack на max_hz: 2
    expect(conn.getTopicForStream(0x1001)).toBeUndefined();
    conn.subscribe("lidar_2d", undefined, { maxHz: 2 });
    expect(subscribeFrames(client)).toHaveLength(3);
  });

  it("plain subscribe() keeps the old idempotent behaviour", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("camera_rear", "med");
    await ack(server, "camera_rear", 0x1002);
    conn.subscribe("camera_rear", "med");
    expect(subscribeFrames(client)).toEqual([{ topic: "camera_rear", quality: "med" }]);
  });

  it("sends max_width, resends only when the width changes (issue #5788)", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("camera_rear", undefined, { maxHz: null, maxWidth: 800 });
    await ack(server, "camera_rear", 0x1001);
    conn.subscribe("camera_rear", undefined, { maxHz: null, maxWidth: 800 }); // та же ширина — тишина
    conn.subscribe("camera_rear"); // ширина не важна — тишина
    conn.subscribe("camera_rear", undefined, { maxWidth: 1280 });
    conn.subscribe("camera_rear", undefined, { maxWidth: null }); // кадр как есть
    expect(subscribeFrames(client)).toEqual([
      { topic: "camera_rear", max_width: 800 },
      { topic: "camera_rear", max_width: 1280 },
      { topic: "camera_rear" }
    ]);
  });

  it("a repeated SUBSCRIBE carries what did not change — the server reads each one whole (issue #5788)", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("camera_rear", undefined, { maxHz: 5, maxWidth: 800 });
    await ack(server, "camera_rear", 0x1001);
    conn.subscribe("camera_rear", undefined, { maxWidth: 640 }); // меняется только ширина
    conn.subscribe("camera_rear", undefined, { maxHz: 2 }); // меняется только частота
    expect(subscribeFrames(client)).toEqual([
      { topic: "camera_rear", max_hz: 5, max_width: 800 },
      { topic: "camera_rear", max_hz: 5, max_width: 640 },
      { topic: "camera_rear", max_hz: 2, max_width: 640 }
    ]);
  });

  it("UNSUBSCRIBE forgets the width (issue #5788)", async () => {
    const { conn, client, server } = await connectPair();
    conn.subscribe("camera_rear", undefined, { maxHz: 5, maxWidth: 800 });
    await ack(server, "camera_rear", 0x1001);
    conn.unsubscribe("camera_rear");
    conn.subscribe("camera_rear");
    expect(subscribeFrames(client)).toEqual([{ topic: "camera_rear", max_hz: 5, max_width: 800 }, { topic: "camera_rear" }]);
  });
});
