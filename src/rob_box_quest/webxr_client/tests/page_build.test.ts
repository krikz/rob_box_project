// Имя сборки страницы (issue #5721).
//
// Страница мостика в шлеме живёт сутками, консоль за это время меняют. 13–14.12.2026 в шлеме 17 часов была открыта
// сборка без трёх влитых правок, и узнать это можно было только по времени строки «страница открыта» в журнале
// узла. Здесь проверяется вся цепочка: vite даёт сборке имя и кладёт его в `index.html`; страница читает имя,
// называет его в HELLO и сверяет с тем, что назвала консоль в WELCOME; в таблице статуса появляется ячейка.

import { afterEach, beforeAll, describe, expect, it } from "vitest";
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";

import {
  BUILD_MAX_LENGTH,
  BUILD_META_NAME,
  DEV_BUILD,
  isPageStale,
  normalizeBuild,
  readPageBuild
} from "../src/diag/page_build";
import * as fingerprint from "../scripts/build_fingerprint";
import { createMockWebSocketCtor, MockRobot } from "../src/dev/mock_robot";
import { isSimStaleRequested } from "../src/dev/sim_flag";
import { SIM_NEWER_BUILD, SIM_PAGE_BUILD } from "../src/dev/sim_entry";
import {
  STATUS_VALUE_PX,
  fitText,
  formatStatusCells,
  layoutStatusCells,
  valueRoomPx,
  type StatusCellsInput
} from "../src/scene/status_cells";
import { createStatusHud, PAGE_STALE_LINE } from "../src/scene/status_hud";
import { Connection } from "../src/wire/connection";
import { decodeFrame, encodeJsonFrame, FrameType } from "../src/wire/protocol";

describe("имя сборки: что считается именем", () => {
  it("принимает отпечаток и имена с точкой, дефисом, подчёркиванием", () => {
    expect(normalizeBuild("f4b1b6e6a675")).toBe("f4b1b6e6a675");
    expect(normalizeBuild("sim-page")).toBe("sim-page");
    expect(normalizeBuild("v1.2_rc")).toBe("v1.2_rc");
    expect(normalizeBuild("  f4b1b6e6a675 \n")).toBe("f4b1b6e6a675");
  });

  it("не имя: не строка, пусто, длиннее предела, чужие знаки", () => {
    expect(normalizeBuild(undefined)).toBeNull();
    expect(normalizeBuild(null)).toBeNull();
    expect(normalizeBuild(12)).toBeNull();
    expect(normalizeBuild("")).toBeNull();
    expect(normalizeBuild("   ")).toBeNull();
    expect(normalizeBuild("a".repeat(BUILD_MAX_LENGTH))).toBe("a".repeat(BUILD_MAX_LENGTH));
    expect(normalizeBuild("a".repeat(BUILD_MAX_LENGTH + 1))).toBeNull();
    expect(normalizeBuild("abc def")).toBeNull();
    expect(normalizeBuild("abc\nquest: WELCOME")).toBeNull();
    expect(normalizeBuild('abc"><script>')).toBeNull();
  });
});

describe("имя сборки: страница читает его из своего документа", () => {
  const parse = (html: string): Document => new DOMParser().parseFromString(html, "text/html");

  it("берёт content мета-тега", () => {
    const doc = parse(`<html><head><meta name="${BUILD_META_NAME}" content="f4b1b6e6a675" /></head></html>`);
    expect(readPageBuild(doc)).toBe("f4b1b6e6a675");
  });

  it("тега нет или в нём не имя — null", () => {
    expect(readPageBuild(parse("<html><head><meta charset='UTF-8'></head></html>"))).toBeNull();
    expect(readPageBuild(parse(`<html><head><meta name="${BUILD_META_NAME}" content="a b"></head></html>`))).toBeNull();
    expect(readPageBuild(parse(`<html><head><meta name="${BUILD_META_NAME}"></head></html>`))).toBeNull();
  });
});

describe("имя сборки: когда страница устарела", () => {
  it("обе сборки известны и разные", () => {
    expect(isPageStale("aaaaaaaaaaaa", "bbbbbbbbbbbb")).toBe(true);
  });

  it("одинаковые — не устарела", () => {
    expect(isPageStale("aaaaaaaaaaaa", "aaaaaaaaaaaa")).toBe(false);
  });

  it("сверить не с чем — не устарела: узел сборку не назвал или страница своей не знает", () => {
    expect(isPageStale("aaaaaaaaaaaa", null)).toBe(false);
    expect(isPageStale(null, "bbbbbbbbbbbb")).toBe(false);
    expect(isPageStale(null, null)).toBe(false);
  });

  it("режим разработки ни с чем не сравнивается", () => {
    expect(isPageStale(DEV_BUILD, "bbbbbbbbbbbb")).toBe(false);
    expect(isPageStale("aaaaaaaaaaaa", DEV_BUILD)).toBe(false);
  });
});

describe("отпечаток сборки (vite)", () => {
  const files = [
    { path: "assets/index-AAAA.js", digest: fingerprint.digestOf("console.log(1)") },
    { path: "assets/three-BBBB.js", digest: fingerprint.digestOf("three") },
    { path: "models/floor.glb", digest: fingerprint.digestOf(new Uint8Array([1, 2, 3])) },
    { path: "index.html", digest: fingerprint.digestOf("<html></html>") }
  ];

  it("имя — столько hex-знаков, сколько обещано, и оно годится в имя сборки", () => {
    const name = fingerprint.buildFingerprint(files);
    expect(name).toMatch(new RegExp(`^[0-9a-f]{${fingerprint.FINGERPRINT_LENGTH}}$`));
    expect(normalizeBuild(name)).toBe(name);
  });

  it("то же содержимое — то же имя, в каком бы порядке ни шли файлы", () => {
    const reversed = [...files].reverse();
    expect(fingerprint.buildFingerprint(reversed)).toBe(fingerprint.buildFingerprint(files));
  });

  it("изменился один файл — имя другое", () => {
    const changed = files.map((file) =>
      file.path === "models/floor.glb" ? { ...file, digest: fingerprint.digestOf(new Uint8Array([1, 2, 4])) } : file
    );
    expect(fingerprint.buildFingerprint(changed)).not.toBe(fingerprint.buildFingerprint(files));
  });

  it("файл переименован, добавлен или убран — имя другое", () => {
    const base = fingerprint.buildFingerprint(files);
    const renamed = files.map((file) => (file.path === "index.html" ? { ...file, path: "index2.html" } : file));
    expect(fingerprint.buildFingerprint(renamed)).not.toBe(base);
    expect(fingerprint.buildFingerprint(files.slice(1))).not.toBe(base);
    expect(fingerprint.buildFingerprint([...files, { path: "extra.txt", digest: "00" }])).not.toBe(base);
  });

  it("граница между путём и отпечатком файла не плывёт", () => {
    const first = fingerprint.buildFingerprint([{ path: "a", digest: "bc" }]);
    const second = fingerprint.buildFingerprint([{ path: "ab", digest: "c" }]);
    expect(first).not.toBe(second);
  });

  describe("файлы public/", () => {
    let root = "";

    afterEach(() => {
      if (root !== "") rmSync(root, { recursive: true, force: true });
      root = "";
    });

    it("обходит каталог вглубь, пути — через «/» от корня", () => {
      root = mkdtempSync(join(tmpdir(), "rob-box-build-"));
      mkdirSync(join(root, "models", "environment"), { recursive: true });
      writeFileSync(join(root, "robots.txt"), "User-agent: *");
      writeFileSync(join(root, "models", "environment", "floor.glb"), new Uint8Array([7, 7, 7]));

      const entries = fingerprint.directoryEntries(root);

      expect(entries.map((entry) => entry.path).sort()).toEqual(["models/environment/floor.glb", "robots.txt"]);
      const floor = entries.find((entry) => entry.path === "models/environment/floor.glb")!;
      expect(floor.digest).toBe(fingerprint.digestOf(new Uint8Array([7, 7, 7])));
    });

    it("каталога нет — файлов нет, сборка не падает", () => {
      expect(fingerprint.directoryEntries(join(tmpdir(), "rob-box-build-нет-такого-каталога"))).toEqual([]);
    });
  });
});

describe("имя сборки в index.html (vite)", () => {
  const html = '<!DOCTYPE html>\n<html>\n  <head>\n    <meta charset="UTF-8" />\n  </head>\n  <body></body>\n</html>\n';

  it("у страницы и у сборки одно имя тега и одно имя режима разработки", () => {
    expect(fingerprint.BUILD_META_NAME).toBe(BUILD_META_NAME);
    expect(fingerprint.DEV_BUILD).toBe(DEV_BUILD);
  });

  it("тег встаёт в конец <head>, кодировка остаётся первой, страница читает имя обратно", () => {
    const out = fingerprint.injectBuildMeta(html, "f4b1b6e6a675");

    expect(out).toContain('    <meta name="rob-box-build" content="f4b1b6e6a675" />\n  </head>');
    expect(out.indexOf("charset")).toBeLessThan(out.indexOf(BUILD_META_NAME));
    expect(readPageBuild(new DOMParser().parseFromString(out, "text/html"))).toBe("f4b1b6e6a675");
  });

  it("повторная запись заменяет прежнее имя, а не добавляет второе", () => {
    const out = fingerprint.injectBuildMeta(fingerprint.injectBuildMeta(html, "aaaaaaaaaaaa"), "bbbbbbbbbbbb");

    expect(out.match(new RegExp(BUILD_META_NAME, "g"))).toHaveLength(1);
    expect(out).toContain('content="bbbbbbbbbbbb"');
  });

  it("сборка без имени падает: нет </head> или имя не годится", () => {
    expect(() => fingerprint.injectBuildMeta("<html><body></body></html>", "f4b1b6e6a675")).toThrow(/<\/head>/);
    expect(() => fingerprint.injectBuildMeta(html, "a b")).toThrow(/не годится/);
    expect(() => fingerprint.injectBuildMeta(html, "")).toThrow(/не годится/);
  });
});

// ── Страница ↔ консоль ──────────────────────────────────────────────────────

/** Сокет, который запоминает отправленное и даёт тесту сыграть за сервер. */
class RecordingSocket {
  static last: RecordingSocket | null = null;
  readyState = 0;
  protocol = "robbox-quest-v2";
  sent: Uint8Array[] = [];
  private listeners: Record<string, Array<(event: unknown) => void>> = {};

  constructor() {
    RecordingSocket.last = this;
  }

  addEventListener(name: string, listener: (event: unknown) => void): void {
    (this.listeners[name] ??= []).push(listener);
  }

  removeEventListener(): void {}

  send(data: ArrayBuffer | Uint8Array): void {
    this.sent.push(data instanceof Uint8Array ? data : new Uint8Array(data));
  }

  close(): void {
    this.readyState = 3;
  }

  open(): void {
    this.readyState = 1;
    for (const listener of this.listeners.open ?? []) listener({});
  }

  receive(bytes: Uint8Array): void {
    const data = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
    for (const listener of this.listeners.message ?? []) listener({ data });
  }
}

type SocketCtor = new (url: string, protocols?: string | string[]) => WebSocket;

function openConnection(build: string | null | undefined): {
  conn: Connection;
  socket: RecordingSocket;
  hello: Record<string, unknown>;
  welcomes: Array<string | null>;
} {
  const welcomes: Array<string | null> = [];
  const conn = new Connection(
    {
      url: "ws://test",
      clientVersion: "0.1.0",
      build,
      pin: "123456",
      autoReconnect: false,
      pingIntervalMs: 100_000,
      WebSocketCtor: RecordingSocket as unknown as SocketCtor
    },
    { onWelcome: (_sessionId, _serverTimeMs, _heldBy, _arbiterSilent, consoleBuild) => welcomes.push(consoleBuild) }
  );
  conn.connect();
  const socket = RecordingSocket.last!;
  socket.open();
  const frame = decodeFrame(socket.sent[0]);
  expect(frame.type).toBe(FrameType.HELLO);
  const hello = JSON.parse(new TextDecoder().decode(frame.payload)) as Record<string, unknown>;
  return { conn, socket, hello, welcomes };
}

const welcomeFrame = (extra: Record<string, unknown>): Uint8Array =>
  encodeJsonFrame(FrameType.WELCOME, 0, { server_version: "0.1.0", session_id: "s-1", server_time_ms: 1, ...extra });

describe("HELLO: страница называет свою сборку", () => {
  let conn: Connection | null = null;

  afterEach(() => {
    conn?.close();
    conn = null;
  });

  it("имя есть — уходит в HELLO.build", () => {
    const opened = openConnection("f4b1b6e6a675");
    conn = opened.conn;
    expect(opened.hello.build).toBe("f4b1b6e6a675");
    expect(opened.hello.session_pin).toBe("123456");
  });

  it("имени нет или это не имя — поля build в HELLO нет", () => {
    for (const build of [null, undefined, "", "a b"]) {
      const opened = openConnection(build);
      expect("build" in opened.hello).toBe(false);
      opened.conn.close();
    }
  });
});

describe("WELCOME: консоль называет сборку, которую отдаёт", () => {
  let conn: Connection | null = null;

  afterEach(() => {
    conn?.close();
    conn = null;
  });

  it("client_build доходит до слушателя", () => {
    const opened = openConnection("aaaaaaaaaaaa");
    conn = opened.conn;
    opened.socket.receive(welcomeFrame({ client_build: "bbbbbbbbbbbb" }));
    expect(opened.welcomes).toEqual(["bbbbbbbbbbbb"]);
  });

  it("старый узел поля не шлёт, а мусор в нём именем не считается — null", () => {
    for (const extra of [{}, { client_build: null }, { client_build: 42 }, { client_build: "a b" }]) {
      const opened = openConnection("aaaaaaaaaaaa");
      opened.socket.receive(welcomeFrame(extra));
      expect(opened.welcomes).toEqual([null]);
      opened.conn.close();
    }
  });
});

describe("симулятор: мок-консоль называет сборку как узел", () => {
  let conn: Connection | null = null;
  let robot: MockRobot | null = null;

  afterEach(() => {
    conn?.close();
    robot?.stop();
    conn = null;
    robot = null;
  });

  async function welcomeFrom(clientBuild: string | null | undefined): Promise<string | null> {
    robot = new MockRobot({ clientBuild });
    robot.start();
    let consoleBuild: string | null | undefined;
    conn = new Connection(
      {
        url: "sim://mock",
        clientVersion: "test",
        build: SIM_PAGE_BUILD,
        pin: "000000",
        autoReconnect: false,
        WebSocketCtor: createMockWebSocketCtor(robot)
      },
      { onWelcome: (_sid, _time, _heldBy, _silent, build) => (consoleBuild = build) }
    );
    conn.connect();
    const startedAt = Date.now();
    while (consoleBuild === undefined) {
      if (Date.now() - startedAt > 2000) throw new Error("WELCOME не пришёл");
      await new Promise((resolve) => setTimeout(resolve, 5));
    }
    return consoleBuild;
  }

  it("сборка задана — она в WELCOME, и по правилу страница симулятора при ?sim_stale=1 устарела", async () => {
    const consoleBuild = await welcomeFrom(SIM_NEWER_BUILD);
    expect(consoleBuild).toBe(SIM_NEWER_BUILD);
    expect(isPageStale(SIM_PAGE_BUILD, consoleBuild)).toBe(true);
  });

  it("сборка не задана — поля нет, сверять не с чем", async () => {
    expect(await welcomeFrom(undefined)).toBeNull();
  });

  it("?sim_stale читается только как явное «да»", () => {
    expect(isSimStaleRequested("?sim=1&sim_stale=1")).toBe(true);
    expect(isSimStaleRequested("?sim=1&sim_stale=true")).toBe(true);
    expect(isSimStaleRequested("?sim=1")).toBe(false);
    expect(isSimStaleRequested("?sim=1&sim_stale=0")).toBe(false);
    expect(isSimStaleRequested("?sim=1&sim_stale")).toBe(false);
  });
});

describe("таблица статуса: ячейка «СБОРКА старая»", () => {
  const drawn: string[] = [];
  const IDLE_CELLS_INPUT: StatusCellsInput = {
    status: null,
    rttMs: null,
    fps: null,
    supervisorKnown: false,
    supervisorDegraded: false,
    teleopLabel: "unknown",
    navLine: null,
    pageStale: true
  };

  beforeAll(() => {
    const stubContext = {
      fillStyle: "",
      strokeStyle: "",
      lineWidth: 1,
      font: "",
      textAlign: "",
      textBaseline: "",
      fillRect: () => {},
      fillText: (text: string) => {
        drawn.push(text);
      },
      clearRect: () => {
        drawn.length = 0;
      },
      strokeRect: () => {},
      measureText: (text: string) => ({ width: text.length * 7 })
    } as unknown as CanvasRenderingContext2D;
    HTMLCanvasElement.prototype.getContext = function () {
      return stubContext;
    } as unknown as typeof HTMLCanvasElement.prototype.getContext;
  });

  it("ячейка — предупреждение, а подпись с значением влезают в одну колонку полным кеглем", () => {
    expect(PAGE_STALE_LINE.level).toBe("warn");
    const columnWidth = layoutStatusCells(formatStatusCells(IDLE_CELLS_INPUT), false).cells[0].w;
    const room = valueRoomPx(columnWidth, PAGE_STALE_LINE.label);
    expect(fitText(PAGE_STALE_LINE.value, room)).toEqual({ text: PAGE_STALE_LINE.value, px: STATUS_VALUE_PX });
  });

  it("устарела — ячейка рисуется сразу и последней; не устарела — её нет", () => {
    const hud = createStatusHud();
    expect(drawn).not.toContain(PAGE_STALE_LINE.label);

    const before = hud.redrawCount();
    hud.setPageStale(true);
    expect(hud.redrawCount()).toBe(before + 1);
    expect(drawn.slice(-2)).toEqual([PAGE_STALE_LINE.label, PAGE_STALE_LINE.value]);

    hud.setPageStale(true);
    expect(hud.redrawCount()).toBe(before + 1);

    hud.setPageStale(false);
    expect(hud.redrawCount()).toBe(before + 2);
    expect(drawn).not.toContain(PAGE_STALE_LINE.label);
    hud.dispose();
  });

  it("цель навигации важнее: пока она в шестой ячейке, «СБОРКА» ждёт и возвращается после неё", () => {
    const hud = createStatusHud();
    hud.setNav({ label: "NAV", value: "ПРИНЯТО", level: "ok" });
    hud.setPageStale(true);

    expect(drawn.slice(-2)).toEqual(["ЦЕЛЬ", "ПРИНЯТО"]);
    expect(drawn).not.toContain(PAGE_STALE_LINE.label);

    hud.setNav(null);
    expect(drawn.slice(-2)).toEqual([PAGE_STALE_LINE.label, PAGE_STALE_LINE.value]);
    hud.dispose();
  });
});
