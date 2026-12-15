// Пульт «РЕЖИМЫ» знает номер своего клиента (issue #5840).
//
// Пульт создавался без номера (`selfClientId = "quest"`), а арбитр называет держателя `quest:<сеанс>`: свой руль
// пульт подписывал «у quest:…» и рисовал «Взять руль» запертой, пока таблица статуса рядом писала «РУЛЬ МОЙ».
// Чистые правила — в supervisor_panel.test.ts; здесь — что пульт рисует и что main.ts передаёт ему номер.

import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import {
  computeButtonLayout,
  createSupervisorPanel,
  type SupervisorState
} from "../src/scene/supervisor_panel";

const here = dirname(fileURLToPath(import.meta.url));
const mainSource = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");
const bridgeSource = readFileSync(join(here, "..", "src", "scene", "captain_bridge.ts"), "utf-8");

const SESSION = "3f2b6c1e-0d5a-4f6e-9a55-2f1c7d9e8a10";
const ACCENT = "#2ec27e";
const BLOCKED = "#1c2127";

interface Fill {
  style: string;
  x: number;
  y: number;
  w: number;
  h: number;
}

let texts: string[] = [];
let fills: Fill[] = [];
let originalGetContext: HTMLCanvasElement["getContext"];

beforeEach(() => {
  texts = [];
  fills = [];
  originalGetContext = HTMLCanvasElement.prototype.getContext;
  const recording = {
    fillStyle: "",
    strokeStyle: "",
    lineWidth: 1,
    font: "",
    textAlign: "",
    textBaseline: "",
    clearRect: () => {},
    strokeRect: () => {},
    fillRect(this: { fillStyle: string }, x: number, y: number, w: number, h: number) {
      fills.push({ style: this.fillStyle, x, y, w, h });
    },
    fillText: (text: string) => {
      texts.push(text);
    },
    measureText: (text: string) => ({ width: text.length * 7 })
  } as unknown as CanvasRenderingContext2D;
  HTMLCanvasElement.prototype.getContext = function () {
    return recording;
  } as unknown as HTMLCanvasElement["getContext"];
});

afterEach(() => {
  HTMLCanvasElement.prototype.getContext = originalGetContext;
});

function stateWithWheel(clientId: string | null): SupervisorState {
  return {
    mode: "avatar_present",
    teleop_floor: { held_by: clientId === null ? null : { client_id: clientId, since_ms: 5 }, last_event: null },
    voice_floor: { held_by: null, last_event: null },
    last_event: "STATE_UPDATE",
    last_event_ts_ms: 1_700_000_000_000
  };
}

/** Чем залита кнопка: последняя заливка её прямоугольника. */
function fillOf(rect: { x: number; y: number; w: number; h: number }): string | undefined {
  return [...fills].reverse().find((fill) => fill.x === rect.x && fill.y === rect.y && fill.w === rect.w && fill.h === rect.h)
    ?.style;
}

describe("пульт «РЕЖИМЫ»: свой руль", () => {
  const floors = computeButtonLayout(512, 640).floors;

  it("пока номера клиента нет, пульт не называет руль ни своим, ни чужим", () => {
    const panel = createSupervisorPanel();
    panel.setState(stateWithWheel(`quest:${SESSION}`));
    expect(texts.filter((text) => text === "занято")).toHaveLength(2);
    expect(texts).not.toContain("у вас");
    expect(texts.some((text) => text.startsWith("у quest"))).toBe(false);
    panel.dispose();
  });

  it("номер пришёл — под кнопками руля «у вас», «Отдать руль» подсвечена, «Взять руль» не заперта", () => {
    const panel = createSupervisorPanel();
    panel.setState(stateWithWheel(`quest:${SESSION}`));
    const before = panel.redrawCount();
    texts = [];
    fills = [];

    panel.setSelfClientId(`quest:${SESSION}`);

    expect(panel.redrawCount()).toBe(before + 1);
    expect(texts.filter((text) => text === "у вас")).toHaveLength(2);
    expect(texts).not.toContain("занято");
    expect(fillOf(floors.teleop.release.rect)).toBe(ACCENT);
    expect(fillOf(floors.teleop.acquire.rect)).not.toBe(BLOCKED);
    // Голос свободен: его кнопки не подсвечены и не заперты.
    expect(texts.filter((text) => text === "свободно")).toHaveLength(2);
    expect(fillOf(floors.voice.release.rect)).not.toBe(ACCENT);
    panel.dispose();
  });

  it("тот же номер ещё раз — без перерисовки; номер снят при обрыве — «занято» возвращается", () => {
    const panel = createSupervisorPanel();
    panel.setState(stateWithWheel(`quest:${SESSION}`));
    panel.setSelfClientId(`quest:${SESSION}`);
    const drawn = panel.redrawCount();

    panel.setSelfClientId(`quest:${SESSION}`);
    expect(panel.redrawCount()).toBe(drawn);

    texts = [];
    panel.setSelfClientId(null);
    expect(panel.redrawCount()).toBe(drawn + 1);
    expect(texts.filter((text) => text === "занято")).toHaveLength(2);
    panel.dispose();
  });

  it("руль у другого сеанса мостика: «Взять руль» заперта, держатель назван словом", () => {
    const panel = createSupervisorPanel();
    panel.setSelfClientId(`quest:${SESSION}`);
    texts = [];
    fills = [];
    panel.setState(stateWithWheel("quest:0a1b2c3d-another"));
    expect(texts.filter((text) => text === "у другого мостика")).toHaveLength(2);
    expect(fillOf(floors.teleop.acquire.rect)).toBe(BLOCKED);
    expect(fillOf(floors.teleop.release.rect)).not.toBe(ACCENT);
    panel.dispose();
  });
});

describe("main.ts и сцена: кто даёт пульту номер клиента", () => {
  const flat = mainSource.replace(/\s+/g, " ");

  it("после WELCOME пульт получает тот же номер, что и таблица статуса", () => {
    expect(flat).toMatch(
      /supervisorMyClientId = questServerClientId\(sessionId\);( \/\/[^;]*?)? bridge\.supervisorPanel\.setSelfClientId\(supervisorMyClientId\);/
    );
  });

  it("при обрыве связи номер снимается и у пульта", () => {
    expect(flat).toContain("supervisorMyClientId = null; bridge.supervisorPanel.setSelfClientId(null);");
  });

  it("сцена создаёт пульт без выдуманного номера", () => {
    expect(bridgeSource).toContain("const supervisorPanel = createSupervisorPanel();");
  });
});
