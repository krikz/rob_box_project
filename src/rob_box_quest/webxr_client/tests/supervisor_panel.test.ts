// supervisor_panel (R14, ADR-0027 R14 + ADR-0028 §4): pure-логика и
// формат-парсер. Только чистые функции: parseSupervisorState (msgpack),
// hitTest (геометрия без Three.js),
// formatStateLine / formatDialogueToggle (UX-тексты).
//
// Render/Three.js не тестируем — jsdom не даёт WebGL, в остальных тестах
// пакета так же (см. bridge_environment.test.ts, status_hud.test.ts).
// msgpack-encoder свой — без зависимостей; структура совпадает с
// `decodeMsgpackMap` в src/wire/msgpack.ts.

import { describe, it, expect } from "vitest";
import {
  type SupervisorState,
  type AvatarMode,
  type Floor,
  UNKNOWN_STATE,
  computeButtonLayout,
  formatModeBadge,
  DIALOGUE_HINT_MAX_CHARS,
  PANEL_BUTTONS,
  formatDialogueToggle,
  hitTest,
  humanMode,
  isUnknownState,
  parseSupervisorState,
  shortHolderName,
  FLOOR_UNKNOWN_HINT,
  floorButtonLooks,
  floorHeldBySelf,
  floorOccupantLabel,
  holderWord,
  SUPERVISOR_FONT_PX,
  SUPERVISOR_PANEL_ANGLE_DEG,
  SUPERVISOR_PANEL_H_M,
  SUPERVISOR_PANEL_W_M
} from "../src/scene/supervisor_panel";
import { VOICE_PIPELINE_ANGLE_DEG } from "../src/scene/voice_pipeline_panel";
import { CONSOLE_HEIGHT_M, consolePose, sightAngles } from "../src/scene/console_layout";

/**
 * Минимальный msgpack-encoder для тестов: строки, числа, null, bool, map.
 * Соответствует тому, что умеет `decodeMsgpackMap` в src/wire/msgpack.ts.
 */
function pack(value: unknown): Uint8Array {
  const out: number[] = [];
  const encode = (v: unknown): void => {
    if (v === null) {
      out.push(0xc0);
      return;
    }
    if (typeof v === "boolean") {
      out.push(v ? 0xc3 : 0xc2);
      return;
    }
    if (typeof v === "number") {
      if (Number.isInteger(v) && v >= 0 && v <= 0x7f) {
        out.push(v & 0x7f);
        return;
      }
      if (Number.isInteger(v) && v >= -32 && v < 0) {
        out.push(0xe0 | (v & 0x1f));
        return;
      }
      if (Number.isInteger(v) && v >= 0 && v <= 0xffff) {
        out.push(0xcd, (v >>> 8) & 0xff, v & 0xff);
        return;
      }
      if (Number.isInteger(v) && v >= 0 && v <= 0xffffffff) {
        out.push(0xce, (v >>> 24) & 0xff, (v >>> 16) & 0xff, (v >>> 8) & 0xff, v & 0xff);
        return;
      }
      if (Number.isInteger(v) && v >= 0) {
        // Большие числа в тестах нам не нужны.
        throw new Error(`test pack: uint too large (${v})`);
      }
      throw new Error(`test pack: negative integer (${v})`);
    }
    if (typeof v === "string") {
      const bytes = new TextEncoder().encode(v);
      if (bytes.length <= 31) out.push(0xa0 | bytes.length);
      else if (bytes.length <= 0xffff) {
        out.push(0xda, (bytes.length >>> 8) & 0xff, bytes.length & 0xff);
      } else {
        throw new Error("test pack: string too long");
      }
      for (const b of bytes) out.push(b);
      return;
    }
    if (Array.isArray(v)) {
      if (v.length <= 15) out.push(0x90 | v.length);
      else out.push(0xdc, (v.length >>> 8) & 0xff, v.length & 0xff);
      for (const e of v) encode(e);
      return;
    }
    if (typeof v === "object") {
      const entries = Object.entries(v as Record<string, unknown>);
      if (entries.length <= 15) out.push(0x80 | entries.length);
      else throw new Error("test pack: map too large");
      for (const [k, val] of entries) {
        const kb = new TextEncoder().encode(k);
        if (kb.length <= 31) out.push(0xa0 | kb.length);
        else throw new Error("test pack: key too long");
        for (const b of kb) out.push(b);
        encode(val);
      }
      return;
    }
    throw new Error(`test pack: unsupported value ${typeof v}`);
  };
  encode(value);
  return new Uint8Array(out);
}

interface FloorSpec {
  held_by: { client_id: string; since_ms: number } | null;
  last_event: Floor["last_event"];
}

function buildFloor(spec: Partial<FloorSpec> = {}): Floor {
  return {
    held_by: spec.held_by ?? null,
    last_event: spec.last_event ?? null
  };
}

function buildState(over: {
  mode?: AvatarMode;
  teleop?: FloorSpec;
  voice?: FloorSpec;
  last_event?: string;
  last_event_ts_ms?: number;
}): SupervisorState {
  return {
    mode: over.mode ?? "off",
    teleop_floor: buildFloor(over.teleop),
    voice_floor: buildFloor(over.voice),
    last_event: over.last_event ?? "STATE_UPDATE",
    last_event_ts_ms: over.last_event_ts_ms ?? 1_700_000_000_000
  };
}

// ───────────────────────────── parseSupervisorState ─────────────────────────────

describe("parseSupervisorState — well-formed msgpack", () => {
  // Реалистичный диапазон timestamp: msgpack webxr_client поддерживает
  // int32 (0xd2 через 0xce→uint32) — выберем значение < 2^32.
  const TS = 1_700_000_000;

  it("decodes a complete state payload with held teleop", () => {
    const payload = pack({
      mode: "avatar_present",
      teleop: { held_by: { client_id: "quest:abc123", since_ms: TS }, last_event: "ACQUIRED" },
      voice: { held_by: null, last_event: "RELEASED" },
      last_event: "ACQUIRED",
      last_event_ts_ms: TS
    });
    const s = parseSupervisorState(payload);
    expect(s).not.toBeNull();
    expect(s!.mode).toBe("avatar_present");
    expect(s!.teleop_floor.held_by?.client_id).toBe("quest:abc123");
    expect(s!.teleop_floor.last_event).toBe("ACQUIRED");
    expect(s!.voice_floor.held_by).toBeNull();
    expect(s!.voice_floor.last_event).toBe("RELEASED");
    expect(s!.last_event).toBe("ACQUIRED");
    expect(s!.last_event_ts_ms).toBe(TS);
  });

  it("returns null on a broken payload", () => {
    // 0xcd 0x30 — стартовый байт, после которого нечего парсить.
    const s = parseSupervisorState(new Uint8Array([0xcd, 0x30, 0x00, 0x00]));
    expect(s).toBeNull();
  });

  it("substitutes sentinels for missing fields", () => {
    // mixed — реальный режим core.fsm.Mode. Раньше здесь стоял
    // voice_only: такого режима у автомата нет, и теперь он honestly
    // деградирует в off (см. тест ниже про неизвестный режим).
    const payload = pack({ mode: "mixed" });
    const s = parseSupervisorState(payload);
    expect(s).not.toBeNull();
    expect(s!.mode).toBe("mixed");
    expect(s!.teleop_floor.held_by).toBeNull();
    expect(s!.voice_floor.last_event).toBeNull();
    expect(s!.last_event).toBe("STATE_UPDATE");
    expect(typeof s!.last_event_ts_ms).toBe("number");
  });

  it("falls back to `off` for an unknown mode", () => {
    const payload = pack({ mode: "polymorphism_deprecated" });
    const s = parseSupervisorState(payload);
    expect(s!.mode).toBe("off");
  });

  it("recovers from a payload where mode key is absent", () => {
    const payload = pack({
      teleop: { held_by: null, last_event: null },
      voice: { held_by: null, last_event: null }
    });
    const s = parseSupervisorState(payload);
    expect(s!.mode).toBe("off");
  });
});

// ───────────────────────────── геометрия пульта ─────────────────────────────

describe("console geometry (issue #5550)", () => {
  it("is the right-hand console in front: no need to turn around to change the mode", () => {
    // Было −145°: за левым плечом, и в шлеме панель не открывалась вовсе.
    expect(SUPERVISOR_PANEL_ANGLE_DEG).toBeGreaterThan(0);
    expect(SUPERVISOR_PANEL_ANGLE_DEG).toBeLessThanOrEqual(45);
    const pose = consolePose(SUPERVISOR_PANEL_ANGLE_DEG);
    expect(pose.position.x).toBeGreaterThan(0);
    expect(pose.position.z).toBeLessThan(0);
    // Ниже линии глаз: экраны остаются перед глазами, пульт — под ними.
    expect(sightAngles(pose.position).elevationDeg).toBeLessThan(-20);
  });

  it("mirrors the voice console on the left", () => {
    expect(SUPERVISOR_PANEL_ANGLE_DEG).toBe(-VOICE_PIPELINE_ANGLE_DEG);
  });

  it("fills the console band and keeps the canvas aspect (512×640): buttons are not stretched", () => {
    expect(SUPERVISOR_PANEL_H_M).toBe(CONSOLE_HEIGHT_M);
    expect(SUPERVISOR_PANEL_W_M / SUPERVISOR_PANEL_H_M).toBeCloseTo(512 / 640, 6);
  });
});

// ───────────────────────────── hitTest ─────────────────────────────

describe("computeButtonLayout: every button is on the canvas and none overlap (issue #5550)", () => {
  // Раньше mode-кнопки забирали всю высоту, floor-строка «руль» ложилась под
  // тумблер диалога, а строка «голос» уходила за нижний край канваса.
  function allRects(layout: ReturnType<typeof computeButtonLayout>) {
    return [
      { name: "header", rect: layout.header },
      ...layout.modeButtons.map((b) => ({ name: b.buttonId, rect: b.rect })),
      { name: "floor:teleop:acquire", rect: layout.floors.teleop.acquire.rect },
      { name: "floor:teleop:release", rect: layout.floors.teleop.release.rect },
      { name: "floor:voice:acquire", rect: layout.floors.voice.acquire.rect },
      { name: "floor:voice:release", rect: layout.floors.voice.release.rect },
      { name: "dialogue:toggle", rect: layout.dialogueToggle.rect }
    ];
  }

  it.each([
    [512, 640],
    [512, 800],
    [384, 480]
  ])("canvas %i×%i", (W, H) => {
    const rects = allRects(computeButtonLayout(W, H));
    for (const { name, rect } of rects) {
      expect(rect.x, name).toBeGreaterThanOrEqual(0);
      expect(rect.y, name).toBeGreaterThanOrEqual(0);
      expect(rect.x + rect.w, name).toBeLessThanOrEqual(W);
      expect(rect.y + rect.h, name).toBeLessThanOrEqual(H);
    }
    for (let i = 0; i < rects.length; i += 1) {
      for (let j = i + 1; j < rects.length; j += 1) {
        const a = rects[i].rect;
        const b = rects[j].rect;
        const apart =
          a.x + a.w <= b.x + 1e-9 || b.x + b.w <= a.x + 1e-9 || a.y + a.h <= b.y + 1e-9 || b.y + b.h <= a.y + 1e-9;
        expect(apart, `${rects[i].name} ↔ ${rects[j].name}`).toBe(true);
      }
    }
  });

  it("three modes, four floor buttons and the dialogue toggle are all there", () => {
    const layout = computeButtonLayout(512, 640);
    expect(layout.modeButtons).toHaveLength(3);
    expect(allRects(layout)).toHaveLength(1 + 3 + 4 + 1);
  });

  it("every button is a ray target of at least 64 dmm on the console (512×640 canvas)", () => {
    const layout = computeButtonLayout(512, 640);
    const metresPerPixel = SUPERVISOR_PANEL_H_M / 640;
    const CONSOLE_DISTANCE_M = 1.2;
    for (const { name, rect } of allRects(layout).slice(1)) {
      const heightDmm = (rect.h * metresPerPixel * 1000) / CONSOLE_DISTANCE_M;
      expect(heightDmm, name).toBeGreaterThanOrEqual(64);
    }
  });

  it("all text on the console is at least 20 dmm — labels, hints and the refusal banner (issue #5550, этап 3)", () => {
    const dmmPerPx = (SUPERVISOR_PANEL_H_M / 640) * 1000 / 1.2;
    for (const [name, px] of Object.entries(SUPERVISOR_FONT_PX)) {
      expect(px * dmmPerPx, name).toBeGreaterThanOrEqual(20);
    }
  });

  it("a label and a hint both fit the height of the lowest button", () => {
    const layout = computeButtonLayout(512, 640);
    const lowest = Math.min(...allRects(layout).slice(1).map(({ rect }) => rect.h));
    // Подпись с отступом 10 px сверху, подсказка с отступом 9 px снизу, между ними не меньше 4 px.
    expect(10 + SUPERVISOR_FONT_PX.labelMax + 4 + SUPERVISOR_FONT_PX.hint + 9).toBeLessThanOrEqual(lowest);
  });
});

describe("hitTest (pure hit-rect detector)", () => {
  const W = 512;
  const H = 640;
  const layout = computeButtonLayout(W, H);

  it("hits every mode button at its centre", () => {
    const modes = ["mode:avatar_present", "mode:mixed", "mode:off"];
    expect(layout.modeButtons.map((b) => b.buttonId)).toEqual(modes);
    for (const [idx, m] of modes.entries()) {
      const r = layout.modeButtons[idx].rect;
      const cx = (r.x + r.w / 2) / W;
      const cy = (r.y + r.h / 2) / H;
      expect(hitTest(cx, cy, layout, W, H)).toBe(m);
    }
  });

  it("offers only modes the supervisor accepts (WIRE_MODES in arbiter_node.py)", () => {
    // `teleop_only` и `voice_only` в автомате нет: на эти кнопки он отвечал bad_request.
    const wireModes = ["off", "telegram_active", "avatar_present", "mixed"];
    for (const button of PANEL_BUTTONS.filter((b) => b.kind === "mode")) {
      expect(wireModes, button.label).toContain(button.key);
    }
  });

  it("hits the teleop acquire button at its centre", () => {
    const r = layout.floors.teleop.acquire.rect;
    expect(hitTest((r.x + r.w / 2) / W, (r.y + r.h / 2) / H, layout, W, H)).toBe(
      "floor:teleop:acquire"
    );
  });

  it("hits the voice release button at its centre", () => {
    const r = layout.floors.voice.release.rect;
    expect(hitTest((r.x + r.w / 2) / W, (r.y + r.h / 2) / H, layout, W, H)).toBe(
      "floor:voice:release"
    );
  });

  it("hits the dialogue toggle at its centre", () => {
    const r = layout.dialogueToggle.rect;
    expect(hitTest((r.x + r.w / 2) / W, (r.y + r.h / 2) / H, layout, W, H)).toBe(
      "dialogue:toggle"
    );
  });

  it("returns null just above the top-left corner (outside everything)", () => {
    expect(hitTest(0.001, 0.001, layout, W, H)).toBeNull();
  });

  it("treats right/bottom edges as outside (no NaN-trap on seams)", () => {
    const last = layout.modeButtons[layout.modeButtons.length - 1].rect;
    const xRight = (last.x + last.w) / W;
    const yMid = (last.y + last.h / 2) / H;
    expect(hitTest(xRight, yMid, layout, W, H)).toBeNull();
  });

  it("ignores non-finite coordinates", () => {
    expect(hitTest(NaN, 0.5, layout, W, H)).toBeNull();
    expect(hitTest(0.5, Infinity, layout, W, H)).toBeNull();
    expect(hitTest(-0.1, 0.5, layout, W, H)).toBeNull();
  });

  it("ignores a zero-sized canvas", () => {
    expect(hitTest(0.5, 0.5, layout, 0, 0)).toBeNull();
  });
});

// ───────────────────────────── format texts ─────────────────────────────

describe("formatModeBadge (заголовок панели)", () => {
  it("says there is no data before the first STATE_UPDATE", () => {
    expect(formatModeBadge(UNKNOWN_STATE)).toEqual({ text: "нет данных", known: false });
  });

  it("names the mode after STATE_UPDATE", () => {
    const badge = formatModeBadge(buildState({ mode: "avatar_present" }));
    expect(badge).toEqual({ text: "вы — оператор", known: true });
  });

  it("fits the header next to the title (464 px, 20 px font ≈ 12 px a character)", () => {
    for (const mode of ["off", "telegram_active", "avatar_present", "mixed"] as AvatarMode[]) {
      // Заголовок «РЕЖИМЫ» 28 px занимает ~105 px; режиму (22 px ≈ 13,2 px на знак) остаётся ~340 px.
      expect(formatModeBadge(buildState({ mode })).text.length * 13.2, mode).toBeLessThanOrEqual(340);
    }
  });
});

describe("formatDialogueToggle — honesty about voice_off semantics", () => {
  it("shows a generic placeholder before the first STATE_UPDATE", () => {
    const t = formatDialogueToggle(UNKNOWN_STATE, false);
    expect(t.label).toContain("…");
    expect(t.hint.toLowerCase()).toContain("неизвест");
  });

  it("ON-label is honest when voice is on", () => {
    const t = formatDialogueToggle(buildState({ mode: "avatar_present" }), false);
    expect(t.label).toContain("ВКЛ");
    expect(t.hint).toMatch(/микрофон/);
  });

  it("OFF-label is honest and explains which source it actually mutes", () => {
    // Сценарий: оператор жмёт «Диалог робота: ВЫКЛ» на панели — внутри
    // dialogue_node ставится voice_input_mode=off, и это глушит ТОЛЬКО
    // ReSpeaker (люди рядом), а не Quest-микрофон. Без честной подписи
    // оператор будет думать, что всё молчит.
    const t = formatDialogueToggle(buildState({ mode: "avatar_present" }), true);
    expect(t.label).toContain("ВЫКЛ");
    expect(t.hint).toMatch(/ReSpeaker|рядом/);
    expect(t.hint).toMatch(/очков|Quest|микрофон/);
  });

  it("every hint fits its button in one line", () => {
    const states: Array<[SupervisorState, boolean]> = [
      [UNKNOWN_STATE, false],
      [buildState({ mode: "avatar_present" }), false],
      [buildState({ mode: "avatar_present" }), true]
    ];
    for (const [state, voiceOff] of states) {
      const toggle = formatDialogueToggle(state, voiceOff);
      expect(toggle.hint.length, toggle.hint).toBeLessThanOrEqual(DIALOGUE_HINT_MAX_CHARS);
    }
    // Кнопки floor — в полширины: подсказке там вдвое меньше места.
    for (const button of PANEL_BUTTONS) {
      expect(button.hint.length, button.label).toBeLessThanOrEqual(Math.floor(DIALOGUE_HINT_MAX_CHARS / 2));
    }
  });
});

describe("humanMode / shortHolderName / floorOccupantLabel", () => {
  it("translates known modes", () => {
    expect(humanMode("off")).toBe("аватар выкл");
    expect(humanMode("avatar_present")).toBe("вы — оператор");
    expect(humanMode("mixed")).toBe("смешанный");
  });

  it("returns the original id when it fits in 8 chars", () => {
    expect(shortHolderName("tg:42")).toBe("tg:42");
    expect(shortHolderName("a")).toBe("a");
  });

  it("truncates ids longer than 8 chars to 6 chars + ellipsis", () => {
    expect(shortHolderName("quest:supersession")).toBe("quest:…");
    expect(shortHolderName("abcdefghijk")).toBe("abcdef…");
  });

  it("labels `свободно` for an empty floor", () => {
    expect(floorOccupantLabel({ held_by: null, last_event: null }, "quest:me")).toBe(
      "свободно"
    );
  });

  it("labels `у вас` for own floor, names someone else in words", () => {
    const mine = {
      held_by: { client_id: "quest:me", since_ms: 1 },
      last_event: "ACQUIRED" as const
    };
    const theirs = {
      held_by: { client_id: "tg:42", since_ms: 1 },
      last_event: "ACQUIRED" as const
    };
    expect(floorOccupantLabel(mine, "quest:me")).toBe("у вас");
    expect(floorOccupantLabel(theirs, "quest:me")).toBe("у Telegram");
  });
});

// issue #5840: пульт создавался без номера клиента (`selfClientId = "quest"`), а арбитр называет держателя
// `quest:<сеанс>` — свой руль пульт подписывал «у quest:…» и рисовал «Взять руль» запертой, пока таблица
// статуса рядом писала «РУЛЬ МОЙ».
describe("свой и чужой руль на пульте «РЕЖИМЫ» (issue #5840)", () => {
  const SESSION = "3f2b6c1e-0d5a-4f6e-9a55-2f1c7d9e8a10";
  const heldBy = (clientId: string): Floor => ({ held_by: { client_id: clientId, since_ms: 1 }, last_event: "ACQUIRED" });
  const free: Floor = { held_by: null, last_event: null };

  it("держатель `quest:<мой сеанс>` — это я, в каком бы виде страница ни знала свой номер", () => {
    const mine = heldBy(`quest:${SESSION}`);
    expect(floorHeldBySelf(mine, `quest:${SESSION}`)).toBe(true);
    expect(floorHeldBySelf(mine, SESSION)).toBe(true);
    expect(floorOccupantLabel(mine, `quest:${SESSION}`)).toBe("у вас");
  });

  it("прежнее сравнение со строкой «quest» своим руль не считало", () => {
    expect(floorHeldBySelf(heldBy(`quest:${SESSION}`), "quest")).toBe(false);
  });

  it("свой руль: «Отдать» подсвечена, «Взять» не заперта, подсказка «у вас»", () => {
    expect(floorButtonLooks(heldBy(`quest:${SESSION}`), `quest:${SESSION}`, false)).toEqual({
      acquire: "idle",
      release: "active",
      hint: "у вас"
    });
  });

  it("чужой руль: «Взять» заперта, держатель назван словом", () => {
    expect(floorButtonLooks(heldBy("quest:another-session"), `quest:${SESSION}`, false)).toEqual({
      acquire: "blocked",
      release: "idle",
      hint: "у другого мостика"
    });
    expect(floorButtonLooks(heldBy("telegram:7"), `quest:${SESSION}`, false).hint).toBe("у Telegram");
    expect(floorButtonLooks(heldBy("tg:42"), `quest:${SESSION}`, false).hint).toBe("у Telegram");
  });

  it("незнакомый номер держателя показан коротко, как пришёл: кто это, пульт не знает", () => {
    expect(holderWord("dashboard-operator-7")).toBe("dashbo…");
    expect(holderWord("cli")).toBe("cli");
    expect(floorButtonLooks(heldBy("cli"), `quest:${SESSION}`, false).hint).toBe("у cli");
  });

  it("свободный руль: обе кнопки доступны, «свободно»", () => {
    expect(floorButtonLooks(free, `quest:${SESSION}`, false)).toEqual({ acquire: "idle", release: "idle", hint: "свободно" });
  });

  it("своего номера ещё нет: руль занят, а чей — сказать нечем; «у другого» было бы выдумкой", () => {
    expect(floorButtonLooks(heldBy(`quest:${SESSION}`), null, false)).toEqual({
      acquire: "blocked",
      release: "idle",
      hint: "занято"
    });
  });

  it("состояние арбитра ещё не пришло: обе кнопки заперты, подсказка «нет данных», а не «свободно»", () => {
    expect(floorButtonLooks(free, `quest:${SESSION}`, true)).toEqual({
      acquire: "blocked",
      release: "blocked",
      hint: FLOOR_UNKNOWN_HINT
    });
    expect(FLOOR_UNKNOWN_HINT).toBe("нет данных");
  });

  it("каждая подсказка помещается в половинную кнопку своим кеглем", () => {
    const layout = computeButtonLayout(512, 640);
    // Подсказка рисуется с полями по 12 px; моноширинный — шаг знака 0,6 кегля.
    const room = layout.floors.teleop.acquire.rect.w - 24;
    for (const hint of ["у вас", "у другого мостика", "у Telegram", "свободно", "занято", FLOOR_UNKNOWN_HINT, "у dashbo…"]) {
      expect(hint.length * SUPERVISOR_FONT_PX.hint * 0.6, hint).toBeLessThanOrEqual(room);
    }
  });
});

describe("isUnknownState", () => {
  it("identifies the initial sentinel state", () => {
    expect(isUnknownState(UNKNOWN_STATE)).toBe(true);
  });
  it("rejects any real state", () => {
    expect(isUnknownState(buildState({ mode: "off" }))).toBe(false);
  });
});
