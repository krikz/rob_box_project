// Голос ТАРС и голос личности — раздельно (issue #5827, слово владельца 15.12 22:51Z: «я хочу сам менять голос тарсу
// и личности»). Робот различает голоса агентов — в `voice_list` есть `operator_voice` (пусть null); тогда в меню «ГОЛОС»
// вместо заголовка переключатель «ЛИЧНОСТЬ | ТАРС». Нет поля — старый робот: меню как было.

import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { createTtsPickerMenu } from "../src/scene/tts_picker_menu";
import {
  INITIAL_TTS_PICKER_STATE,
  OPERATOR_VOICE_INHERITED,
  agentTargetId,
  agentVoiceId,
  parseTtsTargetId,
  ttsAgentViews,
  ttsFooterText,
  ttsHeaderText,
  ttsPickerReducer,
  ttsRowViews,
  voiceName,
  type TtsPickerAction,
  type TtsPickerState
} from "../src/state/tts_picker_state";
import type { VoiceInfo } from "../src/wire/messages";

let drawn: string[] = [];
let originalGetContext: HTMLCanvasElement["getContext"];

beforeEach(() => {
  drawn = [];
  originalGetContext = HTMLCanvasElement.prototype.getContext;
  HTMLCanvasElement.prototype.getContext = vi.fn(() => {
    const store: Record<string | symbol, unknown> = {};
    return new Proxy(store, {
      get(target, prop) {
        if (prop in target) return target[prop];
        if (prop === "fillText") return (text: string) => drawn.push(text);
        // Ширина строки: отметка «СЕЙЧАС» отмеряет место у подписи строки голоса.
        if (prop === "measureText") return (text: string) => ({ width: text.length * 10 });
        return () => undefined;
      },
      set(target, prop, value) {
        target[prop] = value;
        return true;
      }
    });
  }) as unknown as HTMLCanvasElement["getContext"];
});

afterEach(() => {
  HTMLCanvasElement.prototype.getContext = originalGetContext;
});

const VOICES: VoiceInfo[] = Array.from({ length: 8 }, (_, index) => ({
  voice_id: `voice${index}`,
  display_name: `Голос ${index}`,
  language: "ru-RU",
  gender: "female",
  provider: "yandex"
}));

function stateOf(actions: TtsPickerAction[]): TtsPickerState {
  return actions.reduce((state, action) => ttsPickerReducer(state, action), INITIAL_TTS_PICKER_STATE);
}

const open = (operatorVoice?: string | null): TtsPickerAction[] => [
  { kind: "open" },
  { kind: "voice_list", voices: VOICES, activeVoice: "voice1", activeProvider: "yandex", operatorVoice }
];

describe("состояние: чей голос меняем", () => {
  it("старый робот (нет operator_voice): переключателя нет, переключение не действует", () => {
    const state = stateOf([...open(), { kind: "agent", agent: "operator" }]);
    expect(state.agentsSupported).toBe(false);
    expect(state.agent).toBe("personality");
    expect(ttsAgentViews(state)).toEqual([]);
    expect(ttsHeaderText(state)).toBe("ГОЛОС РОБОТА · yandex · сейчас: Голос 1");
  });

  it("ТАРС своего голоса не выбирал — говорит голосом личности, так и написано", () => {
    const state = stateOf(open(null));
    expect(state.agentsSupported).toBe(true);
    expect(ttsAgentViews(state)).toEqual([
      { agent: "personality", text: "ЛИЧНОСТЬ · Голос 1", active: true },
      { agent: "operator", text: `ТАРС · ${OPERATOR_VOICE_INHERITED}`, active: false }
    ]);
    const operator = ttsPickerReducer(state, { kind: "agent", agent: "operator" });
    expect(ttsHeaderText(operator)).toBe(`ГОЛОС ТАРС · yandex · сейчас: ${OPERATOR_VOICE_INHERITED}`);
    expect(ttsFooterText(operator).text).toBe("ТАРС говорит голосом личности — выберите ему свой");
    // Голос, которым ТАРС говорит на деле, — голос личности: строка «СЕЙЧАС» на нём.
    expect(ttsRowViews(operator).find((row) => row.current)?.voiceId).toBe("voice1");
  });

  it("переключение: выбор снят, список — на странице с голосом агента", () => {
    const state = stateOf([...open("voice7"), { kind: "select", voiceId: "voice2" }]);
    expect(state.page).toBe(0);
    const operator = ttsPickerReducer(state, { kind: "agent", agent: "operator" });
    expect(operator.agent).toBe("operator");
    expect(operator.selectedVoiceId).toBeNull();
    expect(operator.page).toBe(1);
    expect(agentVoiceId(operator)).toBe("voice7");
    expect(ttsRowViews(operator).find((row) => row.current)?.voiceId).toBe("voice7");
  });

  it("ack с agent=operator меняет голос ТАРС, голос личности — прежний; без agent — голос личности", () => {
    const operator = stateOf([
      ...open(null),
      { kind: "agent", agent: "operator" },
      { kind: "select", voiceId: "voice3" },
      { kind: "apply_sent", voiceId: "voice3" }
    ]);
    expect(ttsFooterText(operator)).toEqual({ text: "ПРИМЕНЯЮ ТАРС: Голос 3…", level: "warn" });
    const acked = ttsPickerReducer(operator, { kind: "voice_set_ack", voiceId: "voice3", agent: "operator" });
    expect(acked.operatorVoiceId).toBe("voice3");
    expect(acked.currentVoiceId).toBe("voice1");
    const personality = ttsPickerReducer(acked, { kind: "voice_set_ack", voiceId: "voice4" });
    expect(personality.currentVoiceId).toBe("voice4");
    expect(personality.operatorVoiceId).toBe("voice3");
  });

  it("разрыв связи: различает ли робот голоса — скажет новый список; чей голос меняли — помнится", () => {
    const state = stateOf([...open("voice7"), { kind: "agent", agent: "operator" }, { kind: "disconnected" }]);
    expect(state.agentsSupported).toBe(false);
    expect(state.operatorVoiceId).toBeNull();
    expect(state.agent).toBe("operator");
    const back = ttsPickerReducer(state, { kind: "voice_list", voices: VOICES, activeVoice: "voice1", operatorVoice: "voice7" });
    expect(back.agent).toBe("operator");
    // Робот откатили на старый — меню снова про голос робота целиком.
    const old = ttsPickerReducer(state, { kind: "voice_list", voices: VOICES, activeVoice: "voice1" });
    expect(old.agent).toBe("personality");
  });

  it("цели луча переключателя", () => {
    expect(parseTtsTargetId(agentTargetId("operator"))).toEqual({ kind: "agent", agent: "operator" });
    expect(parseTtsTargetId(agentTargetId("personality"))).toEqual({ kind: "agent", agent: "personality" });
    expect(parseTtsTargetId("tts:agent:robot")).toBeNull();
  });
});

describe("меню: переключатель вместо заголовка", () => {
  it("робот различает голоса — две плашки и две цели луча; применяется голос — переключатель не ловит луч", () => {
    const menu = createTtsPickerMenu();
    menu.show({ x: 0, y: 1, z: -1 } as never, 0);
    const state = stateOf(open(null));
    menu.render(state);
    const ids = menu.targets().map((target) => target.id);
    expect(ids).toContain(agentTargetId("personality"));
    expect(ids).toContain(agentTargetId("operator"));
    expect(drawn).toContain("ЛИЧНОСТЬ · Голос 1");
    expect(drawn).toContain(`ТАРС · ${OPERATOR_VOICE_INHERITED}`);
    const applying = ttsPickerReducer(ttsPickerReducer(state, { kind: "select", voiceId: "voice2" }), {
      kind: "apply_sent",
      voiceId: "voice2"
    });
    menu.render(applying);
    expect(menu.targets().map((target) => target.id)).not.toContain(agentTargetId("operator"));
    menu.dispose();
  });

  it("старый робот — заголовок, как было, целей переключателя нет", () => {
    const menu = createTtsPickerMenu();
    menu.show({ x: 0, y: 1, z: -1 } as never, 0);
    menu.render(stateOf(open()));
    expect(menu.targets().map((target) => target.id)).not.toContain(agentTargetId("operator"));
    expect(drawn).toContain("ГОЛОС РОБОТА · yandex · сейчас: Голос 1");
    menu.dispose();
  });
});

describe("имена голосов словами оператора (#5837)", () => {
  it("display_name из списка, без списка — id как есть", () => {
    expect(voiceName(VOICES, "voice2")).toBe("Голос 2");
    expect(voiceName([], "English_Jovialman")).toBe("English_Jovialman");
    expect(voiceName(VOICES, "нет такого")).toBe("нет такого");
  });

  it("проводка main.ts: пульт «ГОЛОС» — имя голоса; ack голоса ТАРС не трогает голос робота", () => {
    const here = dirname(fileURLToPath(import.meta.url));
    const main = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");
    const panelCalls = main.match(/bridge\.voicePipeline\.setCurrentVoice\(([^)]*\))?\)/g) ?? [];
    expect(panelCalls.length).toBeGreaterThanOrEqual(3);
    for (const call of panelCalls) expect(call).toMatch(/setCurrentVoice\(voiceName\(ttsState\.voices, /);
    expect(main).toMatch(/ack\.voice_id && ack\.agent !== "operator"\)/);
  });
});
