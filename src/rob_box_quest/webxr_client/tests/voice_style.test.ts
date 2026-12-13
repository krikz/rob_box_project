// Стиль и язык речи оператора — две независимые оси (issue #5680).

import { describe, expect, it } from "vitest";
import {
  TRANSLATE_PRESET,
  initialVoiceStyle,
  llmStageHint,
  voicePipelineFields,
  voiceStyleFromAck,
  voiceStyleReducer,
  type VoiceStyleAction,
  type VoiceStyleDefaults,
  type VoiceStyleState
} from "../src/state/voice_style";
import type { VoiceLanguage, VoicePresetId } from "../src/wire/messages";

const DEFAULTS: VoiceStyleDefaults = { language: "ru", style: "technical" };
const STYLES: VoicePresetId[] = ["technical", "street", "caveman", "business", "philosopher", "lenin"];
const LANGUAGES: VoiceLanguage[] = ["ru", "en", "fr", "de", "zh", "hi"];

function after(...actions: VoiceStyleAction[]): VoiceStyleState {
  return actions.reduce((state, action) => voiceStyleReducer(state, action, DEFAULTS), initialVoiceStyle(DEFAULTS));
}

function wire(state: VoiceStyleState): { llm_enabled: boolean; preset: string; language: string } {
  const fields = voicePipelineFields(state, DEFAULTS);
  return { llm_enabled: fields.llmOn, preset: fields.preset, language: fields.language };
}

describe("what the robot is asked to do (the owner's table)", () => {
  it("no style, operator's language: verbatim, the LLM is not called", () => {
    expect(wire(after())).toEqual({ llm_enabled: false, preset: "", language: "ru" });
  });

  it("no style, another language: translation — picking the language is enough", () => {
    expect(wire(after({ kind: "lang", language: "hi" }))).toEqual({
      llm_enabled: true,
      preset: "translate",
      language: "hi"
    });
  });

  it("a style, operator's language: rewriting in the style", () => {
    expect(wire(after({ kind: "style", preset: "street" }))).toEqual({
      llm_enabled: true,
      preset: "street",
      language: "ru"
    });
  });

  it("a style and another language: the style in that language — «по понятиям на хинди»", () => {
    const expected = { llm_enabled: true, preset: "street", language: "hi" };

    expect(wire(after({ kind: "style", preset: "street" }, { kind: "lang", language: "hi" }))).toEqual(expected);
    expect(wire(after({ kind: "lang", language: "hi" }, { kind: "style", preset: "street" }))).toEqual(expected);
  });
});

describe("style and language do not touch each other", () => {
  it("picking a language keeps the style; picking a style keeps the language", () => {
    const state = after(
      { kind: "style", preset: "lenin" },
      { kind: "lang", language: "fr" },
      { kind: "style", preset: "caveman" },
      { kind: "lang", language: "de" }
    );

    expect(state.style).toBe("caveman");
    expect(state.language).toBe("de");
  });

  it("«Без стиля» with another language leaves the translation on", () => {
    const state = after({ kind: "style", preset: "street" }, { kind: "lang", language: "en" }, { kind: "style_off" });

    expect(state.style).toBeNull();
    expect(wire(state)).toEqual({ llm_enabled: true, preset: "translate", language: "en" });
  });

  it("back to the operator's language without a style: verbatim again", () => {
    const state = after({ kind: "lang", language: "en" }, { kind: "lang", language: "ru" });

    expect(wire(state)).toEqual({ llm_enabled: false, preset: "", language: "ru" });
  });

  it("back to the operator's language with a style: the style stays", () => {
    const state = after({ kind: "style", preset: "business" }, { kind: "lang", language: "zh" }, { kind: "lang", language: "ru" });

    expect(wire(state)).toEqual({ llm_enabled: true, preset: "business", language: "ru" });
  });

  it("a click on the translation preset is not a style: it means no style", () => {
    const state = after({ kind: "lang", language: "fr" }, { kind: "style", preset: TRANSLATE_PRESET });

    expect(state.style).toBeNull();
    expect(wire(state)).toEqual({ llm_enabled: true, preset: "translate", language: "fr" });
  });
});

describe("the LLM switch", () => {
  it("off: verbatim, the choice stays selected but is not applied", () => {
    const state = after({ kind: "style", preset: "street" }, { kind: "lang", language: "hi" }, { kind: "llm_toggle" });

    expect(state.llmOn).toBe(false);
    expect(state.style).toBe("street");
    expect(state.language).toBe("hi");
    expect(wire(state)).toEqual({ llm_enabled: false, preset: "", language: "hi" });
  });

  it("on again: the same choice is applied again", () => {
    const state = after(
      { kind: "style", preset: "street" },
      { kind: "lang", language: "hi" },
      { kind: "llm_toggle" },
      { kind: "llm_toggle" }
    );

    expect(wire(state)).toEqual({ llm_enabled: true, preset: "street", language: "hi" });
  });

  it("on with nothing chosen: the default style, so that the stage has something to do", () => {
    expect(wire(after({ kind: "llm_toggle" }))).toEqual({ llm_enabled: true, preset: "technical", language: "ru" });
  });

  it("on with nothing chosen now but a style chosen before: that style comes back", () => {
    const state = after({ kind: "style", preset: "philosopher" }, { kind: "style_off" }, { kind: "llm_toggle" });

    expect(wire(state)).toEqual({ llm_enabled: true, preset: "philosopher", language: "ru" });
  });

  it("picking a style or a language switches a switched-off stage back on", () => {
    const off = after({ kind: "style", preset: "street" }, { kind: "llm_toggle" });

    expect(voiceStyleReducer(off, { kind: "lang", language: "en" }, DEFAULTS).llmOn).toBe(true);
    expect(voiceStyleReducer(off, { kind: "style", preset: "lenin" }, DEFAULTS).llmOn).toBe(true);
  });
});

describe("what the server says", () => {
  it("voice_mode_ack that matches changes nothing", () => {
    const state = after({ kind: "lang", language: "hi" });

    expect(voiceStyleReducer(state, { kind: "llm_ack", on: true }, DEFAULTS)).toBe(state);
  });

  it("voice_mode_ack «LLM off» switches the stage off and keeps the choice", () => {
    const state = voiceStyleReducer(after({ kind: "style", preset: "street" }), { kind: "llm_ack", on: false }, DEFAULTS);

    expect(state.llmOn).toBe(false);
    expect(state.style).toBe("street");
  });

  it("voice_pipeline_ack with the translation preset is «no style» plus the language", () => {
    const state = voiceStyleFromAck(
      initialVoiceStyle(DEFAULTS),
      { llm_enabled: true, preset: "translate", language: "hi" },
      DEFAULTS,
      STYLES,
      LANGUAGES
    );

    expect(state).toMatchObject({ style: null, language: "hi", llmOn: true });
  });

  it("voice_pipeline_ack with a style and a language sets both", () => {
    const state = voiceStyleFromAck(
      initialVoiceStyle(DEFAULTS),
      { llm_enabled: true, preset: "street", language: "hi" },
      DEFAULTS,
      STYLES,
      LANGUAGES
    );

    expect(state).toMatchObject({ style: "street", language: "hi", llmOn: true, lastStyle: "street" });
  });

  it("voice_pipeline_ack «LLM off» does not erase the operator's choice", () => {
    const chosen = after({ kind: "style", preset: "street" }, { kind: "lang", language: "hi" }, { kind: "llm_toggle" });

    const state = voiceStyleFromAck(chosen, { llm_enabled: false, preset: "", language: "hi" }, DEFAULTS, STYLES, LANGUAGES);

    expect(state).toEqual(chosen);
  });

  it("an unknown preset or language in the ack is not taken", () => {
    const chosen = after({ kind: "style", preset: "street" });

    const state = voiceStyleFromAck(chosen, { llm_enabled: true, preset: "pirate", language: "tlh" }, DEFAULTS, STYLES, LANGUAGES);

    expect(state).toEqual(chosen);
  });

  it("an ack without llm_enabled only moves the language", () => {
    const state = voiceStyleFromAck(after({ kind: "style", preset: "street" }), { language: "de" }, DEFAULTS, STYLES, LANGUAGES);

    expect(state).toMatchObject({ style: "street", language: "de", llmOn: true });
  });
});

describe("the caption of the LLM switch says what the stage does", () => {
  it.each([
    [after(), "RU", "дословно"],
    [after({ kind: "lang", language: "hi" }), "HI", "перевод: HI"],
    [after({ kind: "style", preset: "street" }), "RU", "стиль"],
    [after({ kind: "style", preset: "street" }, { kind: "lang", language: "hi" }), "HI", "стиль + перевод: HI"],
    [after({ kind: "style", preset: "street" }, { kind: "lang", language: "hi" }, { kind: "llm_toggle" }), "HI", "дословно"]
  ])("%#", (state, label, expected) => {
    expect(llmStageHint(state, DEFAULTS, label)).toBe(expected);
  });
});
