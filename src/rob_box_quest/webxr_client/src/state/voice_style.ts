// Стиль и язык речи оператора — две независимые оси (issue #5680).
//
// Раньше перевод был одним из «стилей» пульта «ГОЛОС», а «Без стиля» выключал LLM-ступень целиком: выбран язык, но
// стиля нет — робот повторял сказанное дословно по-русски; выбор языка включал LLM с последним выбранным стилем, и
// вместо перевода оператор получал переписывание. Слова владельца после сеанса в шлеме 13.12.2026: «когда я выбираю
// язык, я уже сразу хочу переводить на тот язык, который выбрал, а стиль беседы — он как стиль: хочу общаться по
// понятиям на хинди — это нормально».
//
// Теперь у оператора два независимых выбора — стиль (или «Без стиля») и язык, — а что делает LLM-ступень, из них
// следует:
//
//   без стиля + язык по умолчанию → ступень выключена, робот повторяет дословно;
//   без стиля + другой язык       → перевод (пресет `translate` на проводе);
//   стиль     + любой язык        → переписывание в стиле на выбранном языке.
//
// Тумблер LLM остаётся выключателем ступени: выключен — дословно, выбранные стиль и язык остаются выбранными, но не
// применяются. Робот и протокол не менялись: супервизор (`rob_box_supervisor/grip_pipeline.py`) давно принимает
// `{llm_enabled, preset, language}` и собирает просьбу «в стиле … на языке …».
//
// Модуль — чистые функции; команды и пульт ведёт main.ts.

import type { VoiceLanguage, VoicePresetId } from "../wire/messages";

/** Пресет перевода: на пульте его нет — это выбор языка без стиля. */
export const TRANSLATE_PRESET: VoicePresetId = "translate";

export interface VoiceStyleDefaults {
  /** Язык, на котором оператор говорит: на него переводить нечего. */
  language: VoiceLanguage;
  /** Стиль, который включает тумблер LLM, когда оператор ещё ничего не выбирал. */
  style: VoicePresetId;
}

export interface VoiceStyleState {
  /** Выбранный стиль; `null` — «Без стиля». Пресета перевода здесь не бывает. */
  style: VoicePresetId | null;
  language: VoiceLanguage;
  /** LLM-ступень включена. `false` при выбранных стиле или языке — оператор выключил её тумблером. */
  llmOn: boolean;
  /** Последний выбранный стиль: его возвращает тумблер LLM, когда включать больше нечего. */
  lastStyle: VoicePresetId | null;
}

export type VoiceStyleAction =
  /** Клик по стилю. */
  | { kind: "style"; preset: VoicePresetId }
  /** Клик по «Без стиля». */
  | { kind: "style_off" }
  /** Клик по языку. */
  | { kind: "lang"; language: VoiceLanguage }
  /** Клик по тумблеру LLM. */
  | { kind: "llm_toggle" }
  /** Сервер сказал, включена ли LLM-ступень (`voice_mode_ack`). */
  | { kind: "llm_ack"; on: boolean };

export function initialVoiceStyle(defaults: VoiceStyleDefaults): VoiceStyleState {
  return { style: null, language: defaults.language, llmOn: false, lastStyle: null };
}

/** Есть ли LLM-ступени что делать: выбран стиль или язык, отличный от языка оператора. */
export function llmHasWork(state: VoiceStyleState, defaults: VoiceStyleDefaults): boolean {
  return state.style !== null || state.language !== defaults.language;
}

function withLlmFollowingWork(state: VoiceStyleState, defaults: VoiceStyleDefaults): VoiceStyleState {
  return { ...state, llmOn: llmHasWork(state, defaults) };
}

function withSomeStyle(state: VoiceStyleState, defaults: VoiceStyleDefaults): VoiceStyleState {
  const style = state.lastStyle ?? defaults.style;
  return { ...state, style, lastStyle: style, llmOn: true };
}

export function voiceStyleReducer(
  state: VoiceStyleState,
  action: VoiceStyleAction,
  defaults: VoiceStyleDefaults
): VoiceStyleState {
  switch (action.kind) {
    case "style":
      // Перевод — не стиль: такой клик (старый пульт, чужой список пресетов) значит «без стиля».
      if (action.preset === TRANSLATE_PRESET) return withLlmFollowingWork({ ...state, style: null }, defaults);
      return { ...state, style: action.preset, lastStyle: action.preset, llmOn: true };
    case "style_off":
      return withLlmFollowingWork({ ...state, style: null }, defaults);
    case "lang":
      return withLlmFollowingWork({ ...state, language: action.language }, defaults);
    case "llm_toggle":
      if (state.llmOn) return { ...state, llmOn: false };
      // Включить ступень, которой нечего делать, нельзя: возвращаем последний стиль.
      return llmHasWork(state, defaults) ? { ...state, llmOn: true } : withSomeStyle(state, defaults);
    case "llm_ack":
      if (action.on === state.llmOn) return state;
      if (!action.on) return { ...state, llmOn: false };
      return llmHasWork(state, defaults) ? { ...state, llmOn: true } : withSomeStyle(state, defaults);
  }
}

/** Что уходит супервизору в `voice_pipeline`. */
export interface VoicePipelineFields {
  llmOn: boolean;
  preset: VoicePresetId | "";
  language: VoiceLanguage;
}

export function voicePipelineFields(state: VoiceStyleState, defaults: VoiceStyleDefaults): VoicePipelineFields {
  if (!state.llmOn || !llmHasWork(state, defaults)) return { llmOn: false, preset: "", language: state.language };
  return { llmOn: true, preset: state.style ?? TRANSLATE_PRESET, language: state.language };
}

/**
 * Состояние пульта по подтверждению супервизора (`voice_pipeline_ack`): что он на самом деле применил.
 *
 * `preset: "translate"` — это «без стиля» с переводом; пустой пресет при включённой ступени — тоже «без стиля».
 * Выключенная ступень выбора оператора не стирает: стиль и язык остаются выбранными, но не применяются.
 * Пресет не из списка `knownStyles` и чужой язык не принимаются — остаётся прежнее.
 */
export function voiceStyleFromAck(
  state: VoiceStyleState,
  ack: { llm_enabled?: unknown; preset?: unknown; language?: unknown },
  defaults: VoiceStyleDefaults,
  knownStyles: ReadonlyArray<VoicePresetId>,
  knownLanguages: ReadonlyArray<VoiceLanguage>
): VoiceStyleState {
  let next = state;
  if (typeof ack.language === "string" && (knownLanguages as readonly string[]).includes(ack.language)) {
    next = { ...next, language: ack.language as VoiceLanguage };
  }
  if (typeof ack.llm_enabled !== "boolean") return next;
  if (!ack.llm_enabled) return { ...next, llmOn: false };
  if (ack.preset === "" || ack.preset === TRANSLATE_PRESET) {
    next = { ...next, style: null };
  } else if (typeof ack.preset === "string" && (knownStyles as readonly string[]).includes(ack.preset)) {
    next = { ...next, style: ack.preset as VoicePresetId, lastStyle: ack.preset as VoicePresetId };
  }
  return withLlmFollowingWork(next, defaults);
}

/** Подпись тумблера LLM: что ступень делает сейчас. `languageLabel` — как язык назван на его кнопке. */
export function llmStageHint(state: VoiceStyleState, defaults: VoiceStyleDefaults, languageLabel: string): string {
  if (!state.llmOn) return "дословно";
  const translating = state.language !== defaults.language;
  if (state.style === null) return translating ? `перевод: ${languageLabel}` : "дословно";
  return translating ? `стиль + перевод: ${languageLabel}` : "стиль";
}
