import { FALLBACK_PRESETS, LANG_LABELS, LANG_ORDER, type VoicePipelinePanelHandle } from "../scene/voice_pipeline_panel";
import type { CaptainBridgeOptions } from "../scene/captain_bridge";
import { canApply, canStopPreview, isInteractive, ttsAgentViews, ttsEmptyText, ttsFooterText,
  ttsHeaderText, ttsPageInfo, ttsRowViews, type TtsPickerState } from "../state/tts_picker_state";
import { parseVoiceState } from "../ui/voice_state_indicator";
import { bindHold, type DeskInput } from "./controls";
import { get, icon, button, put, line } from "./ui";

export const voiceMarkup = `
  <section id="d-voice" hidden><h2>Голос</h2>
    <div id="d-picker" hidden></div>
    <div id="d-pipeline">
      <h3>Микрофон</h3>
      <button id="d-wake">Слушать «ТАРС»</button>
      <p id="d-voice-hint"></p>
      <h3>Обработка речи</h3>
      <div class="d-row"><button id="d-stt">Распознавание</button><button id="d-llm">Языковая модель</button></div>
      <p id="d-stage"></p>
      <h3>Синтез</h3>
      <button id="d-tts">Выбрать голос</button>
      <h3>Язык</h3><div id="d-langs" class="d-row"></div>
      <h3>Стиль речи</h3><div id="d-styles" class="d-row"></div><p id="d-loading"></p>
    </div>
  </section>`;
export const talkMarkup = `
  <div class="d-talk">
    <small id="d-talk-status"></small>
    <div class="d-row"><button id="d-mic">${icon("mic")}<span id="d-mic-word">Микрофон</span></button>
      <button id="d-radio" title="Удерживайте для прямой передачи голоса">${icon("radio")}Рация</button>
      <button id="d-robot" title="Удерживайте, чтобы говорить голосом робота">${icon("voice")}Робот</button></div>
  </div>`;

type Setters = Pick<VoicePipelinePanelHandle,
  "setPresets" | "setLanguages" | "setCurrentLanguage" | "setCurrentPreset" | "setLoading" | "setSttOn" |
  "setLlmOn" | "setLlmStage" | "setCurrentVoice" | "setProgress">;

export function createVoice(opts: CaptainBridgeOptions, input: DeskInput, show: () => void) {
  const mic = get<HTMLButtonElement>("d-mic");
  const wake = get<HTMLButtonElement>("d-wake");
  let pending = false;
  let error = "";
  let progress = "";
  mic.onclick = async () => {
    pending = true;
    const starting = !input.state().mic;
    error = "";
    try {
      await input.microphone();
      if (starting && !input.state().mic) error = "Нет доступа к микрофону";
    } catch { error = "Микрофон недоступен"; }
    finally { pending = false; }
  };
  wake.onclick = input.wake;
  const holds = (["radio", "robot"] as const).map(key =>
    bindHold(get("d-" + key), () => input.talk(key), () => input.talk(null)));
  const sim = opts.rooms?.room() != null;
  put("d-voice-hint", sim ? "В SIM речь не распознаётся." : "Включите микрофон и разрешите обращение по имени для разговора с ТАРС.");
  function sync() {
    const s = input.state();
    mic.disabled = pending || !s.connected;
    wake.disabled = !s.mic || !s.connected;
    wake.classList.toggle("active", s.wake);
    mic.classList.toggle("active", s.mic);
    put("d-mic-word", s.mic ? "Выключить" : "Микрофон");
    get<HTMLButtonElement>("d-radio").disabled = get<HTMLButtonElement>("d-robot").disabled = wake.disabled;
    put("d-talk-status", pending ? "Запрашиваю доступ…" : error || progress ||
      (s.mic ? (s.wake ? "Слушаю «ТАРС» · " : "") + "Удерживайте кнопку для речи"
        : sim ? "SIM · Распознавание речи недоступно" : "Микрофон выключен"));
  }
  for (const kind of ["stt", "llm", "tts"] as const) {
    get("d-" + kind).onclick = () => opts.onPipelineAction?.({ kind });
  }
  const styles = get("d-styles"), languages = get("d-langs");
  let preset: string | null = null, language: string | null = null;
  function paint() {
    for (const key of styles.querySelectorAll("button")) key.classList.toggle("active", key.dataset.value === (preset || ""));
    for (const key of languages.querySelectorAll("button")) key.classList.toggle("active", key.dataset.value === language);
  }
  const voicePipeline: Setters = {
    setPresets(items) {
      const off = button("Без стиля", () => opts.onPipelineAction?.({ kind: "style_off" }));
      off.dataset.value = "";
      styles.replaceChildren(off, ...items.map(item => {
        const key = button(item.name, () => opts.onPipelineAction?.({ kind: "preset", preset: item.id }));
        key.dataset.value = item.id;
        return key;
      }));
      paint();
    },
    setLanguages(items) {
      languages.replaceChildren(...items.map(lang => {
        const key = button(LANG_LABELS[lang], () => opts.onPipelineAction?.({ kind: "lang", language: lang }));
        key.dataset.value = lang;
        return key;
      }));
      paint();
    },
    setCurrentLanguage(value) { language = value; paint(); },
    setCurrentPreset(value) { preset = value; paint(); },
    setLoading(value) { put("d-loading", value ? "Получаю настройки…" : ""); },
    setSttOn(value) { get("d-stt").classList.toggle("active", value === true); },
    setLlmOn(value) { get("d-llm").classList.toggle("active", value === true); },
    setLlmStage(stage) { put("d-stage", stage.hint || ""); },
    setCurrentVoice(value) { put("d-tts", (value || "Выбрать голос") + " ›"); },
    setProgress(value) { progress = value && value.level !== "idle" ? [value.label, value.hint].filter(Boolean).join(" · ") : ""; }
  };
  voicePipeline.setPresets([...FALLBACK_PRESETS]);
  voicePipeline.setLanguages([...LANG_ORDER]);
  const picker = get("d-picker");
  const send = opts.onTtsPickerAction;
  function close() {
    picker.hidden = true;
    get("d-pipeline").hidden = false;
  }
  function open() {
    show();
    picker.hidden = false;
    get("d-pipeline").hidden = true;
  }
  function renderTtsPicker(state: TtsPickerState) {
    if (state.phase === "closed") return close();
    const back = button("← Назад", () => { close(); send?.({ kind: "close" }); });
    picker.replaceChildren(back, line(ttsHeaderText(state), state.phase === "empty" ? ttsEmptyText(state) : ttsFooterText(state).text));
    if (state.agentsSupported) for (const item of ttsAgentViews(state)) {
      picker.append(button(item.text, () => send?.({ kind: "agent", agent: item.agent }), item.active));
    }
    for (const v of ttsRowViews(state)) {
      const row = document.createElement("div");
      row.className = "d-row";
      const pick = button((v.current ? "✓ " : "") + v.title, () => send?.({ kind: "select", voiceId: v.voiceId }), v.selected);
      pick.title = v.subtitle;
      const preview = button("▶", () => send?.({ kind: "preview", voiceId: v.voiceId }), v.previewing);
      preview.setAttribute("aria-label", "Прослушать " + v.title);
      preview.disabled = pick.disabled = !isInteractive(state);
      row.append(pick, preview);
      picker.append(row);
    }
    const { pages } = ttsPageInfo(state);
    if (pages > 1) {
      const pager = document.createElement("div");
      pager.className = "d-row";
      pager.append(button("←", () => send?.({ kind: "page", delta: -1 })),
        " " + (state.page + 1) + " / " + pages + " ", button("→", () => send?.({ kind: "page", delta: 1 })));
      picker.append(pager);
    }
    if (canStopPreview(state)) picker.append(button("Остановить", () => send?.({ kind: "stop" })));
    const apply = button("Применить", () => send?.({ kind: "apply" }));
    apply.disabled = !canApply(state);
    picker.append(apply);
  }
  return {
    voicePipeline, renderTtsPicker,
    isTtsPickerOpen: () => !picker.hidden, closeTtsPicker: close, openTtsPicker: open, openTtsPickerNearPipeline: open,
    setVoiceState: (payload: Uint8Array | null) => payload && parseVoiceState(payload),
    sync, dispose: () => holds.forEach(stop => stop())
  };
}
