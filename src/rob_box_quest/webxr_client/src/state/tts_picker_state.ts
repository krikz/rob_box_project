// Чистая модель состояния TTS picker'а (AV-27 / issue #1919, карточка t_a4cdf35f).
//
// Wire-контракт — `wire/messages.ts` (list_voices / set_voice / preview_voice +
// события voice_list / voice_set_ack / voice_set_nack / preview_voice_audio /
// preview_voice_done / preview_voice_error). Здесь НЕТ ни three.js, ни DOM:
// только состояние и переходы, чтобы 3D-меню (`scene/tts_picker_menu.ts`) и
// `main.ts` были тонкими применителями (тот же приём, что в
// `state/supervisor_state.ts` → `supervisorEffect`).
//
// Пять UI-состояний карточки:
//   1. loading    — открыли меню, отправили list_voices, ответа ещё нет;
//   2. empty      — сервер ответил `{voices: []}` → честный текст
//                   EMPTY_VOICES_TEXT, никаких выдуманных голосов;
//   3. ready      — список есть, текущий голос подсвечен;
//   4. previewing — идёт preview: progress по seq/total + кнопка STOP;
//   5. applying   — set_voice отправлен, UI залочен до ack/nack.
//
// Честность (ADR-0018): пока сервер не ответил, `currentVoiceId` = null и в
// UI прочерк, а не «первый голос из списка». Ошибку сервера показываем
// текстом reason, а не «применилось».

import type { VoiceInfo, VoicePreset } from "../wire/messages";

/**
 * Текст пустого состояния. Смысл — из карточки AV-27 (#1919): список пуст, потому что провайдер его не отдаёт;
 * это не то же, что «голосов нет». По-русски — с issue #5827, как всё меню.
 */
export const EMPTY_VOICES_TEXT = "Провайдер не отдаёт список голосов";

/**
 * Списка нет, и провайдер тут ни при чём: консоль не получила его от робота или источник списка пропал
 * (`voice_list.error`, issue #5831). Раньше и этот случай назывался «провайдер не отдаёт список».
 */
export const NO_VOICE_LIST_TEXT = "Робот не прислал список голосов";

/** Что написать на месте списка, когда он пуст. */
export function ttsEmptyText(state: Pick<TtsPickerState, "listUnavailable">): string {
  return state.listUnavailable !== null ? NO_VOICE_LIST_TEXT : EMPTY_VOICES_TEXT;
}

/** Имя меню в заголовке: выбирают голос, которым говорит робот. */
export const TTS_MENU_TITLE = "ГОЛОС РОБОТА";

/**
 * Чей голос меняем (слово владельца 15.12 22:51Z: «я хочу сам менять голос тарсу и личности»): личности (`personality`
 * — она говорит с людьми у робота) или ТАРС (`operator` — он отвечает оператору). Имена — как у ядра
 * (`set_voice.agent`, `voice_set_ack.agent`; голос ТАРС — `voice_list.operator_voice`).
 */
export type VoiceAgent = "personality" | "operator";

/** Подписи агентов в меню. */
export const VOICE_AGENT_WORDS: Readonly<Record<VoiceAgent, string>> = { personality: "ЛИЧНОСТЬ", operator: "ТАРС" };

/** Заголовок меню, когда робот различает голоса агентов: чей голос выбирают. */
const VOICE_AGENT_TITLES: Readonly<Record<VoiceAgent, string>> = {
  personality: "ГОЛОС ЛИЧНОСТИ",
  operator: "ГОЛОС ТАРС"
};

/** ТАРС своего голоса не выбирал — говорит голосом личности. */
export const OPERATOR_VOICE_INHERITED = "как у личности";

/**
 * Имя голоса словами оператора (#5837): `display_name` из списка («Весельчак»), а не служебный id провайдера
 * («English_Jovialman»). Голоса нет в списке (список ещё не пришёл) — id как есть: выдумывать имя нельзя.
 */
export function voiceName(voices: ReadonlyArray<VoiceInfo>, voiceId: string): string {
  const voice = voices.find((item) => item.voice_id === voiceId);
  return voice?.display_name || voiceId;
}

/**
 * Причины отказа сервера по-русски (issue #5827). Коды — из `voice_set_nack` и `preview_voice_error`
 * (ws_server.py, quest_node.py). Неизвестный код показывается как есть: выдумывать объяснение нельзя.
 */
const TTS_ERROR_REASONS: Readonly<Record<string, string>> = {
  rate_limited: "слишком часто, подождите",
  timeout: "робот не ответил",
  too_many: "уже играет другой голос",
  too_many_concurrent_previews: "уже играет другой голос",
  tts_unreachable: "синтез речи недоступен",
  voice_unavailable: "голос недоступен",
  "not connected": "нет связи с консолью"
};

/** Страница списка, на которой стоит голос; голоса в списке нет — первая. */
export function pageOfVoice(voices: ReadonlyArray<VoiceInfo>, voiceId: string | null): number {
  const index = voiceId === null ? -1 : voices.findIndex((voice) => voice.voice_id === voiceId);
  return index < 0 ? 0 : Math.floor(index / PAGE_SIZE);
}

/** Строка ошибки для подвала меню. */
export function ttsErrorText(reason: string): string {
  return `ОШИБКА: ${TTS_ERROR_REASONS[reason] ?? reason}`;
}

/** Фраза, которой озвучиваем preview. Короткая: preview — не спектакль. */
export const PREVIEW_TEXT = "Привет, оператор. Это проверка голоса.";

/** Префикс id целей указателя — чтобы не путать со `menu:` (stream_menu). */
export const TTS_TARGET_PREFIX = "tts:";

export type TtsPickerPhase = "closed" | "loading" | "empty" | "ready";

export interface TtsPreviewProgress {
  requestId: string;
  voiceId: string;
  /** Сколько чанков audio уже пришло. */
  received: number;
  /** Сколько обещал сервер в `total` (0 — ещё не знаем). */
  total: number;
  /** true — сервер прислал preview_voice_done. */
  done: boolean;
}

/**
 * Сколько строк голосов помещается в меню за раз.
 *
 * Меню над пультом ужимается так, чтобы полная страница кончалась не выше удобного предела взгляда. С восемью
 * строками оно ужималось в 0,44 раза — строки и кнопки выходили мельче нормы цели луча (64 dmm), текст — мельче
 * 20 dmm. С пятью строками нормы держатся (issue #5827, тест раскладки в tts_picker_menu.test.ts).
 *
 * У провайдеров голосов БОЛЬШЕ (yandex — 11, minimax — 10, см.
 * tts_voice_registry.PROVIDER_VOICES), поэтому список листается: одиннадцать голосов — три страницы.
 */
export const PAGE_SIZE = 5;

export interface TtsPickerState {
  phase: TtsPickerPhase;
  voices: ReadonlyArray<VoiceInfo>;
  /** Текущая страница списка (0-based). */
  page: number;
  /** Активный голос по данным сервера (voice_list.active_voice / voice_set_ack). */
  currentVoiceId: string | null;
  /** Активный провайдер (voice_list.active_provider). null — сервер не сказал. */
  activeProvider: string | null;
  /** Что оператор выделил в списке (ещё не применено). */
  selectedVoiceId: string | null;
  /** Не-null — set_voice отправлен, ждём ack/nack: UI залочен. */
  applyingVoiceId: string | null;
  /** Текущий preview (или null). */
  preview: TtsPreviewProgress | null;
  /** Инлайновая ошибка (nack / preview_error). null — ошибок нет. */
  error: string | null;
  /**
   * Почему списка голосов нет, по слову консоли (`voice_list.error`, issue #5831): робот список не прислал или
   * источник пропал. null — список есть либо пуст у самого провайдера.
   */
  listUnavailable: string | null;
  /** Чей голос меняем сейчас. Пока робот голоса агентов не различает — всегда личность. */
  agent: VoiceAgent;
  /**
   * Робот различает голоса агентов: в `voice_list` есть поле `operator_voice` (пусть и null). Нет поля — старый робот:
   * переключателя нет, голос один на двоих, как раньше.
   */
  agentsSupported: boolean;
  /** Голос ТАРС (`voice_list.operator_voice`, ack с `agent: operator`); null — ТАРС говорит голосом личности. */
  operatorVoiceId: string | null;
}

export const INITIAL_TTS_PICKER_STATE: TtsPickerState = Object.freeze({
  phase: "closed",
  voices: Object.freeze([]) as ReadonlyArray<VoiceInfo>,
  page: 0,
  currentVoiceId: null,
  activeProvider: null,
  selectedVoiceId: null,
  applyingVoiceId: null,
  preview: null,
  error: null,
  listUnavailable: null,
  agent: "personality",
  agentsSupported: false,
  operatorVoiceId: null
});

export type TtsPickerAction =
  | { kind: "open" }
  | { kind: "close" }
  | { kind: "select"; voiceId: string }
  /** Переключатель «ЛИЧНОСТЬ | ТАРС»: чей голос меняем. */
  | { kind: "agent"; agent: VoiceAgent }
  /** Листание списка: +1 / −1 страницы (за границы не уходит). */
  | { kind: "page"; delta: number }
  | {
      kind: "voice_list";
      voices: ReadonlyArray<VoiceInfo>;
      activeVoice?: string | null;
      activeProvider?: string | null;
      /** `voice_list.error`: списка нет не из-за провайдера (issue #5831). */
      error?: string | null;
      /**
       * `voice_list.operator_voice`: голос ТАРС (null — голосом личности). `undefined` — поля нет: робот голоса
       * агентов не различает.
       */
      operatorVoice?: string | null;
    }
  | { kind: "apply_sent"; voiceId: string }
  /** `agent` — эхо из запроса; нет — личность (старый робот его не шлёт). */
  | { kind: "voice_set_ack"; voiceId: string; preset?: VoicePreset; agent?: VoiceAgent }
  | { kind: "voice_set_nack"; voiceId?: string | null; reason: string; available?: ReadonlyArray<string> }
  | { kind: "preview_sent"; requestId: string; voiceId: string }
  | { kind: "preview_audio"; requestId: string; seq: number; total: number }
  | { kind: "preview_done"; requestId: string }
  | { kind: "preview_error"; requestId: string; reason: string }
  /** Оператор нажал STOP (или ушёл из меню) — локальная остановка. */
  | { kind: "preview_stopped" }
  /** Соединение потеряно: список/активный голос больше не факт. */
  | { kind: "disconnected" };

/**
 * Переход состояния. Чистая функция: тот же state на входе → тот же на
 * выходе, никаких side-effect'ов (команды на сокет отправляет `main.ts`).
 */
export function ttsPickerReducer(state: TtsPickerState, action: TtsPickerAction): TtsPickerState {
  switch (action.kind) {
    case "page": {
      if (!isInteractive(state)) return state;
      const next = clampPage(state.page + action.delta, state.voices.length);
      if (next === state.page) return state;
      return { ...state, page: next };
    }

    case "open":
      if (state.phase !== "closed") return state;
      // Открытие всегда идёт через loading: список запрашиваем заново
      // (провайдер мог смениться), но старые voices не выбрасываем —
      // они рисуются приглушённо, пока не пришёл свежий voice_list.
      return { ...state, phase: "loading", error: null };

    case "close":
      if (state.phase === "closed") return state;
      return { ...state, phase: "closed", preview: null, error: null };

    case "select": {
      if (!isInteractive(state)) return state;
      if (!state.voices.some((v) => v.voice_id === action.voiceId)) return state;
      if (state.selectedVoiceId === action.voiceId) return state;
      return { ...state, selectedVoiceId: action.voiceId, error: null };
    }

    case "agent": {
      if (!isInteractive(state) || !state.agentsSupported || state.agent === action.agent) return state;
      const next = { ...state, agent: action.agent, selectedVoiceId: null, error: null };
      // Список открывается на странице с голосом выбранного агента, как при открытии меню.
      return { ...next, page: pageOfVoice(state.voices, agentVoiceId(next)) };
    }

    case "voice_list": {
      const voices = [...action.voices];
      // Пустая строка от консоли — «не знаю», а не имя: прежнее знание ею не затираем.
      const activeVoice = action.activeVoice || null;
      const activeProvider = action.activeProvider || null;
      // Поле `operator_voice` есть (пусть null) — робот различает голоса агентов; нет — переключателя нет.
      const agentsSupported = action.operatorVoice !== undefined;
      const operatorVoiceId = agentsSupported ? action.operatorVoice || null : null;
      const agent: VoiceAgent = agentsSupported ? state.agent : "personality";
      // Сервер прислал список — выбор оператора оставляем, только если
      // такой голос в новом списке ещё существует.
      const selected =
        state.selectedVoiceId && voices.some((v) => v.voice_id === state.selectedVoiceId)
          ? state.selectedVoiceId
          : null;
      const current = activeVoice ?? state.currentVoiceId;
      const shownVoice = agentVoiceId({ agent, currentVoiceId: current, operatorVoiceId });
      // Меню закрыто: список спросили при подключении для пульта «ГОЛОС» (#5837). Знание обновляем, а меню не
      // «открываем». Раньше закрытое меню получало здесь фазу ready, следующее «open» из-за неё ничего не делало, и
      // первое после подключения меню открывалось на первой странице, а не на странице голоса агента (консоль
      // площадки, 16.12, issue #5827).
      const closed = state.phase === "closed";
      return {
        ...state,
        phase: closed ? "closed" : listPhase(voices.length),
        voices,
        // Список пришёл после открытия меню — показываем страницу с голосом, которым робот говорит сейчас: на
        // странице пять строк, и иначе он мог бы оказаться за листанием (issue #5827). Список обновился, пока
        // оператор листает, — его страницу не трогаем, только не даём ей уехать за конец списка.
        page: closed || state.phase === "loading" ? pageOfVoice(voices, shownVoice) : clampPage(state.page, voices.length),
        currentVoiceId: current,
        activeProvider: activeProvider ?? state.activeProvider,
        selectedVoiceId: selected,
        error: null,
        listUnavailable: voices.length === 0 && action.error ? action.error : null,
        agent,
        agentsSupported,
        operatorVoiceId
      };
    }

    case "apply_sent":
      if (state.applyingVoiceId !== null) return state;
      return { ...state, applyingVoiceId: action.voiceId, error: null };

    case "voice_set_ack":
      if (action.agent === "operator") {
        return { ...state, applyingVoiceId: null, operatorVoiceId: action.voiceId, selectedVoiceId: null, error: null };
      }
      return {
        ...state,
        applyingVoiceId: null,
        currentVoiceId: action.voiceId,
        selectedVoiceId: null,
        error: null
      };

    case "voice_set_nack": {
      const available = action.available && action.available.length > 0
        ? ` (доступно: ${action.available.slice(0, 4).join(", ")})`
        : "";
      return {
        ...state,
        applyingVoiceId: null,
        error: `${ttsErrorText(action.reason)}${available}`
      };
    }

    case "preview_sent":
      return {
        ...state,
        preview: {
          requestId: action.requestId,
          voiceId: action.voiceId,
          received: 0,
          total: 0,
          done: false
        },
        error: null
      };

    case "preview_audio": {
      const p = state.preview;
      if (!p || p.requestId !== action.requestId) return state;
      return {
        ...state,
        preview: {
          ...p,
          received: p.received + 1,
          total: action.total > 0 ? action.total : p.total
        }
      };
    }

    case "preview_done": {
      const p = state.preview;
      if (!p || p.requestId !== action.requestId) return state;
      return { ...state, preview: { ...p, done: true } };
    }

    case "preview_error": {
      const p = state.preview;
      if (p && p.requestId !== action.requestId) return state;
      return { ...state, preview: null, error: ttsErrorText(action.reason) };
    }

    case "preview_stopped":
      if (state.preview === null) return state;
      return { ...state, preview: null };

    case "disconnected":
      // Список голосов и активный голос после разрыва — не факт (ADR-0018):
      // возвращаемся в loading, но меню не закрываем.
      return {
        ...state,
        phase: state.phase === "closed" ? "closed" : "loading",
        currentVoiceId: null,
        applyingVoiceId: null,
        preview: null,
        error: null,
        listUnavailable: null,
        // Различает ли робот голоса агентов и какой у ТАРС — скажет следующий список; чей голос меняли — помним.
        agentsSupported: false,
        operatorVoiceId: null
      };

    default:
      return state;
  }
}

/** Сколько всего страниц в списке (минимум одна, даже если он пуст). */
export function pageCount(voiceCount: number): number {
  return Math.max(1, Math.ceil(voiceCount / PAGE_SIZE));
}

/**
 * Голос, которым говорит выбранный агент: у личности — активный голос робота, у ТАРС — свой, а не выбран — голос
 * личности (ТАРС тогда говорит им). null — сервер ещё не сказал.
 */
export function agentVoiceId(state: Pick<TtsPickerState, "agent" | "currentVoiceId" | "operatorVoiceId">): string | null {
  return state.agent === "operator" ? state.operatorVoiceId ?? state.currentVoiceId : state.currentVoiceId;
}

function clampPage(page: number, voiceCount: number): number {
  if (!Number.isFinite(page)) return 0;
  return Math.min(Math.max(0, Math.trunc(page)), pageCount(voiceCount) - 1);
}

/** Фаза открытого меню, когда пришёл список: пустой — empty, иначе ready. */
function listPhase(voiceCount: number): TtsPickerPhase {
  return voiceCount === 0 ? "empty" : "ready";
}

/** Меню открыто и не залочено (не идёт apply) — можно жать строки/кнопки. */
export function isInteractive(state: TtsPickerState): boolean {
  return state.phase !== "closed" && state.applyingVoiceId === null;
}

/** Кнопка APPLY активна: выделен голос, меню не залочено. */
export function canApply(state: TtsPickerState): boolean {
  return isInteractive(state) && state.selectedVoiceId !== null;
}

/** Кнопка STOP активна: идёт preview (и он ещё не завершён сервером). */
export function canStopPreview(state: TtsPickerState): boolean {
  return state.preview !== null && !state.preview.done;
}

// ---------------------------------------------------------------------------
// Цели указателя (PointerSystem): id → действие.
// ---------------------------------------------------------------------------

export type TtsPickerTarget =
  | { kind: "select"; voiceId: string }
  | { kind: "preview"; voiceId: string }
  | { kind: "page"; delta: number }
  | { kind: "apply" }
  | { kind: "stop" }
  | { kind: "close" }
  /** Переключатель «ЛИЧНОСТЬ | ТАРС» в заголовке меню. */
  | { kind: "agent"; agent: VoiceAgent }
  /** Постоянная «вкладка» в сцене: открыть/закрыть меню (доступна в VR). */
  | { kind: "launch" };

export function selectTargetId(voiceId: string): string {
  return `${TTS_TARGET_PREFIX}voice:${voiceId}`;
}

export function previewTargetId(voiceId: string): string {
  return `${TTS_TARGET_PREFIX}preview:${voiceId}`;
}

export function agentTargetId(agent: VoiceAgent): string {
  return `${TTS_TARGET_PREFIX}agent:${agent}`;
}

export const PREV_PAGE_TARGET_ID = `${TTS_TARGET_PREFIX}page:prev`;
export const NEXT_PAGE_TARGET_ID = `${TTS_TARGET_PREFIX}page:next`;
export const APPLY_TARGET_ID = `${TTS_TARGET_PREFIX}apply`;
export const STOP_TARGET_ID = `${TTS_TARGET_PREFIX}stop`;
export const CLOSE_TARGET_ID = `${TTS_TARGET_PREFIX}close`;
export const LAUNCH_TARGET_ID = `${TTS_TARGET_PREFIX}launch`;

/**
 * Разобрать id цели указателя. `null` — цель не наша (панель, строка
 * stream_menu и т.п.), обработчик должен пропустить её дальше.
 */
export function parseTtsTargetId(id: string): TtsPickerTarget | null {
  if (!id.startsWith(TTS_TARGET_PREFIX)) return null;
  const rest = id.slice(TTS_TARGET_PREFIX.length);
  if (rest === "page:prev") return { kind: "page", delta: -1 };
  if (rest === "page:next") return { kind: "page", delta: 1 };
  if (rest === "apply") return { kind: "apply" };
  if (rest === "stop") return { kind: "stop" };
  if (rest === "close") return { kind: "close" };
  if (rest === "launch") return { kind: "launch" };
  if (rest === "agent:personality" || rest === "agent:operator") {
    return { kind: "agent", agent: rest.slice("agent:".length) as VoiceAgent };
  }
  if (rest.startsWith("voice:")) {
    const voiceId = rest.slice("voice:".length);
    return voiceId ? { kind: "select", voiceId } : null;
  }
  if (rest.startsWith("preview:")) {
    const voiceId = rest.slice("preview:".length);
    return voiceId ? { kind: "preview", voiceId } : null;
  }
  return null;
}

// ---------------------------------------------------------------------------
// Форматирование для отрисовки (canvas-текстуры рисует scene/tts_picker_menu).
// ---------------------------------------------------------------------------

export interface TtsRowView {
  voiceId: string;
  /** Основная строка: display_name + язык. */
  title: string;
  /** Вторая строка: provider + gender + tags/пресеты. */
  subtitle: string;
  /** Этот голос активен на сервере. */
  current: boolean;
  /** Этот голос выделен оператором. */
  selected: boolean;
  /** По этой строке сейчас идёт preview. */
  previewing: boolean;
}

/** Границы текущей страницы + счётчики для футера. */
export interface TtsPageInfo {
  page: number;
  pages: number;
  /** Номер первого голоса страницы (1-based); 0 — список пуст. */
  from: number;
  /** Номер последнего голоса страницы (1-based); 0 — список пуст. */
  to: number;
  total: number;
  hasPrev: boolean;
  hasNext: boolean;
}

export function ttsPageInfo(state: TtsPickerState): TtsPageInfo {
  const total = state.voices.length;
  const pages = pageCount(total);
  const page = clampPage(state.page, total);
  const start = page * PAGE_SIZE;
  const end = Math.min(start + PAGE_SIZE, total);
  return {
    page,
    pages,
    from: total === 0 ? 0 : start + 1,
    to: end,
    total,
    hasPrev: page > 0,
    hasNext: end < total
  };
}

/** Какие голоса на странице: «6–10 из 11»; на странице один голос — «11 из 11», без «11–11». */
export function ttsPageRangeText(info: TtsPageInfo): string {
  const range = info.from === info.to ? `${info.to}` : `${info.from}–${info.to}`;
  return `${range} из ${info.total}`;
}

/**
 * Строки ТЕКУЩЕЙ страницы для рендера. Пустой массив в loading/empty.
 */
export function ttsRowViews(state: TtsPickerState): TtsRowView[] {
  if (state.phase !== "ready") return [];
  const { from, to } = ttsPageInfo(state);
  const slice = from === 0 ? [] : state.voices.slice(from - 1, to);
  return slice.map((v) => ({
    voiceId: v.voice_id,
    title: `${v.display_name || v.voice_id}${v.language ? ` · ${v.language}` : ""}`,
    subtitle: rowSubtitle(v),
    current: agentVoiceId(state) === v.voice_id,
    selected: state.selectedVoiceId === v.voice_id,
    previewing: state.preview?.voiceId === v.voice_id && !state.preview.done
  }));
}

/** Пол голоса по-русски; слово, которого здесь нет, показывается как пришло. */
const VOICE_GENDER_RU: Readonly<Record<string, string>> = {
  female: "женский",
  male: "мужской",
  neutral: "нейтральный"
};

function rowSubtitle(v: VoiceInfo): string {
  const parts: string[] = [];
  if (v.provider) parts.push(v.provider);
  if (v.gender) parts.push(VOICE_GENDER_RU[v.gender] ?? v.gender);
  if (v.presets && v.presets.length > 0) parts.push(v.presets.join("/"));
  else if (v.description) parts.push(v.description);
  return parts.join(" · ");
}

/**
 * Заголовок меню: одна строка, честно отражающая фазу. Прочерк вместо
 * выдуманного значения (тот же принцип, что в status HUD).
 */
export function ttsHeaderText(state: TtsPickerState): string {
  const title = state.agentsSupported ? VOICE_AGENT_TITLES[state.agent] : TTS_MENU_TITLE;
  if (state.applyingVoiceId !== null) {
    const whose = state.agentsSupported ? ` ${VOICE_AGENT_WORDS[state.agent]}` : "";
    return `ПРИМЕНЯЮ${whose}: ${voiceName(state.voices, state.applyingVoiceId)}…`;
  }
  if (state.phase === "loading") return `${title} · загрузка…`;
  if (state.phase === "empty") return `${title} · —`;
  const provider = state.activeProvider ?? "—";
  return `${title} · ${provider} · сейчас: ${agentVoiceText(state)}`;
}

/** Чем говорит агент сейчас, для заголовка и переключателя: имя голоса, у ТАРС без своего — «как у личности». */
export function agentVoiceText(
  state: Pick<TtsPickerState, "agent" | "currentVoiceId" | "operatorVoiceId"> & { voices?: ReadonlyArray<VoiceInfo> }
): string {
  if (state.agent === "operator" && state.operatorVoiceId === null) return OPERATOR_VOICE_INHERITED;
  const voiceId = agentVoiceId(state);
  return voiceId === null ? "—" : voiceName(state.voices ?? [], voiceId);
}

/** Плашки переключателя «ЛИЧНОСТЬ | ТАРС»: подпись (агент и его голос) и какая выбрана. Робот не различает — пусто. */
export function ttsAgentViews(state: TtsPickerState): { agent: VoiceAgent; text: string; active: boolean }[] {
  if (!state.agentsSupported) return [];
  return (["personality", "operator"] as const).map((agent) => ({
    agent,
    text: `${VOICE_AGENT_WORDS[agent]} · ${agentVoiceText({ ...state, agent })}`,
    active: state.agent === agent
  }));
}

/**
 * Строка футера (прогресс preview / ошибка / подсказка). Возвращает текст и
 * уровень для цвета: ошибка красная, прогресс жёлтый, обычное — серое.
 */
export function ttsFooterText(state: TtsPickerState): { text: string; level: "ok" | "warn" | "bad" } {
  if (state.error) return { text: state.error, level: "bad" };
  // Робот различает голоса агентов — заголовка нет (на его месте переключатель «ЛИЧНОСТЬ | ТАРС»): «применяю» — здесь.
  if (state.agentsSupported && state.applyingVoiceId !== null) return { text: ttsHeaderText(state), level: "warn" };
  const p = state.preview;
  if (p) {
    const name = voiceName(state.voices, p.voiceId);
    if (p.done) return { text: `прослушан: ${name}`, level: "ok" };
    const total = p.total > 0 ? ` из ${p.total}` : "";
    return { text: `играет ${name}: часть ${p.received}${total}…`, level: "warn" };
  }
  if (state.phase === "empty") return { text: ttsEmptyText(state), level: "warn" };
  if (state.phase === "loading") return { text: "жду список голосов от робота…", level: "warn" };
  if (state.selectedVoiceId) {
    return { text: `выбран ${voiceName(state.voices, state.selectedVoiceId)} — нажмите ПРИМЕНИТЬ`, level: "ok" };
  }
  if (state.agentsSupported && state.agent === "operator" && state.operatorVoiceId === null) {
    return { text: "ТАРС говорит голосом личности — выберите ему свой", level: "ok" };
  }
  const page = ttsPageInfo(state);
  if (page.total > PAGE_SIZE) {
    // Явно говорим, что список длиннее экрана: без этого оператор
    // не знает, что за последним голосом страницы есть ещё.
    return {
      text: `голоса ${ttsPageRangeText(page)} · ◀ ▶ листать`,
      level: "ok"
    };
  }
  return { text: "выберите голос: СЛУШАТЬ или ПРИМЕНИТЬ", level: "ok" };
}

// ---------------------------------------------------------------------------
// request_id для preview_voice.
// ---------------------------------------------------------------------------

/**
 * `request_id` обязателен (meta-quest-api.md §5): по нему клиент матчит
 * параллельные preview. Берём crypto.randomUUID, если он есть; иначе —
 * счётчик + Math.random (детерминируемо подменяется в тестах).
 */
export function newPreviewRequestId(
  rnd: () => number = Math.random,
  uuid?: () => string
): string {
  const gen =
    uuid ??
    (typeof globalThis.crypto !== "undefined" && typeof globalThis.crypto.randomUUID === "function"
      ? () => globalThis.crypto.randomUUID()
      : null);
  if (gen) return gen();
  return `pv-${Date.now().toString(36)}-${Math.floor(rnd() * 0xffffff).toString(16)}`;
}
