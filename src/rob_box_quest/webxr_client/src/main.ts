// Bootstrap: подключение к WSS, инициализация сцены, teleop, WebXR auto-entry, overlays.
//
// Вход на мостик — только PIN-форма. После ввода PIN:
//   - если браузер поддерживает WebXR (immersive-vr) — сразу входим в VR
//     (requestSession вызывается в user-activation submit handler);
//   - иначе остаёмся в desktop-режиме (WASD fallback + 2D-рендер).
//
// Phase 2 интеграция:
//   - loading_screen показывает пока грузятся CC0 GLB/HDR ассеты;
//   - error_overlay сообщает о disconnect > 5s и ошибках сервера;
//   - help_overlay (H key) — список горячих клавиш;
//   - mode_manager — клиентский стор UI-состояния (voice mode / armed / current voice).
// Debug-панелей (lil-gui) больше нет — вход только через PIN-форму.

import type * as THREE from "three";
import { Connection, PARKED_INFO, type ConnectionOptions } from "./wire/connection";
import { mayDrive, type DeskInput } from "./desk/controls";
import { createCaptainBridge, MAIN_SCREEN_TOPIC, type CaptainBridgeOptions, type BridgeUploadStats } from "./scene/captain_bridge";
import { surroundingsFromSearch } from "./scene/bridge_backdrop";
import { parseStreamWidthOverride } from "./scene/video_lod";
import { buildClientReport, RenderReportCollector, REPORT_INTERVAL_MS } from "./diag/render_report";
import { slowWindowLine } from "./diag/upload_sources";
import { watchLongTasks } from "./diag/long_tasks";
import {
  SubscriptionManager,
  videoPlaceholderLines,
  type SubscriptionStorage
} from "./state/subscription_manager";
import { parseRobotStatus, type RobotStatus } from "./scene/status_hud";
import { serviceMissing, steadyShown } from "./scene/status_cells";
import { createAlertToast, alertText } from "./scene/alert_toast";
import { TeleopFSM } from "./input/teleop_fsm";
import { EmergencyLock, type StopAction } from "./state/emergency_lock";
import { createDesktopTeleop } from "./input/desktop_teleop";
import { createDesktopWalk, type WalkPose } from "./input/desktop_walk";
import { bridgeHotkey } from "./input/bridge_hotkeys";
import { createXrTeleop, pollXrInput } from "./input/xr_teleop";
import { armedCue, playHaptic, refusalCue, type HapticCue } from "./input/xr_haptics";
import {
  AUTOPILOT_NOTE,
  AUTOPILOT_TOAST,
  DOCK_AUTOPILOT_NOTES,
  DOCK_AUTOPILOT_TOAST,
  autopilotGoalLive,
  autopilotHandover,
  dockAutopilotLive,
  dockHandover
} from "./input/nav_autopilot";
import { DOCK_REPLIES, GoalFloorGate, goalCanceled, goalRefusal } from "./input/goal_floor";
import type { DockCmd, NavCancelCmd, NavGoalCmd } from "./wire/protocol_generated";
import {
  INITIAL_DOCK_STATE,
  REASON_NO_LINK,
  dockCancelCommand,
  dockCanceledUpdate,
  dockCommand,
  dockUpdateFromEvent,
  dockView,
  firstDockSeq,
  isDockEvent,
  isDockLive,
  reduceDock,
  type DockServer,
  type DockState,
  type DockUpdate
} from "./state/dock";
import type { DockTileCommand } from "./scene/dock_tile";
import { DEFAULT_BINDINGS } from "./input/teleop_config";
import { createVoiceCapture } from "./input/voice_capture";
import { createXrBootstrap, type XrBootstrap } from "./xr_bootstrap";
import { createDesktopPointer } from "./interaction/desktop_pointer";
import { createXrPointerSource, type XrPointerSource } from "./interaction/xr_pointer";
import { createLoadingScreen } from "./ui/loading_screen";
import {
  createErrorOverlay,
  createDisconnectWatchdog,
  type ErrorOverlay,
  type DisconnectWatchdog
} from "./ui/error_overlay";
import { createHelpOverlay, type HelpOverlay } from "./ui/help_overlay";
import {
  createModeManager,
  type ClientModeManager,
  type ClientModeDefaults
} from "./ui/mode_manager";
import { LANG_LABELS, LANG_ORDER, PRESET_ORDER } from "./scene/voice_pipeline_panel";
import {
  INITIAL_UTTERANCE_PROGRESS,
  utteranceProgressReducer,
  utteranceProgressView,
  type UtteranceProgressAction,
  type UtteranceProgressState
} from "./state/utterance_progress";
import type {
  VoiceLanguage,
  VoicePresetId,
  VoicePresetInfo
} from "./wire/messages";
import { createToast, type Toast } from "./ui/toast";
import { formatClock } from "./state/tars1_layout";
import { floorsLine, linkWord, modeTitle, pttTitle } from "./state/bridge_words";
import { parseTarsStatus, type TarsStatusFields } from "./state/tars_status";
import {
  ALONE_OFF,
  aloneNearbyText,
  aloneTransitionText,
  aloneWakeText,
  parseAloneMode,
  type AloneMode
} from "./state/alone_mode";
import { parseConsoleEvent } from "./state/tars_console_lines";
import { parseMindEvent, parseMindSnapshot, parseMindTasks } from "./state/mind_feed";
import { startsRobotMove } from "./state/wing_return";
import { parseNavActivity } from "./state/nav_activity";
import { parseTaskDraft } from "./state/task_draft";
import { parseFaceList, parseFaceMerge, parseFacePhoto, parseTarsFaceList, type FacePhoto } from "./state/faces";
import { FacePhotoQueue, transientPhotoFailure } from "./state/face_photo_queue";
import { FrontPersonModel } from "./state/front_person";
import { HIL_RTF_STEP, hilActive, hilText, parseHilState, type HilState } from "./state/hil";
import {
  addObserveResult,
  parseObserveMosaic,
  parseObserveResult,
  parseObserveSnapshot,
  type ObserveResult
} from "./state/observe";
import { parseMusicCode, type MusicCode } from "./state/music_code";
import { DEPTH_OVERLAY_STORAGE_KEY, parseDepthOverlaySettings } from "./state/depth_pairing";
import { DEPTH_OVERLAY_TOPIC } from "./scene/depth_overlay";
import { parseDetections } from "./state/detections";
import { LocalizationGuardTracker, parseLocalizationGuard } from "./state/localization_guard";

/**
 * Сколько графики ТАРС 2 держат крыло, прежде чем оно само вернётся к «ГОЛОВЕ» (#5895): хватает прочитать ответ на
 * «покажи задержки» и не держать экран мёртвым до конца сеанса. Нажатие на вкладку возврат отменяет.
 */
const MIND_YIELD_TO_METRICS_MS = 120_000;
import {
  ARBITER_SILENT_ALERT,
  ARM_NOTES,
  SERVICE_MISSING_ALERT,
  armBlockNote,
  armConfirmExpired,
  armHudState,
  armNoteStillTrue,
  armStickDecision,
  floorLabel,
  floorLossNote,
  floorRefusalNote,
  questServerClientId,
  supervisorEffect,
  teleopFloorClaim,
  type ArmHudState,
  type FloorLabel,
  type SupervisorState
} from "./state/supervisor_state";
import { createBridgeMusic } from "./ui/bridge_music";
import { mountMusicMenu } from "./ui/music_menu";
import type { RoomControls } from "./scene/room_dock";
import { createPreviewAudioSink, type PreviewAudioSink } from "./ui/preview_audio_sink";
import { createOperatorAudioSink, type OperatorAudioSink } from "./ui/operator_audio_sink";
import {
  createAcceptTonePlayer,
  type AcceptTonePlayer
} from "./ui/accept_tone";
import { createTarsActivityTracker } from "./state/tars_activity";
import { createLinkStatus } from "./state/link_status";
import {
  FlatActivity,
  OPERATOR_INPUT_EVENTS,
  ViewerPresence,
  standbyNote,
  type PresenceSignals,
  type XrVisibility
} from "./state/viewer_presence";
import { StandbyParking } from "./state/standby_parking";
import {
  initialVoiceStyle,
  llmStageHint,
  voicePipelineFields,
  voiceStyleFromAck,
  voiceStyleReducer,
  type VoiceStyleAction,
  type VoiceStyleDefaults,
  type VoiceStyleState
} from "./state/voice_style";
import { createLoopGuard } from "./diag/loop_guard";
import { createClientJournal } from "./diag/client_journal";
import { isPageStale, readPageBuild } from "./diag/page_build";
import { StaleReloader, type ParkedSignals, type ReloadDeps } from "./state/stale_reload";
import {
  parseTarsStateEvent,
  tarsIdleNote,
  type TarsStage,
  type TarsStateEvent
} from "./ui/tars_state_indicator";
import {
  INITIAL_TTS_PICKER_STATE,
  PREVIEW_TEXT,
  newPreviewRequestId,
  ttsPickerReducer,
  voiceName,
  type TtsPickerAction,
  type TtsPickerState,
  type TtsPickerTarget
} from "./state/tts_picker_state";
import type { JsonEvent, VoiceInfo, VoicePreset } from "./wire/messages";
import { buildVoicePipelineCmd } from "./wire/voice_pipeline_cmd";
import { createEdge, navAimPressed } from "./nav/nav_xr_input";

const CLIENT_VERSION = "0.1.0";
// AV-17: subprotocol v2 по умолчанию. Если сервер на v1 — supervisor
// не используется (Connection.canSendSupervisor → false), и HUD
// показывает строку «SUPERVISOR: v1 (no coordination)». См.
// docs/architecture/meta-quest-api.md §11 + docs/adr/0028 §4.4.
const SUBPROTOCOL = "robbox-quest-v2";

// AV-28 §P7: дефолты UI до ответа сервера. Должны совпадать с
// default_preset / default_language в voice_presets.yaml.
const DEFAULT_VOICE_PRESET: VoicePresetId = "technical";
const DEFAULT_VOICE_LANGUAGE: VoiceLanguage = "ru";

// Не-видео стримы. Список видео-топиков берём у сцены (`videoTopics()`),
// чтобы подписка не разъезжалась с тем, что она реально умеет показать.
const NON_VIDEO_TOPICS = ["lidar_2d", "map_2d", "robot_status", "voice_state"];
// #3151: путь Nav2 на полу (0x1104). Отдельной константой — чтобы правка
// списка выше соседними карточками не конфликтовала с этой.
NON_VIDEO_TOPICS.push("nav_path");
// #5660: слои местной навигации — траектория контроллера (0x1106) и
// локальный костмап (0x1105).
NON_VIDEO_TOPICS.push("nav_local_path", "costmap_local");
// Служебные потоки: без них не живут HUD и индикатор голоса, выключать их
// незачем. Подписаны всегда; строки на пульте «ПОТОКИ» у них нет — на пульте
// восемь строк, больше при норме цели 64 dmm не входит (#5550, #5660).
const SERVICE_TOPICS = ["robot_status", "voice_state"];

/** localStorage, если доступен (приватный режим / тесты — null). */
function browserStorage(): SubscriptionStorage | null {
  try {
    return typeof window !== "undefined" && window.localStorage ? window.localStorage : null;
  } catch {
    return null;
  }
}

interface BootstrapOptions {
  desk?: typeof import("./desk").createDesk;
  url?: string;
  pin: string;
  canvas: HTMLCanvasElement;
  pinOverlay: HTMLElement;
  pinInput: HTMLInputElement;
  pinForm: HTMLFormElement;
  pinError: HTMLElement;
  statusEl: HTMLElement;
  /** Контейнер для overlay'ов (loading/error/help). Обычно document.body. */
  body: HTMLElement;
  /** Опциональная кнопка "?" в HUD; клик тогглит help overlay. */
  helpToggle?: HTMLElement | null;
  /**
   * Подмена WebSocket — симулятор мостика (`?sim=1`, src/dev/) подсовывает
   * сюда мок-робота. В проде не задаётся: Connection берёт globalThis.WebSocket.
   */
  WebSocketCtor?: ConnectionOptions["WebSocketCtor"];
  simRooms?: { index(): 0 | 1; switchTo(index: 0 | 1): void };
  /**
   * Имя сборки страницы (#5721). Не задано — берётся из документа (`<meta name="rob-box-build">`, его ставит
   * vite). Симулятор подставляет своё, чтобы показать ячейку «СБОРКА старая» без второй сборки клиента.
   */
  pageBuild?: string | null;
  /**
   * Чем страница проверяет консоль и перезагружается (#5735). Не задано — запрос своего адреса мимо кэша и
   * `location.reload()`. Симулятор подставляет своё: перезагружать его незачем, а показать, что страница
   * перезагрузилась бы, нужно.
   */
  pageReload?: Pick<ReloadDeps, "fetchPage" | "reload">;
}

/** sessionStorage, если доступен: отметка «на эту сборку уже перезагружалась» живёт, пока жива вкладка. */
function tabStorage(): ReloadDeps["storage"] {
  try {
    return typeof window !== "undefined" && window.sessionStorage ? window.sessionStorage : null;
  } catch {
    return null;
  }
}

export function bootstrap(opts: BootstrapOptions): {
  /**
   * ADR-0071 §2.2: панельный тумблер «всегда слушать» управляет
   * wake-каналом (true = слушаем, false = подавлено).
   */
  setWakeListen(on: boolean): void;
  /** Десктопная поза оператора (симулятор: осмотреться без pointer lock). */
  setWalkPose(pose: Partial<WalkPose>): void;
  getWalkPose(): WalkPose;
  /** Сцена мостика — для отладочного хука симулятора (window.__robBoxSim). */
  readonly scene: THREE.Scene;
  /** Счётчики заливок текстур (issue #5539): сколько залито и сколько — посреди кадра. */
  uploadStats(): BridgeUploadStats;
  /** Сколько программ шейдеров собрано у рендерера (issue #5805): после первых секунд сеанса число должно стоять. */
  shaderPrograms(): number;
  dispose(): void;
} {
  const url = opts.url ?? deriveWsUrl();
  // «Чёрный ящик» страницы (issue #5672): события клиента лежат в localStorage и уходят серверу при входе и раз в
  // десять секунд (flushJournal) — в том числе записи прошлой загрузки страницы и времени без связи. Консоль
  // браузера в шлеме без кабеля не прочитать; по этим строкам в журнале сервера видно, что делала страница.
  const journal = createClientJournal({ storage: browserStorage() });
  journal.note(`страница открыта: клиент ${CLIENT_VERSION}, ${navigator.userAgent}`);
  // Имя сборки страницы (#5721): в журнал, в HELLO и для сверки с той сборкой, которую отдаёт консоль. Страница в
  // шлеме живёт сутками, консоль за это время меняют — по имени видно, что открыто в шлеме.
  const pageBuild = opts.pageBuild !== undefined ? opts.pageBuild : readPageBuild(document);
  journal.note(`сборка страницы: ${pageBuild ?? "без имени"}`);
  let pageStale = false;
  // Сборка клиента, которую консоль назвала в последнем WELCOME (#5735: на неё устаревшая страница перезагрузится).
  let consoleBuildNamed: string | null = null;
  // Сервер прежней сборки команды `client_journal` не знает и отвечает на неё ошибкой — тогда журнал не шлём.
  let journalAccepted = true;
  // В сводку клиента (`client_report`): ошибок страницы с её загрузки и сколько раз сервер сказал WELCOME.
  let clientErrorsTotal = 0;
  let welcomesTotal = 0;
  function noteClientError(text: string): void {
    clientErrorsTotal += 1;
    journal.note(text);
  }
  const onWindowError = (ev: ErrorEvent): void => {
    const file = (ev.filename ?? "").split("/").pop() ?? "";
    noteClientError(`ошибка страницы: ${ev.message} (${file}:${ev.lineno ?? 0})`);
  };
  const onUnhandledRejection = (ev: PromiseRejectionEvent): void => {
    noteClientError(`ошибка страницы (promise): ${String(ev.reason)}`);
  };
  const onPageHide = (): void => {
    journal.note("страница закрывается");
    journal.flush();
  };
  const onDocumentVisibility = (): void => journal.note(`страница: ${document.visibilityState}`);
  window.addEventListener("error", onWindowError);
  window.addEventListener("unhandledrejection", onUnhandledRejection);
  window.addEventListener("pagehide", onPageHide);
  document.addEventListener("visibilitychange", onDocumentVisibility);
  // Phase 2.3 overlays — создаём ДО старта асинхронных pipeline'ов,
  // чтобы loading-screen сразу перекрыл экран пока грузятся CC0 GLB.
  const loading = createLoadingScreen(opts.body, "Loading environment…");
  const errorOverlay: ErrorOverlay = createErrorOverlay(opts.body);
  const help: HelpOverlay = createHelpOverlay(opts.body, opts.desk ? [
    { key: "Пульт", description: "Возьмите руль и удерживайте кнопку направления." },
    { key: "Space + стрелки", description: "Движение с клавиатуры" },
    { key: "E", description: "Аварийный стоп. Возврат только по кнопке «Снять стоп»." },
    { key: "K / G", description: "План / выбор цели с подтверждением" },
    { key: "Shift + G", description: "Отменить навигацию" },
    { key: "V / P / U", description: "Голоса / потоки / голова и графики" },
    { key: "R", description: "Вернуться к камере и ТАРС" },
    { key: "H / Esc", description: "Справка / закрыть" }
  ] : undefined);
  // AV-28 §P7: defaults UI = voice_presets.yaml default_preset / default_language.
  const voiceDefaults: ClientModeDefaults = {
    preset: DEFAULT_VOICE_PRESET,
    language: DEFAULT_VOICE_LANGUAGE
  };
  const modeManager: ClientModeManager = createModeManager(undefined, voiceDefaults);
  const watchdog: DisconnectWatchdog = createDisconnectWatchdog(errorOverlay, {
    headline: "Связь потеряна",
    detailTemplate: "Нет ответа уже {seconds} с"
  });
  // AV-17: короткие уведомления о supervisor-событиях (потерял руль,
  // floor занят другим клиентом). Создаём сразу, чтобы не пропустить
  // первый STATE_UPDATE в гонке с инициализацией UI.
  const toast: Toast = createToast(opts.body);
  // AV-26: robot_alert toast + дублирование в status HUD как постоянная
  // метка пока алёрт активен. Error-алёрты ещё и в errorOverlay.
  const alertToast = createAlertToast({
    parent: opts.body,
    errorOverlay
  });
  // #5379 — «НЕТ КАРТЫ»: переходы сторожа локализации робота → тревога в тот же тост и HUD.
  const localizationGuard = new LocalizationGuardTracker();

  // W6-2 / спека §3.6: панель голосового пайплайна теперь 3D на мостике
  // (bridge.voicePipeline). Здесь — только клиентское состояние тумблеров
  // STT/LLM (намерение оператора) и маппинг в wire-команды. Дефолт —
  // ttts_proxy (STT вкл, LLM выкл) — ровно то, что шлёт applyVoicePtt при
  // входе в робот-голос; voice_mode_ack синхронизирует состояние.
  let pipelineSttOn: boolean | null = true;
  let pipelineLlmOn: boolean | null = false;
  // Стиль и язык речи — две независимые оси (issue #5680, state/voice_style.ts): язык сам включает перевод, стиль
  // накладывается поверх, а что делает LLM-ступень, из них следует. Здесь — выбор оператора; `pipelineLlmOn` выше
  // повторяет `voiceStyle.llmOn` и бывает `null`, только когда сервер назвал режим, которого пульт не знает.
  const voiceStyleDefaults: VoiceStyleDefaults = { language: DEFAULT_VOICE_LANGUAGE, style: DEFAULT_VOICE_PRESET };
  let voiceStyle: VoiceStyleState = initialVoiceStyle(voiceStyleDefaults);
  // Последний выбор, который подтвердил супервизор (voice_pipeline_ack): на отказ пульт возвращается к нему,
  // иначе оператор смотрит на стиль и язык, которых на роботе нет (ADR-0018).
  let ackedVoiceStyle: VoiceStyleState = voiceStyle;
  // Сколько команд voice_pipeline ждут ответа. Ответ применяется, когда он на последнюю из них: два клика
  // подряд — и подтверждение первого на мгновение вернуло бы на пульт прежний язык.
  let voicePipelineAwaiting = 0;
  // Последние стиль/язык, ПОДТВЕРЖДЁННЫЕ сервером (voice_set_ack). После ADR-0087 такие ответы не приходят;
  // ветки ниже по файлу оставлены как были.
  let ackedPreset: VoicePreset | null = null;
  let ackedLanguage: VoiceLanguage | null = null;

  /** Текущие тумблеры панели → wire-режим `voice_mode` (WIRE_TO_VOICE_INPUT_MODE). */
  function voiceModeForToggles(): string {
    if (pipelineSttOn === false) return "passthrough";
    return pipelineLlmOn ? "llm_formalize" : "ttts_proxy";
  }

  /** Показать на пульте выбор оператора и то, что из него следует для LLM-ступени. */
  function showVoiceStyle(): void {
    pipelineLlmOn = voiceStyle.llmOn;
    bridge.voicePipeline.setCurrentPreset(voiceStyle.style);
    bridge.voicePipeline.setCurrentLanguage(voiceStyle.language);
    bridge.voicePipeline.setLlmOn(voiceStyle.llmOn);
    bridge.voicePipeline.setLlmStage({
      hint: llmStageHint(voiceStyle, voiceStyleDefaults, LANG_LABELS[voiceStyle.language]),
      styleApplied: voiceStyle.llmOn || voiceStyle.style === null,
      languageApplied: voiceStyle.llmOn || voiceStyle.language === voiceStyleDefaults.language
    });
    modeManager.setCurrentPreset(voiceStyle.style);
    modeManager.setCurrentLanguage(voiceStyle.language);
  }

  /**
   * Клик по стилю, языку, «Без стиля» или тумблеру LLM: новый выбор — на пульт и роботу.
   *
   * Роботу уходят две команды: `voice_mode` — если LLM-ступень включилась или выключилась (диалоговая нода слушает
   * стиль и язык только в режиме `llm_formalize`), и `voice_pipeline` — что именно делать с репликой грипа.
   */
  function applyVoiceStyle(action: VoiceStyleAction): void {
    const modeBefore = voiceModeForToggles();
    voiceStyle = voiceStyleReducer(voiceStyle, action, voiceStyleDefaults);
    // LLM работает по распознанному тексту: включённая ступень включает и STT.
    if (voiceStyle.llmOn && pipelineSttOn !== true) {
      pipelineSttOn = true;
      bridge.voicePipeline.setSttOn(true);
    }
    showVoiceStyle();
    const modeNow = voiceModeForToggles();
    if (modeNow !== modeBefore) sendCmd({ cmd: "voice_mode", ts_ms: Date.now(), mode: modeNow });
    sendVoicePipeline();
  }

  /**
   * Шаг 4б (t_80e7aa1e, issue #1989): синхронизировать конфиг пайплайна
   * грипа на супервизоре. Это ЕДИНСТВЕННЫЙ канал смены стиля/языка
   * речи с панели пайплайна (ADR-0087, 2026-09-09): legacy AV-28
   * `set_voice` cmd с payload {preset, language} удалён из ws_server
   * вместе с подписками `/avatar/set_voice_preset|language` на
   * супервизоре.
   *
   * Что отправляется (см. buildVoicePipelineCmd): {llm_enabled, preset,
   * language} — точно та полезная нагрузка, что парсит
   * supervisor._on_grip_voice_pipeline. Сервер валидирует whitelist и
   * публикует в /avatar/voice_pipeline. Поля следуют из выбора оператора
   * (voicePipelineFields): без стиля и на языке оператора — дословно, без
   * стиля на другом языке — пресет перевода, со стилем — стиль на выбранном
   * языке (issue #5680).
   *
   * Зовётся при любой смене (stt, llm, стиль, язык) и при входе — чтобы
   * супервизор всегда имел актуальный снимок пульта.
   */
  function sendVoicePipeline(): void {
    if (!conn || disconnected) return;
    const fields = voicePipelineFields(voiceStyle, voiceStyleDefaults);
    const cmd = buildVoicePipelineCmd({
      sttOn: pipelineSttOn === true,
      llmOn: fields.llmOn,
      preset: fields.preset,
      language: fields.language
    });
    if (sendCmd(cmd)) voicePipelineAwaiting += 1;
  }

  /**
   * WIRE_TO_VOICE_INPUT_MODE (quest_node.py) → тумблеры панели пайплайна:
   *   passthrough → STT выкл (рация);
   *   ttts_proxy → STT вкл, LLM выкл (STT→TTS дословно);
   *   stt_llm / llm_formalize → STT вкл, LLM вкл (полный пайплайн);
   *   off / прочее → неизвестно (показываем «…»).
   */
  function applyVoiceModeToPipeline(mode: string | undefined): void {
    let llmOn: boolean | null;
    switch (mode) {
      case "passthrough":
        pipelineSttOn = false;
        llmOn = false;
        break;
      case "ttts_proxy":
        pipelineSttOn = true;
        llmOn = false;
        break;
      case "stt_llm":
      case "llm_formalize":
        pipelineSttOn = true;
        llmOn = true;
        break;
      default:
        pipelineSttOn = null;
        llmOn = null;
        break;
    }
    bridge.voicePipeline.setSttOn(pipelineSttOn);
    if (llmOn === null) {
      // Режим, которого пульт не знает: тумблер показывает «…», выбор оператора не трогаем.
      pipelineLlmOn = null;
      bridge.voicePipeline.setLlmOn(null);
      return;
    }
    voiceStyle = voiceStyleReducer(voiceStyle, { kind: "llm_ack", on: llmOn }, voiceStyleDefaults);
    showVoiceStyle();
  }

  // HUD: подключаем help-toggle кнопку (если есть) к help overlay.
  if (opts.helpToggle) {
    opts.helpToggle.addEventListener("click", () => {
      opts.helpToggle?.blur();
      help.toggle();
    });
  }
  // Mode-manager → voice/teleop состояние. Сейчас в HUD напрямую не
  // показываем (Phase 2.3 не делал voice picker UI — голос управляется
  // гриппами XR-контроллеров), но mode_manager используется ниже
  // для синхронизации с реальным состоянием и для будущих подписчиков.
  modeManager.on(() => {
    // no-op placeholder: реальный HUD-индикатор добавим в Phase 3,
    // здесь только проверяем, что стор жив и listener работает.
  });

  // Сводка об отрисовке и связи — раз в десять секунд строкой в журнал
  // консоли (issues #5539, #5579): кадры, заливки текстур, пауза таймера ping.
  const renderReport = new RenderReportCollector();

  // issue #5788: ширина видеопотока по размеру панели в кадре. Сцена считает её с первого кадра — раньше, чем
  // создан менеджер подписок, поэтому до него значения ждут здесь.
  const streamWidthsWaiting = new Map<string, number | null>();
  let applyStreamWidth = (topic: string, maxWidth: number | null): void => {
    streamWidthsWaiting.set(topic, maxWidth);
  };

  let switchingRoom = false;
  const music = opts.desk ? null : createBridgeMusic();
  const rooms: RoomControls = {
    room: () => opts.simRooms?.index() ?? null,
    switchRoom(index) {
      if (!opts.simRooms || disconnected || index === opts.simRooms.index()) return;
      resetDesktop();
      releaseFloorAndDisarm();
      applyVoicePtt(false, false);
      operatorAudioSink.stop();
      music?.cue.reset();
      bridge.wallPlan.setOpen(false);
      bridge.taskDraft.dismiss();
      bridge.tars2Panel.clear();
      if ("resetRoom" in bridge) {
        stopDeskMic();
        tarsStatus = {};
        tarsLastReplyAtMs = null;
        aloneMode = personalityAlone = ALONE_OFF;
        ttsState = INITIAL_TTS_PICKER_STATE;
        bridge.resetRoom();
      } else bridge.wing.open("mind");
      applyMusicCode(null);
      frontPerson.reset();
      resetObserve();
      applyHil(null);
      linkStatus.reset();
      switchingRoom = true;
      opts.simRooms.switchTo(index);
    },
    music: () => music?.status() ?? "",
    toggleMusic() {
      void music?.toggle().catch(() => {
        toast.show("Не удалось включить музыку", { level: "warn", autoHideMs: 3000 });
      });
    }
  };
  const musicMenu = music && mountMusicMenu(opts.statusEl.parentElement ?? opts.body, music, rooms);
  const makeBridge = (config: CaptainBridgeOptions) =>
    opts.desk ? opts.desk(config, deskInput()) : createCaptainBridge(config);
  const bridge = makeBridge({
    rooms,
    onRobotYaw: music ? yaw => music.cue.sample(yaw, performance.now()) : undefined,
    canvas: opts.canvas,
    enableXr: true,
    onStreamWidth: (topic, maxWidth) => applyStreamWidth(topic, maxWidth),
    // `?cam_w=800` держит ширину на всех видеопотоках, `?cam_w=full` — кадр как есть (опыт в шлеме).
    streamWidthOverride: parseStreamWidthOverride(typeof window !== "undefined" ? window.location.search : ""),
    // issue #5663: вид окружения — из адреса (`?env=room` — прежняя комната).
    surroundings: surroundingsFromSearch(typeof window !== "undefined" ? window.location.search : ""),
    onFrame: (nowMs, renderMs, stray) => renderReport.noteFrame(nowMs, renderMs, stray),
    // issue #3150: сброс раскладки (R) сменил топики панелей — менеджер
    // подписок переподписывается на новый набор (и снимает старые).
    onVideoTopicsReset: (topics) => subs.setVideoTopics(topics),
    // issue #3150: панель «ПОТОКИ» — профиль / вкл-выкл / частота.
    onStreamsAction: (action) => {
      if (action.kind === "profile") subs.applyProfile(action.profile);
      else if (action.kind === "toggle") subs.toggle(action.topic);
      else subs.cycleRate(action.topic);
    },
    // AV-27: клик по TTS picker'у. Сцена уже открыла/закрыла меню сама,
    // здесь остаётся то, что требует сокета и стора.
    onTtsPickerAction: (action) => handleTtsPickerAction(action),
    // #3151: nav_goal / nav_cancel из навигационного слоя (жест лучом по
    // полу, план этажа, кнопка отмены, Shift+G). submitNavCommand объявлен ниже — вызов только
    // по действию оператора, к тому времени bootstrap уже прошёл. Цель при свободном руле ждёт его выдачи (#5766).
    onNavCommand: (cmd) => submitNavCommand(cmd),
    // #6302: плитка «СТАНЦИЯ» — «НА СТАНЦИЮ» / «СО СТАНЦИИ» / «ОТМЕНА»; руль под команду — как у цели (#5766).
    onDockCommand: (command) => submitDockCommand(command),
    onEmergencyStop: () => emergencyStop("ui_button"),
    onStopAction: pressStopAction,
    onNavNotify: (text, level) => toast.show(text, { level, autoHideMs: 4000 }),
    // Клик по панели голосового пайплайна (W6-2 / спека §3.6).
    onPipelineAction: (action) => {
      if (!conn || disconnected) {
        // Нет связи: выбор не меняем — роботу его всё равно не передать; пульт показывает прежнее.
        showVoiceStyle();
        return;
      }
      switch (action.kind) {
        case "stt": {
          pipelineSttOn = !pipelineSttOn;
          bridge.voicePipeline.setSttOn(pipelineSttOn);
          sendCmd({ cmd: "voice_mode", ts_ms: Date.now(), mode: voiceModeForToggles() });
          // Шаг 4б (t_80e7aa1e): грип-пайплайн тоже должен знать про
          // STT-тумблер. llm_enabled идёт от выбора стиля и языка, не от sttOn —
          // см. сужение «стиль/язык грипа не зависят от STT» в buildVoicePipelineCmd.
          sendVoicePipeline();
          return;
        }
        case "tts": {
          if (bridge.isTtsPickerOpen()) {
            bridge.closeTtsPicker();
            previewSink.stop();
            dispatchTts({ kind: "close" });
          } else {
            bridge.openTtsPickerNearPipeline();
            dispatchTts({ kind: "open" });
            requestVoiceList();
          }
          return;
        }
        // Стиль, язык, «Без стиля» и тумблер LLM — один выбор оператора (issue #5680): язык сам включает
        // перевод, стиль накладывается поверх, тумблер выключает ступень, не стирая выбора.
        case "llm":
          applyVoiceStyle({ kind: "llm_toggle" });
          return;
        case "style_off":
          applyVoiceStyle({ kind: "style_off" });
          return;
        case "preset":
          applyVoiceStyle({ kind: "style", preset: action.preset });
          return;
        case "lang":
          applyVoiceStyle({ kind: "lang", language: action.language });
          return;
      }
    }
  });
  bridge.initLayout();
  // Пульт «ГОЛОС» с первого кадра показывает выбор оператора: без стиля, язык оператора, дословно.
  showVoiceStyle();
  const stopRender = bridge.start();
  // Phase 2.1: load Captain Bridge CC0 environment (5 GLB + HDR).
  // Fail-soft — see captain_bridge.ts → loadEnvironment(). The procedural
  // fallback floor + grid stays in place if the GLB fetch fails.
  // loading.watch прячет overlay при успехе или показывает ошибку при сбое.
  void loading.watch(bridge.loadEnvironment(), "Loading environment…");

  // Указатель: на десктопе — мышь через камеру, в VR — луч контроллера
  // (см. XR-цикл ниже). Панели наводятся, выбираются и перетаскиваются.
  // lockOnClick: клик захватывает мышь для ходьбы (#3149), дальше луч из
  // центра экрана под прицелом.
  const desktopPointer = opts.desk ? null : createDesktopPointer({
    canvas: opts.canvas,
    camera: bridge.camera,
    lockOnClick: true
  });

  const fsm = new TeleopFSM();
  const xr: XrBootstrap = createXrBootstrap();
  let operatorStop = new EmergencyLock();
  // Цель с плана или жестом при свободном руле (#5766): заявка на руль, цель уходит после выдачи (input/goal_floor.ts).
  const goalFloor = new GoalFloorGate<NavGoalCmd>();
  // Плитка «СТАНЦИЯ» (#6302): состояние стыковки (state/dock.ts) и тот же гейт руля под команду `dock`.
  const dockFloor = new GoalFloorGate<DockCmd>(DOCK_REPLIES);
  let dock: DockState = INITIAL_DOCK_STATE;
  let nextDockSeq = firstDockSeq();
  // Виден ли узлу консоли сервер стыковки робота (robot_status.dock_service); узел старше поля не шлёт.
  let dockServer: DockServer = "unknown";
  let padHeld = false;
  const desktopTeleop = createDesktopTeleop({
    fsm,
    canDrive: () => !padHeld && !operatorStop.active && !xr.isActive() && !help.isVisible && !document.hidden && !disconnected && fsm.hasFloor(),
    onEmergency: () => emergencyStop("ui_button"),
    onRelease: () => disarmLocally(null)
  });
  const stopButton = document.createElement("button");
  stopButton.id = "emergency-stop";
  stopButton.type = "button";
  stopButton.textContent = "СТОП · E";
  stopButton.title = "Аварийная остановка робота";
  stopButton.onclick = () => {
    emergencyStop("ui_button");
    stopButton.blur();
  };
  opts.helpToggle?.before(stopButton);
  const unlockButton = document.createElement("button");
  unlockButton.id = "stop-action";
  unlockButton.type = "button";
  unlockButton.hidden = true;
  stopButton.before(unlockButton);
  unlockButton.onclick = () => {
    pressStopAction(shownStopAction);
    unlockButton.blur();
  };
  let shownStopAction: StopAction | null = null;

  function currentClaim() {
    return teleopFloorClaim(teleopFloorHeldBy, mySessionId, teleopFloorKnown);
  }

  function pressStopAction(action: StopAction | null): void {
    const client = mySessionId && questServerClientId(mySessionId);
    if (!action || disconnected || action !== operatorStop.action(client, currentClaim())) return;
    const command = operatorStop.command(client, currentClaim());
    if (action === "acquire") cancelAutopilotGoal();
    if (command) sendCmd(command);
  }

  function syncStopButton(): void {
    const client = mySessionId && questServerClientId(mySessionId);
    const action = disconnected ? null : operatorStop.action(client, currentClaim());
    if (action === shownStopAction) return;
    shownStopAction = action;
    unlockButton.hidden = !action;
    unlockButton.dataset.action = action ?? "";
    unlockButton.textContent = action === "reset" ? "Снять стоп" : "Взять руль";
    bridge.setStopAction(action);
  }

  /**
   * Пульт держит руль без нажатой стрелки (#6123): взвод у пульта — только пока нажата стрелка, а арбитр робота
   * снимает руль, если 0,5 с нет heartbeat (сторож `dead_man_trip`, стенд 17.12.2026 18:48Z: «Взять руль» → руль
   * слетал через 0,55 с). Пока руль у пульта и вкладка на экране, heartbeat идёт и без движения — как во взводе в
   * шлеме. Вкладка скрыта — heartbeat нет, и руль отпускает сторож.
   */
  function deskHoldsFloor(): boolean {
    return Boolean(opts.desk) && !document.hidden && currentClaim() === "my";
  }

  function resetDesktop(): void {
    desktopTeleop.reset();
    if (padHeld) {
      padHeld = false;
      disarmLocally(null);
    }
  }

  // Read lazily: the surface mounts before the connection starts.
  let micGeneration = 0;
  function stopDeskMic() {
    if (!opts.desk) return;
    micGeneration++;
    applyVoicePtt(false, false);
    setWakeListen(false);
    voiceCapture.stop();
  }

  function deskInput(): DeskInput {
    const state = () => ({
      connected: !disconnected && !switchingRoom, floor: currentClaim(), stop: operatorStop.active,
      blocked: document.hidden || help.isVisible || !fsm.hasFloor(),
      mic: voiceCapture.isCapturing(), wake: wakeListenEnabled
    });
    return {
      state,
      floor() {
        if (!state().connected) return;
        resetDesktop();
        if (currentClaim() === "my") releaseFloorAndDisarm();
        else if (currentClaim() === "free" && !operatorStop.active) {
          cancelAutopilotGoal();
          sendCmd({ cmd: "avatar_acquire_floor", kind: "teleop", ts_ms: Date.now() });
        }
      },
      drive(linear, angular) {
        if (padHeld || !mayDrive(state())) return false;
        desktopTeleop.reset();
        padHeld = true;
        fsm.setLinear(linear);
        fsm.setAngular(angular);
        fsm.setDeadman(true);
        return true;
      },
      release: resetDesktop,
      async microphone() {
        if (voiceCapture.isCapturing()) {
          stopDeskMic();
        } else if (state().connected) {
          const generation = micGeneration;
          await voiceCapture.start();
          if (!state().connected || generation !== micGeneration) voiceCapture.stop();
        }
      },
      wake() { if (state().mic && state().connected) setWakeListen(!wakeListenEnabled); },
      talk(channel) {
        if (channel && (!state().connected || !state().mic || voicePttMode !== "none" || help.isVisible)) return false;
        applyVoicePtt(channel === "radio", channel === "robot");
        return true;
      }
    };
  }
  musicMenu?.menu.addEventListener("toggle", () => { if (musicMenu.menu.open) resetDesktop(); });
  window.addEventListener("pagehide", resetDesktop);
  help.onChange((visible) => {
    if (!visible) return;
    resetDesktop();
    if (document.pointerLockElement) document.exitPointerLock();
  });
  // Десктоп: WASD/мышь водят оператора по мостику (#3149); в VR выключено.
  const desktopWalk = opts.desk ? null : createDesktopWalk({
    canvas: opts.canvas,
    camera: bridge.camera,
    isXrActive: () => xr.isActive()
  });
  // Источник XR-луча: держит активную руку и гистерезис trigger'а между
  // кадрами (см. interaction/xr_pointer.ts — оба против ложных кликов).
  const xrPointer: XrPointerSource = createXrPointerSource();

  let conn: Connection | null = null;
  let disconnected = true;
  // Разрыв связи глазами оператора в шлеме: строка на полосе статуса (issue #5672).
  const linkStatus = createLinkStatus(() => switchingRoom);
  // AV-19 (issue #1911, ADR-0028 §4.4): session_id нашей сессии.
  // WELCOME.teleop_floor_held_by — server_client_id ``quest:<uuid>``
  // (issue #2190), не голый session_id. Сверка — sameFloorClient.
  // Запоминается при первом WELCOME и сбрасывается на disconnect.
  let mySessionId: string | null = null;
  // true только после WELCOME или STATE_UPDATE. До этого «свободен»
  // выдумывать нельзя (ADR-0018): клик ARM не берёт чужой руль вслепую.
  let teleopFloorKnown = false;
  let teleopFloorHeldBy: string | null = null;
  // #5621: консоль не слышит арбитр робота (WELCOME.arbiter_silent или JSON_EVENT{arbiter_silent}); снимает
  // первый же STATE_UPDATE. Пока true, руль неизвестен: взвода нет и заявка на руль не уходит.
  let arbiterSilent = false;
  // AV-19: текст тоста «возьми руль», показывается когда ARM заблокирован
  // из-за чужого floor. Снимается когда floor снова наш.
  let floorBlockToast: { show(): void; hide(): void } | null = null;
  // AV-17: avatar_supervisor state. `null` = STATE_UPDATE ещё не пришёл
  // (или сервер на v1, тогда degraded=true). myClientId придёт в WELCOME,
  // когда AV-16 добавит поле; пока WELCOME его не содержит — оставляем
  // null и UI честно показывает «?».
  let supervisorState: SupervisorState | null = null;
  let supervisorMyClientId: string | null = null;
  let supervisorDegraded = false;
  // #5817: узел консоли слышит робота, но не видит его службу руля и режимов (robot_status.supervisor_service).
  let robotServiceMissing = false;
  // Кэш предыдущего floorLabel для teleop: чтобы зафиксировать переход
  // «my → other» и снять ARM (только на этом переходе).
  let prevTeleopLabel: FloorLabel = "unknown";
  let xrTeleopHandle: ReturnType<typeof createXrTeleop> | null = null;
  // Последний кэшированный inputSources; обновляется через inputsourceschange.
  let xrInputSources: XRInputSource[] = [];
  // XR-кадровый цикл teleop (session.requestAnimationFrame) — window.rAF
  // в immersive-vr заморожен. xrRafSession нужен для cancelAnimationFrame.
  let xrRafSession: XRSession | null = null;
  let xrRafId = 0;
  // Edge-trigger для B/Y: шлём emergency один раз на нажатие.
  let xrEmergencyWasPressed = false;
  // Guard: авто-вход в VR — не более одной сессии на submit PIN.
  let vrRequested = false;
  // Голос: рация/робот-голос (грип → PTT, stream_id=1) и wake-канал
  // (always-on, stream_id=2) делят один mic-захват (ADR-0071 step 5а).
  // ptt идёт БЕЗ VAD (sound_node не рвёт стрим watchdog'ом); wake — через
  // RMS-VAD + hangover 200мс + подавление при грипе (одна фраза — один
  // маршрут). Сервер маршрутизирует по stream_id: 1 → /avatar/voice_in,
  // 2 → /audio/quest_wake.
  const voiceCapture = createVoiceCapture({
    onChunk: (pcm, channel) => {
      if (!conn || disconnected) return;
      const bytes = new Uint8Array(pcm.buffer, pcm.byteOffset, pcm.byteLength);
      // channel: 'ptt' → stream_id=1, 'wake' → stream_id=2.
      const streamId: 1 | 2 = channel === "wake" ? 2 : 1;
      conn.sendVoiceAudio(bytes, streamId);
    },
    // issue #1992: getUserMedia/AudioWorklet failure (permission denied,
    // no mic, immersive-session quirk — гипотеза владельца #4) раньше
    // проглатывалась молча: onError не был подключён вовсе, поэтому даже
    // при открытой консоли шлема не было ни строки. Теперь хотя бы
    // видно, что capture не поднялся и почему.
    onError: (err) => {
      console.warn("[quest] voiceCapture start failed:", err.message);
    }
  });
  // ADR-0071 §2.2: wake-канал включается автоматически при создании
  // voiceCapture (см. setWakeGate ниже). Это позволяет оператору не лезть
  // в панель каждый раз — микрофон «всегда слышит», wake-фильтр гонит
  // только речь через VAD.
  voiceCapture.setWakeGate({ enabled: !opts.desk, suppressed: !!opts.desk });
  // issue #1992 — БАГ: до этой правки этот комментарий был неправдой.
  // "Включается автоматически" описывало намерение, а единственный вызов
  // voiceCapture.start() во всём файле жил внутри applyVoicePtt() и
  // срабатывал только на зажатие грипа (PTT) — т.е. ИМЕННО тогда, когда
  // wake ниже принудительно подавляется setWakeGate({suppressed:true})
  // (см. applyVoicePtt). Итог: capturing никогда не был true одновременно
  // с !suppressed, поэтому push() в voice_capture.ts никогда не пропускал
  // wake-чанк — VOICE_AUDIO(stream_id=2) не отправлялся НИ РАЗУ ни при
  // каких обстоятельствах. Здесь — реальный старт единого mic-захвата,
  // независимый от грипа. applyVoicePtt() больше не глушит capture на
  // отпускание (см. комментарий там) — вместо этого только выключает
  // ptt-канал и снимает wake-suppression.
  if (!opts.desk) void voiceCapture.start();
  // Edge-состояние PTT. Робот-голос приоритетнее рации, если зажаты оба.
  let voicePttMode: "none" | "radio" | "robot_voice" = "none";
  // ADR-0071 §2.2: панель тумблера управляет wake-каналом (UI — отдельная
  // маленькая карточка; здесь — связка). По умолчанию включён (set выше).
  let wakeListenEnabled = !opts.desk;
  function setWakeListen(on: boolean): void {
    if (on === wakeListenEnabled) return;
    wakeListenEnabled = on;
    voiceCapture.setWakeGate({ enabled: on, suppressed: !on ? true : false });
    // Сервер должен знать: мост держит флаг wake-канала и при выключении
    // сбрасывает недособранную фразу, иначе она склеится со следующей (#2135).
    sendCmd({ cmd: on ? "voice_listen_start" : "voice_listen_stop", ts_ms: Date.now() });
  }

  /**
   * AV-19: показать/скрыть оверлей «руль у другого оператора».
   * Отдельный ErrorOverlay как info-toast (не конфликтует с disconnect-overlay); общий parent — body.
   * Показывается только когда руль действительно держит другой клиент (#5594): раньше тот же текст висел
   * и при свободном руле — после ``floor_lost`` и при неизвестном состоянии. В шлеме оверлей не виден
   * (DOM): там то же самое говорит строка на плитке TELEOP, см. ``explainArm``.
   */
  function setFloorBlocked(blocked: boolean): void {
    if (blocked) {
      if (floorBlockToast === null) {
        const toast = createErrorOverlay(opts.body, { level: "info" });
        floorBlockToast = {
          show() {
            toast.show("Руль занят", "Управление у другого оператора");
          },
          hide() {
            toast.dismiss();
          }
        };
      }
      floorBlockToast.show();
    } else {
      floorBlockToast?.hide();
    }
  }

  // ---- «Где сейчас моя реплика» (state/utterance_progress.ts) ----------
  //
  // Мост знает только idle/listening/speaking, а стадии «отправлено» и
  // «обрабатываю» знает клиент — он сам зажимал грипп. Сводим оба
  // источника в один стор и отдаём его панели пайплайна.
  let utterance: UtteranceProgressState = INITIAL_UTTERANCE_PROGRESS;

  function pushUtteranceView(): void {
    bridge.voicePipeline.setProgress(utteranceProgressView(utterance, Date.now()));
  }

  function dispatchUtterance(action: UtteranceProgressAction): void {
    const next = utteranceProgressReducer(utterance, action);
    if (next === utterance) return;
    utterance = next;
    pushUtteranceView();
  }

  // Тик раз в секунду: крутит счётчик ожидания, гасит «✓ готово» и
  // переводит зависшую реплику в «нет ответа». Секунды достаточно —
  // счётчик показывается с точностью до секунды.
  // issue #3150: подписки (профиль, частоты) + счётчик трафика по потокам.
  const subs = new SubscriptionManager({
    topics: [...bridge.videoTopics(), ...NON_VIDEO_TOPICS],
    mainVideoTopic: MAIN_SCREEN_TOPIC,
    serviceTopics: SERVICE_TOPICS,
    // Глубина — только слой экрана-стены (#5785): подписка, пока стоит галочка «ГЛУБИНА».
    layerTopics: [DEPTH_OVERLAY_TOPIC],
    storage: browserStorage()
  });
  let videoLinkLost = false;
  const renderSubs = (): void => {
    const view = subs.view();
    bridge.renderStreams(view);
    // Выключенный видеопоток — заглушка на его экранах, а не замёрзший кадр.
    for (const t of bridge.videoTopics()) {
      const lines = switchingRoom ? ["СМЕНА КОМНАТЫ", "ждём новый кадр"] : videoPlaceholderLines(view, t, videoLinkLost);
      bridge.setVideoPlaceholder(t, lines);
    }
  };
  subs.onChange(renderSubs);
  renderSubs();
  // issue #5788: теперь ширину есть куда нести. Строка в журнал — по ней в журнале консоли видно, какой размер
  // выбрала страница в шлеме.
  applyStreamWidth = (topic, maxWidth) => {
    journal.note(`поток ${topic}: кадр ${maxWidth === null ? "как есть" : `не шире ${maxWidth}`}`);
    subs.setMaxWidth(topic, maxWidth);
  };
  for (const [topic, maxWidth] of streamWidthsWaiting) applyStreamWidth(topic, maxWidth);
  streamWidthsWaiting.clear();
  // issue #5718: оператор не смотрит (шлем снят, страница в фоне) дольше 15 с — потоки для глаз не тянем с робота.
  // Признаки приходят событиями, ожидание наступает по времени — поэтому сверка идёт и по событию, и по тику.
  const presence = new ViewerPresence();
  // #6221: браузер Quest не прячет плоскую страницу, когда шлем засыпает, — давно не трогали, значит, никого нет.
  const flatActivity = new FlatActivity(Date.now());
  let xrVisibility: XrVisibility = null;
  const syncPresence = (): void => {
    if (document.hidden && !xr.isActive()) resetDesktop();
    const nowMs = Date.now();
    const signals: PresenceSignals = {
      documentHidden: document.visibilityState === "hidden",
      xr: xrVisibility,
      flatIdle: !opts.desk && flatActivity.update({ xr: xrVisibility, armed }, nowMs)
    };
    const standby = presence.update(signals, nowMs);
    if (standby === subs.isStandby()) return;
    subs.setStandby(standby);
    // #6037: рамки детекций — тоже поток для глаз (подписка мимо менеджера, по галочке «РАМКИ»): в ожидании не тянем.
    if (bridge.detections.enabled()) {
      if (standby) conn?.unsubscribe("person_detections");
      else subscribeDetections();
    }
    journal.note(standby ? standbyNote(signals) : "оператор вернулся — потоки возвращены");
    // #6221: связь, отпущенная в ожидании, возвращается сразу. #6086: оборвалась, пока шлем спал, — входим сразу,
    // а не после паузы до 30 с.
    if (!standby && !conn?.resume("оператор вернулся")) conn?.retryNow("оператор вернулся");
  };
  // #6221: шлем, пробывший в ожидании PARK_AFTER_STANDBY_MS, отпускает связь — спящий не держит сеанс консоли
  // (выкатка и замена консоли ждут 0 сеансов). Пульт ?desk=1 — не отпускает.
  const parking = new StandbyParking();
  const syncParking = (): void => {
    if (parking.update({ standby: !opts.desk && subs.isStandby(), armed }, Date.now())) conn?.park("оператор не смотрит");
  };
  document.addEventListener("visibilitychange", syncPresence);
  // #6221: указка или клавиша у плоской страницы — оператор здесь; из ожидания выходим сразу, не ждём тика.
  const onOperatorInput = (): void => {
    flatActivity.touch(Date.now());
    if (subs.isStandby()) syncPresence();
  };
  for (const type of OPERATOR_INPUT_EVENTS) window.addEventListener(type, onOperatorInput, { capture: true, passive: true });
  const onOnline = (): void => {
    conn?.retryNow("сеть вернулась");
  };
  window.addEventListener("online", onOnline);
  // issue #5735: устаревшая страница перезагружается сама — только пока оператор не смотрит, связь есть и стик не
  // взведён, и только убедившись, что консоль уже отдаёт новую сборку (state/stale_reload.ts). Сверка идёт по тику:
  // и WELCOME новой консоли, и вход в ожидание, и снятие взвода она увидит не позже чем через секунду.
  const staleReloader = new StaleReloader({
    fetchPage:
      opts.pageReload?.fetchPage ??
      (async () => {
        const response = await fetch(location.href, { cache: "no-store" });
        return response.ok ? await response.text() : null;
      }),
    reload: opts.pageReload?.reload ?? (() => location.reload()),
    storage: tabStorage(),
    note: (text) => journal.note(text),
    flushJournal: () => journal.flush()
  });
  // #6221: связь отпущена в ожидании — WELCOME со сборкой консоли не придёт, страница сама спрашивает свой адрес.
  const parkedSignals = (): ParkedSignals => ({ standby: subs.isStandby(), armed, pageBuild });
  const considerReload = (): void => {
    if (conn?.isParked()) {
      void staleReloader.considerParked(parkedSignals, Date.now());
      return;
    }
    void staleReloader.consider(
      () => ({
        stale: pageStale,
        standby: subs.isStandby(),
        connected: !disconnected,
        armed,
        pageBuild,
        consoleBuild: consoleBuildNamed
      }),
      Date.now()
    );
  };
  const subsTicker = setInterval(() => {
    subs.tick(Date.now());
    syncPresence();
    syncParking();
    considerReload();
    // #5767: адресат задания (имя из шага встречи с человеком на «ГОЛОВЕ») — карточке; человека перед роботом давно не
    // видно — карточка уходит.
    frontPerson.setAddressee(bridge.mind.addressee(), Date.now());
    frontPerson.tick(Date.now());
  }, 1000);
  // Строка о связи на полосе статуса меняется со временем (секунды разрыва, срок «связь вернулась»):
  // перерисовываем её по таймеру, пока она есть, и ещё раз, когда её не стало. В сеансе XR таймеры страницы идут.
  let linkAlertShown = false;
  const linkTicker = setInterval(() => {
    const showing = linkStatus.alert(Date.now()) !== null;
    if (showing || linkAlertShown) syncHudAlert();
    linkAlertShown = showing;
    // ADR-0178 §4: «включён» со стенда давно не приходил — стенда нет (событие «выключен» могло не дойти).
    if (hilState !== null && !hilActive(hilState, Date.now())) applyHil(null);
  }, 500);

  // Длинные задачи главного потока — для строки журнала о плохом окне (#5977).
  const longTasks = watchLongTasks();
  const reportTicker = setInterval(() => {
    const report = buildClientReport(renderReport, {
      uploadStats: () => bridge.uploadStats(),
      xrSnapshot: () => bridge.xrSnapshot(),
      takePingGapMaxMs: () => conn?.takePingGapMaxMs() ?? 0,
      errorsTotal: () => clientErrorsTotal,
      reconnects: () => Math.max(0, welcomesTotal - 1),
      programs: () => bridge.shaderPrograms()
    });
    // Окно закрывается каждые десять секунд и без связи: иначе первый отчёт
    // после переподключения описывал бы всё время разрыва. Источники заливок — за то же окно.
    const sources = bridge.uploadSources();
    const timing = bridge.frameTiming();
    const messages = conn?.takeMessageTiming();
    const tasks = longTasks.take();
    if (report) {
      sendCmd(report);
      const slowWindow = slowWindowLine(report, sources, timing, {
        messages,
        longTasks: longTasks.supported ? tasks : null
      });
      if (slowWindow) journal.note(slowWindow);
    }
    flushJournal();
  }, REPORT_INTERVAL_MS);

  /**
   * Отдать серверу неотправленные записи журнала страницы, пачками. Пачка считается отданной, когда ушла в сокет;
   * без связи записи ждут следующего входа.
   */
  function flushJournal(): void {
    if (!journalAccepted) return;
    for (let batches = 0; batches < 4; batches += 1) {
      const batch = journal.takeBatch();
      if (batch === null) return;
      if (!sendCmd({ cmd: "client_journal", ts_ms: Date.now(), entries: batch.lines })) return;
      journal.confirm(batch.through);
    }
  }

  let lastMusic = music?.status();
  const musicTicker = music && musicMenu ? setInterval(() => {
    music.guard(disconnected || operatorStop.active || document.hidden || (xr.isActive() && xrVisibility !== "visible"),
      voicePttMode !== "none" || currentTarsStage !== "idle" || utterance.stage !== "idle");
    if (music.status() !== lastMusic) {
      musicMenu.refresh();
      lastMusic = music.status();
    }
  }, 150) : undefined;

  const utteranceTicker = setInterval(() => {
    dispatchUtterance({ kind: "tick", atMs: Date.now() });
    // Даже без смены стадии счётчик секунд должен идти.
    if (utterance.stage !== "idle") pushUtteranceView();
  }, 1000);

  pushUtteranceView();

  function applyVoicePtt(radio: boolean, robot: boolean): void {
    const next: "none" | "radio" | "robot_voice" = robot ? "robot_voice" : radio ? "radio" : "none";
    if (next === voicePttMode) return;
    const prevMode = voicePttMode;

    // Закрыть предыдущий PTT-режим. Без связи команда не уходит (sendCmd): сеанс на сервере закрыт вместе с его
    // рацией, а отпускание гриппа в эти секунды не должно ронять опрос контроллеров (issue #5672).
    if (voicePttMode !== "none") {
      sendCmd({ cmd: "voice_ptt_stop", mode: voicePttMode, ts_ms: Date.now() });
    }
    // Отпустили грипп робот-голоса — реплика ушла, дальше её ведёт робот
    // (стадия «отправлено» → «обрабатываю»). Рацию не трекаем: там нет ни
    // STT, ни LLM, и стадию целиком описывает voice_state моста.
    if (prevMode === "robot_voice") {
      dispatchUtterance({ kind: "ptt_stop", atMs: Date.now() });
    }
    // Режим голоса ПЕРСИСТЕНТНЫЙ: при входе в робот-голос ставим режим из
    // тумблеров панели пайплайна (применяет супервизор, ADR-0028 S5) и НЕ
    // сбрасываем на отпускание —
    // иначе STT, дораспознающий уже после release, приходит при
    // voice_input_mode=respeaker и dialogue_node его игнорирует (гонка).
    voicePttMode = next;
    tarsActivity.notePtt(next !== "none");
    syncTarsInfo();
    if (next !== "none") {
      // Барж-ин: оператор заговорил — реплика ТАРС в шлеме обрывается
      // (operatorAudioSink.stop() ниже), «говорит» гасим сразу.
      tarsActivity.noteTarsStage("idle", Date.now());
      tarsActivity.noteTars1Stream(false, Date.now());
    }
    syncTarsActivity();
    if (next === "none") {
      // issue #1992 — раньше здесь стоял stop() у voiceCapture. ptt и wake
      // делят ОДИН mic-захват (см. комментарий у createVoiceCapture выше);
      // тот вызов рвал getUserMedia-стрим целиком, а значит убивал и wake —
      // ровно в момент, когда wake должен снова заработать (следующая
      // строка снимает suppression). Итог был: wake физически не мог
      // слать ничего никогда — либо capture не запущен (нет грипа), либо
      // запущен, но wake принудительно suppressed (грип зажат). Капчур
      // теперь живёт от boot до dispose(); здесь только гасим ptt-канал.
      voiceCapture.setPttEnabled(false);
      // ADR-0071 §2.3: после отпускания грипа wake снова разрешён (если
      // panel-toggle включён). Не сбрасываем enabled — это стирает
      // пользовательский выбор панели.
      voiceCapture.setWakeGate({ suppressed: false });
      // Mode-manager: клиентский UI-state — "off".
      modeManager.setVoiceMode("off");
      return;
    }
    if (next === "robot_voice") {
      // Стадия «запись»: панель показывает её сразу, не дожидаясь моста —
      // это единственный момент пути, о котором клиент знает точно.
      dispatchUtterance({ kind: "ptt_start", atMs: Date.now() });
      sendCmd({ cmd: "voice_mode", mode: voiceModeForToggles(), ts_ms: Date.now() });
    }
    sendCmd({ cmd: "voice_ptt_start", mode: next, ts_ms: Date.now() });
    // ADR-0055 / issue #1993 — локальный barge-in: обрываем проигрывание
    // ТАРС в шлем ДО отправки команды на сервер. Оператор должен услышать
    // тишину раньше, чем сервер обработает STOP и перестанет слать чанки
    // в /avatar/tts/audio → ws_server.deliver_audio(stream="operator_tts").
    // Динамики робота (say) это не трогает — они живут на /voice/tts/*.
    operatorAudioSink.stop();
    // ADR-0071 §2.3: пока грип зажат — wake подавлен (одна фраза — один
    // маршрут). enabled остаётся true; gate прокидывается внутрь.
    voiceCapture.setWakeGate({ suppressed: true });
    voiceCapture.setPttEnabled(true);
    // Mode-manager: клиентский UI-state — текущий voice mode.
    modeManager.setVoiceMode(next);
    // issue #1992: capture теперь запускается один раз при создании
    // voiceCapture (см. выше), это — защитный повторный вызов, не
    // основной путь. start() idempotent (no-op если уже capturing), так
    // что это лишь ретрай на случай, если самый первый start() не удался
    // (напр. permission dialog ещё не был подтверждён на момент boot).
    void voiceCapture.start();
  }

  // ---- AV-27: TTS picker (list_voices / set_voice / preview_voice) ----------
  //
  // Стор — чистый редьюсер (`state/tts_picker_state.ts`), сцена — только
  // отрисовка (`scene/tts_picker_menu.ts`). Здесь связка с сокетом:
  //   open        → JSON_CMD{list_voices}
  //   select      → локально
  //   preview     → JSON_CMD{preview_voice, request_id}
  //   apply       → JSON_CMD{set_voice}
  // и обратно: voice_list / voice_set_ack / voice_set_nack /
  // preview_voice_audio+BINARY_FRAME / preview_voice_done / _error.
  //
  // ВАЖНО: этот код-путь — единственный, через который оператор
  // меняет голос (AV-27 picker, ``set_voice`` cmd). Стиль речи/язык
  // меняется через ``voice_pipeline`` cmd (AV-28 §P7, ADR-0087) — тот
  // путь живёт в `sendVoicePipeline()` рядом, не здесь. Смешение двух
  // фич в одной функции вернёт баг #2138. См. ADR-0073.

  let ttsState: TtsPickerState = INITIAL_TTS_PICKER_STATE;
  const previewSink: PreviewAudioSink = createPreviewAudioSink();
  // ADR-0055 / issue #1993 — обратный канал ТАРС в шлем. Симметричен
  // previewSink, но БЕЗ UI-стейта (речь в шлем, не picker). Barge-in:
  // ``stop()`` зовётся на voice_ptt_start ДО отправки на сервер
  // (оператор должен услышать тишину раньше, чем сервер обработает STOP).
  const operatorAudioSink: OperatorAudioSink = createOperatorAudioSink();
  // ADR-0078 / issue #2162 — локальный акцепт-тон в шлеме. Шифу слышит
  // короткий «тик» в момент, когда STT подтвердил wake-word (стадия
  // accepted), ДО голоса ТАРС.
  const acceptTonePlayer: AcceptTonePlayer = createAcceptTonePlayer();
  // ADR-0078 §3.6 — текущая стадия tars_state (для HUD/логов).
  // currentTarsStage читается в UI-логике (case "operator_tts_audio":
  // если ещё не speaking — выставить), lastTarsEvent — последний полный
  // event для отладки (можно экспортировать в window.__tars в e2e-build).
  let currentTarsStage: TarsStage = "idle";
  let lastTarsEvent: TarsStateEvent | null = null;
  // Диагностика 2026-09-08 (ТАРС не слышно в шлеме): request_id последней
  // пришедшей operator_tts_audio меты. BINARY_FRAME с байтами этого чанка
  // приходит ОТДЕЛЬНЫМ WS-сообщением ПОСЛЕ меты (ws_server.deliver_audio
  // шлёт meta через _schedule_ws_send, потом bytes через
  // _schedule_ws_send_binary — см. ws_server.py:981-983). play() поэтому
  // обязан вызываться ПОСЛЕ onChunk() (в onBinaryFrame), а не сразу на
  // мете — иначе entry.bytes ещё 0, play() молча удаляет pending-запись и
  // сбрасывает currentRequestId, и когда бинарный фрейм наконец приходит,
  // onChunk() находит currentRequestId===null и роняет чанк без единого
  // лога. Так ронялся КАЖДЫЙ чанк КАЖДОЙ реплики (полная тишина в шлеме,
  // хотя accept-тон — независимый локальный синтез — слышен нормально).
  let lastOperatorTtsRequestId: string | null = null;

  // Индикатор «ТАРС слушает / думает / говорит» на консоли ТАРС 1. Только
  // существующие сигналы клиента (см. state/tars_activity.ts): PTT оператора,
  // voice_state моста, tars_state, чанки operator_tts_audio, tars1_text.
  const tarsActivity = createTarsActivityTracker();
  function syncTarsActivity(): void {
    bridge.tars1Panel.setActivity(tarsActivity.state(Date.now()));
  }
  // TTL сигналов истекает сам по себе (сервер `idle` может не прислать).
  const tarsActivityTicker = setInterval(syncTarsActivity, 500);
  // Правая колонка рамки ТАРС 1 (#3253 Ш1): только то, что клиент реально знает, и словами оператора
  // (state/bridge_words.ts, issue #5837). Раньше сюда шли имена из кода: CONNECTED, teleop my, avatar_present,
  // none. Чего клиент не знает — панель рисует прочерк, ничего не выдумываем.
  let tarsLinkText: string | null = null;
  let tarsLastReplyAtMs: number | null = null;
  // #3253 Ш3: модель, синтез, слова вызова, тема и «кто рядом» — от узла консоли (tars_status). Чего узел на
  // роботе не слышал, того в событии нет.
  let tarsStatus: TarsStatusFields = {};
  // #5972: режим «наедине» (ТАРС слушает фразы шлема без позывного) — тоже из tars_status.
  let aloneMode: AloneMode = ALONE_OFF;
  // #5972: режим «наедине» Личности (отвечает людям у робота без вейка) — строка «рядом».
  let personalityAlone: AloneMode = ALONE_OFF;
  function syncTarsInfo(): void {
    const sup = supervisorState;
    bridge.tars1Panel.setInfo({
      ...tarsStatus,
      // Пока режим «наедине» включён, позывной не нужен — строка «зовут» говорит об этом вместо списка слов.
      wake: aloneWakeText(aloneMode, formatClock) ?? tarsStatus.wake,
      nearby: aloneNearbyText(tarsStatus.nearby, personalityAlone, formatClock),
      link: linkWord(tarsLinkText),
      floor: sup
        ? floorsLine(floorLabel(sup, "teleop", supervisorMyClientId), floorLabel(sup, "voice", supervisorMyClientId))
        : null,
      mode: sup ? modeTitle(String(sup.mode)) : null,
      ptt: pttTitle(voicePttMode),
      lastReplyAt: tarsLastReplyAtMs === null ? null : formatClock(tarsLastReplyAtMs)
    });
  }
  /** Режим «наедине» из tars_status: смена — тостом (вход, выход фразой или по тишине). */
  function noteAloneMode(next: AloneMode): void {
    const message = aloneTransitionText(aloneMode, next, Date.now());
    aloneMode = next;
    if (message) toast.show(message, { level: "info", autoHideMs: 5000 });
  }
  function logLastTarsEvent(): void {
    // no-op в проде; в dev-build можно подвесить на window.
    if (lastTarsEvent) {
      // eslint-disable-next-line no-console
      console.debug("[quest] tars_state:", lastTarsEvent.stage);
    }
  }
  // Первая отрисовка: меню скрыто, но текстуры готовы — при открытии не
  // будет кадра с пустыми плашками.
  bridge.renderTtsPicker(ttsState);

  function dispatchTts(action: TtsPickerAction): void {
    const next = ttsPickerReducer(ttsState, action);
    if (next === ttsState) return;
    ttsState = next;
    bridge.renderTtsPicker(ttsState);
  }

  // APPLY лочит picker до ack/nack. Если ответа нет вовсе (сервер молчит,
  // ветка команды сменилась, кадр потерян) — оператор остался бы навсегда
  // в «APPLYING …» без единой кнопки. Ставим честный таймаут: показываем
  // ошибку и разблокируем, а не притворяемся, что голос применён.
  const APPLY_TIMEOUT_MS = 6000;
  let applyTimer: ReturnType<typeof setTimeout> | null = null;

  function clearApplyTimeout(): void {
    if (applyTimer === null) return;
    clearTimeout(applyTimer);
    applyTimer = null;
  }

  function armApplyTimeout(voiceId: string): void {
    clearApplyTimeout();
    applyTimer = setTimeout(() => {
      applyTimer = null;
      if (ttsState.applyingVoiceId !== voiceId) return;
      dispatchTts({
        kind: "voice_set_nack",
        voiceId,
        reason: "нет ответа от робота"
      });
      toast.show("Голос не применён: нет ответа от робота", {
        level: "warn",
        autoHideMs: 5000
      });
    }, APPLY_TIMEOUT_MS);
  }

  /**
   * Отправить команду, если сокет жив. `false` — не отправили.
   *
   * Единственное место, где мостик зовёт `Connection.send`: команда без связи молча не уходит, а не роняет того,
   * кто её послал, — цикл ввода, слушателя состояния или обработчик клика (issue #5672).
   */
  function sendCmd(cmd: Parameters<Connection["send"]>[0]): boolean {
    if (!conn || disconnected) return false;
    try {
      return conn.send(cmd);
    } catch (err) {
      // eslint-disable-next-line no-console
      console.warn("[quest] send failed:", (err as Error).message, cmd);
      noteClientError(`команда ${cmd.cmd} не ушла: ${(err as Error).message}`);
      return false;
    }
  }

  // Рамки детекций на главном экране (#6037): галочка «РАМКИ» — подписка на поток person_detections, пока включена;
  // выбор хранит шлем. Кадры — onBinaryFrame → bridge.detections.update.
  const DETECTIONS_STORAGE_KEY = "robbox.detections";
  function subscribeDetections(): void {
    conn?.subscribe("person_detections", "low");
  }
  bridge.detections.setEnabled(browserStorage()?.getItem(DETECTIONS_STORAGE_KEY) === "1");
  bridge.detections.onToggle((on) => {
    try {
      window.localStorage?.setItem(DETECTIONS_STORAGE_KEY, on ? "1" : "0");
    } catch {
      // приватный режим — выбор живёт до перезагрузки
    }
    journal.note(`рамки детекций: ${on ? "включены" : "выключены"}`);
    if (on) {
      subscribeDetections();
    } else {
      conn?.unsubscribe("person_detections");
      frontPerson.hide(); // #5767: карточка «кто перед роботом» живёт на кадрах рамок
    }
  });

  // Глубина поверх главного экрана (#5785): галочка и прозрачность живут в localStorage; поток глубины подписан, пока
  // слой включён, даже если на пульте «ПОТОКИ» он выключен (ожидание его снимает, как остальные).
  const depthSettings = parseDepthOverlaySettings(browserStorage()?.getItem(DEPTH_OVERLAY_STORAGE_KEY) ?? null);
  bridge.depthOverlay.setOpacity(depthSettings.opacity);
  bridge.depthOverlay.setEnabled(depthSettings.on);
  subs.setRequired(DEPTH_OVERLAY_TOPIC, depthSettings.on);
  bridge.depthOverlay.onChange((on, opacity) => {
    try {
      window.localStorage?.setItem(DEPTH_OVERLAY_STORAGE_KEY, JSON.stringify({ on, opacity }));
    } catch {
      // приватный режим — выбор живёт до перезагрузки
    }
    journal.note(`глубина поверх экрана: ${on ? `включена, ${Math.round(opacity * 100)} %` : "выключена"}`);
    subs.setRequired(DEPTH_OVERLAY_TOPIC, on);
  });
  // Вид «глазами робота» (#5796) есть только в сцене мостика, у плоского пульта (desk/) его нет. Выбор хранит сама
  // сцена (robot_eyes.ts), журналу сеанса — когда его меняли.
  if ("robotEyes" in bridge) {
    bridge.robotEyes.onToggle((on) => journal.note(`вид «глазами робота»: ${on ? "включён" : "выключен"}`));
  }

  // Экран «ЛИЦА» (ADR-0135, #6033, #6051, #6103): список — по открытию экрана и страницами по 30 со смещением, снимки —
  // страницы на экране, первыми и не больше трёх в полёте (state/face_photo_queue.ts, #6119); склейка «ОБЪЕДИНИТЬ» —
  // по подтверждению оператора. Ответы — события face_list / face_photo / face_merge.
  const facePhotos = new FacePhotoQueue();
  // Карточка «кто перед роботом» (#5767): кого показать — по кадрам рамок (state/front_person.ts); снимок и сводку она
  // спрашивает теми же командами, что экран «ЛИЦА»: снимок — вне очереди страницы, список «сегодня» — пока экран закрыт.
  const frontPerson = new FrontPersonModel({
    askPhoto: (personId) => {
      facePhotos.requestFirst(personId);
      pumpFacePhotos();
      return true;
    },
    askRows: () => !bridge.faces.isOpen() && sendCmd({ cmd: "face_list", ts_ms: Date.now(), filter: "today", offset: 0 }),
    show: (view) => bridge.frontPerson.show(view)
  });

  function requestFaces(filter: "today" | "all" | "unnamed" | "candidates", offset: number): void {
    if (offset === 0) facePhotos.clearPending();
    if (sendCmd({ cmd: "face_list", ts_ms: Date.now(), filter, offset })) {
      if (offset === 0) bridge.faces.showLoading();
      return;
    }
    const offline = { ok: false, reason: "offline", filter, people: [], total: 0, query: null, offset, groups: null };
    bridge.faces.setList(offline);
  }

  function requestFaceMerge(targetId: string, sourceIds: string[]): void {
    journal.note(`лица: склейка ${sourceIds.join(",")} → ${targetId}`);
    if (sendCmd({ cmd: "face_merge", ts_ms: Date.now(), target_id: targetId, source_ids: sourceIds })) return;
    bridge.faces.setMergeResult({ ok: false, reason: "offline", targetId, merged: 0, name: null, mergedIds: [] });
  }

  function pumpFacePhotos(): void {
    facePhotos.pump(
      (id) => sendCmd({ cmd: "face_photo", ts_ms: Date.now(), person_id: id }),
      (id) => (frontPerson.ownsPhoto(id) ? frontPerson.photoFailed(id) : bridge.faces.setPhoto(id, null))
    );
  }

  function requestFacePhotos(ids: string[]): void {
    facePhotos.request(ids);
    pumpFacePhotos();
  }

  /** JPEG base64 → картинка для холста; не разобрался — `null`. */
  async function decodeJpegBase64(jpegB64: string): Promise<CanvasImageSource | null> {
    if (typeof createImageBitmap !== "function") return null;
    try {
      const binary = atob(jpegB64);
      const bytes = new Uint8Array(binary.length);
      for (let i = 0; i < binary.length; i += 1) bytes[i] = binary.charCodeAt(i);
      return await createImageBitmap(new Blob([bytes], { type: "image/jpeg" }));
    } catch {
      return null;
    }
  }

  /** Снимок лица → картинка для холста; не разобрался — «нет снимка». */
  async function decodeFacePhoto(photo: FacePhoto): Promise<CanvasImageSource | null> {
    return photo.ok && photo.jpegB64 !== null ? decodeJpegBase64(photo.jpegB64) : null;
  }

  function onFacePhoto(photo: FacePhoto): void {
    facePhotos.done(photo.personId);
    pumpFacePhotos();
    // #5767: снимок, который спросила карточка «кто перед роботом», — ей, а не экрану «ЛИЦА».
    const forCard = frontPerson.ownsPhoto(photo.personId);
    // Сбой связи — не «нет снимка»: ячейка ждёт, снимок спросят снова при следующем показе страницы (#6119).
    if (!photo.ok && transientPhotoFailure(photo.reason)) {
      if (forCard) frontPerson.photoFailed(photo.personId);
      return;
    }
    const room = rooms.room();
    void decodeFacePhoto(photo).then((image) => {
      if (rooms.room() !== room) {
        if (image && "close" in image) image.close();
      } else if (forCard) frontPerson.setPhoto(photo.personId, image, Date.now());
      else bridge.faces.setPhoto(photo.personId, image);
    });
  }

  bridge.faces.bind({ onRequest: requestFaces, onPage: requestFacePhotos, onMerge: requestFaceMerge });

  // Панель «НАБЛЮДЕНИЕ» (#6158): итоги «понаблюдай» (новый первым) и картинка решающей мозаики держит страница; сцена и
  // пульт только рисуют. Мозаика приходит своим событием (бывает и раньше итога); картинка в памяти одна — последняя.
  let observeResults: ObserveResult[] = [];
  let observeMosaic: { id: string; image: CanvasImageSource } | null = null;
  const showObserve = (): void => bridge.observe.show({ results: observeResults, mosaic: observeMosaic });

  function closeObserveMosaic(): void {
    const image = observeMosaic?.image;
    if (image && "close" in image) image.close();
    observeMosaic = null;
  }

  function setObserveMosaic(id: string, jpegB64: string): void {
    if (observeMosaic?.id === id) return; // снимок вошедшему позже — та же мозаика ещё раз
    const room = rooms.room();
    void decodeJpegBase64(jpegB64).then((image) => {
      if (image === null) return;
      if (rooms.room() !== room) {
        if ("close" in image) image.close();
        return;
      }
      closeObserveMosaic();
      observeMosaic = { id, image };
      showObserve();
    });
  }

  function resetObserve(): void {
    observeResults = [];
    closeObserveMosaic();
    showObserve();
  }

  // Панель «КОД» (#6949, Ж4): живой код играющего трека. Новый сет (или отдельный трек) открывает её сам, но только на
  // свободном крыле: вкладку, которую выбрал оператор, музыка не закрывает. Код смолк — крыло снова у «ГОЛОВЫ».
  let codeShownFor: string | null = null;

  function applyMusicCode(card: MusicCode | null): void {
    bridge.code.show(card);
    const source = card === null ? null : card.set ?? card.track;
    if (source === codeShownFor) return;
    codeShownFor = source;
    if (card === null) {
      bridge.wing.release("code");
      return;
    }
    journal.note(`живой код: ${card.title || card.track}`);
    if (bridge.wing.vacant()) bridge.wing.openAuto("code");
  }

  function requestVoiceList(): void {
    if (!sendCmd({ cmd: "list_voices", ts_ms: Date.now() })) {
      // Честно: не смогли спросить — не показываем «пусто», показываем
      // ошибку (пустой список означал бы «провайдер без голосов»).
      dispatchTts({ kind: "preview_error", requestId: "", reason: "not connected" });
    }
  }

  /**
   * Открыть/закрыть picker из кода (клавиша V на десктопе). Видимость
   * держит сцена, поэтому синхронизируем её и стор в одном месте.
   */
  function toggleTtsPicker(): void {
    if (bridge.isTtsPickerOpen()) {
      bridge.closeTtsPicker();
      previewSink.stop();
      dispatchTts({ kind: "close" });
      return;
    }
    bridge.openTtsPicker();
    dispatchTts({ kind: "open" });
    requestVoiceList();
  }

  function handleTtsPickerAction(action: TtsPickerTarget): void {
    switch (action.kind) {
      case "launch":
        // Сцена уже переключила видимость по клику: синхронизируем стор и,
        // если открылись, запрашиваем свежий список.
        if (bridge.isTtsPickerOpen()) {
          dispatchTts({ kind: "open" });
          requestVoiceList();
        } else {
          previewSink.stop();
          dispatchTts({ kind: "close" });
        }
        return;
      case "close":
        previewSink.stop();
        dispatchTts({ kind: "close" });
        return;
      case "select":
        dispatchTts({ kind: "select", voiceId: action.voiceId });
        return;
      case "page":
        // Чисто локально: список уже у клиента, второй list_voices не нужен.
        dispatchTts({ kind: "page", delta: action.delta });
        return;
      case "agent":
        // Чей голос меняем — локально: список у клиента тот же, голоса агентов в нём уже есть (voice_list).
        dispatchTts({ kind: "agent", agent: action.agent });
        return;
      case "preview": {
        const requestId = newPreviewRequestId();
        const ok = sendCmd({
          cmd: "preview_voice",
          ts_ms: Date.now(),
          voice_id: action.voiceId,
          text: PREVIEW_TEXT,
          request_id: requestId
        });
        if (!ok) return;
        previewSink.stop();
        dispatchTts({ kind: "preview_sent", requestId, voiceId: action.voiceId });
        return;
      }
      case "stop":
        previewSink.stop();
        dispatchTts({ kind: "preview_stopped" });
        return;
      case "apply": {
        const voiceId = ttsState.selectedVoiceId;
        if (!voiceId) return;
        // preset НЕ шлём. Это поле делят две фичи: у picker'а (AV-27) это
        // пресет провайдера (standard|friendly|…), у панели стилей (AV-28)
        // — id стиля речи (technical|lenin|…). Сервер разводит их по
        // ЗНАЧЕНИЮ: любой стиль речи в `preset` уводит запрос в AV-28-ветку,
        // где voice_id игнорируется, — и голос молча не менялся, хотя ack
        // приходил. Picker меняет только голос; стиль — отдельные чипы.
        const ok = sendCmd({
          cmd: "set_voice",
          ts_ms: Date.now(),
          voice_id: voiceId,
          // Чей голос (#5827, ядро 0.7.84): робот различает голоса агентов — агент явно; нет — поля нет, как раньше.
          ...(ttsState.agentsSupported ? { agent: ttsState.agent } : {})
        });
        if (!ok) return;
        // Лочим UI до ack/nack — второй set_voice до ответа не отправить.
        dispatchTts({ kind: "apply_sent", voiceId });
        armApplyTimeout(voiceId);
        return;
      }
      default:
        return;
    }
  }

  /** Голосовые JSON_EVENT'ы TTS picker'а. `true` — событие обработано здесь. */
  function handleVoiceEvent(ev: JsonEvent): boolean {
    const type = (ev as { type?: string }).type;
    switch (type) {
      case "voice_list": {
        const e = ev as {
          voices?: VoiceInfo[];
          active_voice?: string;
          active_provider?: string;
          error?: string;
          operator_voice?: string | null;
        };
        dispatchTts({
          kind: "voice_list",
          voices: Array.isArray(e.voices) ? e.voices : [],
          activeVoice: e.active_voice ?? null,
          activeProvider: e.active_provider ?? null,
          // Списка нет не из-за провайдера (issue #5831): меню скажет «робот не прислал список голосов».
          error: typeof e.error === "string" && e.error ? e.error : null,
          // Голос ТАРС (#5827): поле есть (пусть null) — робот различает голоса агентов, меню покажет переключатель.
          operatorVoice: "operator_voice" in e ? (typeof e.operator_voice === "string" ? e.operator_voice : null) : undefined
        });
        // Активный голос сервера — единственный источник истины для
        // mode_manager и панели пайплайна (клиент своё значение не выдумывает).
        // Пустая строка — консоль голоса не знает: прежнюю подпись ею не стираем (issue #5831).
        if (typeof e.active_voice === "string" && e.active_voice !== "") {
          modeManager.setCurrentVoice(e.active_voice);
          // Пульт «ГОЛОС» — имя голоса словами оператора (#5837): «Весельчак», а не «English_Jovialman».
          bridge.voicePipeline.setCurrentVoice(voiceName(ttsState.voices, e.active_voice));
        }
        return true;
      }
      case "voice_set_ack": {
        // AV-27 picker (set_voice cmd) — единственный маршрут этого
        // ack после ADR-0087. AV-28 style/language ветка удалена, и
        // voice_set_ack приходит ТОЛЬКО с `voice_id` (style-ack'ов
        // больше нет в протоколе). Старый комментарий про «обе фичи»
        // оставлен в ADR-0087 §2.1 как точка отсчёта для регрессии.
        // До правки обработчик безусловно писал `e.voice_id` в
        // mode_manager, и style-ack затирал активный голос `undefined`;
        // теперь это уже невозможно.
        const e = ev as {
          voice_id?: string;
          preset?: VoicePreset;
          language?: VoiceLanguage;
          agent?: string;
        };
        const voiceId = typeof e.voice_id === "string" && e.voice_id ? e.voice_id : null;
        if (voiceId !== null && e.agent === "operator") {
          // Голос ТАРС (#5827): у личности и у панели пайплайна голос прежний — меняется только строка ТАРС в меню.
          clearApplyTimeout();
          dispatchTts({ kind: "voice_set_ack", voiceId, preset: e.preset, agent: "operator" });
        } else if (voiceId !== null) {
          clearApplyTimeout();
          dispatchTts({ kind: "voice_set_ack", voiceId, preset: e.preset });
          modeManager.setCurrentVoice(voiceId);
          // Панель пайплайна показывает активный голос в строке «ГОЛОС:» —
          // без этого applied-голос был виден только после нового voice_list.
          bridge.voicePipeline.setCurrentVoice(voiceName(ttsState.voices, voiceId));
        }
        // `preset` / `language` в voice_set_ack больше не приходят
        // (после ADR-0087 AV-28 ветка удалена), но если бэкенд
        // когда-то вернёт эти поля — продолжаем обновлять кеш.
        if (e.preset) {
          ackedPreset = e.preset;
          modeManager.setCurrentPreset(e.preset);
          bridge.voicePipeline.setCurrentPreset(e.preset);
        }
        if (e.language) {
          ackedLanguage = e.language;
          modeManager.setCurrentLanguage(e.language);
          bridge.voicePipeline.setCurrentLanguage(e.language);
        }
        return true;
      }
      case "voice_set_nack": {
        const e = ev as {
          voice_id?: string;
          preset?: VoicePreset | null;
          language?: VoiceLanguage | null;
          reason: string;
          available?: string[];
        };
        clearApplyTimeout();
        // AV-28-nack (стиль/язык) отличается от AV-27-nack (голос) полем
        // `language`: ws_server кладёт его всегда, даже пустым. Голос при
        // этом никто не отклонял — сообщение про «голос не применён» тут
        // соврало бы оператору.
        const isStyleNack = "language" in e;
        if (isStyleNack) {
          bridge.voicePipeline.setCurrentPreset(ackedPreset);
          bridge.voicePipeline.setCurrentLanguage(ackedLanguage);
          modeManager.setCurrentPreset(ackedPreset);
          modeManager.setCurrentLanguage(ackedLanguage);
          toast.show(`Стиль/язык не применён: ${e.reason}`, {
            level: "warn",
            autoHideMs: 5000
          });
          return true;
        }
        dispatchTts({
          kind: "voice_set_nack",
          voiceId: e.voice_id ?? null,
          reason: e.reason,
          available: e.available
        });
        toast.show(`Голос не применён: ${e.reason}`, { level: "warn", autoHideMs: 5000 });
        return true;
      }
      case "preview_voice_audio": {
        const e = ev as { request_id: string; content_type?: string; seq: number; total: number };
        previewSink.onMeta(e.request_id, e.content_type ?? "audio/mpeg", e.seq, e.total);
        dispatchTts({
          kind: "preview_audio",
          requestId: e.request_id,
          seq: e.seq,
          total: e.total
        });
        return true;
      }
      case "preview_voice_done": {
        const e = ev as { request_id: string };
        dispatchTts({ kind: "preview_done", requestId: e.request_id });
        void previewSink.play(e.request_id);
        return true;
      }
      case "preview_voice_error": {
        const e = ev as { request_id: string; reason: string };
        previewSink.stop();
        dispatchTts({ kind: "preview_error", requestId: e.request_id, reason: e.reason });
        return true;
      }
      // ADR-0055 / issue #1993 + ADR-0078 — обратный канал ТАРС в шлем.
      // Каждый чанк operator_tts_audio САМОДОСТАТОЧНЫЙ: играется сразу по
      // приходу байт (ставя в очередь), НЕ ждём operator_tts_done.
      // sample_rate нужен ручной сборке AudioBuffer из int16-LE PCM.
      // operator_tts_done/error оставлены как flush/сброс (forward-compat).
      case "operator_tts_audio": {
        const e = ev as {
          request_id: string;
          content_type?: string;
          sample_rate?: number;
          seq: number;
          total: number;
        };
        operatorAudioSink.onMeta(
          e.request_id,
          e.content_type ?? "audio/pcm",
          e.seq,
          e.total,
          e.sample_rate
        );
        // ADR-0078 §3.1: запускаем ПОСЛЕ прихода байт, не здесь — см.
        // onBinaryFrame ниже и комментарий у lastOperatorTtsRequestId.
        // Байты этого чанка идут отдельным BINARY_FRAME ПОСЛЕ этой меты.
        lastOperatorTtsRequestId = e.request_id;
        tarsActivity.noteTtsChunk(Date.now());
        syncTarsActivity();
        // ADR-0078 §3.6: speaking-стадия tars_state на ПЕРВОМ чанке
        // реплики. Если стадия уже speaking/accepted — не обновляем.
        if (currentTarsStage !== "speaking") {
          currentTarsStage = "speaking";
          lastTarsEvent = {
            stage: "speaking",
            requestId: e.request_id,
            tsMs: Date.now()
          };
        }
        return true;
      }
      case "operator_tts_done": {
        const e = ev as { request_id: string };
        // Раньше тут вызывался play() — теперь чанки играются сами по
        // приходу. Метод play() уже мог быть вызван; тут только синхро-
        // низируем tars_state→idle (после последнего чанка опера услышала
        // ответ полностью).
        // NB: после #3272 сервер шлёт done по концу реплики (tars_stage_relay).
        // С request_id: done вытесненной реплики новую не обрывает.
        operatorAudioSink.stop(e.request_id);
        tarsActivity.noteTarsStage("idle", Date.now());
        syncTarsActivity();
        bridge.tars1Panel.endReply();
        if (currentTarsStage !== "idle") {
          currentTarsStage = "idle";
          lastTarsEvent = {
            stage: "idle",
            requestId: e.request_id,
            tsMs: Date.now()
          };
        }
        return true;
      }
      case "operator_tts_error": {
        const e = ev as { request_id: string; reason: string };
        operatorAudioSink.error(e.reason, e.request_id);
        tarsActivity.noteTarsStage("idle", Date.now());
        syncTarsActivity();
        bridge.tars1Panel.endReply();
        if (currentTarsStage !== "idle") {
          currentTarsStage = "idle";
          lastTarsEvent = {
            stage: "idle",
            requestId: e.request_id,
            tsMs: Date.now()
          };
        }
        return true;
      }
      case "tars_state": {
        // ADR-0078 §3.6 — стадии accepted/thinking/speaking/idle.
        const parsed = parseTarsStateEvent(ev);
        if (!parsed) return true;
        currentTarsStage = parsed.stage;
        lastTarsEvent = parsed;
        tarsActivity.noteTarsStage(parsed.stage, Date.now());
        syncTarsActivity();
        if (parsed.stage === "accepted") {
          // Короткий «тик» в шлеме — Шифу слышит, что wake принят.
          void acceptTonePlayer.play();
        }
        // UI-индикация: setStreaming(true) на стадии speaking делает
        // «мигание» в TARS1-панели, чтобы Шифу видел «ТАРС говорит».
        // idle — гасит. Это НЕ новый UI, переиспользуем существующий
        // поток (см. tars1_text_panel.ts). accepted/thinking — тосты.
        if (parsed.stage === "speaking") {
          bridge.tars1Panel.setStreaming(true);
        } else if (parsed.stage === "idle") {
          bridge.tars1Panel.setStreaming(false);
          bridge.tars1Panel.endReply();
          // Ход без реплики в шлем — иначе на консоли пусто, и не понять, был ли ответ.
          const idleNote = tarsIdleNote(parsed);
          if (idleNote) bridge.tars1Panel.appendLine("event", idleNote);
        } else if (parsed.stage === "accepted") {
          toast.show("✓ ТАРС принял", { level: "info", autoHideMs: 2000 });
        } else if (parsed.stage === "thinking") {
          toast.show("… ТАРС думает", { level: "info", autoHideMs: 4000 });
        }
        logLastTarsEvent();
        return true;
      }
      default:
        return false;
    }
  }

  // ---- HUD helpers ----------------------------------------------------------

  function setStatus(text: string, cls: "connected" | "connecting" | "lost"): void {
    opts.statusEl.textContent = text;
    tarsLinkText = text;
    syncTarsInfo();
    opts.statusEl.className = `status status--${cls}`;
  }

  // ---- Connection lifecycle -------------------------------------------------

  /**
   * Применить supervisor-state: HUD + дисарм на потере teleop-floor + тост.
   * Вызывается из onSupervisorState и из onStateChange (reset при reconnect).
   */
  function noteTeleopFloor(heldBy: string | null, known: boolean): void {
    teleopFloorKnown = known;
    teleopFloorHeldBy = known ? heldBy : null;
    if (!known) {
      resetDesktop();
      return;
    }
    const claim = teleopFloorClaim(heldBy, mySessionId, true);
    const weHold = claim === "my";
    if (!weHold) resetDesktop();
    fsm.setHasFloor(weHold);
    // Оверлей «руль у другого оператора» и такое же пояснение на плитке остаются только пока это правда.
    if (claim !== "other") setFloorBlocked(false);
    if (!armNoteStillTrue(armNote, claim)) armNote = "";
    if (weHold) armRequestedAtMs = null; // заявка подтверждена
    syncArmHud();
  }

  /**
   * Строка тревоги в таблице статуса — она одна, старшинство такое. Нет связи с консолью: без неё всё остальное на
   * мостике устарело (issue #5672). Молчание арбитра старше алёртов робота: они о роботе, которого консоль сейчас
   * не слышит. Следом — «служба руля не видна» (#5817): робот слышен, но руль с мостика не взять.
   * «Связь вернулась» держится несколько секунд и уступает любой ошибке.
   */
  function syncHudAlert(): void {
    const link = linkStatus.alert(Date.now());
    if (link !== null && link.level === "error") {
      bridge.statusHud.setAlert(link);
      return;
    }
    if (arbiterSilent) {
      bridge.statusHud.setAlert({ text: ARBITER_SILENT_ALERT, level: "error" });
      return;
    }
    if (robotServiceMissing) {
      bridge.statusHud.setAlert({ text: SERVICE_MISSING_ALERT, level: "error" });
      return;
    }
    const worst = alertToast.worstActive;
    if (worst !== null && worst.level === "error") {
      bridge.statusHud.setAlert({ text: alertText(worst), level: "error" });
      return;
    }
    if (link !== null) {
      bridge.statusHud.setAlert(link);
      return;
    }
    bridge.statusHud.setAlert(worst ? { text: alertText(worst), level: "warn" } : null);
  }

  /**
   * «Замок HIL» (ADR-0178 §4, Э2): робот на стенде — колёса стоят, руль и цели идут в симулятор. Шлем — ячейка
   * «РОБОТ: СТЕНД HIL», пульт — строка в шапке; в журнал — включение и выключение.
   */
  let hilState: HilState | null = null;
  function applyHil(next: HilState | null): void {
    const was = hilActive(hilState, Date.now());
    // Темп сима — прежний, пока новый не ушёл на шаг: строка пульта не дёргается каждые 2 с.
    const rtf = next !== null ? steadyShown(hilState?.rtf ?? null, next.rtf, HIL_RTF_STEP) : null;
    hilState = next !== null && next.on ? { ...next, rtf } : null;
    const now = hilActive(hilState, Date.now());
    bridge.statusHud.setHil(now && hilState !== null ? hilText(hilState) : null);
    if (was !== now) journal.note(now && hilState !== null ? `стенд HIL: ${hilText(hilState)}` : "стенд HIL: выключен");
  }

  /**
   * Новый robot_status (или `null` — консоль больше не слышно). Вместе с таблицей обновляет тревогу «служба руля
   * не видна» (#5817): она встаёт и гаснет по слову узла консоли.
   */
  function noteRobotStatus(status: RobotStatus | null): void {
    bridge.setRobotStatus(status);
    // #6302: сервер стыковки робота — плитке «СТАНЦИЯ» (кнопки гаснут, пока его нет).
    dockServer = status?.dock_service ?? "unknown";
    const missing = serviceMissing(status);
    if (missing === robotServiceMissing) return;
    robotServiceMissing = missing;
    syncHudAlert();
  }

  /**
   * #5621: консоль перестала слышать арбитр робота или услышала снова.
   *
   * Пока арбитр молчит, о руле никто ничего не знает: взвод снимается с пояснением на плитке, twist и heartbeat
   * не идут, таблица статуса и экран ТАРС показывают «неизвестно», а не последнее услышанное. Робот в это
   * время останавливается сам (сторож арбитра, срок входа в twist_mux). Возвращает всё первый же STATE_UPDATE.
   */
  function setArbiterSilent(silent: boolean): void {
    if (silent === arbiterSilent) return;
    arbiterSilent = silent;
    syncHudAlert();
    if (!silent) return;
    noteTeleopFloor(null, false);
    fsm.setHasFloor(false);
    setFloorBlocked(false);
    if (armed) disarmLocally(ARM_NOTES.robotSilent);
    else syncArmHud();
    // Метка «руль наш» сброшена здесь же: общий путь потери руля дописал бы на плитку «руль снят роботом».
    prevTeleopLabel = "unknown";
    applySupervisorState(null);
  }

  function applySupervisorState(next: SupervisorState | null): void {
    const before = supervisorState;
    supervisorState = next;
    if (next !== null) noteTeleopFloor(next.teleopFloor.clientId, true);
    syncTarsInfo();
    // Вся логика перехода — в чистом редьюсере (state/supervisor_state.ts),
    // здесь только применение эффектов к железу UI.
    const eff = supervisorEffect(prevTeleopLabel, next, supervisorMyClientId);

    if (eff.disarm) {
      // Руль был наш и перестал. Если оператор сам снял взвод (DISARM отпускает руль), сообщать нечего;
      // если взвод стоял — руль сняли без него (сторож арбитра, другой клиент): говорим об этом на плитке.
      const takenWhileArmed = armed;
      // Признак «стик был нажат» здесь не трогаем: он следует только за самой кнопкой. Раньше он сбрасывался,
      // и если руль уходил, пока стик ещё нажат (DISARM отпускает руль за десятки миллисекунд), следующий
      // опрос видел «новое» нажатие и тут же слал заявку снова.
      fsm.reset();
      // fsm.reset() оптимистично считает руль своим; состояние только что сказало обратное.
      fsm.setHasFloor(false);
      const newHolder = next?.teleopFloor.clientId ?? null;
      disarmLocally(takenWhileArmed ? floorLossNote(before, next, supervisorMyClientId) : null);
      if (takenWhileArmed) {
        // eslint-disable-next-line no-console
        console.warn("[quest] supervisor: teleop-floor revoked → DISARM", { newHolder });
      }
    }
    prevTeleopLabel = eff.teleopLabel;

    bridge.statusHud.setSupervisor(next, supervisorMyClientId, { degraded: supervisorDegraded });

  }

  function openConnection(): void {
    conn = new Connection(
      {
        url,
        subprotocol: SUBPROTOCOL,
        clientVersion: CLIENT_VERSION,
        build: pageBuild,
        capabilities: ["webxr"],
        pin: opts.pin,
        WebSocketCtor: opts.WebSocketCtor
      },
      {
        onStateChange: (state, info) => {
          journal.note(info ? `связь: ${state} — ${info}` : `связь: ${state}`);
          // #6221: связь отпущена в ожидании (park) — оператор не смотрит: тревога и толчок в руку не нужны.
          const parked = info === PARKED_INFO;
          if (state === "connected") {
            disconnected = false;
            linkStatus.noteRestored(Date.now());
            syncHudAlert();
            switchingRoom = false;
            setStatus("CONNECTED", "connected");
            // Phase 2.3: ошибка прячется при восстановлении коннекта.
            watchdog.markConnected();
            // issue #3150: новая сессия сервера — менеджер подписывает
            // включённые потоки с их max_hz.
            const c = conn!;
            videoLinkLost = false;
            subs.attach({
              subscribe: (topic, maxHz, maxWidth) => c.subscribe(topic, undefined, { maxHz, maxWidth }),
              unsubscribe: (topic) => c.unsubscribe(topic)
            });
            renderSubs();
            // AV-27: если picker открыт (например, разрыв случился при
            // открытом меню) — перезапрашиваем список: провайдер мог
            // смениться, а старый список после реконнекта не факт.
            if (bridge.isTtsPickerOpen()) requestVoiceList();
            // AV-28 §P7: запросить список голосов для панели пресетов.
            // Сервер ответит JSON_EVENT{type:"voice_list"} (voice_id+display_name)
            // и/или {type:"voice_presets"} (список пресетов+языков+дефолты).
            sendCmd({ cmd: "list_voices", ts_ms: Date.now() });
            // Шаг 4б (t_80e7aa1e): первичная синхронизация конфига
            // пайплайна грипа с супервизором. До этой правки канал
            // /avatar/voice_pipeline не имел автора, и супервизор сидел
            // на default «Без стиля» — грип повторял дословно при любом
            // выборе оператора (см. карточку t_80e7aa1e). После
            // подключения шлём текущее состояние панели.
            sendVoicePipeline();
            opts.pinOverlay.classList.add("pin-overlay--hidden");
          } else if (state === "auth_failed") {
            linkStatus.reset();
            syncHudAlert();
            setStatus("WRONG PIN", "lost");
            opts.pinOverlay.classList.remove("pin-overlay--hidden");
            opts.pinError.hidden = false;
            // Если уже вошли в VR с неверным PIN — выходим обратно к форме.
            void exitVr();
          } else if (state === "reconnecting") {
            // Связи нет с этой строки и до WELCOME: команды не уходят (sendCmd). Раньше флаг поднимался только в
            // `closed`, и всё время переподключения мостик считал сокет живым (issue #5672).
            disconnected = true;
            // Первым делом — строка на полосе статуса и толчок в руку: в шлеме больше ничто о разрыве не скажет.
            // Взведённому стику толчок даст снятие взвода ниже.
            if (!parked) linkStatus.noteLost(Date.now());
            syncHudAlert();
            if (!armed && !parked) hapticCue("lost");
            stopDeskMic();
            // Ответы прежнего сеанса на voice_pipeline уже не придут.
            voicePipelineAwaiting = 0;
            if (switchingRoom) setStatus("СМЕНА SIM…", "connecting");
            else if (parked) setStatus("STANDBY", "connecting");
            else setStatus("RECONNECTING…", "connecting");
            subs.detach();
            videoLinkLost = true;
            renderSubs();
            // #3151: статус nav-цели после разрыва — не факт (ADR-0018). Цель, ждавшая руля, не уйдёт (#5766).
            goalFloor.drop();
            bridge.nav.onDisconnected();
            // #6302: судьба стыковки после разрыва — не факт; команда, ждавшая руля, не уйдёт.
            dockFloor.drop();
            applyDock({ kind: "disconnected" });
            // Старый RTT после разрыва — враньё: обнуляем до первого pong.
            bridge.statusHud.setRtt(null);
            // То же с роботом: «на связи», заряд и ход сказала консоль, которой больше не слышно (#5768).
            noteRobotStatus(null);
            // AV-19: руль принадлежал сеансу, которого больше нет. Взвод снимается, руль считается не нашим
            // до WELCOME.teleop_floor_held_by / STATE_UPDATE нового сеанса; после входа стик взводят заново.
            // Раньше FSM «оптимистично» считал руль своим и после переподключения слал twist без заявки (#5594).
            mySessionId = null;
            // #5621: слышит ли консоль арбитр, скажет WELCOME нового сеанса.
            setArbiterSilent(false);
            noteTeleopFloor(null, false);
            fsm.setHasFloor(false);
            setFloorBlocked(false);
            if (armed) disarmLocally(ARM_NOTES.linkLost);
            else syncArmHud();
            // Аналогично supervisor-state: после разрыва мы не знаем, кто
            // держит floor-ы → «неизвестно», не «свободно» (ADR-0018).
            supervisorMyClientId = null;
            supervisorDegraded = false;
            prevTeleopLabel = "unknown";
            applySupervisorState(null);
            // AV-27: активный голос/список после разрыва — не факт
            // (ADR-0018). Picker уходит в loading, preview обрывается.
            previewSink.stop();
            dispatchTts({ kind: "disconnected" });
            clearApplyTimeout();
            // Стадия реплики после разрыва — тоже не факт: висящее
            // «обрабатываю…» соврало бы, что робот ещё работает над ней.
            dispatchUtterance({ kind: "disconnected" });
            // Disconnect-watchdog начинает отсчёт; если > 5s без успеха —
            // покажем error overlay (см. createDisconnectWatchdog). Отпущенная связь (#6221) — не разрыв.
            if (!parked) watchdog.markDisconnected();
            // Сервер ещё может быть жив (например, Wi-Fi дёрнулся) → держим
            // существующие alert'ы; они вернутся в onJsonEvent после reconnect.
          } else if (state === "connecting") {
            setStatus("CONNECTING…", "connecting");
          } else if (state === "closed") {
            setStatus("CLOSED", "lost");
            subs.detach();
            videoLinkLost = true;
            renderSubs();
            goalFloor.drop(); // #5766
            bridge.nav.onDisconnected(); // #3151
            dockFloor.drop(); // #6302
            applyDock({ kind: "disconnected" });
            bridge.statusHud.setRtt(null);
            noteRobotStatus(null);
            disconnected = true;
            stopDeskMic();
            // AV-19: сброс FSM-state и тостов; взвод снимается вместе с сеансом.
            mySessionId = null;
            noteTeleopFloor(null, false);
            fsm.setHasFloor(false);
            setFloorBlocked(false);
            if (armed) disarmLocally(ARM_NOTES.connectionClosed);
            else syncArmHud();
            // "closed" — окончательно (не reconnect). Прямо сейчас
            // показываем overlay без 5-секундного порога.
            errorOverlay.show("Связь потеряна", "Сервер закрыл соединение");
            // Очищаем alert'ы — соединения нет, оператору не показываем
            // устаревшие «Батарея 12%».
            alertToast.clear();
            localizationGuard.reset();
            arbiterSilent = false;
            linkStatus.reset();
            syncHudAlert();
          }
        },
        onWelcome: (sessionId, _serverTimeMs, welcomeHeldBy, welcomeArbiterSilent, consoleBuild) => {
          // Журнал страницы: сеанс назван, и всё, что накопилось без связи и на прошлой загрузке, уходит серверу.
          welcomesTotal += 1;
          journal.note(`сеанс: ${sessionId.slice(0, 8)}`);
          flushJournal();
          // #5721: консоль отдаёт другую сборку клиента — страница устарела, правки появятся после перезагрузки.
          // Оператор видит это ячейкой в таблице статуса; сама страница не перезагружается. Сверка стоит после
          // отправки журнала: накопленное без связи уходит серверу, что бы ни случилось дальше.
          const stale = isPageStale(pageBuild, consoleBuild);
          consoleBuildNamed = consoleBuild;
          if (stale !== pageStale) {
            pageStale = stale;
            bridge.statusHud.setPageStale(stale);
            journal.note(
              stale
                ? `страница устарела: её сборка ${pageBuild}, консоль отдаёт ${consoleBuild}`
                : consoleBuild === null
                  ? "консоль свою сборку не назвала: сверить страницу не с чем"
                  : "сборка страницы снова та же, что отдаёт консоль"
            );
            flushJournal();
          }
          // #6037: рамки детекций включены — подписка на кадры детектора заново (сокет новый); в ожидании — нет.
          if (bridge.detections.enabled() && !subs.isStandby()) subscribeDetections();
          // #6119: ответы на снимки лиц в полёте ушли с прежним сокетом — счёт заново, недостающие снимки — снова.
          facePhotos.reset();
          bridge.faces.retryPhotos();
          frontPerson.connectionReset();
          // AV-19: session_id — uuid; держатель floor — ``quest:<uuid>``.
          operatorStop = new EmergencyLock(); // сервер сразу после WELCOME присылает действующий стоп
          mySessionId = sessionId;
          supervisorMyClientId = questServerClientId(sessionId);
          if (welcomeArbiterSilent) {
            // #5621: консоль не слышит арбитр робота. Пустое поле держателя тут не «руль свободен»:
            // руль неизвестен, и заявка на него не уходит, пока не придёт STATE_UPDATE.
            setArbiterSilent(true);
          } else if (welcomeHeldBy !== null || !teleopFloorKnown) {
            // Поле отсутствует (Phase 1) — оптимистичный default, пока не
            // придёт STATE_UPDATE / floor_lost. Явный null — руль свободен.
            noteTeleopFloor(welcomeHeldBy, true);
            if (teleopFloorClaim(welcomeHeldBy, sessionId, true) === "other") {
              setFloorBlocked(true);
            }
          }
          // v1-сервер → supervisor-координации нет, HUD это показывает.
          supervisorDegraded = conn?.getNegotiatedVersion() === "v1";
          applySupervisorState(supervisorState);
        },
        onBinaryFrame: (streamId, payload) => {
          // AV-27: preview-аудио приходит с stream_id = 0 (control), у него
          // нет topic'а в subscribe_ack — маршрутизируем в preview-sink по
          // последней пришедшей мете preview_voice_audio.
          // ADR-0055: оператор-канал ТАРС идёт через тот же stream_id=0;
          // каждый sink знает свой currentRequestId, поэтому «чужие»
          // чанки просто отбрасываются (sink.onChunk вернёт false).
          if (streamId === 0) {
            previewSink.onChunk(payload);
            const operatorConsumed = operatorAudioSink.onChunk(payload);
            // Диагностика 2026-09-08: play() зовём ТОЛЬКО теперь, когда
            // байты этого чанка реально накоплены (см. комментарий у
            // lastOperatorTtsRequestId выше) — раньше play() звался на
            // мете, ДО этого onChunk, и ронял чанк молча.
            if (operatorConsumed && lastOperatorTtsRequestId !== null) {
              void operatorAudioSink.play(lastOperatorTtsRequestId);
            }
            return;
          }
          const topic = conn!.getTopicForStream(streamId);
          if (!topic) return;
          subs.recordFrame(topic, payload.byteLength);
          if (topic === "lidar_2d") {
            bridge.lidar.ingestPayload(payload);
            return;
          }
          if (topic === "person_detections") {
            // #6037: кадр детектора — рамки поверх главного экрана (часы — те же, что у цикла кадров).
            const detections = parseDetections(payload);
            if (detections === null) return;
            bridge.detections.update(detections, performance.now());
            // #5767: кто перед роботом — по тем же кадрам; рамки выключили, а кадр ещё летел — карточку не показываем.
            if (bridge.detections.enabled()) frontPerson.update(detections, Date.now());
            return;
          }
          if (topic === "nav_path") {
            // #3151: глобальный путь Nav2 — светящаяся линия на полу.
            bridge.nav.ingestPathPayload(payload);
            return;
          }
          if (topic === "nav_local_path") {
            // #5660: траектория контроллера — куда робот поворачивает сейчас.
            bridge.nav.ingestLocalPath(payload);
            return;
          }
          if (topic === "costmap_local") {
            // #5660: локальный костмап — чего робот сейчас избегает.
            bridge.nav.ingestLocalCostmap(payload);
            return;
          }
          if (topic === "map_2d") {
            // SLAM-карта под ногами. Битый кадр (или кадр без позы робота)
            // просто пропускается — карта декорация пола, не телеметрия.
            bridge.ingestMapFrame(payload);
            return;
          }
          if (topic === "robot_status") {
            noteRobotStatus(parseRobotStatus(payload));
            return;
          }
          if (topic === "voice_state") {
            // AV-20: voice_state (0x1202) → центральный HUD-индикатор.
            // Парсинг внутри bridge.setVoiceState — битый payload не падает.
            const frame = bridge.setVoiceState(payload);
            if (frame) {
              tarsActivity.noteVoiceState(frame.state, Date.now());
              syncTarsActivity();
              dispatchUtterance({
                kind: "voice_state",
                state: frame.state,
                detail: frame.detail,
                atMs: Date.now()
              });
            }
            return;
          }
          // Видео: экран-стена и боковые панели (Wave 3.A).
          bridge.ingestPanelFrame(topic, payload);
        },
        onRtt: (rttMs) => {
          bridge.statusHud.setRtt(rttMs);
          renderReport.noteRtt(rttMs);
        },
        onSupervisorState: (state) => {
          // #5621: STATE_UPDATE и есть знак, что консоль слышит арбитр.
          setArbiterSilent(false);
          applySupervisorState(state);
        },
        onSupervisorError: (code, message) => {
          if (code !== "FLOOR_HELD") {
            toast.show(`Режим не разрешён сейчас: ${message}`, { level: "warn", autoHideMs: 5000 });
            return;
          }
          // Причину называет сервер. «У другого оператора» пишем только когда это она и есть: раньше так
          // подписывался любой отказ, в том числе «арбитр не ответил» (#5594).
          const note = floorRefusalNote(message);
          // Стик взведён, а руль не подтверждён — отказ пришёл на нашу заявку: взвод снимается.
          if (armed && !fsm.hasFloor()) disarmLocally(note);
          else explainArm(note);
        },
        onJsonEvent: (event) => {
          if (operatorStop.receive(event)) {
            // Ни после входа другого зрителя, ни после снятия стопа не оживлять старую позу стика.
            resetDesktop();
            disarmLocally(null);
            return;
          }
          // AV-27: voice_list / voice_set_ack / voice_set_nack /
          // preview_voice_audio / _done / _error → TTS picker.
          // Диспетчер сам игнорирует чужие типы, поэтому зовём его
          // первым и не мешаем обработчикам ниже: voice_set_ack нужен
          // обоим — picker'у и панели пресетов AV-28.
          handleVoiceEvent(event as JsonEvent);
          // #3151: nav_goal_ack / nav_goal_nack / nav_status / nav_cancel_ack.
          if (bridge.nav.handleEvent(event)) {
            // #5766: отказ цели, под которую страница брала свободный руль, — руль отпустить.
            if (goalFloor.settle(event)) releaseGoalFloor();
            // #5761: цель ушла в Nav2, а руль у нас — замок руля глушил бы Nav2: руль отдаётся автопилоту.
            handOverToAutopilot(event);
            return;
          }
          // #6302: dock_ack / dock_nack / dock_status / dock_cancel_ack — плитке «СТАНЦИЯ», тем же путём, что цель.
          if (isDockEvent(event)) {
            const update = dockUpdateFromEvent(event);
            if (update) applyDock(update);
            if (dockFloor.settle(event)) releaseGoalFloor();
            handOverDockToAutopilot(event);
            return;
          }
          // Ответы на заявку и отпускание руля по стику (avatar_acquire_floor / avatar_release_floor). Состояние
          // руля приходит в STATE_UPDATE, ack ничего не добавляет; отказ показываем тостом. До #5844 оба ответа
          // рисовал пульт «РЕЖИМЫ» — его убрали.
          const t = (event as { type?: string }).type;
          // #5752: консоль отказала в подписке — у потока нет источника: на его экранах «НЕТ ИСТОЧНИКА», заново не просим.
          if (t === "subscribe_nack") {
            const nack = event as { topic?: unknown; reason?: unknown };
            if (typeof nack.topic === "string" && nack.reason === "no_source") subs.markNoSource(nack.topic);
            return;
          }
          if (t === "avatar_state_ack") return;
          if (t === "avatar_state_nack") {
            const reason = (event as { reason?: string }).reason ?? "супервизор отклонил";
            toast.show(reason, { level: "warn", autoHideMs: 4000 });
            return;
          }
          if (t === "voice_mode_ack") {
            applyVoiceModeToPipeline((event as { mode?: string }).mode);
            return;
          }

          // AV-28 §P7: voice_presets / voice_set_ack / voice_set_nack.
          // Свои типы событий, дальше по функции их уже не ждут.
          const type = (event as { type?: string }).type;
          if (type === "voice_presets") {
            // Сервер прислал канонический список пресетов + дефолты
            // (AV-28 §P7). Заменяем fallback-список на серверный.
            const p = event as {
              presets?: VoicePresetInfo[];
              languages?: VoiceLanguage[];
              default_preset?: VoicePresetId;
              default_language?: VoiceLanguage;
            };
            if (Array.isArray(p.presets) && p.presets.length > 0) {
              bridge.voicePipeline.setPresets(p.presets);
            }
            if (Array.isArray(p.languages) && p.languages.length > 0) {
              bridge.voicePipeline.setLanguages(p.languages);
            }
            // Дефолты сервера — это язык оператора и стиль, который включает тумблер LLM, когда оператор ещё
            // ничего не выбирал. Самого выбора они не меняют: стиль и язык выбирает оператор (issue #5680).
            if (p.default_preset && (PRESET_ORDER as readonly string[]).includes(p.default_preset)) {
              voiceStyleDefaults.style = p.default_preset;
            }
            if (p.default_language && (LANG_ORDER as readonly string[]).includes(p.default_language)) {
              voiceStyleDefaults.language = p.default_language;
            }
            showVoiceStyle();
            bridge.voicePipeline.setLoading(false);
            return;
          }
          if (type === "voice_set_ack") {
            const ack = event as {
              voice_id?: string;
              preset?: string;
              language?: string;
              agent?: string;
            };
            // AV-27 (TTS picker): ack всегда с voice_id; preset там — пресет
            // провайдера (standard/friendly/...), а НЕ стиль речи AV-28.
            // Голос ТАРС (#5827, ack с agent=operator) — не голос робота: пульт и режимы его не показывают.
            if (typeof ack.voice_id === "string" && ack.voice_id && ack.agent !== "operator") {
              modeManager.setCurrentVoice(ack.voice_id);
              bridge.voicePipeline.setCurrentVoice(voiceName(ttsState.voices, ack.voice_id));
            }
            // AV-28 (§P7): стиль речи только из whitelist'а PRESET_ORDER.
            const stylePreset =
              typeof ack.preset === "string" && (PRESET_ORDER as readonly string[]).includes(ack.preset)
                ? (ack.preset as VoicePresetId)
                : null;
            if (stylePreset) {
              modeManager.setCurrentPreset(stylePreset);
              bridge.voicePipeline.setCurrentPreset(stylePreset);
            }
            if (ack.language === "ru" || ack.language === "en") {
              modeManager.setCurrentLanguage(ack.language);
              bridge.voicePipeline.setCurrentLanguage(ack.language);
            }
            return;
          }
          if (type === "voice_set_nack") {
            // Сервер отказал — откатываем UI и mode_manager к последнему
            // известному «хорошему» значению из snapshot.
            const nack = event as { reason?: string };
            // eslint-disable-next-line no-console
            console.warn("[quest] voice_set_nack:", nack.reason ?? "(no reason)");
            const snap = modeManager.snapshot();
            bridge.voicePipeline.setCurrentPreset(snap.currentPreset);
            bridge.voicePipeline.setCurrentLanguage(snap.currentLanguage);
            errorOverlay.show(
              "Не удалось сменить голос",
              nack.reason ?? "Сервер отклонил запрос"
            );
            return;
          }
          // Шаг 4б (t_80e7aa1e): подтверждение конфига пайплайна грипа.
          // ack → синхронизируем modeManager/UI с тем, что супервизор
          // реально применил (полезно, если сервер дропнул/изменил поля).
          if (type === "voice_pipeline_ack") {
            voicePipelineAwaiting = Math.max(0, voicePipelineAwaiting - 1);
            // Ответ на команду, после которой оператор успел кликнуть ещё: ждём ответа на последнюю.
            if (voicePipelineAwaiting > 0) return;
            // Пульт показывает то, что супервизор применил: пресет перевода — это «без стиля» с языком,
            // выключенная ступень выбора оператора не стирает (voiceStyleFromAck).
            voiceStyle = voiceStyleFromAck(
              voiceStyle,
              event as { llm_enabled?: unknown; preset?: unknown; language?: unknown },
              voiceStyleDefaults,
              PRESET_ORDER,
              LANG_ORDER
            );
            ackedVoiceStyle = voiceStyle;
            showVoiceStyle();
            return;
          }
          // Шаг 4б: сервер отказал в конфиге пайплайна → пульт возвращается к
          // последнему выбору, который супервизор подтвердил (ackedVoiceStyle).
          if (type === "voice_pipeline_nack") {
            const nack = event as { reason?: string };
            // eslint-disable-next-line no-console
            console.warn(
              "[quest] voice_pipeline_nack:",
              nack.reason ?? "(no reason)"
            );
            // Пульт возвращается к последнему выбору, который супервизор подтвердил.
            voicePipelineAwaiting = Math.max(0, voicePipelineAwaiting - 1);
            voiceStyle = ackedVoiceStyle;
            showVoiceStyle();
            errorOverlay.show(
              "Не удалось обновить пайплайн",
              nack.reason ?? "Сервер отклонил запрос"
            );
            return;
          }
          // AV-19: JSON_EVENT{type:"floor_lost"} → мгновенный DISARM.
          if ((event as { type?: string }).type === "floor_lost") {
            // Событие не говорит, свободен руль или его забрали.
            // «lost» — не free: следующий клик не шлёт acquire вслепую.
            // Оверлей «руль у другого оператора» здесь не показываем: чей руль теперь, скажет STATE_UPDATE,
            // который сервер шлёт следом; он же снимет взвод (applySupervisorState).
            noteTeleopFloor("lost", true);
            // eslint-disable-next-line no-console
            console.warn(
              "[quest] floor_lost (reason=%s). my_session_id=%s",
              (event as { reason?: string }).reason ?? "n/a",
              mySessionId ?? "unknown"
            );
            return;
          }
          // #5621: консоль не слышит арбитр робота дольше срока свежести — руль неизвестен до STATE_UPDATE.
          if ((event as { type?: string }).type === "arbiter_silent") {
            // eslint-disable-next-line no-console
            console.warn(
              "[quest] arbiter_silent (silent_ms=%s)",
              (event as { silent_ms?: number }).silent_ms ?? "n/a"
            );
            setArbiterSilent(true);
            return;
          }
          // issue #2113 (quest #2112, Captain Bridge) — TARS 1 text echo.
          // Формат: {type:"tars1_text", request_id, text, streaming, done,
          // ts_ms} (см. quest_node._on_tars1_text, зеркало
          // tts_node._publish_tars1_text). append() сам склеивает чанки по
          // \n; setStreaming только когда состояние меняется (см.
          // tars1_text_panel.ts).
          // #3253 Ш3 — служебная информация ТАРС 1 (quest_node._on_tars_status_timer).
          const tarsStatusEvent = parseTarsStatus(event);
          if (tarsStatusEvent !== null) {
            tarsStatus = tarsStatusEvent;
            noteAloneMode(parseAloneMode(event) ?? ALONE_OFF);
            personalityAlone = parseAloneMode(event, "personality_alone") ?? ALONE_OFF;
            syncTarsInfo();
            return;
          }
          // #3253 Ш4 — фраза оператора / событие хода в консоль ТАРС 1
          // (quest_node: tars_console, core/tars_console.py).
          const consoleLine = parseConsoleEvent(event);
          if (consoleLine !== null) {
            bridge.tars1Panel.appendLine(consoleLine.kind, consoleLine.text);
            return;
          }
          // #5895 — экран «ГОЛОВА»: событие хода робота и снимок последних для вошедшего позже
          // (quest_node: /dialog/mind, core/mind_feed.py).
          const mindEvent = parseMindEvent(event);
          if (mindEvent !== null) {
            bridge.mind.push(mindEvent);
            // Робот снова поехал — вкладка, открытая событием («НАБЛЮДЕНИЕ», «КОД»), уступает крыло «ГОЛОВЕ»
            // (state/wing_return.ts).
            if (startsRobotMove(mindEvent)) bridge.wing.release();
            return;
          }
          const mindSnapshot = parseMindSnapshot(event);
          if (mindSnapshot !== null) {
            bridge.mind.pushSnapshot(mindSnapshot);
            return;
          }
          // Доска задач (/dialog/tasks, core/mind_tasks.py): маршрут и действия в работе — «сейчас» по словам робота.
          const mindTasks = parseMindTasks(event);
          if (mindTasks !== null) {
            bridge.mind.pushTasks(mindTasks);
            return;
          }
          // Куда робот едет на самом деле — цель Nav2 от любого источника (core/nav_activity.py): «ИСПОЛНЯЕТСЯ».
          const navActivity = parseNavActivity(event);
          if (navActivity !== null) {
            bridge.mind.pushNavActivity(navActivity);
            return;
          }
          if ((event as { type?: string }).type === "tars1_text") {
            const t = event as {
              text?: string;
              streaming?: boolean;
              done?: boolean;
            };
            if (typeof t.text === "string" && t.text.length > 0) {
              bridge.tars1Panel.append(t.text);
              tarsLastReplyAtMs = Date.now();
              syncTarsInfo();
            }
            const tars1Streaming =
              typeof t.streaming === "boolean" ? t.streaming && !t.done : false;
            bridge.tars1Panel.setStreaming(tars1Streaming);
            tarsActivity.noteTars1Stream(tars1Streaming, Date.now());
            syncTarsActivity();
            return;
          }
          // issue #2113 — TARS 2 panel URL от avatar_supervisor
          // (tars_panel.py, show_metrics tool). Формат:
          // {type:"tars_panel_url", request_id, url, status, error, ts_ms}.
          // status="error" → url пуст: показываем честное состояние
          // (setState("error")), а не пытаемся грузить пустой URL.
          if ((event as { type?: string }).type === "tars_panel_url") {
            const p = event as { url?: string; status?: string };
            if (p.status === "ok" && typeof p.url === "string" && p.url) {
              bridge.tars2Panel.setPanelUrl(p.url);
            } else {
              bridge.tars2Panel.setState("error");
            }
            // #5895: «ГОЛОВА» — основной вид ТАРС 2; ТАРС показал графики — экран уступает крыло на время.
            bridge.wing.open("metrics");
            bridge.mind.yieldFor(MIND_YIELD_TO_METRICS_MS);
            return;
          }
          // issue #2184 — TARS 2 panel DATA: ряды точек из Prometheus или
          // строки Loki. Приходит следом за tars_panel_url на тот же
          // tool call и перекрывает его: setPanelData рисует настоящий
          // график, а не host/path ссылки. Формат — messages.ts,
          // {type:"tars_panel_data", status, query, title, note, summary,
          //  series, lines, available, url, error, ts_ms}.
          if ((event as { type?: string }).type === "tars_panel_data") {
            bridge.tars2Panel.setPanelData(
              event as unknown as Parameters<
                typeof bridge.tars2Panel.setPanelData
              >[0]
            );
            bridge.wing.open("metrics");
            bridge.mind.yieldFor(MIND_YIELD_TO_METRICS_MS);
            return;
          }
          // #5917 — задание личности от ТАРС: черновик целиком, «отправлено» или отказ — на крыле ТАРС 2 поверх
          // «ГОЛОВЫ» (итог хода ТАРС, quest_node: /avatar/command_result, тул personality_task).
          // #6033 — «ТАРС, выведи лица»: тул people_list в итоге хода открывает экран «ЛИЦА» с его списком.
          const tarsFaces = parseTarsFaceList(event);
          if (tarsFaces !== null) {
            bridge.faces.present(tarsFaces);
            bridge.wing.open("faces");
            frontPerson.noteRows(tarsFaces.people, Date.now());
          }
          const taskDraft = parseTaskDraft(event);
          if (taskDraft !== null) {
            bridge.taskDraft.show(taskDraft);
            // Вопрос ждёт глаз оператора и держит крыло; отправленное уступает «ГОЛОВЕ» (робот поехал) и «КОДУ» (сет).
            if (taskDraft.outcome === "sent") bridge.wing.openAuto("task");
            else bridge.wing.open("task");
            return;
          }
          // #6033 — экран «ЛИЦА»: список и снимки от владельца лиц через консоль.
          const faceList = parseFaceList(event);
          if (faceList !== null) {
            // #5767: строки — и в сводку карточки «кто перед роботом»; её собственный список экран не спрашивал.
            if (!frontPerson.takeList(faceList, Date.now())) bridge.faces.setList(faceList);
            return;
          }
          const facePhoto = parseFacePhoto(event);
          if (facePhoto !== null) {
            onFacePhoto(facePhoto);
            return;
          }
          // ADR-0178 §4 — «замок HIL»: стенд включён (раз в 2 с) или выключен.
          const hil = parseHilState(event, Date.now());
          if (hil !== null) {
            applyHil(hil);
            return;
          }
          // #6158 — панель «НАБЛЮДЕНИЕ»: итог «понаблюдай» открывает её сам (если оператор не на «ЛИЦАХ»), до новой
          // поездки робота (state/wing_return.ts); мозаика — своим событием; вошедшему позже — снимок последних.
          const observed = parseObserveResult(event);
          if (observed !== null) {
            observeResults = addObserveResult(observeResults, observed);
            showObserve();
            journal.note(`наблюдение: ${observed.ok ? observed.answer : `отказ ${observed.reason}`} — ${observed.question}`);
            if (!bridge.faces.isOpen()) bridge.wing.openAuto("observe");
            return;
          }
          const observeMosaicEvent = parseObserveMosaic(event);
          if (observeMosaicEvent !== null) {
            setObserveMosaic(observeMosaicEvent.id, observeMosaicEvent.jpegB64);
            return;
          }
          const observeSnapshot = parseObserveSnapshot(event);
          if (observeSnapshot !== null) {
            observeResults = [...observeSnapshot.results].reverse();
            showObserve();
            if (observeSnapshot.mosaic) setObserveMosaic(observeSnapshot.mosaic.id, observeSnapshot.mosaic.jpegB64);
            return;
          }
          // #6949, Ж4 — панель «КОД»: код играющего трека на старте и на каждой смене; «не играет» — код погас.
          const musicCode = parseMusicCode(event);
          if (musicCode !== null) {
            applyMusicCode(musicCode.card);
            return;
          }
          // #6051, #6103 — склейка «ОБЪЕДИНИТЬ»: итог владельца лиц на экран и в журнал страницы.
          const faceMerge = parseFaceMerge(event);
          if (faceMerge !== null) {
            const outcome = faceMerge.ok ? `влито ${faceMerge.merged}` : `отказ ${faceMerge.reason}`;
            journal.note(`лица: склейка в ${faceMerge.targetId} — ${outcome}`);
            bridge.faces.setMergeResult(faceMerge);
            return;
          }
          // #5379 — сторож локализации: потерял карту — тревога «НЕТ КАРТЫ», вернул — снята (повтор состояния — тихо).
          const guard = parseLocalizationGuard(event);
          if (guard !== null) {
            const guardAlert = localizationGuard.apply(guard, Date.now());
            if (guardAlert !== null) {
              alertToast.ingest(guardAlert);
              syncHudAlert();
            }
            return;
          }
          // AV-26 / R7: robot_alert от сервера → toast + HUD-метка.
          // Формат: { type:"robot_alert", code, level, active?, args, ts_ms }.
          // active:true → поднятие; active:false или отсутствует +
          // level:"info" → снятие (см. meta-quest-api.md §6 + наш серверный
          // _send_alert_event, level="info" при снятии).
          const ev = event as { type?: string; code?: string; level?: string; active?: boolean; args?: Record<string, unknown>; ts_ms?: number };
          if (ev.type !== "robot_alert" || typeof ev.code !== "string") return;
          const level: "warn" | "error" = ev.level === "error" ? "error" : "warn";
          // Сервер шлёт active явно; старые клиенты могут не знать — считаем
          // active отсутствующим с level=warn как поднятие (обратная совмест).
          const isCleared = ev.active === false || ev.level === "info";
          if (isCleared) {
            alertToast.ingest({
              code: ev.code,
              active: false,
              level: "info",
              args: ev.args,
              ts_ms: typeof ev.ts_ms === "number" ? ev.ts_ms : Date.now()
            });
          } else {
            alertToast.ingest({
              code: ev.code,
              active: true,
              level,
              args: ev.args,
              ts_ms: typeof ev.ts_ms === "number" ? ev.ts_ms : Date.now()
            });
          }
          // HUD-метка: worst активного алёрта (или молчание арбитра, оно старше).
          syncHudAlert();
        },
        onError: (code, message) => {
          if (code === "AUTH_FAIL") {
            journal.note("PIN отвергнут сервером");
            return;
          }
          if (code === "UNKNOWN_COMMAND" && message.includes("client_journal")) {
            journalAccepted = false;
            return;
          }
          // #6221: связь отпущена в ожидании и возвращена — не ошибки, строка журнала.
          if (code === "PARKED" || code === "RESUME") {
            journal.note(message);
            return;
          }
          if (code === "INTERNAL") noteClientError(`ошибка клиента: ${message}`);
          else if (code !== "RECONNECT") journal.note(`ошибка сервера ${code}: ${message}`);
          if (code === "RECONNECT") {
            journal.note(`вход заново: ${message}`);
            // eslint-disable-next-line no-console
            console.warn("[quest] reconnect:", message);
            // Назначена очередная попытка входа: её номер — на полосе статуса.
            linkStatus.noteAttempt(Date.now());
            syncHudAlert();
            return;
          }
          // eslint-disable-next-line no-console
          console.warn(`[quest] server error ${code}: ${message}`);
        }
      }
    );
    conn.connect();
  }

  // ---- PIN form -------------------------------------------------------------

  opts.pinForm.addEventListener("submit", (ev) => {
    ev.preventDefault();
    const v = opts.pinInput.value.trim();
    if (!/^\d{6}$/.test(v)) {
      opts.pinError.textContent = "PIN must be 6 digits";
      opts.pinError.hidden = false;
      return;
    }
    opts.pinError.hidden = true;
    opts.pin = v;
    openConnection();
    // WebXR requestSession требует user-activation — вызываем сразу из submit,
    // пока активация ещё действительна.
    if (!opts.desk) void autoEnterVr();
  });

  // ---- AV-25: глобальные хоткеи мостика ----
  //
  // R — сброс раскладки панелей к default (стирает localStorage и
  // пересоздаёт панели). Слушаем на document, чтобы работало и в VR
  // (XR-сессия не глушит document keydown), и в desktop-режиме.
  document.addEventListener("keydown", (ev) => {
    const target = ev.target as HTMLElement | null;
    const tag = target?.tagName?.toLowerCase();
    if (opts.desk && (tag === "input" || tag === "select") && ev.code === "KeyE" && !ev.repeat && !disconnected) {
      ev.preventDefault();
      emergencyStop("ui_button");
      return;
    }
    if (tag === "input" || tag === "select" || tag === "textarea" || target?.isContentEditable) return;
    // Раскладка клавиш — input/bridge_hotkeys.ts (сверяется с help_overlay).
    if (help.isVisible) return;
    if (opts.simRooms && !ev.altKey && !ev.ctrlKey && !ev.metaKey && !ev.repeat &&
        (ev.code === "Digit1" || ev.code === "Digit2")) {
      rooms.switchRoom(ev.code === "Digit1" ? 0 : 1);
      return;
    }
    const action = bridgeHotkey(ev);
    if (!action) return;
    ev.preventDefault();
    switch (action) {
      case "reset_layout":
        bridge.resetPanelLayout();
        break;
      // AV-27: TTS picker. В VR — кликом по вкладке VOICE (клавиатуры нет).
      case "tts_picker":
        toggleTtsPicker();
        break;
      // #3151: прицел nav-цели (дальше ЛКМ по полу, потянуть — курс,
      // отпустить — цель ушла); в VR то же делает A/X (pollXrNavAim).
      case "nav_aim":
        bridge.nav.toggleAim();
        break;
      case "nav_cancel":
        bridge.nav.cancel();
        break;
      // #3150: панель «ПОТОКИ».
      case "streams_panel":
        bridge.toggleConsole("streams");
        break;
      // #5766: план этажа на экране-стене; в VR — вкладка «ПЛАН ЭТАЖА» в углу экрана.
      case "floor_plan":
        bridge.wallPlan.toggle();
        break;
      // #5895: экран «ГОЛОВА» на крыле ТАРС 2 (клавиша U, в русской раскладке «Г»); в VR — вкладка в углу крыла.
      case "mind_panel":
        bridge.wing.toggle();
        break;
    }
  });

  // ---- Teleop loop -----------------------------------------------------------

  let lastTickTs = 0;

  // Полинг XR-контроллеров: агрегируем по всем inputSources — arm-клик =
  // любой правый стик, стик-оси = контроллер с наибольшим отклонением,
  // B/Y = любой нажат. Arm/disarm: клик правого стика тогглит активацию
  // телеопа. DISARM по умолчанию.
  let armed = false;
  // Когда ушла заявка на руль, которую арбитр ещё не подтвердил; null — заявки нет.
  let armRequestedAtMs: number | null = null;
  // Пояснение на плитке TELEOP (почему руль не выдан или снят); гаснет само через ARM_NOTE_MS.
  let armNote = "";
  let armNoteUntilMs = 0;
  const ARM_NOTE_MS = 5000;

  // Что плитка TELEOP показывала в прошлый раз: по переходу в ARM рука получает отклик (input/xr_haptics.ts).
  let shownArmHudState: ArmHudState = "disarmed";
  // Цель, которую ведёт автопилот (#5761): её номер, пока она жива; null — автопилот не ведёт.
  let autopilotSeq: number | null = null;
  // То же для стыковки (#6302): номер команды `dock`, которую автопилот ведёт.
  let dockAutopilotSeq: number | null = null;

  /**
   * Команда слоя навигации (#5766). Консоль площадки пропускает цель только от держателя руля: при свободном руле
   * цель ждёт его выдачи, а после `nav_goal_ack` руль отдаётся автопилоту. Отмена снимает и ждущую цель.
   */
  function submitNavCommand(cmd: NavGoalCmd | NavCancelCmd): boolean {
    if (cmd.cmd === "nav_cancel") {
      const dropped = goalFloor.drop();
      if (dropped.waiting) bridge.nav.handleEvent(goalCanceled(dropped.waiting));
      if (dropped.claimed) releaseGoalFloor();
      return sendCmd(cmd);
    }
    // При стопе консоль откажет сама («аварийный стоп»), без связи цель не уйдёт — руль под неё не берём.
    const claim: FloorLabel = operatorStop.active || disconnected ? "unknown" : currentClaim();
    if (goalFloor.submit(cmd, claim, Date.now()) === "send") return sendCmd(cmd);
    if (sendCmd({ cmd: "avatar_acquire_floor", kind: "teleop", ts_ms: Date.now() })) return true;
    goalFloor.drop();
    return false;
  }

  /** Обновить состояние стыковки и плитку «СТАНЦИЯ» (#6302). */
  function applyDock(update: DockUpdate): void {
    dock = reduceDock(dock, update);
    showDock();
  }

  function showDock(): void {
    bridge.setDock(dockView(dock, { connected: !disconnected, stop: operatorStop.active, server: dockServer }));
  }

  /**
   * Кнопка плитки «СТАНЦИЯ» (#6302). Консоль пропускает `dock` только от держателя руля, как цель: при свободном
   * руле команда ждёт его выдачи, после `dock_ack` руль отдаётся автопилоту. «ОТМЕНА» уходит и без руля.
   */
  function submitDockCommand(command: DockTileCommand): boolean {
    if (command === "cancel") {
      const dropped = dockFloor.drop();
      if (dropped.waiting) applyDock(dockCanceledUpdate(dropped.waiting));
      if (dropped.claimed) releaseGoalFloor();
      return sendCmd(dockCancelCommand());
    }
    if (isDockLive(dock)) return false;
    const cmd = dockCommand(nextDockSeq++, command);
    applyDock({ kind: "sent", seq: cmd.seq, action: cmd.action });
    // При стопе консоль откажет сама («аварийный стоп») — руль под команду не берём, как под цель.
    const claim: FloorLabel = operatorStop.active || disconnected ? "unknown" : currentClaim();
    if (dockFloor.submit(cmd, claim, Date.now()) === "send") {
      if (sendCmd(cmd)) return true;
    } else if (sendCmd({ cmd: "avatar_acquire_floor", kind: "teleop", ts_ms: Date.now() })) {
      return true;
    }
    dockFloor.drop();
    applyDock({ kind: "nack", seq: cmd.seq, reason: REASON_NO_LINK });
    return false;
  }

  /** Руль, взятый под цель, больше не нужен: отпустить, если оператор за это время не взвёл стик. */
  function releaseGoalFloor(): void {
    if (armed || armRequestedAtMs !== null) return;
    sendCmd({ cmd: "avatar_release_floor", ts_ms: Date.now(), kind: "teleop" });
  }

  /** Цель ушла в Nav2, а руль у этого сеанса: отпустить руль, чтобы робот поехал (#5761, input/nav_autopilot.ts). */
  function handOverToAutopilot(event: unknown): void {
    const seq = autopilotHandover(event, bridge.nav.state(), {
      armed,
      requested: armRequestedAtMs !== null,
      floorMine: currentClaim() === "my"
    });
    if (seq === null) return;
    autopilotSeq = seq;
    resetDesktop();
    releaseFloorAndDisarm();
    toast.show(AUTOPILOT_TOAST, { level: "info", autoHideMs: ARM_NOTE_MS });
  }

  /** Стыковка ушла в сервер стыковки, а руль у этого сеанса: отпустить руль, иначе замок руля глушит её (#6302). */
  function handOverDockToAutopilot(event: unknown): void {
    const seq = dockHandover(event, dock, {
      armed,
      requested: armRequestedAtMs !== null,
      floorMine: currentClaim() === "my"
    });
    if (seq === null) return;
    dockAutopilotSeq = seq;
    resetDesktop();
    releaseFloorAndDisarm();
    toast.show(DOCK_AUTOPILOT_TOAST, { level: "info", autoHideMs: ARM_NOTE_MS });
  }

  /** Руль берут, пока автопилот ведёт цель: цель отменяется, иначе она проснётся, когда руль отпустят (#5761). */
  function cancelAutopilotGoal(): void {
    // Стыковку, отданную автопилоту (#6302), руль отменяет так же, как цель.
    if (dockAutopilotLive(dockAutopilotSeq, dock)) {
      dockAutopilotSeq = null;
      sendCmd(dockCancelCommand());
    }
    if (!autopilotGoalLive(autopilotSeq, bridge.nav.state())) return;
    autopilotSeq = null;
    bridge.nav.cancel();
  }

  /**
   * Толчок контроллера той руки, что щёлкает стиком (#5550): о руле оператор узнаёт, не отрывая глаз от видео.
   * Вне шлема и без привода в контроллере ничего не происходит.
   */
  function hapticCue(cue: HapticCue): void {
    if (switchingRoom && cue === "lost") return;
    playHaptic(xrInputSources, cue, DEFAULT_BINDINGS.armHandedness);
  }

  /** Плитка TELEOP показывает взвод и руль как есть: DISARM / ЖДУ РУЛЬ / ARM. */
  function syncArmHud(): void {
    if (armNote && Date.now() >= armNoteUntilMs) armNote = "";
    if (!autopilotGoalLive(autopilotSeq, bridge.nav.state())) autopilotSeq = null;
    if (!dockAutopilotLive(dockAutopilotSeq, dock)) dockAutopilotSeq = null;
    const state = armHudState(armed || fsm.getState() === "armed", fsm.hasFloor());
    const cue = armedCue(shownArmHudState, state);
    shownArmHudState = state;
    if (cue !== null) hapticCue(cue);
    syncStopButton();
    const autopilotNote =
      autopilotSeq !== null ? AUTOPILOT_NOTE : dockAutopilotSeq !== null && dock.action ? DOCK_AUTOPILOT_NOTES[dock.action] : armNote;
    bridge.setArmState(state, operatorStop.active ? "СТОП" : autopilotNote);
  }

  /**
   * Сказать оператору, почему руль не выдан или снят: строкой на плитке (шлем), тостом (экран) и толчком
   * контроллера. ``cue`` — «отказано на клик» по умолчанию; «взвод сняли без оператора» называет disarmLocally.
   */
  function explainArm(note: string, cue: HapticCue = "blocked"): void {
    armNote = note;
    armNoteUntilMs = Date.now() + ARM_NOTE_MS;
    toast.show(note, { level: "warn", autoHideMs: ARM_NOTE_MS });
    hapticCue(cue);
    syncArmHud();
  }

  /** Снять взвод на клиенте. Последний twist с нулями уходит сразу, не дожидаясь следующего тика. */
  function disarmLocally(note: string | null): void {
    const wasArmed = armed;
    armed = false;
    armRequestedAtMs = null;
    fsm.setDeadman(false);
    const stop = fsm.tick(Date.now(), true);
    if (stop) sendCmd(stop.cmd);
    bridge.setControllerActive(false);
    modeManager.setTeleopState("disarmed");
    // Пояснение есть — взвод снят не кликом оператора; свой клик откликом не сопровождается.
    if (note !== null) explainArm(note, refusalCue(wasArmed));
    else syncArmHud();
  }

  /**
   * DISARM оператора: снять взвод и отпустить руль у арбитра.
   * Без явного отпускания руль висел бы за сеансом, пока его не снимет сторож арбитра (0,5 с без heartbeat):
   * в его журнале каждый обычный DISARM выглядел срабатыванием сторожа, а замок /teleop_lock держался лишнее.
   */
  function releaseFloorAndDisarm(): void {
    const floorIsOursOrRequested = fsm.hasFloor() || armRequestedAtMs !== null;
    disarmLocally(null);
    if (floorIsOursOrRequested) sendCmd({ cmd: "avatar_release_floor", ts_ms: Date.now(), kind: "teleop" });
  }

  function emergencyStop(source: "ui_button" | "controller_b"): void {
    // Один путь для клавиатуры, панели и B/Y. Стоп опережает следующий twist, даже без руля.
    sendCmd(fsm.triggerEmergency(source));
    // Цель, ждавшая руля, не уходит (#5766): на плане — «НЕ ПРИНЯТО: аварийный стоп».
    const droppedGoal = goalFloor.drop().waiting;
    if (droppedGoal) bridge.nav.handleEvent(goalRefusal(droppedGoal.seq, "emergency_active"));
    // То же с командой стыковки, ждавшей руля (#6302); идущую стыковку консоль отменит сама.
    const droppedDock = dockFloor.drop().waiting;
    if (droppedDock) applyDock({ kind: "nack", seq: droppedDock.seq, reason: "emergency_active" });
    music?.guard(true, false);
    resetDesktop();
    armed = false;
    armRequestedAtMs = null;
    bridge.setControllerActive(false);
    modeManager.setTeleopState("disarmed");
    setFloorBlocked(false);
    syncArmHud();
  }

  function interruptXr(): void {
    // Обработчик события, а не кадра: после end/hidden следующего кадра может не быть.
    if (armed || armRequestedAtMs !== null) releaseFloorAndDisarm();
    applyVoicePtt(false, false);
    xrPointer.reset();
    xrEmergencyWasPressed = false;
  }

  function pollXrControllers(): void {
    if (!xr.isActive()) return;
    if (!xrTeleopHandle?.isActive() || xrInputSources.length === 0) {
      if (armed) interruptXr();
      return;
    }
    let armPress = false;
    let emergency = false;
    let ptt = false;
    let robotPtt = false;
    let linear = 0;
    let angular = 0;
    let bestMag = -1;
    for (const src of xrInputSources) {
      const r = pollXrInput(src);
      armPress = armPress || r.armPress;
      emergency = emergency || r.emergency;
      ptt = ptt || r.ptt;
      robotPtt = robotPtt || r.robotPtt;
      const mag = r.linear * r.linear + r.angular * r.angular;
      if (mag > bestMag) {
        bestMag = mag;
        linear = r.linear;
        angular = r.angular;
      }
    }
    // Edge-triggered: нажал стик → ARM (свободный руль берём сами),
    // нажал ещё раз → DISARM. Чужой руль не берём и twist не шлём.
    const armClick = xrTeleopHandle.armEdge(armPress);
    if (emergency && !xrEmergencyWasPressed) emergencyStop("controller_b");
    xrEmergencyWasPressed = emergency;
    if (armClick && !emergency && !disconnected && !operatorStop.active) {
      const claim = teleopFloorClaim(teleopFloorHeldBy, mySessionId, teleopFloorKnown);
      const decision = armStickDecision(claim, fsm.hasFloor());
      if (armed) {
        // Взвод стоит (руль наш или заявка ещё ждёт ответа) — клик его снимает.
        releaseFloorAndDisarm();
      } else if (decision.action === "block") {
        // Чужой или ещё неизвестный руль — взвод не ставим, причина на плитке.
        if (claim === "other") setFloorBlocked(true);
        explainArm(armBlockNote(claim, arbiterSilent));
      } else {
        // Руль берут, пока автопилот ведёт цель, — цель отменяется (#5761).
        cancelAutopilotGoal();
        if (decision.action === "acquire_then_arm") {
          // Заявка на свободный руль. hasFloor не поднимаем: twist ждёт подтверждения арбитра
          // (STATE_UPDATE), плитка до него показывает «ЖДУ РУЛЬ». require_teleop_floor не трогаем.
          sendCmd({ cmd: "avatar_acquire_floor", ts_ms: Date.now(), kind: "teleop" });
          armRequestedAtMs = Date.now();
        }
        armed = true;
        armNote = "";
        modeManager.setTeleopState("armed");
        setFloorBlocked(false);
        syncArmHud();
      }
    }
    fsm.setDeadman(armed);
    fsm.setLinear(linear);
    fsm.setAngular(angular);
    bridge.setControllerActive(armed);
    applyVoicePtt(ptt, robotPtt);
  }

  // Сначала проверяем актуальный ввод и B/Y. Старый ход не должен уйти перед стопом.
  function tickTeleop(): void {
    pollXrControllers();
    if (conn && !disconnected) {
      const out = fsm.tick(Date.now());
      if (out) sendCmd(out.cmd);
      // #5766: цель, ждущая руля: выдан — уходит; отказан — «НЕ ПРИНЯТО», заявка отпускается.
      const goalStep = goalFloor.tick(currentClaim(), Date.now());
      if (goalStep.send) sendCmd(goalStep.send);
      if (goalStep.refuse) bridge.nav.handleEvent(goalStep.refuse);
      if (goalStep.release) releaseGoalFloor();
      // #6302: то же для команды стыковки.
      const dockStep = dockFloor.tick(currentClaim(), Date.now());
      if (dockStep.send) sendCmd(dockStep.send);
      if (dockStep.refuse) applyDock({ kind: "nack", seq: dockStep.refuse.seq, reason: dockStep.refuse.reason });
      if (dockStep.release) releaseGoalFloor();
      // AV-19: relay teleop_heartbeat 10 Гц пока FSM в armed (== ARM+floor).
      // Источник живости — клиент; сервер не генерирует heartbeat-ы сам
      // (иначе dead-man теряет смысл). Шлём через общий tick, чтобы
      // пользоваться одним event-loop и не плодить setInterval.
      // Руль без взвода держат пульт (#6123) и цель, ждущая ответа консоли (#5766).
      const hb = fsm.heartbeatCmd(Date.now(), deskHoldsFloor() || goalFloor.holding() || dockFloor.holding());
      if (hb) sendCmd(hb);
    }
    // Стик взведён, а руля нет: либо заявка ждёт ответа, либо руль пропал без объяснения. Ждём подтверждения
    // ограниченное время и снимаем взвод — плитка не должна висеть в «ЖДУ РУЛЬ».
    if (armed && !fsm.hasFloor()) {
      if (armRequestedAtMs === null) armRequestedAtMs = Date.now();
      else if (armConfirmExpired(armRequestedAtMs, Date.now())) disarmLocally(ARM_NOTES.noAnswer);
    }
    syncArmHud();
    // Кнопки «СТАНЦИИ» зависят от связи и стопа, а не только от событий стыковки.
    showDock();
  }

  // Стражи шагов цикла ввода (issue #5672). Оба цикла — на экране и в шлеме — назначают следующий кадр первой
  // строкой и выполняют шаги через стражей: исключение в одном шаге не останавливает ни цикл, ни соседние шаги.
  // Раньше следующий кадр назначался последней строкой, и одно исключение в опросе контроллеров оставляло оператора
  // в шлеме с замершими лучами до перезагрузки страницы.
  const guardOptions = {
    onFault: (): void => {
      clientErrorsTotal += 1;
    },
    log: (line: string, err: unknown): void => {
      // eslint-disable-next-line no-console
      console.error(line, err);
      journal.note(line.replace("[quest] ", ""));
    }
  };
  const inputGuards = {
    teleop: createLoopGuard("руль и кнопки", guardOptions),
    navAim: createLoopGuard("прицел цели", guardOptions),
    pointer: createLoopGuard("луч указателя", guardOptions)
  };

  function teleopLoop(): void {
    requestAnimationFrame(teleopLoop);
    const now = performance.now();
    if (!xr.isActive() && now - lastTickTs >= 33) {
      lastTickTs = now;
      inputGuards.teleop.run(tickTeleop);
    }
    // В immersive-vr этот цикл заморожен, указатель там тикает из
    // XR-кадра (ниже) — здесь только desktop-мышь.
    if (desktopPointer && !xr.isActive() && !help.isVisible) inputGuards.pointer.run(() => bridge.updatePointer(desktopPointer.poll()));
  }
  requestAnimationFrame(teleopLoop);


  async function enterVr(): Promise<void> {
    try {
      const session = await xr.requestSession("immersive-vr");
      resetDesktop();
      help.hide();
      xr.bindSession(session);
      xrTeleopHandle = createXrTeleop({ session, onInterrupt: interruptXr });
      journal.note("XR: сеанс начат");
      xrVisibility = (session.visibilityState as XrVisibility) ?? "visible";
      syncPresence();
      session.addEventListener("end", () => {
        finishVr();
        journal.note("XR: сеанс закончен");
        xrVisibility = null;
        syncPresence();
      });
      session.addEventListener("visibilitychange", () => {
        journal.note(`XR: видимость ${session.visibilityState}`);
        xrVisibility = (session.visibilityState as XrVisibility) ?? "visible";
        syncPresence();
      });
      // refetch input sources каждый раз при добавлении/удалении контроллеров.
      session.addEventListener("inputsourceschange", () => {
        xrInputSources = Array.from(session.inputSources);
      });
      xrInputSources = Array.from(session.inputSources);
      await bridge.attachXrSession(session);
      if (!xr.isActive()) return;
      // window.requestAnimationFrame в immersive-vr заморожен браузером,
      // поэтому teleop тикаем в XR-кадровом цикле (session.requestAnimationFrame).
      xrRafSession = session;
      const refSpace = await session.requestReferenceSpace("local-floor").catch(() =>
        session.requestReferenceSpace("local")
      );
      const xrFrame = (_time: DOMHighResTimeStamp, frame: XRFrame): void => {
        if (!xr.isActive()) return;
        // Следующий кадр — до шагов (см. inputGuards).
        xrRafId = session.requestAnimationFrame(xrFrame);
        inputGuards.teleop.run(tickTeleop);
        if (!xrTeleopHandle?.isActive()) return;
        inputGuards.navAim.run(pollXrNavAim);
        // Луч указателя — из targetRaySpace активного контроллера.
        inputGuards.pointer.run(() =>
          bridge.updatePointer(refSpace ? xrPointer.ray(frame, refSpace, xrInputSources) : null)
        );
      };
      xrRafId = session.requestAnimationFrame(xrFrame);
    } catch (err) {
      // eslint-disable-next-line no-console
      console.warn("[quest] requestSession failed:", err);
      journal.note(`XR: вход не удался — ${String(err)}`);
    }
  }

  // #3151: A/X (любая рука) — взвести/разрядить прицел nav-цели.
  const xrNavAimEdge = createEdge();
  function pollXrNavAim(): void {
    if (xrNavAimEdge(navAimPressed(xrInputSources))) bridge.nav.toggleAim();
  }

  function finishVr(): void {
    interruptXr();
    if (xrRafSession && xrRafId) xrRafSession.cancelAnimationFrame(xrRafId);
    xrRafSession = null;
    xrRafId = 0;
    xrTeleopHandle?.destroy();
    xrTeleopHandle = null;
    xrInputSources = [];
    vrRequested = false;
  }

  async function exitVr(): Promise<void> {
    try {
      await xr.endSession();
    } finally {
      if (xrTeleopHandle) finishVr();
    }
  }

  async function autoEnterVr(): Promise<void> {
    if (vrRequested || xr.isActive()) return;
    vrRequested = true;
    try {
      if (!(await xr.isSupported("immersive-vr"))) {
        vrRequested = false;
        return;
      }
    } catch {
      // WebXR недоступен (desktop) — остаёмся в 2D-режиме.
      vrRequested = false;
      return;
    }
    await enterVr();
  }

  return {
    /**
     * ADR-0071 §2.2: панельный тумблер «всегда слушать» управляет
     * wake-каналом. UI-карточка (отдельная) вызывает это и клиент
     * шлёт `voice_listen_start/stop` на сервер + переключает gate
     * локально. Idempotent.
     */
    setWakeListen,
    setWalkPose: (pose) => desktopWalk?.setPose(pose),
    getWalkPose: () => desktopWalk?.getPose() ?? { x: 0, z: 0, yaw: 0, pitch: 0 },
    scene: bridge.scene,
    uploadStats: () => bridge.uploadStats(),
    shaderPrograms: () => bridge.shaderPrograms(),
    dispose(): void {
      stopRender();
      unlockButton.remove();
      stopButton.remove();
      window.removeEventListener("pagehide", resetDesktop);
      desktopTeleop.destroy();
      desktopWalk?.destroy();
      if (xrRafSession && xrRafId) {
        xrRafSession.cancelAnimationFrame(xrRafId);
      }
      xrTeleopHandle?.destroy();
      desktopPointer?.destroy();
      voiceCapture.stop();
      // ADR-0071: при выходе из сессии — wake выключаем, чтобы не лить
      // PCM в мост после dispose.
      voiceCapture.setWakeGate({ enabled: false, suppressed: true });
      clearInterval(utteranceTicker);
      clearInterval(reportTicker);
      clearInterval(subsTicker);
      clearInterval(linkTicker);
      window.removeEventListener("error", onWindowError);
      window.removeEventListener("unhandledrejection", onUnhandledRejection);
      window.removeEventListener("pagehide", onPageHide);
      document.removeEventListener("visibilitychange", onDocumentVisibility);
      document.removeEventListener("visibilitychange", syncPresence);
      for (const type of OPERATOR_INPUT_EVENTS) window.removeEventListener(type, onOperatorInput, { capture: true });
      window.removeEventListener("online", onOnline);
      journal.flush();
      clearInterval(tarsActivityTicker);
      clearApplyTimeout();
      previewSink.dispose();
      // ADR-0078: operatorAudioSink.dispose() теперь закрывает AudioContext
      // (раньше не закрывался — утечка контекста на каждом reconnect'е).
      operatorAudioSink.dispose();
      clearInterval(musicTicker);
      musicMenu?.menu.remove();
      music?.dispose();
      acceptTonePlayer.dispose();
      conn?.close();
      bridge.dispose();
      // Phase 2.3 overlays cleanup.
      loading.dispose();
      errorOverlay.dispose();
      help.dispose();
      watchdog.dispose();
      alertToast.dispose();
    }
  };
}

function deriveWsUrl(): string {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${location.host}/quest`;
}
