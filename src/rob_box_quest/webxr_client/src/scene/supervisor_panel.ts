// 3D-панель управления режимами аватара (R14, ADR-0027 §2 R14, ADR-0028 §4).
//
// Назначение: оператор из очков меняет режим аватара (off / avatar_present /
// teleop_only / voice_only / mixed) и берёт/отдаёт floor голоса/телеопа, не
// произнося голосовых команд. Это наименьший шаг с наибольшей отдачей для
// голосовой ветки (аудит 30.08 §4-bis): одна и та же панель нужна и
// «заткнуть робота» (off), и «включить оператора» (avatar_present).
//
// Разделение как в остальной сцене: формат/разбор и геометрия — чистая логика
// (`parseSupervisorState`, `hitTest`, поза пульта в console_layout.ts),
// рисование — canvas + CanvasTexture на Plane-меше.
//
// Источник правды — `SupervisorState`, который супервизор публикует в
// `/avatar/state` (msgpack: `mode`, `teleop_floor`, `voice_floor`,
// `last_event`, `last_event_ts_ms`, `held_by_<floor>`). До первого `STATE_UPDATE`
// панель показывает «неизвестно» и БЛОКИРУЕТ кнопки взятия floor (защита
// от того, как оператор шлёт вслепую и клиент тут же репортит ack).
//
// Геометрия (issue #5550): правый пульт — спереди-внизу на +38°, под крылом
// ТАРС 2, в 1,2 м от глаз и наклонён к ним; слева зеркально — «ГОЛОС»
// (−38°), сбоку справа — «ПОТОКИ» (+98°). Правила и числа — в
// console_layout.ts.

import * as THREE from "three";
import { CONSOLE_AZIMUTH_DEG, CONSOLE_HEIGHT_M, consolePose, consoleWidthM } from "./console_layout";
import { consoleHideRectPx } from "./console_fold";
import { markTextureDirty } from "./texture_uploads";
import { decodeMsgpackMap } from "../wire/msgpack";
import { modeTitle } from "../state/bridge_words";
import { sameFloorClient } from "../state/supervisor_state";

// ───────────────────────── источник правды ─────────────────────────

/** Режим аватара согласно ADR-0028 §4.1 — ровно значения `core.fsm.Mode`.
 *
 * `teleop_only` / `voice_only` здесь были, но в автомате их нет: панель
 * рисовала две кнопки, на которые сервер всегда отвечает `bad_request`
 * (см. `WIRE_MODES` в supervisor_node.py и тест
 * `test_wire_modes_match_fsm_mode_enum`). */
export type AvatarMode =
  | "off"
  | "telegram_active"
  | "avatar_present"
  | "mixed";

/** Детальная информация о владельце floor (кто и когда взял). */
export interface FloorHolder {
  client_id: string;
  /** ms since epoch — момент захвата. */
  since_ms: number;
}

/** Один floor (teleop или voice). */
export interface Floor {
  /** null если никто не держит. */
  held_by: FloorHolder | null;
  /** null если ack от супервизора ещё не приходил. */
  last_event: "ACQUIRED" | "RELEASED" | "TAKEOVER" | "DENIED" | null;
}

/** Полный state супервизора, каким его видит клиент. */
export interface SupervisorState {
  mode: AvatarMode;
  teleop_floor: Floor;
  voice_floor: Floor;
  /** Что в последний раз сказал супервизор (для тостов). */
  last_event: string;
  last_event_ts_ms: number;
}

/** Сырое состояние ДО первого `STATE_UPDATE` — показывает «неизвестно». */
export const UNKNOWN_STATE: SupervisorState = Object.freeze({
  mode: "off",
  teleop_floor: { held_by: null, last_event: null },
  voice_floor: { held_by: null, last_event: null },
  last_event: "UNKNOWN",
  last_event_ts_ms: 0
}) as SupervisorState;

/** Состояние «ещё ничего не получали» — для блокировки floor-кнопок. */
export function isUnknownState(s: SupervisorState): boolean {
  return s.last_event === "UNKNOWN" && s.last_event_ts_ms === 0;
}

// ───────────────────────── msgpack разбор ─────────────────────────

/** Numeric floor flags клиента могущего: bit0 = teleop, bit1 = voice. */
export function floorHeldBy(s: SupervisorState, kind: "teleop" | "voice"): FloorHolder | null {
  return s[kind === "teleop" ? "teleop_floor" : "voice_floor"].held_by;
}

export function floorEvent(s: SupervisorState, kind: "teleop" | "voice"): Floor["last_event"] {
  return s[kind === "teleop" ? "teleop_floor" : "voice_floor"].last_event;
}

const FLOOR_EVENTS: ReadonlyArray<Floor["last_event"]> = [
  "ACQUIRED",
  "RELEASED",
  "TAKEOVER",
  "DENIED",
  null
];

/**
 * Разбирает msgpack-payload супервизора. Зеркало `set_avatar_state` на
 * Python-стороне (см. docs/architecture/meta-quest-api.md §6 future).
 * Структура:
 *   {
 *     "mode": "avatar_present",
 *     "teleop": {"held_by": {"client_id": "x", "since_ms": 1700...},
 *                 "last_event": "ACQUIRED"},
 *     "voice":  {"held_by": null, "last_event": "RELEASED"},
 *     "last_event": "SET_MODE",
 *     "last_event_ts_ms": 1700000000
 *   }
 * `null` — payload битый или не map; UI остаётся в UNKNOWN_STATE.
 */
export function parseSupervisorState(payload: Uint8Array): SupervisorState | null {
  let map: Record<string, unknown> | null;
  try {
    map = decodeMsgpackMap(payload);
  } catch {
    return null;
  }
  if (!map) return null;

  const modeRaw = typeof map.mode === "string" ? map.mode : "off";
  const teleop = parseFloor(map.teleop);
  const voice = parseFloor(map.voice);
  const lastEvent = typeof map.last_event === "string" ? map.last_event : "STATE_UPDATE";
  const lastTs = typeof map.last_event_ts_ms === "number" ? map.last_event_ts_ms : Date.now();

  return {
    mode: isAvatarMode(modeRaw) ? modeRaw : "off",
    teleop_floor: teleop,
    voice_floor: voice,
    last_event: lastEvent,
    last_event_ts_ms: lastTs
  };
}

const AVATAR_MODES: ReadonlyArray<AvatarMode> = [
  "off",
  "telegram_active",
  "avatar_present",
  "mixed"
];

function isAvatarMode(v: string): v is AvatarMode {
  return AVATAR_MODES.includes(v as AvatarMode);
}

function parseFloor(v: unknown): Floor {
  const obj = v && typeof v === "object" ? (v as Record<string, unknown>) : null;
  if (!obj) return { held_by: null, last_event: null };

  const heldRaw = obj.held_by;
  let held: FloorHolder | null = null;
  if (heldRaw && typeof heldRaw === "object") {
    const h = heldRaw as Record<string, unknown>;
    const id = typeof h.client_id === "string" ? h.client_id : "unknown";
    const since = typeof h.since_ms === "number" && Number.isFinite(h.since_ms) ? h.since_ms : Date.now();
    held = { client_id: id, since_ms: since };
  }

  const ev = obj.last_event;
  const event: Floor["last_event"] = FLOOR_EVENTS.find((c) => c === ev) ?? null;

  return { held_by: held, last_event: event };
}

// ───────────────────────── геометрия ─────────────────────────

/**
 * Панель режимов — правый пульт (issue #5550): спереди-внизу, под крылом
 * ТАРС 2, наклонена к глазам (console_layout.ts). Раньше стояла за спиной
 * на −145° и была скрыта; в шлеме её нельзя было открыть вовсе.
 */
export const SUPERVISOR_PANEL_ANGLE_DEG = CONSOLE_AZIMUTH_DEG.modes;
/** Размер панели в метрах: высота пульта, ширина — по отношению сторон канваса (512×640). */
export const SUPERVISOR_PANEL_H_M = CONSOLE_HEIGHT_M;
export const SUPERVISOR_PANEL_W_M = consoleWidthM(512 / 640);

// ───────────────────────── кнопки и hitTest ─────────────────────────

/** Префикс id для PointerSystem — отличаем кнопки панели от видео-панелей. */
export const PANEL_TARGET_PREFIX = "sup:";

export interface ButtonRect {
  /** Идентификатор кнопки в PointerSystem: `sup:<buttonId>`. */
  id: string;
  /** Логическое имя для UI/тестов (например `mode:mixed`). */
  buttonId: string;
  /** Нормализованный прямоугольник на канвасе (0..1, 0..1, верх-лево). */
  rect: { x: number; y: number; w: number; h: number };
}

export type ButtonKind = "mode" | "floor" | "dialogue";

export interface PanelButton {
  kind: ButtonKind;
  /** Ключ режима для `kind=mode` или `teleop`/`voice` для kind=floor. */
  key: string;
  /** Подпись (имя для теста, используется во всём коде). */
  label: string;
  /** Длинная подпись для подсказки под кнопкой. */
  hint: string;
}

/**
 * Раскладка кнопок панели (сверху-вниз).
 *
 * Кнопок режима три — по режимам, которые оператор может запросить
 * (`WIRE_MODES` в arbiter_node.py; `telegram_active` включает сам Telegram).
 * «Только рулю» и «Только голос» (`teleop_only`, `voice_only`) убраны: в
 * автомате супервизора таких режимов нет, и на обе кнопки он всегда отвечал
 * `bad_request` (issue #5550).
 */
export const PANEL_BUTTONS: ReadonlyArray<PanelButton> = Object.freeze([
  // Режимы
  { kind: "mode", key: "avatar_present", label: "Я оператор", hint: "Полный доступ" },
  { kind: "mode", key: "mixed", label: "Смешанный", hint: "Руль + голос" },
  { kind: "mode", key: "off", label: "Выключить", hint: "Аватар молчит" },
  // Floor
  { kind: "floor", key: "teleop", label: "Взять руль", hint: "Забрать телеоп" },
  { kind: "floor", key: "voice", label: "Взять голос", hint: "Забрать TTS" }
]);

/**
 * Высоты рядов панели, px при высоте канваса 640 (остальные высоты
 * масштабируются). На пульте 1 px — около 1,08 dmm: ряд 80 px — цель для
 * луча в 86 dmm (норма — от 64), подпись 26 px — 28 dmm (норма текста 20–24).
 */
const LAYOUT_REF_H = 640;
const LAYOUT = {
  padX: 24,
  padY: 18,
  header: 46,
  headerGap: 8,
  /** Зазор между текстом заголовка и кнопкой «СКРЫТЬ» (console_fold.ts). */
  headerFoldGap: 8,
  modeRow: 84,
  modeGap: 8,
  sectionGap: 14,
  floorRow: 80,
  floorGap: 8,
  dialogue: 84
} as const;

/**
 * Вычисляет экранный rect для каждой кнопки на канвасе размером
 * `${canvasW}×${canvasH}`. Чистая функция — детерминированно, без Three.js.
 *
 * Раскладка:
 *   ┌───────────────────────────────┐
 *   │  РЕЖИМЫ   вы оператор [СКРЫТЬ]│  ← заголовок: имя пульта и режим;
 *   ├───────────────────────────────┤     кнопка «СКРЫТЬ» — console_fold.ts
 *   │  [Я оператор]                 │  ← mode-кнопки (PANEL_BUTTONS)
 *   │  [Смешанный]                  │
 *   │  [Выключить]                  │
 *   ├───────────────────────────────┤
 *   │  [Взять руль]  [Отдать руль]  │  ← 2 floor-строки (teleop + voice)
 *   │  [Взять голос] [Отдать голос] │
 *   ├───────────────────────────────┤
 *   │  [Диалог робота: вкл] ◀ toggle │
 *   └───────────────────────────────┘
 *
 * Ряды идут сверху вниз один за другим и не пересекаются. Раньше mode-кнопки
 * забирали всю высоту, floor-строки считались от их низа и ложились под
 * тумблер диалога, а строка «голос» уходила за нижний край канваса: панель
 * была скрыта за спиной оператора, и этого никто не видел (issue #5550).
 */
export function computeButtonLayout(canvasW: number, canvasH: number): {
  header: { x: number; y: number; w: number; h: number };
  floors: Record<"teleop" | "voice", { acquire: ButtonRect; release: ButtonRect }>;
  modeButtons: ButtonRect[];
  dialogueToggle: ButtonRect;
} {
  const modeCount = PANEL_BUTTONS.filter((b) => b.kind === "mode").length;
  const k = canvasH / LAYOUT_REF_H;
  const padX = LAYOUT.padX;
  const usableW = canvasW - 2 * padX;

  let y = LAYOUT.padY * k;
  // Правый конец строки заголовка занят кнопкой «СКРЫТЬ»: заголовок кончается
  // левее неё, а первый ряд кнопок начинается ниже.
  const hideRect = consoleHideRectPx(canvasW, canvasH, SUPERVISOR_PANEL_W_M, SUPERVISOR_PANEL_H_M);
  const header = { x: padX, y, w: hideRect.x - LAYOUT.headerFoldGap - padX, h: LAYOUT.header * k };
  y += header.h + LAYOUT.headerGap * k;

  const modeButtons: ButtonRect[] = [];
  for (let i = 0; i < modeCount; i += 1) {
    modeButtons.push({
      id: `${PANEL_TARGET_PREFIX}mode:${PANEL_BUTTONS[i].key}`,
      buttonId: `mode:${PANEL_BUTTONS[i].key}`,
      rect: { x: padX, y, w: usableW, h: LAYOUT.modeRow * k }
    });
    y += (LAYOUT.modeRow + (i < modeCount - 1 ? LAYOUT.modeGap : 0)) * k;
  }
  y += LAYOUT.sectionGap * k;

  // Floors — две строки (teleop + voice), по 2 кнопки (Взять/Отдать).
  const floorRowH = LAYOUT.floorRow * k;
  const teleopY = y;
  const voiceY = y + floorRowH + LAYOUT.floorGap * k;
  const floors: Record<"teleop" | "voice", { acquire: ButtonRect; release: ButtonRect }> = {
    teleop: {
      acquire: makeFloorRect("teleop", "acquire", padX, teleopY, floorRowH, canvasW),
      release: makeFloorRect("teleop", "release", padX, teleopY, floorRowH, canvasW)
    },
    voice: {
      acquire: makeFloorRect("voice", "acquire", padX, voiceY, floorRowH, canvasW),
      release: makeFloorRect("voice", "release", padX, voiceY, floorRowH, canvasW)
    }
  };
  y = voiceY + floorRowH + LAYOUT.sectionGap * k;

  const dialogueToggle: ButtonRect = {
    id: `${PANEL_TARGET_PREFIX}dialogue:toggle`,
    buttonId: "dialogue:toggle",
    rect: { x: padX, y, w: usableW, h: LAYOUT.dialogue * k }
  };

  return { header, floors, modeButtons, dialogueToggle };
}

function makeFloorRect(
  floor: "teleop" | "voice",
  op: "acquire" | "release",
  padX: number,
  y: number,
  h: number,
  canvasW: number
): ButtonRect {
  const usableW = canvasW - 2 * padX;
  const gap = 8;
  const halfW = (usableW - gap) / 2;
  const x = padX + (op === "release" ? halfW + gap : 0);
  return {
    id: `${PANEL_TARGET_PREFIX}floor:${floor}:${op}`,
    buttonId: `floor:${floor}:${op}`,
    rect: { x, y, w: halfW, h }
  };
}

/**
 * Чистая hit-функция (тестируется без Three.js).
 *
 * Принимает нормализованные координаты [0..1] и buttonLayout (см.
 * `computeButtonLayout`); возвращает `buttonId` первой кнопки, чей rect
 * содержит точку, либо `null`. Граничные правила: левый/верхний край —
 * внутри, правый/нижний — строго меньше (без двоичной ловушки при тач-
 * вводе на стыке).
 *
 * `canvasWidthPx` / `canvasHeightPx` — размеры канваса в пикселях, которые
 * использовались в `computeButtonLayout` (тот же канвас, что рисует
 * supervisorPanel). Нужны для перевода нормированных координат в абсолютные.
 */
export function hitTest(
  xNorm: number,
  yNorm: number,
  layout: ReturnType<typeof computeButtonLayout>,
  canvasWidthPx: number,
  canvasHeightPx: number
): string | null {
  if (
    typeof xNorm !== "number" ||
    typeof yNorm !== "number" ||
    !Number.isFinite(xNorm) ||
    !Number.isFinite(yNorm)
  ) {
    return null;
  }
  if (canvasWidthPx <= 0 || canvasHeightPx <= 0) return null;
  const x = xNorm * canvasWidthPx;
  const y = yNorm * canvasHeightPx;
  const inRect = (r: { x: number; y: number; w: number; h: number }): boolean =>
    x >= r.x && x < r.x + r.w && y >= r.y && y < r.y + r.h;

  // Проверяем в порядке: диалог → floor → mode → отбой.
  if (inRect(layout.dialogueToggle.rect)) return layout.dialogueToggle.buttonId;

  for (const kind of ["teleop", "voice"] as const) {
    const pair = layout.floors[kind];
    if (inRect(pair.acquire.rect)) return pair.acquire.buttonId;
    if (inRect(pair.release.rect)) return pair.release.buttonId;
  }
  for (const b of layout.modeButtons) {
    if (inRect(b.rect)) return b.buttonId;
  }
  return null;
}

// ───────────────────────── тексты / форматирование ─────────────────────────

/** Сколько знаков подсказки (17 px, моноширинный) входит в кнопку во всю ширину панели. */
export const DIALOGUE_HINT_MAX_CHARS = 43;

/**
 * Подпись «кто держит» для индикатора floor. Использует короткую форму
 * (хвост после `:`) для длинных id, чтобы не растягивать UI. Для id < 8
 * символов оставляем оригинал — tg:42 узнаваемее, чем "42".
 */
export function shortHolderName(clientId: string | null | undefined): string {
  if (!clientId) return "—";
  return clientId.length > 8 ? clientId.slice(0, 6) + "…" : clientId;
}

/**
 * Чужой держатель словом (issue #5840): другой сеанс мостика, Telegram. Незнакомый номер — коротко, как пришёл:
 * кто это, пульт не знает и не выдумывает.
 */
export function holderWord(clientId: string): string {
  if (clientId === "quest" || clientId.startsWith("quest:")) return "другого мостика";
  if (clientId.startsWith("telegram:") || clientId.startsWith("tg:")) return "Telegram";
  return shortHolderName(clientId);
}

/**
 * Держит ли руль или голос этот клиент. Номер сеанса и ``quest:<номер>`` — один клиент (issue #2190): то же
 * правило, что у таблицы статуса. Своего номера пульт не знает (``null``: связи ещё нет) — «не мой».
 */
export function floorHeldBySelf(floor: Floor, selfClientId: string | null): boolean {
  return floor.held_by !== null && sameFloorClient(floor.held_by.client_id, selfClientId);
}

/**
 * Подпись под кнопкой «Взять руль» / «Взять голос» — что произойдёт по факту.
 * Используется и в тосте отказа, и в подсказке панели. Своего номера пульт не знает — «занято»: чьё, сказать
 * нечем, а «у другого» было бы выдумкой (ADR-0018).
 */
export function floorOccupantLabel(
  floor: Floor,
  selfClientId: string | null
): string {
  if (floor.held_by === null) return "свободно";
  if (floorHeldBySelf(floor, selfClientId)) return "у вас";
  if (selfClientId === null) return "занято";
  return `у ${holderWord(floor.held_by.client_id)}`;
}

export type FloorButtonLook = "active" | "blocked" | "idle";

/** Подсказка под кнопками руля и голоса, пока состояние арбитра не пришло. */
export const FLOOR_UNKNOWN_HINT = "нет данных";

/**
 * Как нарисовать пару кнопок «Взять» / «Отдать» одного floor и что написать под ними.
 *
 * Свой floor: «Отдать» подсвечена, «Взять» не заперта. Чужой: «Взять» заперта. Состояние неизвестно (до первого
 * STATE_UPDATE) — заперты обе. До #5840 пульт своего номера не знал и свой руль рисовал как чужой.
 */
export function floorButtonLooks(
  floor: Floor,
  selfClientId: string | null,
  unknown: boolean
): { acquire: FloorButtonLook; release: FloorButtonLook; hint: string } {
  // Состояния ещё нет: «свободно» под запертой кнопкой было бы неправдой.
  if (unknown) return { acquire: "blocked", release: "blocked", hint: FLOOR_UNKNOWN_HINT };
  const hint = floorOccupantLabel(floor, selfClientId);
  const mine = floorHeldBySelf(floor, selfClientId);
  return {
    acquire: floor.held_by !== null && !mine ? "blocked" : "idle",
    release: mine ? "active" : "idle",
    hint
  };
}

/**
 * Режим аватара в заголовке панели. До первого STATE_UPDATE — «нет данных»:
 * кнопки floor в это время заблокированы, и оператор должен видеть почему.
 * Кто держит руль и голос, написано на самих кнопках floor.
 */
export function formatModeBadge(s: SupervisorState): { text: string; known: boolean } {
  if (isUnknownState(s)) return { text: "нет данных", known: false };
  return { text: humanMode(s.mode), known: true };
}

/** Русское имя режима аватара для UI — из общего словаря мостика (state/bridge_words.ts). */
export function humanMode(m: AvatarMode): string {
  return modeTitle(m);
}

/**
 * Честная подпись тумблера «Диалог робота». По задаче: если `voice_input_mode
 * = off` на `dialogue_node` глушит ТОЛЬКО ReSpeaker (люди рядом), а голосовой
 * канал из Quest продолжает работать (см. ADR-0028 §2/S5 + meta-quest-api.md
 * voice_mode). Подпись должна это отражать, а не говорить «диалог выключен» —
 * иначе оператор думает, что всё молчит, а потом удивляется, что grip
 * контроллера по-прежнему слышен.
 */
export function formatDialogueToggle(state: SupervisorState, voiceOff: boolean): {
  label: string;
  hint: string;
} {
  // Подсказка — одна строка 17 px на кнопке шириной 464 px: не длиннее
  // DIALOGUE_HINT_MAX_CHARS знаков, иначе хвост уходит за край кнопки.
  if (isUnknownState(state)) {
    return { label: "Диалог робота: …", hint: "Статус неизвестен" };
  }
  if (voiceOff) {
    return {
      label: "Диалог робота: ВЫКЛ",
      hint: "Людей рядом не слышит, микрофон очков — да."
    };
  }
  return {
    label: "Диалог робота: ВКЛ",
    hint: "Слышит людей рядом и микрофон очков."
  };
}

// ───────────────────────── three.js рендер ─────────────────────────

export interface SupervisorPanelOptions {
  /** Дефолтный canvas size (если первый draw вызван до setSize). */
  canvasWidth?: number;
  canvasHeight?: number;
  /**
   * Номер этого клиента — чтобы понять «у вас» в floor. Обычно его ещё нет: страница узнаёт его из WELCOME и
   * отдаёт пульту через `setSelfClientId`.
   */
  selfClientId?: string;
}

export interface SupervisorPanelHandle {
  readonly object: THREE.Group;
  /**
   * Зарегистрировать кнопки панели в PointerSystem. Возвращает массив
   * `{id, object}` — каждая кнопка это отдельный маленький меш.
   */
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Обновить состояние (пришёл `STATE_UPDATE`). */
  setState(state: SupervisorState): void;
  /**
   * Номер этого клиента у консоли (`quest:<сеанс>`); `null` — связи нет, своего номера пульт не знает.
   * Без него пульт писал «у quest:…» про свой же руль и рисовал «Взять руль» запертой (issue #5840).
   */
  setSelfClientId(clientId: string | null): void;
  /** Обновить флажок `voice_off` (по событию voice_mode_ack). */
  setVoiceOff(off: boolean): void;
  /** Показать/скрыть. */
  setVisible(visible: boolean): void;
  isVisible(): boolean;
  /** Тоггл видимости — для горячей клавиши M. */
  toggleVisible(): void;
  /** Подсказка про «почему не нажали» — на случай MODE_CONFLICT. */
  showToast(message: string, level?: "warn" | "bad"): void;
  /** Адаптировать размер канваса под фактический меш (если пользователь drag-ом отрегулировал масштаб). */
  setCanvasSize(w: number, h: number): void;
  /** Сколько раз панель перерисована (каждая перерисовка — заливка 512×640 на GPU). */
  redrawCount(): number;
  dispose(): void;
}

const CANVAS_W = 512;
const CANVAS_H = 640;
/** Сколько висит баннер отказа, мс. */
const TOAST_MS = 2500;
/**
 * Кегли пульта, px канваса: подпись кнопки (потолок), подсказка под ней,
 * текст баннера отказа. На пульте 1 px ≈ 1,08 dmm; норма текста — от 20 dmm,
 * это 19 px (issue #5550).
 */
export const SUPERVISOR_FONT_PX = {
  title: 28,
  badge: 22,
  labelMax: 26,
  hint: 19,
  toast: 20
} as const;
const LABEL_MAX_PX = SUPERVISOR_FONT_PX.labelMax;
const HINT_PX = SUPERVISOR_FONT_PX.hint;
/** Высота баннера отказа, px канваса: строка 20 px и поля по 5 px. */
const TOAST_H_PX = 30;
const COLORS = {
  bg: "#0a0d11",
  accent: "#2ec27e",
  warn: "#f5c211",
  bad: "#e01b24",
  mute: "#8b98a5",
  panel: "rgba(10, 13, 17, 0.92)"
};

export function createSupervisorPanel(
  opts: SupervisorPanelOptions = {}
): SupervisorPanelHandle {
  const canvas = document.createElement("canvas");
  let canvasW = Math.max(1, opts.canvasWidth ?? CANVAS_W);
  let canvasH = Math.max(1, opts.canvasHeight ?? CANVAS_H);
  canvas.width = canvasW;
  canvas.height = canvasH;
  const ctx2d = canvas.getContext("2d");
  if (!ctx2d) throw new Error("supervisor_panel: failed to acquire 2D context");
  const ctx: CanvasRenderingContext2D = ctx2d;
  const texture = new THREE.CanvasTexture(canvas);
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;

  const group = new THREE.Group();
  group.renderOrder = 15; // ниже stream_menu (20), чтобы меню видео-панелей всплывало поверх
  const pose = consolePose(SUPERVISOR_PANEL_ANGLE_DEG);
  group.position.set(pose.position.x, pose.position.y, pose.position.z);
  group.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");
  // Видна всегда (#5550): в шлеме нет клавиши M, а другого входа у панели не было.
  group.visible = true;

  // Plane-меш для canvas-текстуры.
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(SUPERVISOR_PANEL_W_M, SUPERVISOR_PANEL_H_M),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthTest: false })
  );
  mesh.renderOrder = 15;
  group.add(mesh);

  // Каждая кнопка — отдельный маленький меш для hit-test в PointerSystem
  // (так же, как строки меню в stream_menu.ts).
  const buttonMeshes = new Map<string, THREE.Mesh>();
  const buttonMat = new THREE.MeshBasicMaterial({
    color: 0xffffff,
    transparent: true,
    opacity: 0.0,
    depthTest: false
  });
  function rebuildButtonMeshes(): void {
    // Снять старые
    for (const [, m] of buttonMeshes) {
      group.remove(m);
      m.geometry.dispose();
    }
    buttonMeshes.clear();
    const layout = computeButtonLayout(canvasW, canvasH);
    const wScale = SUPERVISOR_PANEL_W_M / canvasW;
    const hScale = SUPERVISOR_PANEL_H_M / canvasH;
    const add = (id: string, r: { x: number; y: number; w: number; h: number }) => {
      const g = new THREE.PlaneGeometry(r.w * wScale, r.h * hScale);
      const m = new THREE.Mesh(g, buttonMat);
      m.position.set(
        -SUPERVISOR_PANEL_W_M / 2 + (r.x + r.w / 2) * wScale,
        SUPERVISOR_PANEL_H_M / 2 - (r.y + r.h / 2) * hScale,
        0.005
      );
      m.renderOrder = 16;
      group.add(m);
      buttonMeshes.set(id, m);
    };
    for (const b of layout.modeButtons) add(b.id, b.rect);
    add(layout.dialogueToggle.id, layout.dialogueToggle.rect);
    for (const kind of ["teleop", "voice"] as const) {
      add(layout.floors[kind].acquire.id, layout.floors[kind].acquire.rect);
      add(layout.floors[kind].release.id, layout.floors[kind].release.rect);
    }
  }
  rebuildButtonMeshes();

  let state: SupervisorState = UNKNOWN_STATE;
  let voiceOff = false;
  let toast: { message: string; level: "warn" | "bad" } | null = null;
  let toastTimer: ReturnType<typeof setTimeout> | null = null;
  let selfClientId: string | null = opts.selfClientId ?? null;
  let redraws = 0;
  let drawnKey = "";

  /**
   * Всё, от чего зависит картинка. Супервизор шлёт состояние раз в секунду
   * и тогда, когда ничего не изменилось; панель теперь видна всегда, и
   * перерисовка на каждое такое сообщение — это 1,3 МБ заливки в секунду
   * (issue #5539). Перерисовываем, только когда ключ изменился.
   */
  function contentKey(): string {
    const unknown = isUnknownState(state);
    return JSON.stringify([
      canvasW,
      canvasH,
      unknown,
      unknown ? null : state.mode,
      state.teleop_floor.held_by?.client_id ?? null,
      state.voice_floor.held_by?.client_id ?? null,
      selfClientId,
      voiceOff,
      toast
    ]);
  }

  function redrawIfChanged(): void {
    const key = contentKey();
    if (key === drawnKey) return;
    drawnKey = key;
    draw();
  }

  function draw(): void {
    redraws += 1;
    ctx.clearRect(0, 0, canvasW, canvasH);
    ctx.fillStyle = COLORS.panel;
    ctx.fillRect(0, 0, canvasW, canvasH);

    const layout = computeButtonLayout(canvasW, canvasH);

    // Заголовок: имя пульта слева, режим справа.
    const badge = formatModeBadge(state);
    drawText(ctx, "РЕЖИМЫ", layout.header.x, layout.header.y + 8, COLORS.accent, SUPERVISOR_FONT_PX.title, "left");
    drawText(
      ctx,
      badge.text,
      layout.header.x + layout.header.w,
      layout.header.y + 12,
      badge.known ? "#d6dde5" : COLORS.warn,
      SUPERVISOR_FONT_PX.badge,
      "right"
    );

    // Mode buttons
    for (let i = 0; i < PANEL_BUTTONS.length; i += 1) {
      const meta = PANEL_BUTTONS[i];
      const r = layout.modeButtons[i]?.rect;
      if (meta.kind !== "mode" || !r) continue;
      const active = !isUnknownState(state) && state.mode === meta.key;
      drawButton(ctx, r, meta.label, meta.hint, active ? "active" : "idle");
    }

    // Floor buttons
    const unknown = isUnknownState(state);
    for (const kind of ["teleop", "voice"] as const) {
      const pair = layout.floors[kind];
      const floor = kind === "teleop" ? state.teleop_floor : state.voice_floor;
      const look = floorButtonLooks(floor, selfClientId, unknown);
      const what = kind === "teleop" ? "руль" : "голос";
      drawButton(ctx, pair.acquire.rect, `Взять ${what}`, look.hint, look.acquire);
      drawButton(ctx, pair.release.rect, `Отдать ${what}`, look.hint, look.release);
    }

    // Dialogue toggle
    const dt = formatDialogueToggle(state, voiceOff);
    drawButton(ctx, layout.dialogueToggle.rect, dt.label, dt.hint, voiceOff ? "warn" : "idle");

    // Toast (красный/жёлтый баннер сверху). Кончается у кнопки «СКРЫТЬ»:
    // под ней конец сообщения не был бы виден.
    if (toast) {
      const toastW = layout.header.x + layout.header.w;
      ctx.fillStyle = toast.level === "bad" ? COLORS.bad : COLORS.warn;
      ctx.fillRect(0, 0, toastW, TOAST_H_PX);
      // Baseline у drawText — «top»: строка 20 px занимает 5…25 px баннера.
      drawText(ctx, toast.message, 8, 5, "#0a0d11", SUPERVISOR_FONT_PX.toast, "left", toastW - 16);
    }

    markTextureDirty(texture);
  }

  function clearToast(): void {
    if (toastTimer !== null) clearTimeout(toastTimer);
    toastTimer = null;
    toast = null;
  }

  function showToast(message: string, level: "warn" | "bad" = "warn"): void {
    clearToast();
    toast = { message, level };
    // Баннер гаснет сам: ежесекундное сообщение супервизора панель больше не
    // перерисовывает, и ждать его, чтобы стереть баннер, нельзя.
    toastTimer = setTimeout(() => {
      clearToast();
      redrawIfChanged();
    }, TOAST_MS);
    redrawIfChanged();
  }

  function setState(next: SupervisorState): void {
    const before = contentKey();
    state = next;
    // Состояние действительно сменилось — баннер про прошлый отказ устарел.
    // Повтор того же состояния баннер не трогает: иначе он жил бы меньше секунды.
    if (toast && contentKey() !== before) clearToast();
    redrawIfChanged();
  }

  function setSelfClientId(clientId: string | null): void {
    selfClientId = clientId;
    redrawIfChanged();
  }

  function setVoiceOff(off: boolean): void {
    voiceOff = off;
    redrawIfChanged();
  }

  function setVisible(v: boolean): void {
    group.visible = v;
  }

  function isVisibleFn(): boolean {
    return group.visible;
  }

  function toggleVisibleFn(): void {
    setVisible(!group.visible);
  }

  function setCanvasSize(w: number, h: number): void {
    if (w === canvasW && h === canvasH) return;
    canvasW = Math.max(1, w);
    canvasH = Math.max(1, h);
    canvas.width = canvasW;
    canvas.height = canvasH;
    rebuildButtonMeshes();
    redrawIfChanged();
  }

  function dispose(): void {
    clearToast();
    for (const [, m] of buttonMeshes) m.geometry.dispose();
    buttonMat.dispose();
    texture.dispose();
    (mesh.material as THREE.Material).dispose();
    mesh.geometry.dispose();
  }

  // Первая отрисовка — сразу показываем UNKNOWN.
  redrawIfChanged();

  return {
    object: group,
    targets() {
      return [...buttonMeshes.entries()].map(([id, object]) => ({ id, object }));
    },
    setState,
    setSelfClientId,
    setVoiceOff,
    setVisible,
    isVisible: isVisibleFn,
    toggleVisible: toggleVisibleFn,
    showToast,
    setCanvasSize,
    redrawCount: () => redraws,
    dispose
  };
}

// ───────────────────────── helpers ─────────────────────────

interface ButtonVisualProps {
  rect: { x: number; y: number; w: number; h: number };
  label: string;
  hint: string;
  /** активная = горит зелёным; warn = жёлтый; bad = красный; blocked = серый + курсор невидим; idle = тёмный. */
  visual: "active" | "warn" | "bad" | "idle" | "blocked";
}

function drawButton(ctx: CanvasRenderingContext2D, r: ButtonVisualProps["rect"], label: string, hint: string, visual: ButtonVisualProps["visual"]): void {
  const fill =
    visual === "active"
      ? COLORS.accent
      : visual === "warn"
        ? COLORS.warn
        : visual === "bad"
          ? COLORS.bad
          : visual === "blocked"
            ? "#1c2127"
            : "rgba(28, 33, 39, 0.92)";
  ctx.fillStyle = fill;
  ctx.fillRect(r.x, r.y, r.w, r.h);

  // Active outline.
  if (visual === "active") {
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2;
    ctx.strokeRect(r.x + 1, r.y + 1, r.w - 2, r.h - 2);
  }

  ctx.fillStyle =
    visual === "active" ? "#0a0d11" : visual === "blocked" ? COLORS.mute : "#d6dde5";
  // На пульте 1 px ≈ 1,08 dmm: подпись 26 px — 28 dmm, подсказка 19 px — 20 dmm
  // (норма текста 20–24 dmm).
  ctx.font = `bold ${Math.max(14, Math.min(LABEL_MAX_PX, Math.floor(r.h * 0.42)))}px monospace`;
  ctx.textBaseline = "top";
  ctx.fillText(label, r.x + 12, r.y + 10, r.w - 24);

  ctx.font = `${HINT_PX}px monospace`;
  ctx.fillStyle = visual === "active" ? "rgba(10,13,17,0.75)" : COLORS.mute;
  // Самая длинная подсказка (43 знака) на 19 px шире кнопки на 4 %: ужимается.
  ctx.fillText(hint, r.x + 12, r.y + r.h - HINT_PX - 9, r.w - 24);
}

function drawText(
  ctx: CanvasRenderingContext2D,
  text: string,
  x: number,
  y: number,
  color: string,
  sizePx: number,
  align: "left" | "center" | "right",
  maxWidth?: number
): void {
  ctx.fillStyle = color;
  ctx.font = `bold ${sizePx}px monospace`;
  ctx.textAlign = align;
  ctx.textBaseline = "top";
  ctx.fillText(text, x, y, maxWidth);
  ctx.textAlign = "left";
}
