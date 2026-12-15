// Чистая модель состояния avatar_supervisor (AV-17 / docs/adr/0028-avatar-supervisor.md §4.4).
//
// Клиент получает `STATE_UPDATE` (frame 0x33) с msgpack-payload вида:
//   {
//     mode: "off" | "telegram_active" | "avatar_present" | "mixed"
//         | "teleop_only" | "voice_only",
//     floors: {
//       teleop: { client_id: "uuid" | null, since_ms: number } | null,
//       voice:  { client_id: "uuid" | null, since_ms: number } | null
//     },
//     updated_ms: number
//   }
// На этой карте:
//   - `null` в client_id  → floor свободен;
//   - `client_id === myClientId` → floor наш;
//   - иначе → floor держит другой оператор (Telegram-бот, второй Quest).
//
// Никаких зависимостей от three.js / DOM — чистая логика, тесты в
// tests/supervisor_state.test.ts (валидный map, map без floors, битый
// payload → null).

import type { MsgpackValue } from "../wire/msgpack";

/** Режим аватара, как его видит supervisor (ADR-0028 §4.1). */
export type AvatarMode =
  | "off"
  | "telegram_active"
  | "avatar_present"
  | "mixed"
  | "teleop_only"
  | "voice_only"
  | string; // forward-compat: неизвестный серверный режим не должен ломать UI

export type FloorName = "teleop" | "voice";

export interface FloorHolder {
  clientId: string | null;
  sinceMs: number;
}

/**
 * Последнее событие арбитра (``last_event`` состояния). Сейчас арбитр пишет туда одно событие —
 * ``dead_man_trip``: его сторож снял руль у ``clientId``, потому что 0,5 с не получал от него heartbeat.
 */
export interface SupervisorEvent {
  kind: string;
  clientId: string;
  /** ``args.trip_count``: который раз сторож снял руль у этого клиента; null — счётчика в событии нет. */
  tripCount: number | null;
}

export interface SupervisorState {
  mode: AvatarMode;
  teleopFloor: FloorHolder;
  voiceFloor: FloorHolder;
  /** Когда сервер прислал это состояние (мс с epoch). */
  updatedMs: number;
  /** Последнее событие арбитра; null или нет поля — событий не было. */
  lastEvent?: SupervisorEvent | null;
}

/** Каркас для случая «STATE_UPDATE ещё не пришёл» — отличается от «свободен». */
export const UNKNOWN_SUPERVISOR_STATE: SupervisorState = Object.freeze({
  mode: "?",
  teleopFloor: Object.freeze({ clientId: null, sinceMs: 0 }) as FloorHolder,
  voiceFloor: Object.freeze({ clientId: null, sinceMs: 0 }) as FloorHolder,
  updatedMs: 0
});

function asFloorHolder(raw: unknown): FloorHolder | null {
  if (raw === null || raw === undefined) return null;
  if (typeof raw !== "object" || Array.isArray(raw)) return null;
  const m = raw as Record<string, MsgpackValue>;
  const cid = m.client_id;
  const since = m.since_ms;
  return {
    clientId: typeof cid === "string" ? cid : cid === null ? null : null,
    sinceMs: typeof since === "number" && Number.isFinite(since) ? since : 0
  };
}

function asSupervisorEvent(raw: unknown): SupervisorEvent | null {
  if (raw === null || raw === undefined || typeof raw !== "object" || Array.isArray(raw)) return null;
  const m = raw as Record<string, MsgpackValue>;
  if (typeof m.kind !== "string" || typeof m.client_id !== "string") return null;
  const args = m.args;
  const trip =
    args !== null && args !== undefined && typeof args === "object" && !Array.isArray(args)
      ? (args as Record<string, MsgpackValue>).trip_count
      : undefined;
  return {
    kind: m.kind,
    clientId: m.client_id,
    tripCount: typeof trip === "number" && Number.isFinite(trip) ? trip : null
  };
}

/**
 * Разобрать msgpack-map в `SupervisorState`. Возвращает `null`, если
 * payload не map или обязательные поля битые (mode/floors отсутствуют
 * или неправильного типа) — UI должен показать `?`, а не выдумывать
 * «off / свободен» (ADR-0018 честность в UI).
 */
export function parseSupervisorState(map: unknown): SupervisorState | null {
  if (map === null || typeof map !== "object" || Array.isArray(map)) return null;
  const m = map as Record<string, MsgpackValue>;
  const mode = m.mode;
  if (typeof mode !== "string") return null;

  // Основной формат — плоский, как его пакует сервер
  // (`rob_box_supervisor/core/state.py::pack`):
  //   {mode, teleop_floor, voice_floor, last_event, since_ms, version}
  // где *_floor = null | {client_id, since_ms, last_heartbeat_ms}.
  // Дополнительно принимаем вложенный вариант `floors: {teleop, voice}`
  // (черновик meta-quest-api §3) — forward-compat, если сервер сменит форму.
  let teleopRaw: MsgpackValue | undefined = m.teleop_floor;
  let voiceRaw: MsgpackValue | undefined = m.voice_floor;
  const floors = m.floors;
  const hasFlat = "teleop_floor" in m || "voice_floor" in m;
  const hasNested = floors !== null && typeof floors === "object" && !Array.isArray(floors);
  if (!hasFlat && !hasNested) return null;
  if (!hasFlat && hasNested) {
    const f = floors as Record<string, MsgpackValue>;
    teleopRaw = f.teleop;
    voiceRaw = f.voice;
  }
  const teleop = asFloorHolder(teleopRaw ?? null);
  const voice = asFloorHolder(voiceRaw ?? null);
  const updatedMsRaw = m.updated_ms ?? m.since_ms;
  const updatedMs =
    typeof updatedMsRaw === "number" && Number.isFinite(updatedMsRaw) ? updatedMsRaw : 0;
  return {
    mode,
    teleopFloor: teleop ?? { clientId: null, sinceMs: 0 },
    voiceFloor: voice ?? { clientId: null, sinceMs: 0 },
    updatedMs,
    lastEvent: asSupervisorEvent(m.last_event)
  };
}

/**
 * Серверный client_id нашей WS-сессии.
 *
 * WELCOME.session_id — голый uuid. Держатель teleop_floor и
 * WELCOME.teleop_floor_held_by — ``quest:<uuid>``
 * (``make_server_client_id``, issue #2190). Сравнение «как есть»
 * всегда промахивается: свой руль выглядит чужим.
 */
export function questServerClientId(sessionId: string | null): string | null {
  if (!sessionId) return null;
  return sessionId.startsWith("quest:") ? sessionId : `quest:${sessionId}`;
}

/** Один и тот же клиент, если id совпали в любом из двух форматов. */
export function sameFloorClient(
  heldBy: string | null,
  sessionId: string | null
): boolean {
  if (!heldBy || !sessionId) return false;
  if (heldBy === sessionId) return true;
  const mine = questServerClientId(sessionId);
  return mine !== null && heldBy === mine;
}

/** Floor свободен у всех (наш myClientId тут не важен). */
export function floorIsFree(state: SupervisorState, floor: FloorName): boolean {
  const holder = floor === "teleop" ? state.teleopFloor : state.voiceFloor;
  return holder.clientId === null;
}

/** Floor держит наш клиент (session_id и ``quest:<uuid>`` — одно и то же). */
export function floorIsMine(state: SupervisorState, floor: FloorName, myClientId: string | null): boolean {
  const holder = floor === "teleop" ? state.teleopFloor : state.voiceFloor;
  return sameFloorClient(holder.clientId, myClientId);
}

/**
 * Подпись владельца floor-а для HUD. `myClientId=null` (например, наш
 * сервер v1 не выдал client_id) трактуется как «мы не знаем, кто мы» —
 * UI покажет `?`, а не «свободен» / «чужой» (ADR-0018).
 */
export type FloorLabel = "my" | "other" | "free" | "unknown";

export function floorLabel(
  state: SupervisorState,
  floor: FloorName,
  myClientId: string | null
): FloorLabel {
  const holder = floor === "teleop" ? state.teleopFloor : state.voiceFloor;
  if (holder.clientId === null) return "free";
  if (myClientId === null) return "unknown";
  // session_id и ``quest:<uuid>`` — один клиент (issue #2190).
  return sameFloorClient(holder.clientId, myClientId) ? "my" : "other";
}

/**
 * Кто держит teleop_floor для решения ARM (issue #4694).
 *
 * ``heldBy=null`` — руль свободен (WELCOME без держателя или
 * STATE_UPDATE с client_id=null). ``unknown`` — STATE_UPDATE ещё
 * не приходил: свободу выдумывать нельзя (ADR-0018).
 */
export function teleopFloorClaim(
  heldBy: string | null,
  sessionId: string | null,
  known: boolean
): FloorLabel {
  if (!known) return "unknown";
  if (heldBy === null) return "free";
  // ``floor_lost`` не называет нового держателя. Это не «свободен»:
  // следующий клик не должен слать acquire вслепую.
  if (heldBy === "lost") return "unknown";
  return sameFloorClient(heldBy, sessionId) ? "my" : "other";
}

export type ArmStickDecision =
  | { action: "toggle" }
  | { action: "acquire_then_arm" }
  | { action: "block" };

/**
 * Клик стика (edge). Руль наш — тоггл ARM. Свободен — сначала
 * ``avatar_acquire_floor kind=teleop``, и только потом ARM.
 * Чужой или неизвестный — тост, armed не ставить, twist не слать.
 *
 * ``hasFloor`` здесь не оптимистичный флаг FSM, а факт: twist уже
 * можно слать (сервер подтвердил наш teleop_floor). Пока acquire
 * не подтверждён, ``claim=free`` и ``hasFloor=false`` — решение
 * снова ``acquire_then_arm``, а не «уже наш». ``require_teleop_floor``
 * не ослабляется.
 */
export function armStickDecision(claim: FloorLabel, hasFloor: boolean): ArmStickDecision {
  if (claim === "my" || (claim === "unknown" && hasFloor)) return { action: "toggle" };
  if (claim === "free" && hasFloor) return { action: "toggle" };
  if (claim === "free") return { action: "acquire_then_arm" };
  return { action: "block" };
}

/**
 * Что показывает плитка TELEOP в шлеме (#5594).
 *
 * Тосты и оверлеи клиента — DOM, в immersive-vr их не видно: о руле оператору говорит только эта плитка.
 * Раньше она знала два состояния и после клика стика писала ARM сразу, до ответа арбитра.
 *
 *  - ``disarmed`` — стик не взведён;
 *  - ``waiting``  — стик взведён, заявка на руль ушла, арбитр его ещё не подтвердил: twist не шлётся;
 *  - ``armed``    — руль наш, twist и heartbeat идут.
 */
export type ArmHudState = "disarmed" | "waiting" | "armed";

export function armHudState(armed: boolean, hasFloor: boolean): ArmHudState {
  if (!armed) return "disarmed";
  return hasFloor ? "armed" : "waiting";
}

/**
 * Подпись плитки над экраном-стеной и слова её состояний — по-русски (issue #5837). Раньше плитка называлась
 * TELEOP и писала DISARM / ARM рядом с русским «ЖДУ РУЛЬ». В коде и документах она по-прежнему «плитка TELEOP».
 */
export const ARM_HUD_TITLE = "УПРАВЛЕНИЕ";

export const ARM_HUD_WORDS: Readonly<Record<ArmHudState, string>> = Object.freeze({
  disarmed: "ВЫКЛ",
  waiting: "ЖДУ РУЛЬ",
  armed: "ВКЛ"
});

/**
 * Сколько клиент ждёт подтверждения руля после заявки. Ответ арбитра приходит за десятки миллисекунд
 * (стенд 12.12.2026: 43–211 мс); узел консоли сам ждёт супервизор не дольше 0,8 с.
 */
export const ARM_CONFIRM_TIMEOUT_MS = 1500;

/** Заявка на руль ушла, а подтверждения нет дольше срока: взвод снимается, чтобы плитка не висела в ожидании. */
export function armConfirmExpired(requestedAtMs: number | null, nowMs: number): boolean {
  return requestedAtMs !== null && nowMs - requestedAtMs > ARM_CONFIRM_TIMEOUT_MS;
}

/**
 * Все пояснения плитки TELEOP: почему руль не выдан или снят.
 *
 * Собраны в одном месте, потому что каждое обязано уложиться в ``ARM_NOTE_MAX_LINES`` строк по
 * ``ARM_NOTE_LINE_CHARS`` знаков (сверяет тест): только тогда на плитке хватает места для кегля, который в шлеме
 * читается (#5550). До этого пояснение шло одной строкой в 30 px — 10 dmm при норме текста от 20.
 * Причина называется только та, что известна: кто именно снял руль у робота, клиент не знает — «снят роботом».
 */
export const ARM_NOTES = {
  heldByOther: "руль у другого",
  noAnswer: "робот не ответил",
  unavailable: "руль недоступен",
  notGranted: "руль не выдан",
  unknownFloor: "нет данных о руле",
  takenByOther: "руль забрал другой",
  takenByRobot: "руль снят роботом",
  silence: "руль снят: нет связи",
  linkLost: "связь прервалась",
  connectionClosed: "соединение закрыто",
  robotSilent: "робот не отвечает"
} as const;

/**
 * Строка тревоги в таблице статуса, пока консоль не слышит арбитр робота (#5621).
 *
 * Консоль площадки узнаёт о руле только от арбитра на роботе. Его снимков нет дольше срока свежести — сервер шлёт
 * ``JSON_EVENT{arbiter_silent}`` (или ``WELCOME.arbiter_silent``), и до следующего ``STATE_UPDATE`` руль неизвестен:
 * взвод снят, заявка на руль не уходит. Причину клиент не знает (линк до робота или сам арбитр) и не называет.
 */
export const ARBITER_SILENT_ALERT = "Робот не отвечает — руль недоступен";

/**
 * Строка тревоги, пока узел консоли не видит службу руля и режимов робота (#5817).
 *
 * Робот при этом слышен: видео идёт, снимки арбитра приходят, руль по ним «свободен» — а заявка на руль до робота
 * не доходит (`robot_status.supervisor_service = "missing"`); без руля не уходит и цель с плана. Так было
 * 14.12.2026 после перезапуска шлюза (#5772). Лечится на стороне площадки, оператору остаётся это знать.
 * Узел проверяет одну службу — ту, через которую идут руль и режимы; об остальных службах робота строка не говорит.
 */
export const SERVICE_MISSING_ALERT = "Служба руля не видна — руль недоступен";

/** Знаков в строке пояснения: столько помещается на плитке кеглем ``ARM_HUD_NOTE_PX`` (captain_bridge.ts). */
export const ARM_NOTE_LINE_CHARS = 11;
/** Строк пояснения под состоянием. */
export const ARM_NOTE_MAX_LINES = 2;

/**
 * Разложить пояснение по строкам плитки: перенос по словам, не длиннее ``ARM_NOTE_LINE_CHARS``.
 * Что не поместилось в ``ARM_NOTE_MAX_LINES`` строк, дописывается в последнюю (канвас её ужмёт) — текст не теряется.
 */
export function armNoteLines(note: string): string[] {
  const lines: string[] = [];
  for (const word of note.trim().split(/\s+/).filter(Boolean)) {
    const last = lines.length - 1;
    if (last >= 0 && lines[last].length + 1 + word.length <= ARM_NOTE_LINE_CHARS) {
      lines[last] += ` ${word}`;
    } else if (lines.length < ARM_NOTE_MAX_LINES) {
      lines.push(word);
    } else {
      lines[last] += ` ${word}`;
    }
  }
  return lines;
}

/**
 * Руль был наш и перестал — что написать на плитке.
 *
 * Арбитр пишет в состояние последнее срабатывание своего сторожа (``last_event``: ``dead_man_trip`` с
 * ``client_id`` и счётчиком). Если в состоянии, где руля у нас уже нет, это событие про нас и в прежнем состоянии
 * его не было — руль снят из-за тишины: 0,5 с робот не получал от консоли heartbeat. Иначе причина клиенту
 * неизвестна (смена режима, перезапуск арбитра), и плитка её не выдумывает: «руль снят роботом».
 *
 * @param prev         состояние до этого обновления (в нём руль был наш)
 * @param next         состояние, в котором руля у нас нет; null — состояние потеряно
 * @param mySessionId  наш ``session_id`` или ``quest:<uuid>``
 */
export function floorLossNote(
  prev: SupervisorState | null,
  next: SupervisorState | null,
  mySessionId: string | null
): string {
  if ((next?.teleopFloor.clientId ?? null) !== null) return ARM_NOTES.takenByOther;
  const event = next?.lastEvent ?? null;
  if (event !== null && event.kind === "dead_man_trip" && sameFloorClient(event.clientId, mySessionId)) {
    const before = prev?.lastEvent ?? null;
    const alreadySeen =
      before !== null &&
      before.kind === event.kind &&
      before.clientId === event.clientId &&
      before.tripCount === event.tripCount;
    if (!alreadySeen) return ARM_NOTES.silence;
  }
  return ARM_NOTES.takenByRobot;
}

/**
 * Пояснение на плитке держится несколько секунд; «руль у другого» за это время может перестать быть правдой
 * (другой оператор отпустил руль). Такое пояснение гасится сразу, как и оверлей на экране: оператор, прочитав
 * его, не стал бы брать руль, который уже свободен.
 */
export function armNoteStillTrue(note: string, claim: FloorLabel): boolean {
  return !(note === ARM_NOTES.heldByOther && claim !== "other");
}

/**
 * Пояснение для плитки TELEOP: почему руль не выдан.
 *
 * ``message`` — текст ``ERROR{FLOOR_HELD}`` сервера: причина арбитра или узла консоли, после ``;`` может идти
 * ``held_by=<client_id>``. Причину показываем как есть только тогда, когда знаем, что она значит: «у другого» —
 * лишь при ``held_by_other`` (ADR-0018: факт не выдумывается).
 */
export function floorRefusalNote(message: string): string {
  const reason = message.split(";", 1)[0].trim();
  // Консоль не слышит арбитр робота (#5621): заявку передать некому.
  if (reason === "arbiter_silent") return ARM_NOTES.robotSilent;
  // ``teleop_floor held by …`` — отказ шлюза twist на сервере: руль записан за другим сеансом.
  if (reason === "held_by_other" || reason.startsWith("teleop_floor held by")) return ARM_NOTES.heldByOther;
  if (reason.includes("timeout")) return ARM_NOTES.noAnswer;
  if (reason.includes("unavailable") || reason.includes("failed")) return ARM_NOTES.unavailable;
  return ARM_NOTES.notGranted;
}

/**
 * Пояснение для плитки, когда клик стика отклонён ещё на клиенте (заявка не посылалась).
 *
 * ``arbiterSilent`` — консоль не слышит арбитр робота (#5621): причина известна, и она точнее, чем «нет данных».
 */
export function armBlockNote(claim: FloorLabel, arbiterSilent = false): string {
  if (arbiterSilent) return ARM_NOTES.robotSilent;
  return claim === "other" ? ARM_NOTES.heldByOther : ARM_NOTES.unknownFloor;
}

/**
 * Что должен сделать UI при очередном `STATE_UPDATE` (или при сбросе в
 * `null` на reconnect). Чистая функция — вся связка «потеря teleop-floor
 * → снять ARM + показать тост» тестируется без DOM/three.js
 * (tests/supervisor_state.test.ts). `main.ts` только применяет результат.
 *
 * @param prevTeleopLabel  метка teleop-floor до этого обновления
 * @param next             новое состояние; `null` = состояние неизвестно
 *                         (reconnect / STATE_UPDATE ещё не приходил)
 */
export interface SupervisorEffect {
  /** Новая метка teleop-floor — её надо закэшировать для следующего вызова. */
  teleopLabel: FloorLabel;
  /** true → немедленно снять ARM (супервизор забрал право руля). */
  disarm: boolean;
  /** Текст тоста, если пользователя надо уведомить; иначе null. */
  toast: string | null;
}

export function supervisorEffect(
  prevTeleopLabel: FloorLabel,
  next: SupervisorState | null,
  myClientId: string | null
): SupervisorEffect {
  const teleopLabel: FloorLabel =
    next === null ? "unknown" : floorLabel(next, "teleop", myClientId);
  // Дисармим ТОЛЬКО на переходе «руль был наш → уже не наш». Переходы
  // free→other, unknown→other и т.п. нас не касаются: мы и не были armed.
  if (prevTeleopLabel !== "my" || teleopLabel === "my") {
    return { teleopLabel, disarm: false, toast: null };
  }
  const newHolder = next?.teleopFloor.clientId ?? null;
  const toast = newHolder
    ? `Руль забрал другой клиент (${newHolder.slice(0, 8)}…)`
    : "Руль снят супервизором";
  return { teleopLabel, disarm: true, toast };
}
