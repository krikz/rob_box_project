// Экран «ЛИЦА» на мостике (ADR-0135, #6033): разбор событий консоли face_list / face_photo и подписи — чистая логика.
//
// Данные — у владельца лиц на роботе (служба `/perception/people`, та же, что у пульта Telegram). Консоль площадки
// спрашивает её по команде шлема и отвечает событием, когда служба ответит (или по сроку). Здесь — только разбор и
// тексты экрана; рисует `scene/faces_panel.ts`.

/** Строка списка лиц (поля владельца: `people_service._row`). */
export interface FaceRow {
  /** 8 шестнадцатеричных знаков id лица. */
  id: string;
  name: string | null;
  epithet: string | null;
  encounters: number;
  /** Последняя встреча, мс эпохи; `null` — неизвестно. */
  lastSeenMs: number | null;
  hasSnapshot: boolean;
}

export interface FaceList {
  ok: boolean;
  /** Причина отказа (`ok=false`): владельца или консоли. */
  reason: string | null;
  filter: string;
  people: FaceRow[];
  /** Сколько лиц всего (владелец отдаёт не больше 30). */
  total: number;
  /** Что искали (`filter: "name"`, ядро #6041 — «ТАРС, найди Васю»); иначе `null`. */
  query: string | null;
}

export interface FacePhoto {
  personId: string;
  ok: boolean;
  reason: string | null;
  /** JPEG base64 (`ok=true`). */
  jpegB64: string | null;
}

/** Лиц на странице экрана: сетка 3 × 2, снимок и две строки подписи читаются с места оператора. */
export const FACES_PER_PAGE = 6;

function record(value: unknown): Record<string, unknown> | null {
  return value !== null && typeof value === "object" && !Array.isArray(value) ? (value as Record<string, unknown>) : null;
}

function text(value: unknown): string | null {
  return typeof value === "string" && value.trim() !== "" ? value.trim() : null;
}

function faceRow(value: unknown): FaceRow | null {
  const row = record(value);
  const id = row ? text(row.id) : null;
  if (!row || id === null) return null;
  const seconds = typeof row.last_encounter_ts === "number" && row.last_encounter_ts > 0 ? row.last_encounter_ts : null;
  return {
    id,
    name: text(row.name),
    epithet: text(row.epithet),
    encounters: typeof row.encounters === "number" && row.encounters > 0 ? Math.floor(row.encounters) : 0,
    lastSeenMs: seconds === null ? null : Math.round(seconds * 1000),
    hasSnapshot: row.has_snapshot === true
  };
}

/** Событие `face_list` консоли; чужое событие — `null`. */
export function parseFaceList(event: unknown): FaceList | null {
  const e = record(event);
  if (!e || e.type !== "face_list") return null;
  const people = Array.isArray(e.people) ? e.people.map(faceRow).filter((row): row is FaceRow => row !== null) : [];
  return {
    ok: e.ok === true,
    reason: text(e.reason),
    filter: text(e.filter) ?? "today",
    people,
    total: typeof e.total === "number" && e.total >= people.length ? e.total : people.length,
    query: text(e.query)
  };
}

/**
 * Лица из хода ТАРС: тул `people_list` в итоге хода (`avatar_command_result`, ядро #6038) — «ТАРС, выведи лица».
 * Данные тула — ответ владельца лиц и `status`; отказ (`rejected`) экран не открывает: ТАРС скажет причину сам.
 */
export function parseTarsFaceList(event: unknown): FaceList | null {
  const e = record(event);
  if (!e || e.type !== "avatar_command_result" || !Array.isArray(e.tool_calls)) return null;
  const calls = e.tool_calls.map(record).filter((call) => call !== null && call.name === "people_list");
  const call = calls[calls.length - 1];
  if (!call || call.status !== "done") return null;
  return parseFaceList({ ...call, type: "face_list", ok: true });
}

/** Событие `face_photo` консоли; чужое событие — `null`. */
export function parseFacePhoto(event: unknown): FacePhoto | null {
  const e = record(event);
  const personId = e ? text(e.person_id) : null;
  if (!e || e.type !== "face_photo" || personId === null) return null;
  const jpegB64 = text(e.jpeg_b64);
  return { personId, ok: e.ok === true && jpegB64 !== null, reason: text(e.reason), jpegB64 };
}

/** Страниц в списке (пустой — одна, с надписью). */
export function facePageCount(count: number): number {
  return Math.max(1, Math.ceil(count / FACES_PER_PAGE));
}

/** Лица страницы `page` (с нуля). */
export function facesOnPage(people: readonly FaceRow[], page: number): FaceRow[] {
  return people.slice(page * FACES_PER_PAGE, (page + 1) * FACES_PER_PAGE);
}

const pad = (n: number): string => String(n).padStart(2, "0");

/** Когда встречали: «сегодня 18:41», «вчера 09:05», «14.12 18:41»; по часам шлема. */
export function seenWords(ms: number | null, nowMs: number): string {
  if (ms === null) return "когда — неизвестно";
  const seen = new Date(ms);
  const now = new Date(nowMs);
  const time = `${pad(seen.getHours())}:${pad(seen.getMinutes())}`;
  const dayStart = new Date(now.getFullYear(), now.getMonth(), now.getDate()).getTime();
  if (ms >= dayStart) return `сегодня ${time}`;
  if (ms >= dayStart - 24 * 3600 * 1000) return `вчера ${time}`;
  return `${pad(seen.getDate())}.${pad(seen.getMonth() + 1)} ${time}`;
}

function encountersWord(n: number): string {
  const tens = n % 100;
  const ones = n % 10;
  if (tens >= 11 && tens <= 14) return "встреч";
  if (ones === 1) return "встреча";
  if (ones >= 2 && ones <= 4) return "встречи";
  return "встреч";
}

/** Подпись ячейки: имя (или прозвище, или «незнакомец») и строка «N встреч · когда». */
export function faceCaption(row: FaceRow, nowMs: number): { title: string; detail: string } {
  // Незнакомец — с полным id: по нему оператор назовёт лицо (пульт Telegram, ТАРС), а начала id совпадают.
  const title = row.name ?? (row.epithet ? `«${row.epithet}»` : `незнакомец ${row.id}`);
  return { title, detail: `${row.encounters} ${encountersWord(row.encounters)} · ${seenWords(row.lastSeenMs, nowMs)}` };
}

const REASON_WORDS: Record<string, string> = {
  offline: "нет связи с консолью",
  unavailable: "консоль не дошла до службы лиц",
  timeout: "служба лиц не ответила за 8 с",
  busy: "служба лиц занята — повтори",
  call_failed: "сбой вызова службы лиц",
  exhibition_mode: "режим выставки: снимки и список скрыты",
  bad_filter: "неизвестный фильтр списка",
  no_snapshot: "нет снимка",
  person_not_found: "лицо не найдено",
  store_error: "сбой базы лиц на роботе"
};

/** Причина отказа словами оператора; неизвестная — как есть. */
export function faceReasonWords(reason: string | null): string {
  if (reason === null) return "причина не названа";
  return REASON_WORDS[reason] ?? reason;
}
