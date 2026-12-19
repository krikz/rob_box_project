// Экран «ЛИЦА» на мостике (ADR-0135, #6033, #6051, #6103): разбор событий консоли face_list / face_photo / face_merge,
// страницы всей базы, кандидаты на склейку (группы похожих лиц), план склейки «ОБЪЕДИНИТЬ» и подписи — чистая логика.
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
  /** Номер группы похожих лиц (вкладка «КАНДИДАТЫ», #6103); вне неё — `null`. */
  group: number | null;
  /** Наибольшее сходство с другими в группе, 0…1; вне «КАНДИДАТОВ» — `null`. */
  similarity: number | null;
  /** В группе есть тёзка (то же имя). */
  sameName: boolean;
  /**
   * Приметы — раздел «внешность» описания персонажа, который vision-LLM пишет, давая кличку (#6256), не длиннее
   * `FACE_LOOK_MAX`; нет описания — `null`. Одежда с тех пор могла смениться: это «каким его видели», а не «какой сейчас».
   */
  look: string | null;
}

/** Приметы в строке лица не длиннее (`persona.SECTION_MAX_LEN` владельца, #6256); длиннее — обрезаем с «…». */
export const FACE_LOOK_MAX = 240;

export interface FaceList {
  ok: boolean;
  /** Причина отказа (`ok=false`): владельца или консоли. */
  reason: string | null;
  filter: string;
  people: FaceRow[];
  /** Сколько лиц всего (владелец отдаёт страницами по 30). */
  total: number;
  /** Что искали (`filter: "name"`, ядро #6041 — «ТАРС, найди Васю»); иначе `null`. */
  query: string | null;
  /** Номер первой строки этой страницы владельца (0, 30, 60…; #6051). */
  offset: number;
  /** Сколько групп похожих лиц у «КАНДИДАТОВ» (#6103); у других списков — `null`. */
  groups: number | null;
}

/** Ответ консоли на склейку (`face_merge`). */
export interface FaceMergeResult {
  ok: boolean;
  reason: string | null;
  targetId: string;
  /** Сколько записей влилось в цель. */
  merged: number;
  /** Имя цели после склейки (`null` — без имени). */
  name: string | null;
  /** Id влитых записей: их больше нет в базе. */
  mergedIds: string[];
}

/** План склейки выбранных лиц: кто остаётся, кто вливается, какое имя будет. */
export interface MergePlan {
  targetId: string;
  sourceIds: string[];
  /** Имя после склейки (`null` — имён у выбранных нет). */
  name: string | null;
  /** Разные имена выбранных (без учёта регистра): из них оператор выбирает, какое оставить. */
  names: string[];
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
/** Строк в одном ответе владельца лиц (`people_service.LIST_MAX`): следующая страница — запрос со смещением. */
export const OWNER_PAGE_ROWS = 30;
/** Выбрать для склейки не больше: цель и до 12 записей (`face_merge.MERGE_MAX` у владельца). */
export const MERGE_MAX_SELECTED = 13;

function record(value: unknown): Record<string, unknown> | null {
  return value !== null && typeof value === "object" && !Array.isArray(value) ? (value as Record<string, unknown>) : null;
}

function text(value: unknown): string | null {
  return typeof value === "string" && value.trim() !== "" ? value.trim() : null;
}

function clipped(value: string | null, max: number): string | null {
  return value === null || value.length <= max ? value : `${value.slice(0, max - 1)}…`;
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
    hasSnapshot: row.has_snapshot === true,
    group: typeof row.group === "number" && Number.isInteger(row.group) && row.group > 0 ? row.group : null,
    similarity:
      typeof row.similarity === "number" && Number.isFinite(row.similarity)
        ? Math.min(1, Math.max(0, row.similarity))
        : null,
    sameName: row.same_name === true,
    look: clipped(text(row.look), FACE_LOOK_MAX)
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
    query: text(e.query),
    offset: typeof e.offset === "number" && e.offset > 0 ? Math.floor(e.offset) : 0,
    groups: typeof e.groups === "number" && e.groups >= 0 ? Math.floor(e.groups) : null
  };
}

/**
 * Следующая страница владельца — к уже загруженным. Между запросами запись может сместиться (человека встретили снова,
 * он стал свежим): повтор не дублируется. `total` — последний, что назвал владелец.
 */
export function appendFacePage(loaded: FaceList, page: FaceList): FaceList {
  const seen = new Set(loaded.people.map((row) => row.id));
  const fresh = page.people.filter((row) => !seen.has(row.id));
  const people = [...loaded.people, ...fresh];
  return { ...loaded, people, total: Math.max(page.total, people.length) };
}

const sameName = (a: string, b: string): boolean => a.toLocaleLowerCase("ru") === b.toLocaleLowerCase("ru");

/**
 * Кого во что склеить. Цель — запись с выбранным именем (по умолчанию — имя той, кого встречали чаще); имён нет —
 * запись с наибольшим числом встреч (при равенстве — выбранная раньше). Владелец оставляет имя цели (`face_merge`).
 * Меньше двух записей — склеивать нечего (`null`).
 */
export function mergePlan(selected: readonly FaceRow[], chosenName: string | null = null): MergePlan | null {
  if (selected.length < 2) return null;
  const byEncounters = [...selected].sort((a, b) => b.encounters - a.encounters);
  const names: string[] = [];
  for (const row of byEncounters) {
    if (row.name !== null && !names.some((name) => sameName(name, row.name as string))) names.push(row.name);
  }
  const known = chosenName !== null && names.some((name) => sameName(name, chosenName));
  const wanted = known ? chosenName : names[0] ?? null;
  const target =
    wanted === null ? byEncounters[0] : byEncounters.find((row) => row.name !== null && sameName(row.name, wanted));
  if (!target) return null;
  return {
    targetId: target.id,
    sourceIds: selected.filter((row) => row.id !== target.id).map((row) => row.id),
    name: target.name,
    names
  };
}

/** Событие `face_merge` консоли; чужое событие — `null`. */
export function parseFaceMerge(event: unknown): FaceMergeResult | null {
  const e = record(event);
  const targetId = e ? text(e.target_id) : null;
  if (!e || e.type !== "face_merge" || targetId === null) return null;
  const mergedIds = Array.isArray(e.merged_ids)
    ? e.merged_ids.filter((id): id is string => typeof id === "string" && id !== "")
    : [];
  return {
    ok: e.ok === true,
    reason: text(e.reason),
    targetId,
    merged: typeof e.merged === "number" && e.merged > 0 ? Math.floor(e.merged) : mergedIds.length,
    name: text(e.name),
    mergedIds
  };
}

/**
 * Список после удачной склейки — без перезапроса: влитых записей больше нет, у цели — имя от владельца, встречи
 * сложены, последняя встреча — самая свежая. Список и страница на экране остаются на месте.
 */
export function applyFaceMerge(list: FaceList, result: FaceMergeResult, plan: MergePlan | null): FaceList {
  if (!result.ok) return list;
  const gone = new Set(result.mergedIds.length > 0 ? result.mergedIds : plan?.sourceIds ?? []);
  const absorbed = list.people.filter((row) => gone.has(row.id));
  const people = list.people
    .filter((row) => !gone.has(row.id))
    .map((row) => {
      if (row.id !== result.targetId) return row;
      const seen = [row.lastSeenMs, ...absorbed.map((item) => item.lastSeenMs)].filter(
        (ms): ms is number => ms !== null
      );
      return {
        ...row,
        name: result.name ?? row.name,
        encounters: absorbed.reduce((sum, item) => sum + item.encounters, row.encounters),
        lastSeenMs: seen.length > 0 ? Math.max(...seen) : null,
        hasSnapshot: row.hasSnapshot || absorbed.some((item) => item.hasSnapshot)
      };
    });
  return { ...list, people, total: Math.max(people.length, list.total - gone.size) };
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

/** Раскладка списка по страницам: с какой строки начинается каждая загруженная страница и сколько страниц всего. */
export interface FacePages {
  /** Индексы первых строк загруженных страниц. */
  starts: number[];
  /** Страниц всего: загруженные и незагруженный хвост по шесть. */
  count: number;
}

/** Сколько строк подряд с индекса `from` у одной группы кандидатов (строка без группы — одна). */
function groupRun(people: readonly FaceRow[], from: number): number {
  const group = people[from].group;
  let end = from + 1;
  while (group !== null && end < people.length && people[end].group === group) end += 1;
  return end - from;
}

/**
 * Страницы списка. Обычный список — по шесть подряд. У кандидатов (`keepGroups`, #6103) группа похожих лиц не рвётся
 * между страницами: группа, которой не хватает места на странице, начинает следующую (ячейки остаются пустыми), — чтобы
 * все записи одного человека были видны разом, когда их отмечают для «ОБЪЕДИНИТЬ». Группа больше страницы занимает
 * несколько страниц подряд. Незагруженный хвост (`total` больше загруженного) считается по шесть.
 */
export function facePages(people: readonly FaceRow[], total: number, keepGroups: boolean): FacePages {
  const starts: number[] = [];
  if (!keepGroups) {
    for (let start = 0; start < people.length; start += FACES_PER_PAGE) starts.push(start);
    return { starts, count: facePageCount(Math.max(total, people.length)) };
  }
  let index = 0;
  while (index < people.length) {
    starts.push(index);
    let used = 0;
    while (index < people.length && used < FACES_PER_PAGE) {
      const run = groupRun(people, index);
      if (used > 0 && used + run > FACES_PER_PAGE) break;
      const take = Math.min(run, FACES_PER_PAGE - used);
      used += take;
      index += take;
    }
  }
  const rest = Math.max(0, total - people.length);
  return { starts, count: Math.max(1, starts.length + Math.ceil(rest / FACES_PER_PAGE)) };
}

/** Лица страницы `page` по раскладке `pages`; страница незагруженного хвоста — пустая. */
export function facesOnPages(people: readonly FaceRow[], pages: FacePages, page: number): FaceRow[] {
  const start = pages.starts[page];
  if (start === undefined) return [];
  const end = pages.starts[page + 1] ?? Math.min(people.length, start + FACES_PER_PAGE);
  return people.slice(start, end);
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

/**
 * Подпись ячейки: имя (или прозвище, или «незнакомец») и строка «N встреч · когда»; у кандидата (#6103) — «87 % ·
 * N встреч», тёзке — ещё «· тёзка». Номер группы кандидата — значком на снимке, не в подписи: в симуляторе подписи
 * соседних ячеек с ним сливались в одну строку.
 */
export function faceCaption(row: FaceRow, nowMs: number): { title: string; detail: string } {
  // Незнакомец — с полным id: по нему оператор назовёт лицо (пульт Telegram, ТАРС), а начала id совпадают.
  const title = row.name ?? (row.epithet ? `«${row.epithet}»` : `незнакомец ${row.id}`);
  const met = `${row.encounters} ${encountersWord(row.encounters)}`;
  if (row.group !== null) {
    const percent = row.similarity === null ? "" : `${Math.round(row.similarity * 100)} % · `;
    return { title, detail: `${percent}${met}${row.sameName ? " · тёзка" : ""}` };
  }
  return { title, detail: `${met} · ${seenWords(row.lastSeenMs, nowMs)}` };
}

const REASON_WORDS: Record<string, string> = {
  offline: "нет связи с консолью",
  unavailable: "консоль не дошла до службы лиц",
  timeout: "служба лиц не ответила вовремя",
  busy: "служба лиц занята — повтори",
  call_failed: "сбой вызова службы лиц",
  exhibition_mode: "режим выставки: снимки и список скрыты",
  bad_filter: "неизвестный фильтр списка",
  bad_offset: "неверная страница списка",
  no_snapshot: "нет снимка",
  person_not_found: "лицо не найдено — список устарел",
  store_error: "сбой базы лиц на роботе",
  bad_id: "неверный id лица",
  bad_ids: "неверный выбор лиц",
  same_person: "это одна и та же запись",
  ambiguous_id: "id подходит к нескольким записям",
  merge_failed: "объединение на роботе не удалось"
};

/** Причина отказа словами оператора; неизвестная — как есть. */
export function faceReasonWords(reason: string | null): string {
  if (reason === null) return "причина не названа";
  return REASON_WORDS[reason] ?? reason;
}
