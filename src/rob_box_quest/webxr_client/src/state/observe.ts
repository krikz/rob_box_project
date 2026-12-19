// Панель «НАБЛЮДЕНИЕ» (#6158): итог «понаблюдай» и решающая мозаика кадров — разбор событий консоли и слова экрана.
//
// Робот наблюдает по просьбе («Роббокс, понаблюдай, курит ли он»): узел `observe_node` на Vision Pi снимает вырезки
// вокруг человека или места, мозаику кадров отдаёт визуальной модели и публикует итог. Консоль
// (`core/observe_feed.py`) шлёт итог событием `observe_result`, мозаику — `observe_mosaic` (JPEG base64, id наблюдения),
// вошедшему позже — `observe_snapshot`. Здесь — только разбор и тексты; рисует `scene/observe_panel.ts` и пульт.

/** Ответ модели: да / нет / не видно. */
export type ObserveAnswer = "yes" | "no" | "unclear";

export interface ObserveResult {
  /** Id наблюдения (имя папки архива на роботе); отказ до наблюдения — `null`. */
  id: string | null;
  ok: boolean;
  /** Код отказа (`busy`, `privacy_mode`, …); у итога — `null`. */
  reason: string | null;
  question: string;
  answer: ObserveAnswer | null;
  /** Секунда наблюдения, на которой решилось. */
  atS: number | null;
  /** Чем модель объяснила ответ. */
  evidence: string;
  frames: number;
  batches: number;
  /** Ролик наблюдения есть (его забирает бот ТГ). */
  video: boolean;
  /** Когда итог пришёл на консоль, мс эпохи. */
  atMs: number;
}

export interface ObserveMosaic {
  id: string;
  jpegB64: string;
}

/** Итогов в истории панели (как у консоли, `KEEP_RESULTS`). */
export const OBSERVE_KEEP = 5;

function record(value: unknown): Record<string, unknown> | null {
  return value !== null && typeof value === "object" && !Array.isArray(value) ? (value as Record<string, unknown>) : null;
}

function str(value: unknown): string {
  return typeof value === "string" ? value.trim() : "";
}

function count(value: unknown): number {
  return typeof value === "number" && Number.isFinite(value) && value > 0 ? Math.floor(value) : 0;
}

function result(value: unknown): ObserveResult | null {
  const e = record(value);
  if (!e) return null;
  const answer = e.answer === "yes" || e.answer === "no" || e.answer === "unclear" ? e.answer : null;
  const ok = e.ok === true && answer !== null;
  return {
    id: str(e.id) || null,
    ok,
    reason: ok ? null : str(e.reason) || (e.ok === true ? "no_answer" : "unknown"),
    question: str(e.question),
    answer,
    atS: typeof e.at_s === "number" && Number.isFinite(e.at_s) && e.at_s >= 0 ? e.at_s : null,
    evidence: str(e.evidence),
    frames: count(e.frames),
    batches: count(e.batches),
    video: e.video === true,
    atMs: typeof e.ts_ms === "number" && Number.isFinite(e.ts_ms) ? e.ts_ms : 0
  };
}

function mosaic(value: unknown): ObserveMosaic | null {
  const e = record(value);
  const id = e ? str(e.id) : "";
  const jpegB64 = e ? str(e.jpeg_b64) : "";
  return id && jpegB64 ? { id, jpegB64 } : null;
}

/** Событие `observe_result`; чужое — `null`. */
export function parseObserveResult(event: unknown): ObserveResult | null {
  return record(event)?.type === "observe_result" ? result(event) : null;
}

/** Событие `observe_mosaic`; чужое — `null`. */
export function parseObserveMosaic(event: unknown): ObserveMosaic | null {
  return record(event)?.type === "observe_mosaic" ? mosaic(event) : null;
}

/** Событие `observe_snapshot` (вошедшему позже): итоги от старых к новым и последняя мозаика. */
export function parseObserveSnapshot(event: unknown): { results: ObserveResult[]; mosaic: ObserveMosaic | null } | null {
  const e = record(event);
  if (!e || e.type !== "observe_snapshot" || !Array.isArray(e.results)) return null;
  const results = e.results.map(result).filter((item): item is ObserveResult => item !== null);
  return { results: results.slice(-OBSERVE_KEEP), mosaic: mosaic(e.mosaic) };
}

/** Итоги экрана: новый — в начало, тот же id — заменяет, не больше `OBSERVE_KEEP`. */
export function addObserveResult(list: readonly ObserveResult[], next: ObserveResult): ObserveResult[] {
  const rest = next.id === null ? list : list.filter((item) => item.id !== next.id);
  return [next, ...rest].slice(0, OBSERVE_KEEP);
}

export type ObserveTone = "yes" | "no" | "unclear" | "refused";

/** Ответ крупно: слово и тон (цвет). */
export function observeAnswerWords(item: ObserveResult): { word: string; tone: ObserveTone } {
  if (!item.ok) return { word: "НЕ ВЫШЛО", tone: "refused" };
  if (item.answer === "yes") return { word: "ДА", tone: "yes" };
  if (item.answer === "no") return { word: "НЕТ", tone: "no" };
  return { word: "НЕ ВИДНО", tone: "unclear" };
}

const REASON_WORDS: Record<string, string> = {
  busy: "робот уже наблюдает — повтори позже",
  privacy_mode: "режим выставки: наблюдение выключено",
  camera_silent: "камера молчит",
  vlm_unavailable: "нет модели зрения",
  vlm_budget: "исчерпан лимит вызовов модели на час",
  bad_request: "неверная просьба",
  no_answer: "модель не ответила",
  error: "сбой наблюдения на роботе"
};

/** Причина отказа словами оператора; неизвестная — как есть. */
export function observeReasonWords(reason: string | null): string {
  if (reason === null) return "";
  return REASON_WORDS[reason] ?? reason;
}

function plural(n: number, one: string, few: string, many: string): string {
  const mod10 = n % 10;
  const mod100 = n % 100;
  if (mod10 === 1 && mod100 !== 11) return one;
  if (mod10 >= 2 && mod10 <= 4 && (mod100 < 12 || mod100 > 14)) return few;
  return many;
}

/** Строка подробностей: «на 22-й с · 17 кадров · ролик есть». */
export function observeDetails(item: ObserveResult): string {
  if (!item.ok) return observeReasonWords(item.reason);
  const parts: string[] = [];
  if (item.atS !== null) parts.push(`на ${Math.round(item.atS)}-й с`);
  if (item.frames > 0) parts.push(`${item.frames} ${plural(item.frames, "кадр", "кадра", "кадров")}`);
  parts.push(item.video ? "ролик есть" : "без ролика");
  return parts.join(" · ");
}

/** Часы шлема чч:мм. */
export function observeClock(ms: number): string {
  if (ms <= 0) return "--:--";
  const d = new Date(ms);
  return `${String(d.getHours()).padStart(2, "0")}:${String(d.getMinutes()).padStart(2, "0")}`;
}
