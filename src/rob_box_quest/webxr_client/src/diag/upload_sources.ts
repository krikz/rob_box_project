// Что заливалось в окна долгих кадров (#5977).
//
// Сводка `client_report` раз в десять секунд даёт общее число заливок текстур и долгих кадров. В сеансе владельца
// 16.12 долгих кадров становилось в несколько раз больше, пока ТАРС говорил, а какие панели при этом заливали
// текстуры — по сводке не видно. В окне, где долгих кадров не меньше `SLOW_WINDOW_LONG_FRAMES`, клиент пишет в журнал
// страницы (`client_journal`) одну строку: долгие кадры и самые частые источники заливок. Источник — `texture.name`,
// его ставит панель при создании текстуры. Строку видно в журнале консоли рядом с `client_report`, без кабеля и
// DevTools; в спокойных окнах журнал строк не получает.

import type { FlushTiming, UploadSourceCount } from "../scene/texture_uploads";
import { JOURNAL_MAX_TEXT } from "./client_journal";

/** С этого числа долгих кадров за окно (около одного в секунду при окне 10 с) окно считается плохим. */
export const SLOW_WINDOW_LONG_FRAMES = 10;
/** Источников в строке не больше; сколько влезет в запись журнала (`JOURNAL_MAX_TEXT`), остальные — числом. */
export const SLOW_WINDOW_TOP_SOURCES = 4;

/** Время кадра за окно: заливки и вся работа до `renderer.render()` (`CaptainBridgeHandle.frameTiming`). */
export interface SlowWindowTiming extends FlushTiming {
  prepMaxMs: number;
}

/** Имя источника самого долгого разбора в строке не длиннее: строка журнала не резиновая. */
export const SLOW_WINDOW_SOURCE_CHARS = 16;

/** Главный поток вне цикла кадра за окно: разбор кадров сервера и длинные задачи (`diag/long_tasks.ts`). */
export interface SlowWindowMainThread {
  /** `maxSource` — чей самый долгий разбор: поток (`map`, `camera_rear`) или тип события (`Connection.takeMessageTiming`). */
  messages?: { maxMs: number; totalMs: number; maxSource?: string };
  /** `null` — браузер длинные задачи не считает. */
  longTasks?: { count: number; maxMs: number } | null;
}

/** Поля сводки `client_report`, нужные строке. */
export interface SlowWindowReport {
  frames: number;
  long_frames: number;
  uploads: number;
  upload_bytes: number;
}

function megabytes(bytes: number): string {
  return (bytes / 1e6).toFixed(1);
}

function ms(value: number): string {
  return value.toFixed(1);
}

/** «(map)» — чей самый долгий разбор; длинное имя укорочено, пустое — ничего. */
function sourceTag(source?: string): string {
  if (!source) return "";
  const short = source.length > SLOW_WINDOW_SOURCE_CHARS ? `${source.slice(0, SLOW_WINDOW_SOURCE_CHARS - 1)}…` : source;
  return ` (${short})`;
}

/** «; разбор ≤12.3 мс (map) Σ45.0; задачи>50 мс: 2 ≤81.0» — что главный поток делал вне цикла кадра. */
function mainThreadPart(mainThread?: SlowWindowMainThread): string {
  if (!mainThread) return "";
  let part = "";
  const messages = mainThread.messages;
  if (messages) part += `; разбор ≤${ms(messages.maxMs)} мс${sourceTag(messages.maxSource)} Σ${ms(messages.totalMs)}`;
  const tasks = mainThread.longTasks;
  if (tasks) part += `; задачи>50 мс: ${tasks.count}${tasks.count > 0 ? ` ≤${ms(tasks.maxMs)}` : ""}`;
  return part;
}

/**
 * Строка журнала о плохом окне или `null`, если окно спокойное:
 * «долгие кадры 23/650; заливки 144, 69.1 МБ; заливка ≤9.8 мс ×12; до кадра ≤14.2 мс; разбор ≤56.5 мс (map) Σ40.2;
 * задачи>50 мс: 1 ≤62.0: video 93/63.0, tars1-row 30/1.2 +2».
 * «заливка ≤ мс ×N» — самый долгий `flush` и сколько кадров заливали дольше `SLOW_FLUSH_MS`; «до кадра» — самая
 * долгая работа кадра до `renderer.render()`; «разбор» — самый долгий разбор кадра сервера, чей он (поток или тип
 * события) и сумма за окно; «задачи» —
 * длинные задачи главного потока. У источника — заливок за окно и мегабайт.
 */
export function slowWindowLine(
  report: SlowWindowReport,
  sources: readonly UploadSourceCount[],
  timing?: SlowWindowTiming,
  mainThread?: SlowWindowMainThread
): string | null {
  if (report.long_frames < SLOW_WINDOW_LONG_FRAMES) return null;
  const totals = `заливки ${report.uploads}, ${megabytes(report.upload_bytes)} МБ`;
  const times = timing ? `; заливка ≤${ms(timing.maxMs)} мс ×${timing.slow}; до кадра ≤${ms(timing.prepMaxMs)} мс` : "";
  const head = `долгие кадры ${report.long_frames}/${report.frames}; ${totals}${times}${mainThreadPart(mainThread)}`;
  if (sources.length === 0) return head;
  // Источники — пока строка влезает в запись журнала: голова (кадры, заливки, время) важнее хвоста.
  const shown: string[] = [];
  for (const source of sources.slice(0, SLOW_WINDOW_TOP_SOURCES)) {
    const piece = `${source.name} ${source.uploads}/${megabytes(source.bytes)}`;
    const hidden = sources.length - shown.length - 1;
    const candidate = `${head}: ${[...shown, piece].join(", ")}${hidden > 0 ? ` +${hidden}` : ""}`;
    if (candidate.length > JOURNAL_MAX_TEXT && shown.length > 0) break;
    shown.push(piece);
  }
  const rest = sources.length - shown.length;
  return `${head}: ${shown.join(", ")}${rest > 0 ? ` +${rest}` : ""}`;
}
