// Что заливалось в окна долгих кадров (#5977).
//
// Сводка `client_report` раз в десять секунд даёт общее число заливок текстур и долгих кадров. В сеансе владельца
// 16.12 долгих кадров становилось в несколько раз больше, пока ТАРС говорил, а какие панели при этом заливали
// текстуры — по сводке не видно. В окне, где долгих кадров не меньше `SLOW_WINDOW_LONG_FRAMES`, клиент пишет в журнал
// страницы (`client_journal`) одну строку: долгие кадры и самые частые источники заливок. Источник — `texture.name`,
// его ставит панель при создании текстуры. Строку видно в журнале консоли рядом с `client_report`, без кабеля и
// DevTools; в спокойных окнах журнал строк не получает.

import type { FlushTiming, UploadSourceCount } from "../scene/texture_uploads";

/** С этого числа долгих кадров за окно (около одного в секунду при окне 10 с) окно считается плохим. */
export const SLOW_WINDOW_LONG_FRAMES = 10;
/** Источников в строке, остальные — числом: строка должна влезть в запись журнала (`JOURNAL_MAX_TEXT`). */
export const SLOW_WINDOW_TOP_SOURCES = 4;

/** Время кадра за окно: заливки и вся работа до `renderer.render()` (`CaptainBridgeHandle.frameTiming`). */
export interface SlowWindowTiming extends FlushTiming {
  prepMaxMs: number;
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

/**
 * Строка журнала о плохом окне или `null`, если окно спокойное:
 * «долгие кадры 23/650; заливки 144, 69.1 МБ; заливка ≤9.8 мс ×12; до кадра ≤14.2 мс: video 93/63.0, tars1-row 30/1.2 +2».
 * «заливка ≤ мс ×N» — самый долгий `flush` и сколько кадров заливали дольше `SLOW_FLUSH_MS`; «до кадра» — самая
 * долгая работа кадра до `renderer.render()`. У источника — заливок за окно и мегабайт.
 */
export function slowWindowLine(
  report: SlowWindowReport,
  sources: readonly UploadSourceCount[],
  timing?: SlowWindowTiming
): string | null {
  if (report.long_frames < SLOW_WINDOW_LONG_FRAMES) return null;
  const totals = `заливки ${report.uploads}, ${megabytes(report.upload_bytes)} МБ`;
  const times = timing ? `; заливка ≤${ms(timing.maxMs)} мс ×${timing.slow}; до кадра ≤${ms(timing.prepMaxMs)} мс` : "";
  const head = `долгие кадры ${report.long_frames}/${report.frames}; ${totals}${times}`;
  if (sources.length === 0) return head;
  const top = sources
    .slice(0, SLOW_WINDOW_TOP_SOURCES)
    .map((source) => `${source.name} ${source.uploads}/${megabytes(source.bytes)}`)
    .join(", ");
  const rest = sources.length > SLOW_WINDOW_TOP_SOURCES ? ` +${sources.length - SLOW_WINDOW_TOP_SOURCES}` : "";
  return `${head}: ${top}${rest}`;
}
