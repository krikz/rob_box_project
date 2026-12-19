// Сводка клиента об отрисовке и связи за окно — JSON_CMD{cmd: "client_report"}
// (issues #5539, #5579).
//
// Сервер не видит того, что видно только из шлема: сколько длится кадр, были
// ли заливки текстур посреди отрисовки (причина ряби в левом глазу) и на
// сколько опаздывал таймер ping в главном потоке (сторож сеанса рвёт
// соединение после 1,5 с тишины — молчал клиент или ping задержала сеть).
// Клиент копит замеры и раз в десять секунд отдаёт сводку; сервер пишет её
// строкой в журнал узла — читать можно, не снимая шлема.
//
// Чистая логика без Three.js и DOM. Времена — миллисекунды одной монотонной
// шкалы (`performance.now()`).
//
// Тесты: tests/render_report.test.ts.

import type { ClientReportCmd } from "../wire/protocol_generated";
import type { XrSnapshot } from "./xr_snapshot";

/** Счётчики заливок текстур нарастающим итогом (`CaptainBridgeHandle.uploadStats()`). */
export interface UploadCounters {
  /** Всего заливок через контекст рендерера. */
  total: number;
  /** Из них посреди отрисовки кадра. Должно быть 0 (#5539). */
  late: number;
  /** Залито байт (оценка планировщика). */
  bytes: number;
  /** Самая большая заливка одного кадра, байт. */
  worstFrameBytes: number;
}

/** Что отдаётся коллектору при закрытии окна. */
export interface ReportInputs {
  /** Монотонные часы, мс. */
  nowMs: number;
  /** Настенные часы для поля `ts_ms`. */
  wallMs: number;
  uploads: UploadCounters;
  /** Самая долгая пауза таймера ping за окно, мс. */
  pingGapMaxMs: number;
  xr: XrSnapshot;
  /** Занято кучей JS, МБ — если браузер отдаёт. */
  heapMb?: number;
  /** Ошибок страницы с её загрузки, нарастающим итогом (issue #5672); в сводку идёт прирост. */
  errorsTotal?: number;
  /** Входов заново с загрузки страницы (issue #5672). */
  reconnects?: number;
  /** Сколько программ шейдеров собрано у рендерера сейчас (issue #5805). */
  programs?: number;
}

/**
 * Предел числа замеров в окне: 120 Гц × 30 с. Окно длиннее — старые замеры
 * уступают место новым, счётчик кадров остаётся точным.
 */
export const MAX_SAMPLES = 3600;

/** Кадр «длинный», если пришёл позже полутора периодов дисплея. */
export const LONG_FRAME_FACTOR = 1.5;

/** Процентиль по отсортированному по возрастанию массиву; пустой массив — 0. */
export function percentile(sortedAscending: ReadonlyArray<number>, fraction: number): number {
  if (sortedAscending.length === 0) return 0;
  const clamped = Math.min(1, Math.max(0, fraction));
  const index = Math.min(sortedAscending.length - 1, Math.ceil(clamped * sortedAscending.length) - 1);
  return sortedAscending[Math.max(0, index)];
}

function sorted(values: ReadonlyArray<number>): number[] {
  return [...values].sort((a, b) => a - b);
}

function round1(value: number): number {
  return Math.round(value * 10) / 10;
}

function pushBounded(samples: number[], value: number): void {
  samples.push(value);
  if (samples.length > MAX_SAMPLES) samples.shift();
}

function delta(now: number, before: number): number {
  // Счётчик пошёл заново (мостик пересоздан) — берём его как есть.
  return now >= before ? now - before : now;
}

export class RenderReportCollector {
  private frameIntervals: number[] = [];
  private renderTimes: number[] = [];
  private rtts: number[] = [];
  private frames = 0;
  private strayFrames = 0;
  private lastFrameMs: number | null = null;
  private windowStartMs: number | null = null;
  private uploadsBefore: UploadCounters = { total: 0, late: 0, bytes: 0, worstFrameBytes: 0 };
  /** Сколько ошибок страницы уже ушло в сводках. Окно без кадров сводки не даёт — его ошибки ждут следующей. */
  private errorsReported = 0;

  /**
   * Кадр нарисован: момент начала кадра и сколько заняла отрисовка.
   * `stray` — отрисовку в сеансе XR позвали вне кадра XR (второй цикл): такой
   * вызов считается отдельно и в кадры и промежутки не идёт.
   */
  noteFrame(nowMs: number, renderMs: number, stray = false): void {
    if (!Number.isFinite(nowMs)) return;
    if (this.windowStartMs === null) this.windowStartMs = nowMs;
    if (stray) {
      this.strayFrames += 1;
      return;
    }
    if (this.lastFrameMs !== null && nowMs > this.lastFrameMs) {
      pushBounded(this.frameIntervals, nowMs - this.lastFrameMs);
    }
    this.lastFrameMs = nowMs;
    this.frames += 1;
    if (Number.isFinite(renderMs) && renderMs >= 0) pushBounded(this.renderTimes, renderMs);
  }

  /** Пришёл pong: круг ping → pong. */
  noteRtt(rttMs: number): void {
    if (Number.isFinite(rttMs) && rttMs >= 0) pushBounded(this.rtts, rttMs);
  }

  /**
   * Закрыть окно и начать следующее. `null` — отрисовку за окно не звали ни
   * разу (вкладка скрыта, шлем снят): отчитываться не о чем.
   */
  take(inputs: ReportInputs): ClientReportCmd | null {
    const frames = this.frames;
    const strayFrames = this.strayFrames;
    const windowStartMs = this.windowStartMs;
    const intervals = sorted(this.frameIntervals);
    const renders = sorted(this.renderTimes);
    const rtts = sorted(this.rtts);
    const uploadsBefore = this.uploadsBefore;
    this.frameIntervals = [];
    this.renderTimes = [];
    this.rtts = [];
    this.frames = 0;
    this.strayFrames = 0;
    this.windowStartMs = inputs.nowMs;
    this.uploadsBefore = { ...inputs.uploads };
    if ((frames === 0 && strayFrames === 0) || windowStartMs === null) return null;

    const nominalMs =
      inputs.xr.frameRateHz && inputs.xr.frameRateHz > 0 ? 1000 / inputs.xr.frameRateHz : percentile(intervals, 0.5);
    const longLimitMs = nominalMs * LONG_FRAME_FACTOR;
    const report: ClientReportCmd = {
      cmd: "client_report",
      ts_ms: Math.round(inputs.wallMs),
      window_ms: Math.max(0, Math.round(inputs.nowMs - windowStartMs)),
      xr: inputs.xr.active,
      frames,
      frame_p50_ms: round1(percentile(intervals, 0.5)),
      frame_p95_ms: round1(percentile(intervals, 0.95)),
      frame_max_ms: round1(percentile(intervals, 1)),
      long_frames: longLimitMs > 0 ? intervals.filter((interval) => interval > longLimitMs).length : 0,
      stray_frames: strayFrames,
      render_p50_ms: round1(percentile(renders, 0.5)),
      render_p95_ms: round1(percentile(renders, 0.95)),
      render_max_ms: round1(percentile(renders, 1)),
      uploads: delta(inputs.uploads.total, uploadsBefore.total),
      late_uploads: delta(inputs.uploads.late, uploadsBefore.late),
      upload_bytes: delta(inputs.uploads.bytes, uploadsBefore.bytes),
      worst_upload_bytes: Math.max(0, Math.round(inputs.uploads.worstFrameBytes)),
      ping_gap_max_ms: round1(Math.max(0, inputs.pingGapMaxMs))
    };
    if (rtts.length > 0) {
      report.rtt_p50_ms = round1(percentile(rtts, 0.5));
      report.rtt_max_ms = round1(percentile(rtts, 1));
    }
    if (inputs.xr.frameRateHz !== undefined) report.xr_rate_hz = inputs.xr.frameRateHz;
    if (inputs.xr.foveation !== undefined) report.foveation = inputs.xr.foveation;
    if (inputs.xr.fbWidth !== undefined && inputs.xr.fbHeight !== undefined) {
      report.fb_width = Math.round(inputs.xr.fbWidth);
      report.fb_height = Math.round(inputs.xr.fbHeight);
    }
    if (inputs.xr.visibility !== undefined) report.visibility = inputs.xr.visibility;
    if (inputs.heapMb !== undefined && Number.isFinite(inputs.heapMb)) report.heap_mb = round1(inputs.heapMb);
    if (inputs.errorsTotal !== undefined && Number.isFinite(inputs.errorsTotal)) {
      report.errors = Math.max(0, Math.round(inputs.errorsTotal - this.errorsReported));
      this.errorsReported = inputs.errorsTotal;
    }
    if (inputs.reconnects !== undefined && Number.isFinite(inputs.reconnects)) {
      report.reconnects = Math.max(0, Math.round(inputs.reconnects));
    }
    // Число программ шейдеров — как есть, не прирост: по соседним сводкам видно, в каком окне оно выросло.
    if (inputs.programs !== undefined && Number.isFinite(inputs.programs)) {
      report.programs = Math.max(0, Math.round(inputs.programs));
    }
    return report;
  }
}

/** Как часто клиент шлёт сводку, мс. Сервер принимает не чаще раза в 5 с. */
export const REPORT_INTERVAL_MS = 10_000;

/** Откуда сводка берёт то, чего коллектор не копит сам. */
export interface ReportSources {
  /** Счётчики мостика нарастающим итогом (`CaptainBridgeHandle.uploadStats()`). */
  uploadStats(): { totalUploads: number; lateUploads: number; bytes: number; worstFrameBytes: number };
  xrSnapshot(): XrSnapshot;
  /** Самая долгая пауза таймера ping с прошлого вызова, мс (`Connection.takePingGapMaxMs()`). */
  takePingGapMaxMs(): number;
  /** Ошибок страницы с её загрузки, нарастающим итогом (issue #5672). */
  errorsTotal?(): number;
  /** Входов заново с загрузки страницы (issue #5672). */
  reconnects?(): number;
  /** Сколько программ шейдеров собрано у рендерера (`CaptainBridgeHandle.shaderPrograms()`, issue #5805). */
  programs?(): number;
}

/** Занято кучей JS, МБ. Отдаёт только Chromium (`performance.memory`); иначе `undefined`. */
export function usedHeapMb(perf: unknown = globalThis.performance): number | undefined {
  const used = (perf as { memory?: { usedJSHeapSize?: unknown } } | undefined)?.memory?.usedJSHeapSize;
  return typeof used === "number" && Number.isFinite(used) && used >= 0 ? used / 1e6 : undefined;
}

/** Закрыть окно коллектора и собрать команду `client_report`; `null` — кадров не было. */
export function buildClientReport(collector: RenderReportCollector, sources: ReportSources): ClientReportCmd | null {
  const stats = sources.uploadStats();
  return collector.take({
    nowMs: performance.now(),
    wallMs: Date.now(),
    uploads: {
      total: stats.totalUploads,
      late: stats.lateUploads,
      bytes: stats.bytes,
      worstFrameBytes: stats.worstFrameBytes
    },
    pingGapMaxMs: sources.takePingGapMaxMs(),
    xr: sources.xrSnapshot(),
    heapMb: usedHeapMb(),
    errorsTotal: sources.errorsTotal?.(),
    reconnects: sources.reconnects?.(),
    programs: sources.programs?.()
  });
}
