// Сводка клиента об отрисовке и связи (issues #5539, #5579): коллектор
// `RenderReportCollector` и сборка команды `client_report`.
//
// Сценарии:
//   - ровные кадры 72 Гц: медиана, процентили, длинных кадров нет;
//   - пропущенные кадры считаются длинными — по частоте дисплея, а вне VR по медиане;
//   - заливки текстур идут разницей за окно, а не нарастающим итогом;
//   - окно без кадров отчёта не даёт; после отчёта окно начинается заново;
//   - необязательные поля появляются только когда клиент их знает.

import { describe, it, expect } from "vitest";
import {
  buildClientReport,
  LONG_FRAME_FACTOR,
  MAX_SAMPLES,
  percentile,
  RenderReportCollector,
  usedHeapMb,
  type ReportInputs
} from "../src/diag/render_report";

const PERIOD_72_HZ_MS = 1000 / 72;

function inputs(overrides: Partial<ReportInputs> = {}): ReportInputs {
  return {
    nowMs: 10_000,
    wallMs: 1_797_000_000_000,
    uploads: { total: 0, late: 0, bytes: 0, worstFrameBytes: 0 },
    pingGapMaxMs: 0,
    xr: { active: false },
    ...overrides
  };
}

/** Кадры с шагом `periodMs`, начиная с нуля; отрисовка каждого — `renderMs`. */
function feedFrames(collector: RenderReportCollector, count: number, periodMs: number, renderMs = 4): number {
  let now = 0;
  for (let index = 0; index < count; index += 1) {
    collector.noteFrame(now, renderMs);
    now += periodMs;
  }
  return now - periodMs;
}

describe("percentile", () => {
  it("returns 0 for an empty sample", () => {
    expect(percentile([], 0.5)).toBe(0);
  });

  it("takes the nearest rank of a sorted sample", () => {
    const sample = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10];
    expect(percentile(sample, 0.5)).toBe(5);
    expect(percentile(sample, 0.95)).toBe(10);
    expect(percentile(sample, 1)).toBe(10);
    expect(percentile(sample, 0)).toBe(1);
  });
});

describe("RenderReportCollector", () => {
  it("summarises an even 72 Hz window", () => {
    const collector = new RenderReportCollector();
    const lastFrameMs = feedFrames(collector, 720, PERIOD_72_HZ_MS, 4.26);
    const report = collector.take(inputs({ nowMs: lastFrameMs, xr: { active: true, frameRateHz: 72 } }));
    expect(report).not.toBeNull();
    expect(report?.cmd).toBe("client_report");
    expect(report?.xr).toBe(true);
    expect(report?.frames).toBe(720);
    expect(report?.window_ms).toBe(Math.round(lastFrameMs));
    expect(report?.frame_p50_ms).toBe(13.9);
    expect(report?.frame_max_ms).toBe(13.9);
    expect(report?.long_frames).toBe(0);
    expect(report?.stray_frames).toBe(0);
    expect(report?.render_p50_ms).toBe(4.3);
    expect(report?.xr_rate_hz).toBe(72);
  });

  it("counts render calls outside an XR frame apart from the frames", () => {
    const collector = new RenderReportCollector();
    let now = 0;
    for (let index = 0; index < 50; index += 1) {
      collector.noteFrame(now, 4);
      // Второй цикл (оконный) зовёт отрисовку между кадрами XR.
      collector.noteFrame(now + 3.5, 40, true);
      now += PERIOD_72_HZ_MS;
    }
    const report = collector.take(inputs({ nowMs: now, xr: { active: true, frameRateHz: 72 } }));
    expect(report?.frames).toBe(50);
    expect(report?.stray_frames).toBe(50);
    // Промежутки и время отрисовки считаются только по кадрам XR.
    expect(report?.frame_p50_ms).toBe(13.9);
    expect(report?.long_frames).toBe(0);
    expect(report?.render_max_ms).toBe(4);
  });

  it("still reports a window in which only stray calls happened", () => {
    const collector = new RenderReportCollector();
    for (const at of [100, 117, 134]) collector.noteFrame(at, 2, true);
    const report = collector.take(inputs({ nowMs: 1_100, xr: { active: true } }));
    expect(report?.frames).toBe(0);
    expect(report?.stray_frames).toBe(3);
    expect(report?.frame_p50_ms).toBe(0);
    expect(collector.take(inputs({ nowMs: 2_000 }))).toBeNull();
  });

  it("counts frames later than one and a half display periods as long", () => {
    const collector = new RenderReportCollector();
    let now = 0;
    // 101 кадр — 100 промежутков; после каждого десятого кадра один пропущен:
    // следующий приходит через два периода.
    for (let index = 0; index <= 100; index += 1) {
      collector.noteFrame(now, 4);
      now += index % 10 === 9 ? 2 * PERIOD_72_HZ_MS : PERIOD_72_HZ_MS;
    }
    const report = collector.take(inputs({ nowMs: now, xr: { active: true, frameRateHz: 72 } }));
    expect(report?.long_frames).toBe(10);
    expect(report?.frame_max_ms).toBe(27.8);
    expect(2 * PERIOD_72_HZ_MS).toBeGreaterThan(LONG_FRAME_FACTOR * PERIOD_72_HZ_MS);
  });

  it("falls back to the median interval when the display rate is unknown", () => {
    const collector = new RenderReportCollector();
    let now = 0;
    for (let index = 0; index < 60; index += 1) {
      collector.noteFrame(now, 2);
      now += index === 30 ? 50 : 16;
    }
    const report = collector.take(inputs({ nowMs: now }));
    expect(report?.xr).toBe(false);
    expect(report?.frame_p50_ms).toBe(16);
    expect(report?.long_frames).toBe(1);
    expect(report?.xr_rate_hz).toBeUndefined();
  });

  it("reports texture uploads as the difference over the window", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, 16);
    const first = collector.take(
      inputs({ uploads: { total: 100, late: 2, bytes: 5_000_000, worstFrameBytes: 3_686_400 } })
    );
    expect(first?.uploads).toBe(100);
    expect(first?.late_uploads).toBe(2);
    expect(first?.upload_bytes).toBe(5_000_000);
    expect(first?.worst_upload_bytes).toBe(3_686_400);

    feedFrames(collector, 10, 16);
    const second = collector.take(
      inputs({ nowMs: 20_000, uploads: { total: 130, late: 2, bytes: 6_500_000, worstFrameBytes: 3_686_400 } })
    );
    expect(second?.uploads).toBe(30);
    expect(second?.late_uploads).toBe(0);
    expect(second?.upload_bytes).toBe(1_500_000);
  });

  it("takes the counters as they are when the bridge was rebuilt and they started over", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 5, 16);
    collector.take(inputs({ uploads: { total: 500, late: 0, bytes: 9_000_000, worstFrameBytes: 100 } }));
    feedFrames(collector, 5, 16);
    const report = collector.take(inputs({ uploads: { total: 7, late: 1, bytes: 40_000, worstFrameBytes: 100 } }));
    expect(report?.uploads).toBe(7);
    expect(report?.late_uploads).toBe(1);
    expect(report?.upload_bytes).toBe(40_000);
  });

  it("gives no report for a window without frames and starts the next window there", () => {
    const collector = new RenderReportCollector();
    expect(collector.take(inputs({ nowMs: 1_000 }))).toBeNull();
    collector.noteFrame(1_500, 3);
    collector.noteFrame(1_516, 3);
    const report = collector.take(inputs({ nowMs: 2_000 }));
    expect(report?.frames).toBe(2);
    // Окно считается от прошлого закрытия (1000), а не от первого кадра.
    expect(report?.window_ms).toBe(1_000);
    expect(collector.take(inputs({ nowMs: 3_000 }))).toBeNull();
  });

  it("carries the ping timer pause and the round trip of the window", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, 16);
    for (const rtt of [4, 5, 6, 40]) collector.noteRtt(rtt);
    const report = collector.take(inputs({ pingGapMaxMs: 712.44 }));
    expect(report?.ping_gap_max_ms).toBe(712.4);
    expect(report?.rtt_p50_ms).toBe(5);
    expect(report?.rtt_max_ms).toBe(40);

    feedFrames(collector, 10, 16);
    const next = collector.take(inputs({ nowMs: 20_000 }));
    expect(next?.rtt_p50_ms).toBeUndefined();
    expect(next?.rtt_max_ms).toBeUndefined();
  });

  it("adds XR and heap fields only when the client knows them", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    const bare = collector.take(inputs());
    expect(bare).not.toHaveProperty("foveation");
    expect(bare).not.toHaveProperty("fb_width");
    expect(bare).not.toHaveProperty("visibility");
    expect(bare).not.toHaveProperty("heap_mb");

    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    const full = collector.take(
      inputs({
        xr: { active: true, frameRateHz: 90, foveation: 1, fbWidth: 3616, fbHeight: 1920, visibility: "visible" },
        heapMb: 143.26
      })
    );
    expect(full?.foveation).toBe(1);
    expect(full?.fb_width).toBe(3616);
    expect(full?.fb_height).toBe(1920);
    expect(full?.visibility).toBe("visible");
    expect(full?.heap_mb).toBe(143.3);
  });

  it("keeps the frame count exact when a long window overflows the sample buffer", () => {
    const collector = new RenderReportCollector();
    const frames = MAX_SAMPLES + 500;
    feedFrames(collector, frames, 8);
    const report = collector.take(inputs({ nowMs: frames * 8 }));
    expect(report?.frames).toBe(frames);
    expect(report?.frame_p50_ms).toBe(8);
  });

  it("ignores frames and round trips that are not numbers", () => {
    const collector = new RenderReportCollector();
    collector.noteFrame(Number.NaN, 3);
    collector.noteRtt(Number.NaN);
    collector.noteRtt(-1);
    expect(collector.take(inputs())).toBeNull();
  });
});

describe("usedHeapMb", () => {
  it("reads the Chromium heap size in megabytes", () => {
    expect(usedHeapMb({ memory: { usedJSHeapSize: 150_000_000 } })).toBe(150);
  });

  it("is undefined where the browser gives no heap size", () => {
    expect(usedHeapMb({})).toBeUndefined();
    expect(usedHeapMb(undefined)).toBeUndefined();
    expect(usedHeapMb({ memory: { usedJSHeapSize: "many" } })).toBeUndefined();
  });
});

describe("buildClientReport", () => {
  it("reads the bridge counters, the XR session and the ping timer pause once per report", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 20, 16);
    let pingReads = 0;
    const report = buildClientReport(collector, {
      uploadStats: () => ({ totalUploads: 12, lateUploads: 0, bytes: 2_400_000, worstFrameBytes: 921_600 }),
      xrSnapshot: () => ({ active: true, frameRateHz: 72, visibility: "visible-blurred" }),
      takePingGapMaxMs: () => {
        pingReads += 1;
        return 230;
      }
    });
    expect(pingReads).toBe(1);
    expect(report?.uploads).toBe(12);
    expect(report?.late_uploads).toBe(0);
    expect(report?.upload_bytes).toBe(2_400_000);
    expect(report?.worst_upload_bytes).toBe(921_600);
    expect(report?.ping_gap_max_ms).toBe(230);
    expect(report?.xr).toBe(true);
    expect(report?.visibility).toBe("visible-blurred");
    expect(typeof report?.ts_ms).toBe("number");
  });
});

describe("page errors and re-entries in the report (issue #5672)", () => {
  it("reports the errors of the window, not the running total", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    const first = collector.take(inputs({ errorsTotal: 3, reconnects: 0 }));
    expect(first?.errors).toBe(3);
    expect(first?.reconnects).toBe(0);

    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    const second = collector.take(inputs({ nowMs: 20_000, errorsTotal: 3, reconnects: 2 }));

    expect(second?.errors).toBe(0);
    expect(second?.reconnects).toBe(2);
  });

  it("errors of a window without frames wait for the next report", () => {
    // Шлем снят: кадров нет, сводки нет — ошибки этого времени не должны пропасть из счёта.
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    collector.take(inputs({ errorsTotal: 1 }));

    expect(collector.take(inputs({ nowMs: 20_000, errorsTotal: 5 }))).toBeNull();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    const report = collector.take(inputs({ nowMs: 30_000, errorsTotal: 6 }));

    expect(report?.errors).toBe(5);
  });

  it("a client that does not count them sends neither field", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);

    const report = collector.take(inputs());

    expect(report).not.toBeNull();
    expect(report).not.toHaveProperty("errors");
    expect(report).not.toHaveProperty("reconnects");
  });

  it("buildClientReport takes both from the sources", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);

    const report = buildClientReport(collector, {
      uploadStats: () => ({ totalUploads: 0, lateUploads: 0, bytes: 0, worstFrameBytes: 0 }),
      xrSnapshot: () => ({ active: false }),
      takePingGapMaxMs: () => 0,
      errorsTotal: () => 4,
      reconnects: () => 1
    });

    expect(report?.errors).toBe(4);
    expect(report?.reconnects).toBe(1);
  });
});

describe("shader programs in the report (issue #5805)", () => {
  it("reports the count as it is, not the growth: neighbouring reports show the window where it grew", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    expect(collector.take(inputs({ programs: 24 }))?.programs).toBe(24);

    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    expect(collector.take(inputs({ nowMs: 20_000, programs: 24 }))?.programs).toBe(24);

    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    expect(collector.take(inputs({ nowMs: 30_000, programs: 26 }))?.programs).toBe(26);
  });

  it("a renderer that does not say sends no field; a broken number is not sent either", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    expect(collector.take(inputs())).not.toHaveProperty("programs");

    feedFrames(collector, 10, PERIOD_72_HZ_MS);
    expect(collector.take(inputs({ nowMs: 20_000, programs: Number.NaN }))).not.toHaveProperty("programs");
  });

  it("buildClientReport takes it from the sources", () => {
    const collector = new RenderReportCollector();
    feedFrames(collector, 10, PERIOD_72_HZ_MS);

    const report = buildClientReport(collector, {
      uploadStats: () => ({ totalUploads: 0, lateUploads: 0, bytes: 0, worstFrameBytes: 0 }),
      xrSnapshot: () => ({ active: false }),
      takePingGapMaxMs: () => 0,
      programs: () => 24
    });

    expect(report?.programs).toBe(24);
  });
});
