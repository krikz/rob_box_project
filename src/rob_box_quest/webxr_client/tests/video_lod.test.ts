// Размер кадра видеопотока по размеру панели в кадре (issue #5788): чистая логика выбора ширины.

import { describe, it, expect, vi } from "vitest";
import {
  MIN_PANEL_DISTANCE_M,
  STREAM_LOD_PERIOD_MS,
  STREAM_WIDTH_HYSTERESIS,
  STREAM_WIDTH_MARGIN,
  STREAM_WIDTH_STEPS,
  StreamWidthSelector,
  distanceToPanel,
  panelFootprintPx,
  parseStreamWidthOverride,
  pickStreamWidth,
  type StreamPanelView
} from "../src/scene/video_lod";

// Quest 2 в WebXR: буфер 1440 точек на глаз, поле ≈94° (52° наружу, 42° внутрь) — фокус ≈660 точек.
const QUEST2_FOCAL_PX = (1440 / 2) * (2 / (Math.tan((52 * Math.PI) / 180) + Math.tan((42 * Math.PI) / 180)));
// Экран-стена мостика: 4,8 м шириной в 3,9 м от места оператора (captain_bridge.ts MAIN_SCREEN_*).
const WALL_WIDTH_M = 4.8;
const SEAT_DISTANCE_M = 3.9;

describe("panelFootprintPx", () => {
  it("is focal · width / distance", () => {
    expect(panelFootprintPx(4.8, 3.9, 650)).toBeCloseTo(800, 6);
    expect(panelFootprintPx(4.8, 1.95, 650)).toBeCloseTo(1600, 6);
  });

  it("the wall screen takes about 800 px of a Quest 2 eye buffer from the operator seat", () => {
    const footprint = panelFootprintPx(WALL_WIDTH_M, SEAT_DISTANCE_M, QUEST2_FOCAL_PX);
    expect(footprint).toBeGreaterThan(780);
    expect(footprint).toBeLessThan(840);
  });

  it("does not blow up when the head is in the panel", () => {
    expect(panelFootprintPx(1, 0, 600)).toBeCloseTo(600 / MIN_PANEL_DISTANCE_M, 6);
    expect(panelFootprintPx(1, -5, 600)).toBeCloseTo(600 / MIN_PANEL_DISTANCE_M, 6);
  });

  it("is zero without a panel, a projection or a distance", () => {
    expect(panelFootprintPx(0, 3, 600)).toBe(0);
    expect(panelFootprintPx(4.8, 3, 0)).toBe(0);
    expect(panelFootprintPx(4.8, Number.NaN, 600)).toBe(0);
  });
});

describe("distanceToPanel", () => {
  it("in front of the panel it is the distance to its plane", () => {
    expect(distanceToPanel({ x: 0, y: 0, z: 3.9 }, 4.8, 2.7)).toBeCloseTo(3.9, 9);
    expect(distanceToPanel({ x: 2.0, y: -1.0, z: -3.9 }, 4.8, 2.7)).toBeCloseTo(3.9, 9);
  });

  it("beside the panel it is the distance to the nearest edge or corner", () => {
    // 3 м правее правого края, в плоскости панели.
    expect(distanceToPanel({ x: 5.4, y: 0, z: 0 }, 4.8, 2.7)).toBeCloseTo(3.0, 9);
    // За правым верхним углом: 3 по X, 4 по Y от угла.
    expect(distanceToPanel({ x: 2.4 + 3, y: 1.35 + 4, z: 0 }, 4.8, 2.7)).toBeCloseTo(5.0, 9);
  });
});

describe("pickStreamWidth", () => {
  it("first choice is the smallest step that covers the footprint with the margin", () => {
    expect(pickStreamWidth(800 / STREAM_WIDTH_MARGIN)).toBe(800);
    expect(pickStreamWidth(801 / STREAM_WIDTH_MARGIN)).toBe(960);
    expect(pickStreamWidth(100)).toBe(STREAM_WIDTH_STEPS[0]);
    expect(pickStreamWidth(0)).toBe(STREAM_WIDTH_STEPS[0]);
  });

  it("the operator seat lands on 800, close to the screen — on the full frame", () => {
    const seat = panelFootprintPx(WALL_WIDTH_M, SEAT_DISTANCE_M, QUEST2_FOCAL_PX);
    expect(pickStreamWidth(seat)).toBe(800);
    // Оператор подошёл на 1,2 м (как в записи мостика «экран крупно»).
    const close = panelFootprintPx(WALL_WIDTH_M, SEAT_DISTANCE_M - 1.2, QUEST2_FOCAL_PX);
    expect(pickStreamWidth(close)).toBe(1280);
    // Вплотную: нужно больше самой широкой ступени — кадр как есть.
    const nose = panelFootprintPx(WALL_WIDTH_M, 1.0, QUEST2_FOCAL_PX);
    expect(pickStreamWidth(nose)).toBeNull();
  });

  it("goes up only when the need exceeds the current step by the hysteresis", () => {
    const need = (px: number): number => px / STREAM_WIDTH_MARGIN;
    expect(pickStreamWidth(need(800 * (1 + STREAM_WIDTH_HYSTERESIS) - 1), 800)).toBe(800);
    expect(pickStreamWidth(need(800 * (1 + STREAM_WIDTH_HYSTERESIS) + 1), 800)).toBe(960);
    // С запасом перешагнули через ступень — сразу на нужную.
    expect(pickStreamWidth(need(1200), 800)).toBe(1280);
    expect(pickStreamWidth(need(2000), 800)).toBeNull();
  });

  it("goes down as soon as a lower step is enough", () => {
    const need = (px: number): number => px / STREAM_WIDTH_MARGIN;
    expect(pickStreamWidth(need(801), 960)).toBe(960);
    expect(pickStreamWidth(need(800), 960)).toBe(800);
    expect(pickStreamWidth(need(300), 1280)).toBe(320);
    expect(pickStreamWidth(need(900), null)).toBe(960);
  });

  it("does not flap when the head sways at a step boundary", () => {
    let width: number | null | undefined;
    const changes: Array<number | null> = [];
    // Нужная ширина качается ±3 % вокруг границы ступени 800.
    for (let i = 0; i < 40; i += 1) {
      const need = 800 * (1 + 0.03 * Math.sin(i));
      const next = pickStreamWidth(need / STREAM_WIDTH_MARGIN, width);
      if (next !== width) changes.push(next);
      width = next;
    }
    expect(changes.length).toBeLessThanOrEqual(2);
  });

  it("keeps the full frame until a step is enough", () => {
    const need = (px: number): number => px / STREAM_WIDTH_MARGIN;
    expect(pickStreamWidth(need(1281), null)).toBeNull();
    expect(pickStreamWidth(need(1280), null)).toBe(1280);
  });
});

describe("StreamWidthSelector", () => {
  const panel = (topic: string, distanceM: number, widthM = WALL_WIDTH_M): StreamPanelView => ({ topic, widthM, distanceM });

  it("reports the first choice and then only changes", () => {
    const onChange = vi.fn();
    const selector = new StreamWidthSelector(onChange);
    selector.update(0, QUEST2_FOCAL_PX, [panel("camera_rear", SEAT_DISTANCE_M)]);
    expect(onChange.mock.calls).toEqual([["camera_rear", 800]]);

    selector.update(STREAM_LOD_PERIOD_MS, QUEST2_FOCAL_PX, [panel("camera_rear", SEAT_DISTANCE_M)]);
    expect(onChange).toHaveBeenCalledTimes(1);

    selector.update(2 * STREAM_LOD_PERIOD_MS, QUEST2_FOCAL_PX, [panel("camera_rear", SEAT_DISTANCE_M - 1.2)]);
    expect(onChange.mock.calls[1]).toEqual(["camera_rear", 1280]);
    expect(selector.widthFor("camera_rear")).toBe(1280);
  });

  it("recalculates no more often than the period", () => {
    const onChange = vi.fn();
    const selector = new StreamWidthSelector(onChange);
    selector.update(1000, QUEST2_FOCAL_PX, [panel("camera_rear", SEAT_DISTANCE_M)]);
    expect(selector.due(1000 + STREAM_LOD_PERIOD_MS - 1)).toBe(false);
    selector.update(1000 + STREAM_LOD_PERIOD_MS - 1, QUEST2_FOCAL_PX, [panel("camera_rear", 1.0)]);
    expect(onChange).toHaveBeenCalledTimes(1);
    expect(selector.due(1000 + STREAM_LOD_PERIOD_MS)).toBe(true);
    selector.update(1000 + STREAM_LOD_PERIOD_MS, QUEST2_FOCAL_PX, [panel("camera_rear", 1.0)]);
    expect(onChange).toHaveBeenCalledTimes(2);
  });

  it("takes the largest panel of a topic and keeps topics apart", () => {
    const onChange = vi.fn();
    const selector = new StreamWidthSelector(onChange);
    // Маленькая дальняя панель той же темы стоит и до, и после экрана-стены: порядок панелей не важен.
    selector.update(0, QUEST2_FOCAL_PX, [
      panel("camera_rear", 8.0, 1.6),
      panel("camera_rear", SEAT_DISTANCE_M),
      panel("camera_rear", 9.0, 1.2),
      panel("camera_ceiling", 4.2, 1.6)
    ]);
    expect(new Map(onChange.mock.calls as Array<[string, number | null]>)).toEqual(
      new Map([
        ["camera_rear", 800],
        ["camera_ceiling", 320]
      ])
    );
  });

  it("forgets a topic whose panel is gone and chooses anew when it returns", () => {
    const onChange = vi.fn();
    const selector = new StreamWidthSelector(onChange);
    selector.update(0, QUEST2_FOCAL_PX, [panel("camera_rear", SEAT_DISTANCE_M), panel("camera_ceiling", 4.2, 1.6)]);
    selector.update(STREAM_LOD_PERIOD_MS, QUEST2_FOCAL_PX, [panel("camera_rear", SEAT_DISTANCE_M)]);
    expect(selector.widthFor("camera_ceiling")).toBeUndefined();
    onChange.mockClear();
    selector.update(2 * STREAM_LOD_PERIOD_MS, QUEST2_FOCAL_PX, [
      panel("camera_rear", SEAT_DISTANCE_M),
      panel("camera_ceiling", 4.2, 1.6)
    ]);
    expect(onChange.mock.calls).toEqual([["camera_ceiling", 320]]);
  });

  it("leaves the choice alone while there is no projection", () => {
    const onChange = vi.fn();
    const selector = new StreamWidthSelector(onChange);
    selector.update(0, 0, [panel("camera_rear", SEAT_DISTANCE_M)]);
    selector.update(STREAM_LOD_PERIOD_MS, Number.NaN, [panel("camera_rear", SEAT_DISTANCE_M)]);
    expect(onChange).not.toHaveBeenCalled();
  });

  it("a fixed width from the address replaces the calculation", () => {
    const onChange = vi.fn();
    const selector = new StreamWidthSelector(onChange, { mode: "fixed", width: 640 });
    selector.update(0, QUEST2_FOCAL_PX, [panel("camera_rear", 1.0), panel("camera_ceiling", 9.0, 1.6)]);
    selector.update(STREAM_LOD_PERIOD_MS, QUEST2_FOCAL_PX, [panel("camera_rear", 9.0), panel("camera_ceiling", 1.0, 1.6)]);
    expect(onChange.mock.calls).toEqual([
      ["camera_rear", 640],
      ["camera_ceiling", 640]
    ]);

    const full = vi.fn();
    new StreamWidthSelector(full, { mode: "fixed", width: null }).update(0, 0, [panel("camera_rear", 9.0)]);
    expect(full.mock.calls).toEqual([["camera_rear", null]]);
  });
});

describe("parseStreamWidthOverride", () => {
  it("no parameter or garbage — calculate", () => {
    for (const search of ["", "?sim=1", "?cam_w=", "?cam_w=wide", "?cam_w=-640", "?cam_w=6e2", "?cam_w=100", "?cam_w=99999"]) {
      expect(parseStreamWidthOverride(search)).toEqual({ mode: "auto" });
    }
  });

  it("a number pins the width, full means the frame as is", () => {
    expect(parseStreamWidthOverride("?cam_w=640")).toEqual({ mode: "fixed", width: 640 });
    expect(parseStreamWidthOverride("?sim=1&cam_w=1280")).toEqual({ mode: "fixed", width: 1280 });
    expect(parseStreamWidthOverride("?cam_w=full")).toEqual({ mode: "fixed", width: null });
  });
});
