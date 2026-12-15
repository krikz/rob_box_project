// Размер кадра видеопотока по размеру панели в кадре (issue #5788): чистая логика выбора ширины.

import { describe, it, expect, vi } from "vitest";
import {
  MIN_PANEL_DISTANCE_M,
  PANEL_VIEW_INSET_XR_DEG,
  PANEL_VIEW_PERIOD_MS,
  PanelViewGate,
  STREAM_LOD_PERIOD_MS,
  STREAM_WIDTH_HYSTERESIS,
  STREAM_WIDTH_MARGIN,
  STREAM_WIDTH_STEPS,
  StreamWidthSelector,
  distanceToPanel,
  insetView,
  panelFootprintPx,
  parseStreamWidthOverride,
  pickStreamWidth,
  quadInView,
  viewTangentsFromProjection,
  type StreamPanelView,
  type ViewPoint,
  type ViewTangents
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

// ── Кадр не заливается, пока на панель не смотрят (issue #5797) ─────────────────────────────────────────────────

const DEG = Math.PI / 180;
const tanDeg = (degrees: number): number => Math.tan(degrees * DEG);

/** Матрица перспективы по столбцам, как у three.js `makePerspective`: края на ближней плоскости `near`. */
function perspective(left: number, right: number, top: number, bottom: number, near = 0.1, far = 100): number[] {
  const x = (2 * near) / (right - left);
  const y = (2 * near) / (top - bottom);
  const a = (right + left) / (right - left);
  const b = (top + bottom) / (top - bottom);
  const c = -(far + near) / (far - near);
  const d = (-2 * far * near) / (far - near);
  return [x, 0, 0, 0, 0, y, 0, 0, a, b, c, -1, 0, 0, d, 0];
}

// Quest 2 в WebXR, оба глаза вместе: по 52° в стороны, 46° вверх и 50° вниз.
const QUEST2_VIEW: ViewTangents = { left: tanDeg(52), right: tanDeg(52), top: tanDeg(46), bottom: tanDeg(50) };
const QUEST2_PROJECTION = perspective(-0.1 * tanDeg(52), 0.1 * tanDeg(52), 0.1 * tanDeg(46), -0.1 * tanDeg(50));

// Мостик (captain_bridge.ts): глаза оператора на 1,6 м в начале координат, экран-стена 4,8 × 2,7 м в 3,9 м впереди,
// потолочный экран 3,2 × 2,4 м лежит плашмя на 2,85 м прямо над оператором.
const EYE_Y = 1.6;
const WALL_CORNERS = [
  { x: -2.4, y: 0.15, z: -3.9 },
  { x: 2.4, y: 0.15, z: -3.9 },
  { x: 2.4, y: 2.85, z: -3.9 },
  { x: -2.4, y: 2.85, z: -3.9 }
];
const CEILING_CORNERS = [
  { x: -1.6, y: 2.85, z: 1.2 },
  { x: 1.6, y: 2.85, z: 1.2 },
  { x: 1.6, y: 2.85, z: -1.2 },
  { x: -1.6, y: 2.85, z: -1.2 }
];

/** Точки мира в осях головы: голова в месте оператора, повёрнута на `yawDeg` вправо и поднята на `pitchDeg`. */
function seenFromSeat(world: readonly ViewPoint[], yawDeg: number, pitchDeg: number): ViewPoint[] {
  const yaw = yawDeg * DEG;
  const pitch = pitchDeg * DEG;
  const forward = { x: Math.sin(yaw) * Math.cos(pitch), y: Math.sin(pitch), z: -Math.cos(yaw) * Math.cos(pitch) };
  const right = { x: Math.cos(yaw), y: 0, z: Math.sin(yaw) };
  const up = { x: -Math.sin(yaw) * Math.sin(pitch), y: Math.cos(pitch), z: Math.cos(yaw) * Math.sin(pitch) };
  return world.map((point) => {
    const rel = { x: point.x, y: point.y - EYE_Y, z: point.z };
    return {
      x: rel.x * right.x + rel.y * right.y + rel.z * right.z,
      y: rel.x * up.x + rel.y * up.y + rel.z * up.z,
      z: -(rel.x * forward.x + rel.y * forward.y + rel.z * forward.z)
    };
  });
}

/** Квадрат 1 × 1 м в 2 м перед глазами, сдвинутый вбок на угол `azimuthDeg` (центр). */
function squareAt(azimuthDeg: number): ViewPoint[] {
  const centerX = 2 * tanDeg(azimuthDeg);
  return [
    { x: centerX - 0.5, y: -0.5, z: -2 },
    { x: centerX + 0.5, y: -0.5, z: -2 },
    { x: centerX + 0.5, y: 0.5, z: -2 },
    { x: centerX - 0.5, y: 0.5, z: -2 }
  ];
}

describe("viewTangentsFromProjection", () => {
  it("reads a symmetric 90° projection as four unit tangents", () => {
    const view = viewTangentsFromProjection(perspective(-0.1, 0.1, 0.1, -0.1));
    expect(view).not.toBeNull();
    expect(view!.left).toBeCloseTo(1, 9);
    expect(view!.right).toBeCloseTo(1, 9);
    expect(view!.top).toBeCloseTo(1, 9);
    expect(view!.bottom).toBeCloseTo(1, 9);
  });

  it("keeps the four edges of an off-centre headset projection apart", () => {
    // Левый глаз Quest 2: 52° наружу (влево), 42° внутрь, 46° вверх, 50° вниз.
    const view = viewTangentsFromProjection(
      perspective(-0.1 * tanDeg(52), 0.1 * tanDeg(42), 0.1 * tanDeg(46), -0.1 * tanDeg(50))
    );
    expect(view!.left).toBeCloseTo(tanDeg(52), 9);
    expect(view!.right).toBeCloseTo(tanDeg(42), 9);
    expect(view!.top).toBeCloseTo(tanDeg(46), 9);
    expect(view!.bottom).toBeCloseTo(tanDeg(50), 9);
  });

  it("refuses a matrix that is not a perspective", () => {
    expect(viewTangentsFromProjection(new Array(16).fill(0))).toBeNull();
    expect(viewTangentsFromProjection(new Array(16).fill(Number.NaN))).toBeNull();
    const broken = perspective(-0.1, 0.1, 0.1, -0.1);
    broken[8] = 3; // центр проекции за краем кадра
    expect(viewTangentsFromProjection(broken)).toBeNull();
  });
});

describe("insetView", () => {
  it("takes the same angle off every edge", () => {
    const inner = insetView(QUEST2_VIEW, 10);
    expect(Math.atan(inner.left) / DEG).toBeCloseTo(42, 6);
    expect(Math.atan(inner.right) / DEG).toBeCloseTo(42, 6);
    expect(Math.atan(inner.top) / DEG).toBeCloseTo(36, 6);
    expect(Math.atan(inner.bottom) / DEG).toBeCloseTo(40, 6);
  });

  it("widens with a negative inset and never reaches a flat angle", () => {
    const wider = insetView(QUEST2_VIEW, -20);
    expect(Math.atan(wider.left) / DEG).toBeCloseTo(72, 6);
    expect(Math.atan(insetView(QUEST2_VIEW, -80).left) / DEG).toBeCloseTo(89, 6);
  });

  it("leaves a cone around the gaze axis whatever the inset", () => {
    const pinhole = insetView(QUEST2_VIEW, 80);
    expect(Math.atan(pinhole.top) / DEG).toBeCloseTo(5, 6);
    expect(quadInView(squareAt(0), pinhole)).toBe(true);
  });
});

describe("quadInView", () => {
  it("sees a panel straight ahead and not one behind the head", () => {
    expect(quadInView(squareAt(0), QUEST2_VIEW)).toBe(true);
    const behind = squareAt(0).map((point) => ({ ...point, z: 2 }));
    expect(quadInView(behind, QUEST2_VIEW)).toBe(false);
  });

  it("follows the edge of the view: a panel past it is out, a panel across it is in", () => {
    // Край поля зрения — 52°. Ближний к оси край квадрата: с центром на 70° — на 68°, с центром на 55° — на 50°.
    expect(quadInView(squareAt(70), QUEST2_VIEW)).toBe(false);
    expect(quadInView(squareAt(55), QUEST2_VIEW)).toBe(true);
    expect(quadInView(squareAt(-70), QUEST2_VIEW)).toBe(false);
    expect(quadInView(squareAt(-55), QUEST2_VIEW)).toBe(true);
  });

  it("sees a wall whose four corners are all outside the view", () => {
    const wall = [
      { x: -30, y: -30, z: -1 },
      { x: 30, y: -30, z: -1 },
      { x: 30, y: 30, z: -1 },
      { x: -30, y: 30, z: -1 }
    ];
    expect(quadInView(wall, QUEST2_VIEW)).toBe(true);
  });

  it("does not see a panel past the corner of the view although it crosses each edge line", () => {
    // В 2 м от глаз правый край поля зрения — x = 2,56 м, верхний — y = 2,07 м. Панель лежит наискось за углом:
    // левым концом она левее правого края (но выше верхнего), правым — ниже верхнего (но правее правого).
    const pastTheCorner = [
      { x: 2.1, y: 2.7, z: -2 },
      { x: 3.3, y: 1.5, z: -2 },
      { x: 3.7, y: 1.9, z: -2 },
      { x: 2.5, y: 3.1, z: -2 }
    ];
    expect(quadInView(pastTheCorner, QUEST2_VIEW)).toBe(false);
    // Та же панель, сдвинутая к углу на 30 см по обеим осям, в него заходит.
    const intoTheCorner = pastTheCorner.map((point) => ({ x: point.x - 0.3, y: point.y - 0.3, z: point.z }));
    expect(quadInView(intoTheCorner, QUEST2_VIEW)).toBe(true);
  });

  it("cuts exactly at the edge: a strip that enters the view sideways only above its top is out", () => {
    // Узкая полоса идёт из-за правого края вверх-влево. Левее правого края (x = 2,56 м) от неё остаётся кончик на
    // высоте 2,08–2,20 м — выше верхнего края (2,07 м). Отсечение «на глаз» оставило бы кусок и в поле зрения.
    const strip = [
      { x: 2.5, y: 2.1, z: -2 },
      { x: 4.5, y: 1.5, z: -2 },
      { x: 4.5, y: 1.6, z: -2 },
      { x: 2.5, y: 2.2, z: -2 }
    ];
    expect(quadInView(strip, QUEST2_VIEW)).toBe(false);
    // Опущенная на 10 см, она заходит в угол поля зрения.
    expect(quadInView(strip.map((point) => ({ ...point, y: point.y - 0.1 })), QUEST2_VIEW)).toBe(true);
  });

  it("does not see a panel lying in the plane of the eyes: edge-on there is nothing to show", () => {
    const edgeOn = [
      { x: -1, y: -1, z: 0 },
      { x: 1, y: -1, z: 0 },
      { x: 1, y: 1, z: 0 },
      { x: -1, y: 1, z: 0 }
    ];
    expect(quadInView(edgeOn, QUEST2_VIEW)).toBe(false);
  });

  it("does not see a panel that is in front only below the view", () => {
    const floorTile = [
      { x: -0.5, y: -1.6, z: -0.2 },
      { x: 0.5, y: -1.6, z: -0.2 },
      { x: 0.5, y: -1.6, z: -0.9 },
      { x: -0.5, y: -1.6, z: -0.9 }
    ];
    // Ближний край плитки — на 83° ниже взгляда, дальний — на 61°: всё ниже края в 50°.
    expect(quadInView(floorTile, QUEST2_VIEW)).toBe(false);
  });

  describe("the bridge as the operator sees it from the seat", () => {
    const headsetView = insetView(QUEST2_VIEW, PANEL_VIEW_INSET_XR_DEG);

    it("looking ahead: the wall screen is in view, the ceiling screen is not", () => {
      expect(quadInView(seenFromSeat(WALL_CORNERS, 0, 0), headsetView)).toBe(true);
      expect(quadInView(seenFromSeat(CEILING_CORNERS, 0, 0), headsetView)).toBe(false);
    });

    it("without the inset the ceiling screen never leaves the view: its front edge is at the rim of the lens", () => {
      // Передний край потолочного экрана — 46,2° над горизонтом, край линзы — 46°: на грани. С запасом в градус — на виду.
      expect(quadInView(seenFromSeat(CEILING_CORNERS, 0, 0), insetView(QUEST2_VIEW, -1))).toBe(true);
    });

    it("head up by 15°: the ceiling screen comes into view", () => {
      expect(quadInView(seenFromSeat(CEILING_CORNERS, 0, 15), headsetView)).toBe(true);
      expect(quadInView(seenFromSeat(CEILING_CORNERS, 0, 5), headsetView)).toBe(false);
    });

    it("head turned to a wing: the wall screen leaves the view and comes back", () => {
      expect(quadInView(seenFromSeat(WALL_CORNERS, 90, 0), headsetView)).toBe(false);
      expect(quadInView(seenFromSeat(WALL_CORNERS, 60, 0), headsetView)).toBe(true);
      expect(quadInView(seenFromSeat(WALL_CORNERS, -90, 0), headsetView)).toBe(false);
    });

    it("looking straight up: the ceiling screen is in view although it surrounds the gaze axis", () => {
      expect(quadInView(seenFromSeat(CEILING_CORNERS, 0, 89), headsetView)).toBe(true);
    });
  });
});

describe("PanelViewGate", () => {
  function panel(corners: ViewPoint[]) {
    return { corners, setInView: vi.fn<(inView: boolean) => void>() };
  }

  it("tells every panel whether it is in view", () => {
    const gate = new PanelViewGate();
    const ahead = panel(squareAt(0));
    const aside = panel(squareAt(75));
    gate.update(0, QUEST2_PROJECTION, 0, [ahead, aside]);
    expect(ahead.setInView).toHaveBeenCalledExactlyOnceWith(true);
    expect(aside.setInView).toHaveBeenCalledExactlyOnceWith(false);
  });

  it("narrows the view by the inset it is given", () => {
    // Квадрат с центром на 53,5°: ближний к оси край на 48° — внутри поля 52°, но за суженным до 42°.
    const nearTheRim = squareAt(53.5);
    const full = panel(nearTheRim);
    const narrowed = panel(nearTheRim);
    new PanelViewGate().update(0, QUEST2_PROJECTION, 0, [full]);
    new PanelViewGate().update(0, QUEST2_PROJECTION, PANEL_VIEW_INSET_XR_DEG, [narrowed]);
    expect(full.setInView).toHaveBeenCalledWith(true);
    expect(narrowed.setInView).toHaveBeenCalledWith(false);
  });

  it("checks no more often than its period", () => {
    const gate = new PanelViewGate();
    const ahead = panel(squareAt(0));
    expect(gate.due(1000)).toBe(true);
    gate.update(1000, QUEST2_PROJECTION, 0, [ahead]);
    expect(gate.due(1000 + PANEL_VIEW_PERIOD_MS - 1)).toBe(false);
    gate.update(1000 + PANEL_VIEW_PERIOD_MS - 1, QUEST2_PROJECTION, 0, [ahead]);
    expect(ahead.setInView).toHaveBeenCalledTimes(1);
    expect(gate.due(1000 + PANEL_VIEW_PERIOD_MS)).toBe(true);
    gate.update(1000 + PANEL_VIEW_PERIOD_MS, QUEST2_PROJECTION, 0, [ahead]);
    expect(ahead.setInView).toHaveBeenCalledTimes(2);
  });

  it("leaves the panels alone without a projection: better a wasted upload than a frozen screen", () => {
    const gate = new PanelViewGate();
    const aside = panel(squareAt(75));
    gate.update(0, new Array(16).fill(0), PANEL_VIEW_INSET_XR_DEG, [aside]);
    expect(aside.setInView).not.toHaveBeenCalled();
    // Период при этом отсчитан: следующая попытка — через период, а не в каждом кадре.
    expect(gate.due(1)).toBe(false);
  });
});
