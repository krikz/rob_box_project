// Где стоят таблички точек навигации (issue #5698): чистая геометрия.

import { describe, it, expect } from "vitest";
import {
  FOOT_MAX_DISTANCE_M,
  LABEL_BASE_HEIGHT_M,
  LABEL_GAP_DEG,
  LABEL_HEIGHT_DEG,
  LABEL_MAX_ELEVATION_DEG,
  LABEL_MIN_DISTANCE_M,
  OPERATOR_EYE_M,
  STEM_WIDTH_DEG,
  hiddenBehind,
  placeLabels,
  type LabelPlacement
} from "../src/nav/waypoint_labels";
import { tarsWingFloorSegments, tarsWingSectorDeg } from "../src/scene/tars_wing_geometry";
import { MAIN_SCREEN_CENTER, MAIN_SCREEN_SIZE } from "../src/scene/captain_bridge";
import { EYE_HEIGHT_M } from "../src/scene/captain_bridge";

const RAD = Math.PI / 180;

/** Угловой размер таблички по высоте, как её видит оператор, градусы. */
const seenHeightDeg = (label: LabelPlacement): number => {
  const top = Math.atan2(label.y + label.height / 2 - OPERATOR_EYE_M, label.distance);
  const bottom = Math.atan2(label.y - label.height / 2 - OPERATOR_EYE_M, label.distance);
  return (top - bottom) / RAD;
};

describe("таблички точек: размер и поворот", () => {
  it("глаза оператора — там же, где их держит мостик", () => {
    expect(OPERATOR_EYE_M).toBe(EYE_HEIGHT_M);
  });

  it("табличка одного углового размера и в трёх метрах, и в тридцати", () => {
    const [near, far] = placeLabels([
      { x: 0, z: -3, aspect: 4 },
      { x: 20, z: -22, aspect: 4 }
    ]);
    expect(seenHeightDeg(near)).toBeCloseTo(LABEL_HEIGHT_DEG, 0);
    expect(seenHeightDeg(far)).toBeCloseTo(LABEL_HEIGHT_DEG, 0);
    expect(far.height / near.height).toBeCloseTo(far.distance / near.distance, 6);
    expect(far.width).toBeCloseTo(far.height * 4, 9);
  });

  it("табличка стоит лицом к оператору: «вправо» перпендикулярно взгляду на неё", () => {
    for (const point of [{ x: 0, z: -5 }, { x: 4, z: -3 }, { x: -6, z: 2 }, { x: 0, z: 7 }]) {
      const [label] = placeLabels([{ ...point, aspect: 3 }]);
      expect(label.rightX * point.x + label.rightZ * point.z).toBeCloseTo(0, 9);
      expect(Math.hypot(label.rightX, label.rightZ)).toBeCloseTo(1, 9);
    }
    // Впереди (−Z) «вправо» — это +X: текст читается слева направо.
    const [front] = placeLabels([{ x: 0, z: -5, aspect: 3 }]);
    expect(front.rightX).toBeCloseTo(1, 9);
  });

  it("одинокая табличка стоит на своей высоте над точкой", () => {
    const [label] = placeLabels([{ x: 3, z: -4, aspect: 3 }]);
    expect(label.visible).toBe(true);
    expect(label.x).toBe(3);
    expect(label.z).toBe(-4);
    expect(label.y).toBeCloseTo(LABEL_BASE_HEIGHT_M, 9);
    expect(label.distance).toBeCloseTo(5, 9);
  });

  it("стойка — не линия в пиксель: её ширина растёт с расстоянием", () => {
    const [near, far] = placeLabels([
      { x: 0, z: -2, aspect: 3 },
      { x: 0, z: 30, aspect: 3 }
    ]);
    expect(far.stemWidth).toBeCloseTo(30 * Math.tan(STEM_WIDTH_DEG * RAD), 9);
    expect(near.stemWidth).toBeGreaterThanOrEqual(0.012);
    expect(far.stemWidth).toBeGreaterThan(near.stemWidth);
  });

  it("кружок у основания — только вблизи: вдали под скользящим углом он мерцает", () => {
    const [near, far] = placeLabels([
      { x: 0, z: -(FOOT_MAX_DISTANCE_M - 1), aspect: 3 },
      { x: 0, z: FOOT_MAX_DISTANCE_M + 1, aspect: 3 }
    ]);
    expect(near.foot).toBe(true);
    expect(far.foot).toBe(false);
  });

  it("точка под ногами оператора — без таблички", () => {
    const [under, beside] = placeLabels([
      { x: 0.1, z: -0.1, aspect: 3 },
      { x: LABEL_MIN_DISTANCE_M + 0.5, z: 0, aspect: 3 }
    ]);
    expect(under.visible).toBe(false);
    expect(beside.visible).toBe(true);
  });
});

describe("таблички точек: не закрывают друг друга", () => {
  const overlap = (a: LabelPlacement, b: LabelPlacement, aspectA: number, aspectB: number): boolean => {
    const height = LABEL_HEIGHT_DEG * RAD;
    const azimuth = Math.abs(Math.atan2(Math.sin(a.azimuth - b.azimuth), Math.cos(a.azimuth - b.azimuth)));
    const tolerance = 1e-9;
    return (
      azimuth < (height * (aspectA + aspectB)) / 2 - tolerance && Math.abs(a.elevation - b.elevation) < height - tolerance
    );
  };

  it("точки вдоль коридора: ближняя на своей высоте, дальние поднимаются ступенями", () => {
    const inputs = [10, 13, 16, 19, 22].map((distance) => ({ x: 0, z: -distance, aspect: 5 }));
    const labels = placeLabels(inputs);
    expect(labels.every((label) => label.visible)).toBe(true);
    expect(labels[0].y).toBeCloseTo(LABEL_BASE_HEIGHT_M, 9);
    for (let i = 1; i < labels.length; i += 1) {
      expect(labels[i].elevation - labels[i - 1].elevation).toBeGreaterThanOrEqual(
        (LABEL_HEIGHT_DEG + LABEL_GAP_DEG) * RAD - 1e-9
      );
      expect(labels[i].y).toBeGreaterThan(labels[i - 1].y);
    }
    for (let i = 0; i < labels.length; i += 1) {
      for (let j = i + 1; j < labels.length; j += 1) expect(overlap(labels[i], labels[j], 5, 5), `${i}×${j}`).toBe(false);
    }
  });

  it("порядок входа не важен: место уступает дальняя, а не та, что пришла позже", () => {
    const [far, near] = placeLabels([
      { x: 0, z: -20, aspect: 5 },
      { x: 0, z: -10, aspect: 5 }
    ]);
    expect(near.y).toBeCloseTo(LABEL_BASE_HEIGHT_M, 9);
    expect(far.elevation).toBeGreaterThan(near.elevation);
  });

  it("таблички в разных сторонах друг друга не двигают", () => {
    const labels = placeLabels([
      { x: 0, z: -10, aspect: 5 },
      { x: 10, z: 0, aspect: 5 },
      { x: 0, z: 10, aspect: 5 },
      { x: -10, z: 0, aspect: 5 }
    ]);
    for (const label of labels) expect(label.y).toBeCloseTo(LABEL_BASE_HEIGHT_M, 9);
  });

  it("сорок точек в одном направлении: видимые не пересекаются, выше предела — спрятаны", () => {
    const inputs = Array.from({ length: 40 }, (_, index) => ({ x: 0.2 * index, z: -(8 + index), aspect: 6 }));
    const labels = placeLabels(inputs);
    const shown = labels.filter((label) => label.visible);
    expect(shown.length).toBeGreaterThan(5);
    expect(shown.length).toBeLessThan(40);
    for (const label of shown) expect(label.elevation).toBeLessThanOrEqual(LABEL_MAX_ELEVATION_DEG * RAD + 1e-9);
    const indexOf = (label: LabelPlacement): number => labels.indexOf(label);
    for (let i = 0; i < shown.length; i += 1) {
      for (let j = i + 1; j < shown.length; j += 1) {
        expect(overlap(shown[i], shown[j], 6, 6), `${indexOf(shown[i])}×${indexOf(shown[j])}`).toBe(false);
      }
    }
  });

  it("табличка за спиной у стыка ±180° видит соседку по ту сторону стыка", () => {
    const [left, right] = placeLabels([
      { x: -0.3, z: 10, aspect: 5 },
      { x: 0.3, z: 14, aspect: 5 }
    ]);
    expect(left.y).toBeCloseTo(LABEL_BASE_HEIGHT_M, 9);
    expect(right.elevation - left.elevation).toBeGreaterThanOrEqual((LABEL_HEIGHT_DEG + LABEL_GAP_DEG) * RAD - 1e-9);
  });
});

describe("таблички мест не ложатся на крылья ТАРС и не встают башней (#5866)", () => {
  const wings = tarsWingFloorSegments();
  const sector = tarsWingSectorDeg();
  const middle = (sector.min + sector.max) / 2;
  /** Точка на полу по азимуту (0 — вперёд, + вправо) и расстоянию. */
  const at = (azimuthDeg: number, distance: number) => ({
    x: distance * Math.sin(azimuthDeg * RAD),
    z: -distance * Math.cos(azimuthDeg * RAD)
  });
  /** Полоса, которую занимают таблички из глаз оператора: низ нижней и верх верхней, градусы. */
  const band = (labels: readonly LabelPlacement[]) => {
    const half = (LABEL_HEIGHT_DEG * RAD) / 2;
    return {
      bottom: Math.min(...labels.map((label) => label.elevation - half)) / RAD,
      top: Math.max(...labels.map((label) => label.elevation + half)) / RAD
    };
  };

  it("крылья на полу — там же, где их сектор из глаз оператора", () => {
    for (const wing of wings) {
      const ends = [Math.atan2(wing.x1, -wing.z1), Math.atan2(wing.x2, -wing.z2)]
        .map((azimuth) => Math.abs(azimuth) / RAD)
        .sort((a, b) => a - b);
      expect(ends[0]).toBeCloseTo(sector.min, 9);
      expect(ends[1]).toBeCloseTo(sector.max, 9);
    }
    // Левое — ТАРС 1 (x < 0), правое — ТАРС 2 (x > 0).
    expect(wings.map((wing) => Math.sign(wing.x1 + wing.x2))).toEqual([-1, 1]);
  });

  it("место за правым крылом — без таблички; в том же направлении, но до крыла — с табличкой", () => {
    const [behind, before] = placeLabels([{ ...at(middle, 12), aspect: 4 }, { ...at(middle, 1.5), aspect: 4 }], wings);
    expect(behind.visible).toBe(false);
    expect(before.visible).toBe(true);
  });

  it("за левым крылом — так же", () => {
    const [behind, before] = placeLabels([{ ...at(-middle, 12), aspect: 4 }, { ...at(-middle, 1.5), aspect: 4 }], wings);
    expect(behind.visible).toBe(false);
    expect(before.visible).toBe(true);
  });

  it("за экраном-стеной и в стороне за дальней кромкой крыла таблички остаются", () => {
    const labels = placeLabels(
      [
        { ...at(0, 15), aspect: 4 },
        { ...at(25, 15), aspect: 4 },
        { ...at(sector.max + 6, 10), aspect: 4 },
        { ...at(180, 10), aspect: 4 }
      ],
      wings
    );
    expect(labels.map((label) => label.visible)).toEqual([true, true, true, true]);
  });

  it("без крыльев место за крылом табличку получает: прятать его — дело крыльев, а не расстояния", () => {
    const [behind] = placeLabels([{ ...at(middle, 12), aspect: 4 }]);
    expect(behind.visible).toBe(true);
  });

  it("луч взгляда: пересечение до точки — закрыто, отрезок дальше точки или в стороне — нет", () => {
    const wall = { x1: -1, z1: -5, x2: 1, z2: -5 };
    expect(hiddenBehind(0, -8, wall)).toBe(true);
    expect(hiddenBehind(0, -4, wall)).toBe(false);
    expect(hiddenBehind(3, -8, wall)).toBe(false);
    expect(hiddenBehind(0, 8, wall)).toBe(false);
    // Точка ровно на отрезке видна: табличка у самого крыла.
    expect(hiddenBehind(0, -5, wall)).toBe(false);
  });

  it("закрытая крылом табличка ближней места не занимает и выше её не поднимает", () => {
    // Обе — у шарнира правого крыла: ближняя чуть левее, по эту сторону экрана, дальняя — за крылом.
    const near = at(sector.min - 1, 9);
    const far = at(sector.min + 2, 14);
    const [nearLabel, farLabel] = placeLabels([{ ...near, aspect: 6 }, { ...far, aspect: 6 }], wings);
    expect(farLabel.visible).toBe(false);
    expect(nearLabel.visible).toBe(true);
    expect(nearLabel.y).toBeCloseTo(LABEL_BASE_HEIGHT_M, 9);
  });

  it("коридор из 15 мест в одну сторону: столбик не выше предела, видны ближние подряд, дальние — только на плане", () => {
    const inputs = Array.from({ length: 15 }, (_, index) => ({ ...at(8, 6 + 2 * index), aspect: 5 }));
    const labels = placeLabels(inputs, wings);
    const shown = labels.filter((label) => label.visible);
    expect(shown.length).toBeGreaterThanOrEqual(3);
    expect(shown.length).toBeLessThanOrEqual(7);
    for (const label of shown) expect(label.elevation).toBeLessThanOrEqual(LABEL_MAX_ELEVATION_DEG * RAD + 1e-9);
    const firstHidden = labels.findIndex((label) => !label.visible);
    expect(firstHidden).toBe(shown.length);
  });

  it("столбик над экраном-стеной не доходит до верхней четверти экрана (раньше вставал выше рамки)", () => {
    const screenBottom = Math.atan2(MAIN_SCREEN_CENTER.y - MAIN_SCREEN_SIZE.height / 2 - OPERATOR_EYE_M, -MAIN_SCREEN_CENTER.z) / RAD;
    const screenTop = Math.atan2(MAIN_SCREEN_CENTER.y + MAIN_SCREEN_SIZE.height / 2 - OPERATOR_EYE_M, -MAIN_SCREEN_CENTER.z) / RAD;
    const inputs = Array.from({ length: 20 }, (_, index) => ({ ...at(3, 5 + 1.5 * index), aspect: 5 }));
    const shown = placeLabels(inputs, wings).filter((label) => label.visible);
    const occupied = band(shown);
    expect(occupied.top).toBeLessThanOrEqual(LABEL_MAX_ELEVATION_DEG + LABEL_HEIGHT_DEG / 2 + 1e-6);
    expect((screenTop - occupied.top) / (screenTop - screenBottom)).toBeGreaterThanOrEqual(0.25);
  });
});
