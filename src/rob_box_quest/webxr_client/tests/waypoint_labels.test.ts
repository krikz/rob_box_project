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
  placeLabels,
  type LabelPlacement
} from "../src/nav/waypoint_labels";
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
