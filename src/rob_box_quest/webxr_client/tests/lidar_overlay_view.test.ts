// Скан лидара в виде «глазами робота» (issue #5796): точки — на увеличенном полу, занавеса нет.

import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { PLAIN_VIEW, toView } from "../src/nav/world_view";
import { encodeLidar2d } from "../src/dev/sim_encoders";
import type { SimScan } from "../src/dev/sim_world";
import { LIDAR_HEIGHT_M, LIDAR_OFFSET_Z_M, LidarOverlay } from "../src/scene/lidar_overlay";
import { parseLidar2d, scanToFloorPoints } from "../src/scene/lidar_payload";
import { robotEyesView } from "../src/scene/robot_eyes";

const EYES = robotEyesView(1.6);
const RANGES = [1.5, 2.5, 4.0, 6.0];

const SCAN: SimScan = {
  angleMin: 0,
  angleMax: 2 * Math.PI,
  angleIncrement: Math.PI / 2,
  rangeMin: 0.1,
  rangeMax: 10,
  scanTime: 0.1,
  ranges: new Float32Array(RANGES),
  intensities: new Float32Array(RANGES.map(() => 100))
};

/** Где точки скана на полу робота, м: лидар стоит чуть позади центра. */
function robotPoints(): Array<{ x: number; z: number }> {
  return scanToFloorPoints(parseLidar2d(encodeLidar2d(SCAN))).map((p) => ({ x: p.x, z: p.z + LIDAR_OFFSET_Z_M }));
}

/** Точка скана в координатах сцены. */
function pointAt(overlay: LidarOverlay, index: number): THREE.Vector3 {
  overlay.object.updateMatrixWorld(true);
  const position = overlay.points.geometry.getAttribute("position");
  return new THREE.Vector3().fromBufferAttribute(position, index).applyMatrix4(overlay.points.matrixWorld);
}

function pointSize(overlay: LidarOverlay): number {
  return (overlay.points.material as THREE.PointsMaterial).size;
}

describe("скан лидара «глазами робота»", () => {
  it("точки лежат на увеличенном полу там же, где стены на карте; занавеса нет", () => {
    const overlay = new LidarOverlay();
    overlay.ingestPayload(encodeLidar2d(SCAN));
    const plainSize = pointSize(overlay);
    overlay.setView(EYES);

    const expected = robotPoints();
    expect(expected).toHaveLength(RANGES.length);
    expected.forEach((point, index) => {
      const at = pointAt(overlay, index);
      const floor = toView(EYES, point);
      expect(at.x).toBeCloseTo(floor.x, 4);
      expect(at.z).toBeCloseTo(floor.z, 4);
      // Почти на полу: точка над ним казалась бы дальше стены, на которой она стоит.
      expect(at.y).toBeGreaterThan(0);
      expect(at.y).toBeLessThan(0.02);
    });
    expect(overlay.curtain!.visible).toBe(false);
    expect(pointSize(overlay)).toBeCloseTo(plainSize * EYES.scale, 9);
    overlay.dispose();
  });

  it("скан, пришедший уже в этом виде, ложится туда же", () => {
    const overlay = new LidarOverlay();
    overlay.setView(EYES);
    overlay.ingestPayload(encodeLidar2d(SCAN));
    const floor = toView(EYES, robotPoints()[1]);
    const at = pointAt(overlay, 1);
    expect(at.x).toBeCloseTo(floor.x, 4);
    expect(at.z).toBeCloseTo(floor.z, 4);
    overlay.dispose();
  });

  it("обычный вид возвращает всё как было: плоскость луча, занавес, размер точек", () => {
    const overlay = new LidarOverlay();
    overlay.ingestPayload(encodeLidar2d(SCAN));
    const plainSize = pointSize(overlay);
    overlay.setView(EYES);
    overlay.setView(PLAIN_VIEW);
    robotPoints().forEach((point, index) => {
      const at = pointAt(overlay, index);
      expect(at.x).toBeCloseTo(point.x, 5);
      expect(at.y).toBeCloseTo(LIDAR_HEIGHT_M, 5);
      expect(at.z).toBeCloseTo(point.z, 5);
    });
    expect(overlay.curtain!.visible).toBe(true);
    expect(pointSize(overlay)).toBeCloseTo(plainSize, 9);
    overlay.dispose();
  });
});
