// Камера робота (nav/robot_camera.ts): где в её кадре точка мира (issue #5796).

import { describe, expect, it } from "vitest";
import {
  CAMERA_TILT_RAD,
  ROBOT_CAMERA,
  focalPx,
  horizonRow,
  projectToFrame,
  type CameraFrame
} from "../src/nav/robot_camera";

/** Кадр OAK-D на экране-стене. */
const FRAME: CameraFrame = { width: 1280, height: 720, hfovRad: ROBOT_CAMERA.hfovRad };

describe("кадр камеры робота", () => {
  it("точка на оси камеры — середина кадра", () => {
    const ahead = 4;
    const center = projectToFrame(FRAME, {
      x: ROBOT_CAMERA.forwardM + ahead * Math.cos(CAMERA_TILT_RAD),
      y: 0,
      z: ROBOT_CAMERA.heightM + ahead * Math.sin(CAMERA_TILT_RAD)
    });
    expect(center.x).toBeCloseTo(640, 9);
    expect(center.y).toBeCloseTo(360, 9);
    expect(center.depth).toBeCloseTo(ahead, 9);
  });

  it("край кадра по ширине — половина поля зрения", () => {
    const half = ROBOT_CAMERA.hfovRad / 2;
    const depth = 3;
    const left = projectToFrame(FRAME, {
      x: ROBOT_CAMERA.forwardM + depth * Math.cos(CAMERA_TILT_RAD),
      y: depth * Math.tan(half),
      z: ROBOT_CAMERA.heightM + depth * Math.sin(CAMERA_TILT_RAD)
    });
    expect(left.x).toBeCloseTo(0, 6); // влево от робота — влево в кадре
    expect(focalPx(FRAME) * Math.tan(half)).toBeCloseTo(640, 9);
  });

  it("камера задрана: горизонт ниже середины кадра, и к нему сходится пол", () => {
    const horizon = horizonRow(FRAME);
    expect(horizon).toBeGreaterThan(360);
    expect(horizon).toBeLessThan(720);
    const far = projectToFrame(FRAME, { x: 1e6, y: 0, z: 0 });
    expect(far.y).toBeCloseTo(horizon, 2);
    let previous = Infinity;
    for (const x of [2, 4, 8, 16]) {
      const row = projectToFrame(FRAME, { x, y: 0, z: 0 }).y;
      expect(row).toBeLessThan(previous);
      expect(row).toBeGreaterThan(horizon);
      previous = row;
    }
  });

  it("точка позади камеры — глубина не больше нуля", () => {
    expect(projectToFrame(FRAME, { x: -3, y: 0, z: 0.5 }).depth).toBeLessThan(0);
  });
});
