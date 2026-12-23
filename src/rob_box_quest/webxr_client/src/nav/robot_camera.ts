// Камера робота, чей кадр на экране-стене (OAK-D, цвет): где стоит, куда смотрит и где в её кадре точка мира.
//
// Числа — из модели робота (`rob_box.xacro`); что они не разошлись, сторожит
// `src/rob_box_quest/test/unit/test_robot_eyes_camera.py`. По ним стоит экран «глазами робота» (scene/robot_eyes.ts,
// issue #5796) и рисует кадр камера симулятора (dev/sim_camera.ts): стенд показывает то же, что увидит оператор в
// шлеме.

/** Высота над полом, вынос вперёд от центра робота (минус — назад), наклон вверх, поле зрения и пропорции кадра. */
export const ROBOT_CAMERA = {
  heightM: 0.5421,
  forwardM: -0.1079,
  tiltDeg: 15,
  hfovRad: 1.2165,
  aspect: 16 / 9
} as const;

/** Наклон оси камеры над горизонтом, рад. */
export const CAMERA_TILT_RAD = (ROBOT_CAMERA.tiltDeg * Math.PI) / 180;
const TILT_SIN = Math.sin(CAMERA_TILT_RAD);
const TILT_COS = Math.cos(CAMERA_TILT_RAD);

/** Размер кадра в точках и поле зрения по ширине. */
export interface CameraFrame {
  width: number;
  height: number;
  hfovRad: number;
}

/** Точка в осях корпуса робота (REP-103): вперёд, влево и вверх от пола под его центром, м. */
export interface BodyPoint {
  x: number;
  y: number;
  z: number;
}

/** Фокусное расстояние кадра в точках. */
export function focalPx(frame: CameraFrame): number {
  return frame.width / 2 / Math.tan(frame.hfovRad / 2);
}

/** Точка мира → точка кадра (от левого верхнего угла) и глубина вдоль оси камеры, м; `depth` ≤ 0 — позади камеры. */
export function projectToFrame(frame: CameraFrame, point: BodyPoint): { x: number; y: number; depth: number } {
  const forward = point.x - ROBOT_CAMERA.forwardM;
  const up = point.z - ROBOT_CAMERA.heightM;
  const depth = forward * TILT_COS + up * TILT_SIN;
  const perMetre = focalPx(frame) / depth;
  return {
    x: frame.width / 2 - point.y * perMetre,
    y: frame.height / 2 + (forward * TILT_SIN - up * TILT_COS) * perMetre,
    depth
  };
}

/** Строка кадра, на которой лежит горизонт: камера задрана, и он ниже середины. */
export function horizonRow(frame: CameraFrame): number {
  return frame.height / 2 + focalPx(frame) * Math.tan(CAMERA_TILT_RAD);
}
