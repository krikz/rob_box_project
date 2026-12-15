// Пульты мостика (issue #5550): поза, размеры для чтения и нажатия, меню над
// пультом и якорь высоты глаз. Числа — из console_layout.ts.

import { describe, it, expect } from "vitest";
import * as THREE from "three";
import {
  CONSOLE_AZIMUTH_DEG,
  CONSOLE_BOTTOM_ELEVATION_DEG,
  CONSOLE_DISTANCE_M,
  CONSOLE_HEIGHT_M,
  CONSOLE_MENU_GAP_DEG,
  CONSOLE_MENU_TOP_ELEVATION_DEG,
  CONSOLE_TOP_ELEVATION_DEG,
  EYE_ANCHOR_DEADBAND_M,
  EYE_ANCHOR_HOLD_MS,
  OPERATOR_EYE_HEIGHT_M,
  consoleHalfSpanDeg,
  consoleMenuPlacement,
  consolePoint,
  consolePose,
  consoleWidthM,
  createEyeAnchor,
  dmm,
  faceEye,
  recalibrateEyeAnchor,
  sightAngles,
  updateEyeAnchor,
  type EyeAnchor
} from "../src/scene/console_layout";

const EYE = new THREE.Vector3(0, OPERATOR_EYE_HEIGHT_M, 0);
const AZIMUTHS = Object.values(CONSOLE_AZIMUTH_DEG);

/** Меш-плоскость в позе пульта — чтобы сверить формулы с настоящим three.js. */
function planeAt(azimuthDeg: number): THREE.Mesh {
  const pose = consolePose(azimuthDeg);
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1));
  mesh.position.set(pose.position.x, pose.position.y, pose.position.z);
  mesh.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");
  mesh.updateMatrixWorld(true);
  return mesh;
}

describe("console pose", () => {
  it.each(AZIMUTHS)("azimuth %i°: centre is CONSOLE_DISTANCE_M from the eyes, on its azimuth", (azimuthDeg) => {
    const pose = consolePose(azimuthDeg);
    const centre = new THREE.Vector3(pose.position.x, pose.position.y, pose.position.z);
    expect(centre.distanceTo(EYE)).toBeCloseTo(CONSOLE_DISTANCE_M, 6);
    const sight = sightAngles(pose.position);
    expect(sight.azimuthDeg).toBeCloseTo(azimuthDeg, 6);
    expect(sight.elevationDeg).toBeCloseTo((CONSOLE_TOP_ELEVATION_DEG + CONSOLE_BOTTOM_ELEVATION_DEG) / 2, 6);
  });

  it.each(AZIMUTHS)("azimuth %i°: the plane is perpendicular to the line of sight", (azimuthDeg) => {
    const mesh = planeAt(azimuthDeg);
    const normal = new THREE.Vector3(0, 0, 1).transformDirection(mesh.matrixWorld);
    const toEye = EYE.clone().sub(mesh.position).normalize();
    expect(normal.dot(toEye)).toBeCloseTo(1, 6);
  });

  it.each(AZIMUTHS)("azimuth %i°: top and bottom edges sit on the declared elevations", (azimuthDeg) => {
    const pose = consolePose(azimuthDeg);
    const top = sightAngles(consolePoint(pose, 0, CONSOLE_HEIGHT_M / 2));
    const bottom = sightAngles(consolePoint(pose, 0, -CONSOLE_HEIGHT_M / 2));
    expect(top.elevationDeg).toBeCloseTo(CONSOLE_TOP_ELEVATION_DEG, 6);
    expect(bottom.elevationDeg).toBeCloseTo(CONSOLE_BOTTOM_ELEVATION_DEG, 6);
    expect(top.azimuthDeg).toBeCloseTo(azimuthDeg, 6);
  });

  it("consolePoint agrees with three.js (rotation order YXZ)", () => {
    for (const azimuthDeg of AZIMUTHS) {
      const mesh = planeAt(azimuthDeg);
      const pose = consolePose(azimuthDeg);
      for (const [right, up] of [
        [0.3, 0.2],
        [-0.25, -0.4],
        [0.1, -0.05]
      ]) {
        const expected = new THREE.Vector3(right, up, 0).applyMatrix4(mesh.matrixWorld);
        const actual = consolePoint(pose, right, up);
        expect(actual.x).toBeCloseTo(expected.x, 6);
        expect(actual.y).toBeCloseTo(expected.y, 6);
        expect(actual.z).toBeCloseTo(expected.z, 6);
      }
    }
  });

  it("faceEye turns a dragged panel to the eyes wherever it is left", () => {
    for (const position of [
      { x: -1.1, y: 0.7, z: -0.4 },
      { x: 0.9, y: 1.9, z: 0.6 },
      { x: 0.2, y: 1.6, z: -1.2 }
    ]) {
      const facing = faceEye(position);
      const mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1));
      mesh.position.set(position.x, position.y, position.z);
      mesh.rotation.set(facing.pitchRad, facing.yawRad, 0, "YXZ");
      mesh.updateMatrixWorld(true);
      const normal = new THREE.Vector3(0, 0, 1).transformDirection(mesh.matrixWorld);
      expect(normal.dot(EYE.clone().sub(mesh.position).normalize())).toBeCloseTo(1, 6);
    }
  });
});

describe("console ergonomics", () => {
  it("stands within reach of a glance: 1–2 m away, in the lower field, not under the feet", () => {
    expect(CONSOLE_DISTANCE_M).toBeGreaterThanOrEqual(1);
    expect(CONSOLE_DISTANCE_M).toBeLessThanOrEqual(2);
    expect(CONSOLE_TOP_ELEVATION_DEG).toBeLessThan(0);
    expect(CONSOLE_BOTTOM_ELEVATION_DEG).toBeGreaterThanOrEqual(-60);
  });

  it("main consoles need no more than a comfortable head turn (±30° head + ±15° eyes)", () => {
    expect(Math.abs(CONSOLE_AZIMUTH_DEG.voice)).toBeLessThanOrEqual(45);
    expect(Math.abs(CONSOLE_AZIMUTH_DEG.modes)).toBeLessThanOrEqual(45);
  });

  it("the rarely used streams console is off to the side, but not behind the operator", () => {
    // Было +145°. Сбоку: поворот головы до предела (55°) плюс глаза и плечи.
    expect(Math.abs(CONSOLE_AZIMUTH_DEG.streams)).toBeGreaterThan(Math.abs(CONSOLE_AZIMUTH_DEG.modes));
    expect(Math.abs(CONSOLE_AZIMUTH_DEG.streams)).toBeLessThanOrEqual(100);
  });

  it("text on a 640-px-tall canvas is larger than it was behind the operator", () => {
    // Строка 14 px на канвасе 512×640.
    const now = dmm((CONSOLE_HEIGHT_M * 14) / 640, CONSOLE_DISTANCE_M);
    // Было: панель 0.95 × 1.1875 м на радиусе 2.4 м.
    const before = dmm((1.1875 * 14) / 640, 2.4);
    expect(before).toBeCloseTo(10.8, 1);
    expect(now).toBeGreaterThan(before * 1.3);
    // Одного переезда мало: строка 14 px и на пульте мельче нормы в 20 dmm.
    expect(now).toBeLessThan(20);
  });

  it("the norms in canvas pixels: text from 19 px, ray targets from 60 px", () => {
    // Канвас пульта 640 px в высоту — около 1,08 dmm на пиксель.
    const dmmPerPx = dmm(CONSOLE_HEIGHT_M / 640, CONSOLE_DISTANCE_M);
    expect(19 * dmmPerPx).toBeGreaterThanOrEqual(20);
    expect(18 * dmmPerPx).toBeLessThan(20);
    expect(60 * dmmPerPx).toBeGreaterThanOrEqual(64);
    expect(59 * dmmPerPx).toBeLessThan(64);
  });

  it("a 512×640 console spans about ±15° of azimuth", () => {
    const half = consoleHalfSpanDeg(consoleWidthM(512 / 640));
    expect(half).toBeGreaterThan(12);
    expect(half).toBeLessThan(18);
  });
});

describe("console menu placement", () => {
  // Высокое меню для проверки самой формулы: таким было меню выбора голоса с восемью строками на странице.
  // Настоящее меню теперь ниже (пять строк, issue #5827); его размеры над пультом держит tts_picker_menu.test.ts.
  const MENU_HEIGHT_M = 2.02;

  it("stands upright above the console: its bottom edge just over the console's top edge", () => {
    const placement = consoleMenuPlacement(CONSOLE_AZIMUTH_DEG.voice, MENU_HEIGHT_M);
    const bottom = sightAngles(placement.bottom);
    expect(bottom.azimuthDeg).toBeCloseTo(CONSOLE_AZIMUTH_DEG.voice, 6);
    expect(bottom.elevationDeg).toBeCloseTo(CONSOLE_TOP_ELEVATION_DEG + CONSOLE_MENU_GAP_DEG, 6);
  });

  it("the longest list ends at a comfortable gaze limit, not above the operator's head", () => {
    const placement = consoleMenuPlacement(CONSOLE_AZIMUTH_DEG.voice, MENU_HEIGHT_M);
    const top = sightAngles({
      x: placement.bottom.x,
      y: placement.bottom.y + MENU_HEIGHT_M * placement.scale,
      z: placement.bottom.z
    });
    expect(top.elevationDeg).toBeCloseTo(CONSOLE_MENU_TOP_ELEVATION_DEG, 6);
  });

  it("shrinks a 2-metre menu, but its rows stay large ray targets", () => {
    const placement = consoleMenuPlacement(CONSOLE_AZIMUTH_DEG.voice, MENU_HEIGHT_M);
    expect(placement.scale).toBeGreaterThan(0.35);
    expect(placement.scale).toBeLessThan(0.6);
    // Строка меню 0.16 м.
    const distance = Math.hypot(placement.bottom.x, placement.bottom.z);
    expect(dmm(0.16 * placement.scale, distance)).toBeGreaterThan(50);
  });

  it("never enlarges a menu that already fits", () => {
    expect(consoleMenuPlacement(0, 0.3).scale).toBe(1);
  });

  it("faces the operator's axis", () => {
    const placement = consoleMenuPlacement(-70, MENU_HEIGHT_M);
    const normal = new THREE.Vector3(0, 0, 1).applyAxisAngle(new THREE.Vector3(0, 1, 0), placement.yawRad);
    const toAxis = new THREE.Vector3(-placement.bottom.x, 0, -placement.bottom.z).normalize();
    expect(normal.dot(toAxis)).toBeCloseTo(1, 6);
  });
});

describe("eye anchor", () => {
  /** Прогнать якорь `seconds` секунд на высоте `eyeY`, кадры по 90 Гц. */
  function hold(anchor: EyeAnchor, eyeY: number, fromMs: number, seconds: number): { offset: number; nowMs: number } {
    let offset = 0;
    let nowMs = fromMs;
    const frames = Math.round(seconds * 90);
    for (let i = 0; i < frames; i += 1) {
      nowMs += 1000 / 90;
      offset = updateEyeAnchor(anchor, eyeY, nowMs);
    }
    return { offset, nowMs };
  }

  it("leaves the consoles alone on the desktop (eyes at the design height)", () => {
    const anchor = createEyeAnchor();
    expect(hold(anchor, OPERATOR_EYE_HEIGHT_M, 0, 5).offset).toBe(0);
  });

  it("after entering VR fits the consoles to the operator's real eye height", () => {
    const anchor = createEyeAnchor();
    recalibrateEyeAnchor(anchor);
    // Оператор ростом пониже: глаза на 1.52 м — внутри мёртвой зоны, но первая привязка точная.
    const settled = hold(anchor, 1.52, 0, 4);
    expect(settled.offset).toBeCloseTo(1.52 - OPERATOR_EYE_HEIGHT_M, 2);
  });

  it("follows the operator sitting down, but only once the eyes have settled", () => {
    const anchor = createEyeAnchor();
    const standing = hold(anchor, 1.6, 0, 3);
    expect(standing.offset).toBe(0);
    // Сел: глаза на 1.2 м. Первую секунду пульты ещё стоят.
    const early = hold(anchor, 1.2, standing.nowMs, (EYE_ANCHOR_HOLD_MS - 300) / 1000);
    expect(early.offset).toBe(0);
    const seated = hold(anchor, 1.2, early.nowMs, 3);
    expect(seated.offset).toBeCloseTo(-0.4, 2);
  });

  it("moves smoothly, without a jump in one frame", () => {
    const anchor = createEyeAnchor();
    let nowMs = hold(anchor, 1.6, 0, 2).nowMs;
    let previous = 0;
    let largestStep = 0;
    for (let i = 0; i < 90 * 4; i += 1) {
      nowMs += 1000 / 90;
      const offset = updateEyeAnchor(anchor, 1.2, nowMs);
      largestStep = Math.max(largestStep, Math.abs(offset - previous));
      previous = offset;
    }
    expect(previous).toBeCloseTo(-0.4, 2);
    expect(largestStep).toBeLessThan(0.02);
  });

  it("ignores leaning towards a console (inside the dead band)", () => {
    const anchor = createEyeAnchor();
    const standing = hold(anchor, 1.6, 0, 3);
    const leaning = hold(anchor, 1.6 - (EYE_ANCHOR_DEADBAND_M - 0.05), standing.nowMs, 6);
    expect(leaning.offset).toBe(0);
  });

  it("ignores a head that keeps moving", () => {
    const anchor = createEyeAnchor();
    let nowMs = hold(anchor, 1.6, 0, 3).nowMs;
    let offset = 0;
    // Приседания: глаза ходят между 1.1 и 1.6 м с периодом 1 с.
    for (let i = 0; i < 90 * 6; i += 1) {
      nowMs += 1000 / 90;
      const eyeY = 1.35 + 0.25 * Math.sin((2 * Math.PI * nowMs) / 1000);
      offset = updateEyeAnchor(anchor, eyeY, nowMs);
    }
    expect(offset).toBe(0);
  });

  it("ignores implausible heights: headset on the desk, lost floor, NaN", () => {
    const anchor = createEyeAnchor();
    recalibrateEyeAnchor(anchor);
    let state = hold(anchor, 0.75, 0, 4);
    expect(state.offset).toBe(0);
    state = hold(anchor, 0, state.nowMs, 4);
    expect(state.offset).toBe(0);
    state = hold(anchor, Number.NaN, state.nowMs, 4);
    expect(state.offset).toBe(0);
    // Надел шлем: привязка всё ещё впереди и срабатывает точно.
    state = hold(anchor, 1.7, state.nowMs, 4);
    expect(state.offset).toBeCloseTo(0.1, 2);
  });
});
