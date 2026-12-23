// Вид «глазами робота» (issue #5796): экран стоит так, как видит камера, а пол под ним — тот же самый пол.

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import { baseLinkToScene } from "../src/nav/nav_frames";
import { ROBOT_CAMERA, projectToFrame, type CameraFrame } from "../src/nav/robot_camera";
import { PLAIN_VIEW, toView } from "../src/nav/world_view";
import { MAIN_SCREEN_CENTER, MAIN_SCREEN_SIZE } from "../src/scene/captain_bridge";
import { OPERATOR_EYE_HEIGHT_M } from "../src/scene/console_layout";
import { createDepthOverlay } from "../src/scene/depth_overlay";
import { createDetectionOverlay } from "../src/scene/detection_overlay";
import {
  ROBOT_EYES_STORAGE_KEY,
  ROBOT_EYES_TARGET_ID,
  createRobotEyes,
  eyesWindow,
  robotEyesView,
  type RobotEyesState
} from "../src/scene/robot_eyes";
import type { LayoutStorage } from "../src/scene/panel_layout_store";
import { wallPlanLayout } from "../src/scene/wall_plan";

// jsdom без npm-пакета canvas: getContext не реализован и шумит в stderr. Кнопка без холста — пустая.
beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

const FRAME: CameraFrame = { width: 1280, height: 720, hfovRad: ROBOT_CAMERA.hfovRad };
const deg = (rad: number): number => (rad * 180) / Math.PI;

function memory(initial: Record<string, string> = {}): LayoutStorage & { values: Record<string, string> } {
  const values = { ...initial };
  return {
    values,
    getItem: (key) => values[key] ?? null,
    setItem: (key, value) => {
      values[key] = value;
    },
    removeItem: (key) => {
      delete values[key];
    }
  };
}

function setup(options: { storage?: LayoutStorage | null; openSpace?: boolean } = {}) {
  const screen = new THREE.Object3D();
  const { x, y, z } = MAIN_SCREEN_CENTER;
  screen.position.set(x, y, z);
  const eyes = createRobotEyes({
    screen,
    center: MAIN_SCREEN_CENTER,
    size: MAIN_SCREEN_SIZE,
    openSpace: options.openSpace ?? true,
    storage: options.storage ?? null
  });
  screen.add(eyes.object);
  const states: RobotEyesState[] = [];
  eyes.start((state) => states.push(state));
  return { screen, eyes, states };
}

/** Точка кадра камеры → где она на экране, поставленном `screen` (экран на стене — MAIN_SCREEN_SIZE). */
function onScreen(screen: THREE.Object3D, pixel: { x: number; y: number }): THREE.Vector3 {
  screen.updateMatrixWorld(true);
  const { width, height } = MAIN_SCREEN_SIZE;
  const local = new THREE.Vector3(
    (pixel.x / FRAME.width - 0.5) * width,
    (0.5 - pixel.y / FRAME.height) * height,
    0
  );
  return local.applyMatrix4(screen.matrixWorld);
}

describe("картинка камеры и пол из глаз оператора — одно и то же", () => {
  // Точки в осях корпуса: пол впереди и по бокам, основание и верх стены.
  const WORLD = [
    { x: 5, y: 0, z: 0 },
    { x: 7, y: 1.5, z: 0 },
    { x: 9, y: -4, z: 0 },
    { x: 14, y: 6, z: 0 },
    { x: 6, y: 2, z: 1.2 },
    { x: 10, y: -3, z: 2.5 }
  ];

  it.each([
    ["открытое пространство, рост", true, OPERATOR_EYE_HEIGHT_M],
    ["открытое пространство, сидя", true, 1.15],
    ["комната", false, OPERATOR_EYE_HEIGHT_M],
    ["комната, высокий оператор", false, 1.85]
  ])("%s: точка на видео видна там же, где она на увеличенном полу", (_name, openSpace, eyeHeight) => {
    const { screen, eyes, states } = setup({ openSpace });
    eyes.setEyeHeight(eyeHeight);
    eyes.select(ROBOT_EYES_TARGET_ID);
    const { view } = states.at(-1)!;
    const eye = new THREE.Vector3(0, eyeHeight, 0);
    for (const point of WORLD) {
      const pixel = projectToFrame(FRAME, point);
      expect(pixel.x).toBeGreaterThan(0);
      expect(pixel.x).toBeLessThan(FRAME.width);
      expect(pixel.y).toBeLessThan(FRAME.height);
      const floor = toView(view, baseLinkToScene(point));
      const onFloor = new THREE.Vector3(floor.x, point.z * view.scale, floor.z).sub(eye);
      const onVideo = onScreen(screen, pixel).sub(eye);
      // Угол между «где на видео» и «где в сцене», градусы.
      expect(deg(onVideo.angleTo(onFloor)), JSON.stringify(point)).toBeLessThan(1e-4);
    }
  });

  it("обычный вид так не умеет: та же точка расходится на градусы — ради этого режим и заведён", () => {
    const { screen } = setup();
    const eye = new THREE.Vector3(0, OPERATOR_EYE_HEIGHT_M, 0);
    const point = { x: 12, y: 0, z: 0 };
    const floor = baseLinkToScene(point);
    const onFloor = new THREE.Vector3(floor.x, 0, floor.z).sub(eye);
    const onVideo = onScreen(screen, projectToFrame(FRAME, point)).sub(eye);
    expect(deg(onVideo.angleTo(onFloor))).toBeGreaterThan(5);
  });
});

describe("где стоит экран «глазами робота»", () => {
  it("размер экрана — поле зрения камеры на своём расстоянии, ось — её наклон", () => {
    for (const openSpace of [true, false]) {
      const place = eyesWindow(1.6, 4.8, openSpace);
      const distance = Math.hypot(place.position.y - 1.6, place.position.z);
      expect(2 * Math.atan((4.8 * place.scale) / 2 / distance)).toBeCloseTo(ROBOT_CAMERA.hfovRad, 9);
      expect(deg(Math.atan2(place.position.y - 1.6, -place.position.z))).toBeCloseTo(ROBOT_CAMERA.tiltDeg, 9);
      expect(deg(place.tiltRad)).toBeCloseTo(ROBOT_CAMERA.tiltDeg, 9);
    }
  });

  it("открытое пространство: нижний край касается пола, экран — метров восемнадцать в четырнадцати метрах", () => {
    for (const eyeHeight of [1.15, 1.6, 1.85]) {
      const place = eyesWindow(eyeHeight, 4.8, true);
      const halfHeight = (4.8 * place.scale) / ROBOT_CAMERA.aspect / 2;
      expect(place.position.y - halfHeight * Math.cos(place.tiltRad)).toBeCloseTo(0, 9);
    }
    const place = eyesWindow(1.6, 4.8, true);
    expect(4.8 * place.scale).toBeGreaterThan(17);
    expect(4.8 * place.scale).toBeLessThan(20);
    expect(-place.position.z).toBeGreaterThan(12);
    expect(-place.position.z).toBeLessThan(14);
  });

  it("комната: экран не больше стены и ближе её (стена в 4,5 м)", () => {
    const place = eyesWindow(1.6, 4.8, false);
    expect(place.scale).toBeCloseTo(1, 12);
    const top = place.position.z + (4.8 / ROBOT_CAMERA.aspect / 2) * Math.sin(place.tiltRad);
    expect(-top).toBeLessThan(4.5);
    expect(-place.position.z).toBeGreaterThan(3);
  });

  it("пол увеличен во столько раз, во сколько глаза выше камеры; под оператором — точка под камерой", () => {
    const view = robotEyesView(1.6);
    expect(view.scale).toBeCloseTo(1.6 / ROBOT_CAMERA.heightM, 12);
    const underCamera = toView(view, baseLinkToScene({ x: ROBOT_CAMERA.forwardM, y: 0 }));
    expect(underCamera.x).toBeCloseTo(0, 12);
    expect(underCamera.z).toBeCloseTo(0, 12);
  });
});

describe("кнопка и память", () => {
  it("по умолчанию — вид с высоты роста: экран на стене, пол метр в метр", () => {
    const { screen, eyes, states } = setup({ storage: memory() });
    expect(eyes.active()).toBe(false);
    expect(states).toEqual([{ active: false, view: PLAIN_VIEW }]);
    expect(screen.position.toArray()).toEqual([MAIN_SCREEN_CENTER.x, MAIN_SCREEN_CENTER.y, MAIN_SCREEN_CENTER.z]);
    expect(screen.scale.x).toBe(1);
    expect(screen.rotation.x).toBe(0);
  });

  it("нажатие включает, второе возвращает всё как было; чужие цели — не её", () => {
    const { screen, eyes, states } = setup();
    const toggles: boolean[] = [];
    eyes.onToggle((on) => toggles.push(on));
    expect(eyes.select("depth:toggle")).toBe(false);
    expect(eyes.targets()).toEqual([{ id: ROBOT_EYES_TARGET_ID, object: eyes.object }]);

    expect(eyes.select(ROBOT_EYES_TARGET_ID)).toBe(true);
    expect(eyes.active()).toBe(true);
    expect(states.at(-1)).toEqual({ active: true, view: robotEyesView(OPERATOR_EYE_HEIGHT_M) });
    expect(screen.scale.x).toBeGreaterThan(3);

    eyes.select(ROBOT_EYES_TARGET_ID);
    expect(states.at(-1)).toEqual({ active: false, view: PLAIN_VIEW });
    expect(screen.position.z).toBe(MAIN_SCREEN_CENTER.z);
    expect(screen.scale.x).toBe(1);
    expect(screen.rotation.x).toBe(0);
    expect(toggles).toEqual([true, false]);
  });

  it("выбор переживает перезагрузку страницы: следующая сцена открывается в том же виде", () => {
    const storage = memory();
    setup({ storage }).eyes.select(ROBOT_EYES_TARGET_ID);
    expect(storage.values[ROBOT_EYES_STORAGE_KEY]).toBe("on");
    const next = setup({ storage });
    expect(next.eyes.active()).toBe(true);
    expect(next.states[0].active).toBe(true);
    next.eyes.select(ROBOT_EYES_TARGET_ID);
    expect(storage.values).toEqual({});
    expect(setup({ storage }).eyes.active()).toBe(false);
  });

  it("хранилище недоступно (приватный режим) — режим всё равно включается", () => {
    const refuse = (): never => {
      throw new Error("quota");
    };
    const { eyes } = setup({ storage: { getItem: () => null, setItem: refuse, removeItem: refuse } });
    expect(eyes.select(ROBOT_EYES_TARGET_ID)).toBe(true);
    expect(eyes.active()).toBe(true);
  });

  it("план этажа открыт — режим ждёт: экран не трогает, кнопка скрыта; закрыли — вернулся", () => {
    const { screen, eyes, states } = setup();
    eyes.select(ROBOT_EYES_TARGET_ID);
    screen.position.set(1.5, 2.4, -3.8); // сюда экран поставил план: вставка в углу
    eyes.setPlanOpen(true);
    expect(eyes.active()).toBe(false);
    expect(states.at(-1)).toEqual({ active: false, view: PLAIN_VIEW });
    expect(screen.position.toArray()).toEqual([1.5, 2.4, -3.8]);
    expect(screen.scale.x).toBe(1);
    expect(eyes.object.visible).toBe(false);

    eyes.setPlanOpen(false);
    expect(eyes.active()).toBe(true);
    expect(eyes.object.visible).toBe(true);
    expect(screen.scale.x).toBeGreaterThan(3);
  });

  it("глаза на другой высоте: экран и пол — под них; в обычном виде слои не трогает", () => {
    const { eyes, states } = setup();
    eyes.setEyeHeight(1.2);
    expect(states).toHaveLength(1);
    eyes.select(ROBOT_EYES_TARGET_ID);
    expect(states.at(-1)!.view.scale).toBeCloseTo(1.2 / ROBOT_CAMERA.heightM, 12);
    eyes.setEyeHeight(1.7);
    expect(states.at(-1)!.view.scale).toBeCloseTo(1.7 / ROBOT_CAMERA.heightM, 12);
  });

  it("кнопка — в ряду кнопок экрана и ни на какую соседнюю не заходит", () => {
    const { eyes } = setup();
    const size = MAIN_SCREEN_SIZE;
    const depth = createDepthOverlay({ size });
    depth.setEnabled(true);
    const detections = createDetectionOverlay({ size });
    const { tab } = wallPlanLayout(MAIN_SCREEN_CENTER, size, Math.abs(MAIN_SCREEN_CENTER.z));
    const spanOf = (mesh: THREE.Mesh): [number, number] => {
      const { width } = (mesh.geometry as THREE.PlaneGeometry).parameters;
      return [mesh.position.x - width / 2, mesh.position.x + width / 2];
    };
    const spans = [
      spanOf(detections.toggle),
      spanOf(depth.toggle),
      spanOf(depth.less),
      spanOf(depth.more),
      spanOf(eyes.object),
      [tab.x - MAIN_SCREEN_CENTER.x - tab.width / 2, tab.x - MAIN_SCREEN_CENTER.x + tab.width / 2]
    ];
    for (let i = 1; i < spans.length; i += 1) {
      expect(spans[i][0], `кнопка ${i} правее соседней`).toBeGreaterThanOrEqual(spans[i - 1][1] - 1e-9);
    }
    expect(eyes.object.position.y).toBeCloseTo(depth.toggle.position.y, 9);
    expect(spans.at(-1)![1]).toBeLessThanOrEqual(size.width / 2);
  });
});
