// Вид «глазами робота» (issue #5796): экран-стена — окно в то, что видит камера, и пол под ним — тот же самый пол.
//
// Камера робота висит в 0,54 м над полом и задрана на 15°, а глаза оператора — на высоте роста, и экран стоял перед
// ними прямо, в четырёх метрах. Карта под ногами и картинка камеры не сходились: стена на видео начиналась не там, где
// на карте. Здесь экран стоит так, как камера видит мир, — по её оси, размером в её поле зрения, — а пол увеличен в
// (высота глаз / высота камеры) раз (nav/world_view.ts): карта, скан и путь на полу продолжают то, что на видео. Глаза
// при этом настоящие: их высоту сообщает шлем (якорь пультов, console_layout.ts).
//
// Как далеко стоит экран, из одной точки не видно: в градусах он один и тот же. В открытом пространстве он стоит там,
// где его нижний край касается пола, — тогда шов не расходится и от шага в сторону. В комнате столько места нет (стена
// в четырёх с половиной метрах), и экран остаётся шириной со стену.
//
// Обычный вид — «с высоты роста»; режим включает кнопка в ряду кнопок экрана, выбор помнит шлем. Пока открыт план
// этажа, экран — вставка в его углу: режим ждёт, пока план закроют.

import type * as THREE from "three";
import { CAMERA_TILT_RAD, ROBOT_CAMERA } from "../nav/robot_camera";
import { PLAIN_VIEW, type WorldView } from "../nav/world_view";
import { createCanvasButton } from "./canvas_button";
import { OPERATOR_EYE_HEIGHT_M } from "./console_layout";
import type { LayoutStorage } from "./panel_layout_store";

/** Цель луча: кнопка «ГЛАЗАМИ РОБОТА». */
export const ROBOT_EYES_TARGET_ID = "eyes:toggle";
export const ROBOT_EYES_STORAGE_KEY = "rob_box_quest.robot_eyes.v1";
const STORED_ON = "on";

// Кнопка — в ряду «РАМКИ», «ГЛУБИНА ◂ 40 % ▸», перед вкладкой «ПЛАН ЭТАЖА»: тот же размер и отступ (depth_overlay.ts).
const BUTTON_W_M = 0.9;
const BUTTON_H_M = 0.16;
const BUTTON_MARGIN_M = 0.05;
const BUTTON_X_M = 0.71;
const BUTTON_Z_M = 0.014;

/** Половина кадра на метр расстояния: по ширине и по высоте. */
const HALF_WIDTH = Math.tan(ROBOT_CAMERA.hfovRad / 2);
const HALF_HEIGHT = HALF_WIDTH / ROBOT_CAMERA.aspect;

/** Пол, увеличенный под глаза на высоте `eyeHeightM`: под оператором — точка пола под камерой робота. */
export function robotEyesView(eyeHeightM: number): WorldView {
  return { scale: eyeHeightM / ROBOT_CAMERA.heightM, center: { x: 0, z: -ROBOT_CAMERA.forwardM } };
}

/** Где стоит экран «глазами робота»: центр, наклон к глазам и во сколько раз он больше, чем на стене. */
export interface EyesWindow {
  position: { x: number; y: number; z: number };
  tiltRad: number;
  scale: number;
}

/** Экран шириной `screenWidthM` на оси камеры: в открытом пространстве — до касания пола, в комнате — не увеличивая. */
export function eyesWindow(eyeHeightM: number, screenWidthM: number, openSpace: boolean): EyesWindow {
  const up = Math.sin(CAMERA_TILT_RAD);
  const forward = Math.cos(CAMERA_TILT_RAD);
  // На метр расстояния нижний край кадра ниже глаз на столько: половина кадра вниз минус подъём оси камеры.
  const drop = HALF_HEIGHT * forward - up;
  const distance = openSpace ? eyeHeightM / drop : screenWidthM / 2 / HALF_WIDTH;
  return {
    position: { x: 0, y: eyeHeightM + distance * up, z: -distance * forward },
    tiltRad: CAMERA_TILT_RAD,
    scale: (2 * distance * HALF_WIDTH) / screenWidthM
  };
}

export interface RobotEyesOptions {
  /** Меш экрана-стены: режим двигает его, а размер под план этажа задаёт сцена. */
  screen: THREE.Object3D;
  /** Место и размер экрана на стене, м. */
  center: { x: number; y: number; z: number };
  size: { width: number; height: number };
  /** Открытое пространство вокруг мостика или комната со стенами. */
  openSpace: boolean;
  /** Где помнить выбор; `null` — нигде (тесты). */
  storage: LayoutStorage | null;
}

export interface RobotEyesState {
  /** Экран — окно «глазами робота». */
  active: boolean;
  /** Вид пола под ним. */
  view: WorldView;
}

export interface RobotEyesHandle {
  /** Кнопка — дочерняя к экрану-стене (сцена добавляет). */
  readonly object: THREE.Mesh;
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Экран сейчас — окно «глазами робота»: режим включён, и план этажа закрыт. */
  active(): boolean;
  /** Кому сообщать о смене вида; первый раз — сразу, с нынешним. */
  start(listener: (state: RobotEyesState) => void): void;
  /** План этажа открыли или закрыли. */
  setPlanOpen(open: boolean): void;
  /** Глаза держатся на другой высоте. */
  setEyeHeight(heightM: number): void;
  select(id: string): boolean;
  /** Режим сменили лучом — сцена сообщает main.ts (журнал сеанса). */
  onToggle(handler: (on: boolean) => void): void;
  dispose(): void;
}

export function createRobotEyes(opts: RobotEyesOptions): RobotEyesHandle {
  const { screen, center, size, storage } = opts;
  const button = createCanvasButton(BUTTON_W_M, BUTTON_H_M, ROBOT_EYES_TARGET_ID);
  button.mesh.position.set(BUTTON_X_M, size.height / 2 - BUTTON_H_M / 2 - BUTTON_MARGIN_M, BUTTON_Z_M);

  let on = storage?.getItem(ROBOT_EYES_STORAGE_KEY) === STORED_ON;
  let planOpen = false;
  let eyeHeightM: number = OPERATOR_EYE_HEIGHT_M;
  let listener: ((state: RobotEyesState) => void) | null = null;
  let toggled: ((on: boolean) => void) | null = null;

  const isActive = (): boolean => on && !planOpen;

  function placeScreen(): void {
    if (isActive()) {
      const place = eyesWindow(eyeHeightM, size.width, opts.openSpace);
      screen.position.set(place.position.x, place.position.y, place.position.z);
      screen.rotation.x = place.tiltRad;
      screen.scale.setScalar(place.scale);
      return;
    }
    screen.rotation.x = 0;
    screen.scale.setScalar(1);
    // При открытом плане экран — вставка в его углу, и место ей уже дал план (wall_plan.ts).
    if (!planOpen) screen.position.set(center.x, center.y, center.z);
  }

  function apply(): void {
    button.draw(on ? "☑ ГЛАЗАМИ РОБОТА" : "☐ ГЛАЗАМИ РОБОТА", on);
    button.mesh.visible = !planOpen;
    placeScreen();
    listener?.({ active: isActive(), view: isActive() ? robotEyesView(eyeHeightM) : PLAIN_VIEW });
  }

  function save(): void {
    try {
      if (on) storage?.setItem(ROBOT_EYES_STORAGE_KEY, STORED_ON);
      else storage?.removeItem(ROBOT_EYES_STORAGE_KEY);
    } catch {
      // приватный режим — выбор живёт до перезагрузки
    }
  }

  apply();

  return {
    object: button.mesh,
    targets: () => [{ id: ROBOT_EYES_TARGET_ID, object: button.mesh }],
    active: isActive,
    start(next) {
      listener = next;
      apply();
    },
    setPlanOpen(open) {
      planOpen = open;
      apply();
    },
    setEyeHeight(heightM) {
      eyeHeightM = heightM;
      if (isActive()) apply();
    },
    select(id) {
      if (id !== ROBOT_EYES_TARGET_ID) return false;
      on = !on;
      apply();
      save();
      toggled?.(on);
      return true;
    },
    onToggle(handler) {
      toggled = handler;
    },
    dispose: () => button.dispose()
  };
}
