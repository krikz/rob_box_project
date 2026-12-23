// Перевод «пол робота ↔ пол сцены» для режима «глазами робота» (issue #5796).
//
// Обычный вид: сцена = base_link, метр в метр (nav_frames.ts). Камера робота висит в 0,54 м над полом, а глаза
// оператора — на высоте роста: одна и та же точка пола видна под разными углами, и карта под ногами с картинкой
// камеры не сходятся. Пропорция простая: если пол увеличить в (высота глаз / высота камеры) раз вокруг точки под
// камерой, из глаз оператора он виден ровно так, как его видит камера. Глаза при этом остаются настоящими — высоту
// камеры сцены менять нельзя, в шлеме это чувствуется сразу.
//
// Направления и курсы от увеличения не меняются: и луч оператора, и стрелка цели переводятся без поворота. Цель
// навигации, путь, метки и слои считаются в метрах робота, как раньше; увеличенный пол — только картинка, и
// единственное место, где одно переходит в другое, — здесь.

import type { SceneXz } from "./nav_frames";

export interface WorldView {
  /** Во сколько раз пол робота увеличен на сцене. */
  readonly scale: number;
  /** Точка пола робота (сцена метр в метр), которая остаётся под оператором, — под камерой робота. */
  readonly center: SceneXz;
}

/** Обычный вид: метр пола — метр сцены, под оператором base_link. */
export const PLAIN_VIEW: WorldView = { scale: 1, center: { x: 0, z: 0 } };

interface Xyz {
  x: number;
  y: number;
  z: number;
}

/** Точка пола робота → где она на сцене при этом виде. */
export function toView(view: WorldView, point: SceneXz): SceneXz {
  return { x: view.scale * (point.x - view.center.x), z: view.scale * (point.z - view.center.z) };
}

/** Точка пола сцены → пол робота: обратное к {@link toView}. */
export function fromView(view: WorldView, point: SceneXz): SceneXz {
  return { x: point.x / view.scale + view.center.x, z: point.z / view.scale + view.center.z };
}

/**
 * Луч оператора → тот же луч в метрах робота. Увеличение одинаково по всем осям, поэтому направление то же, а начало
 * (глаз, рука) становится ближе к полу: пересечение с полом y = 0 — та самая точка робота, на которую светит луч.
 */
export function rayFromView<Ray extends { origin: Xyz; direction: Xyz }>(view: WorldView, ray: Ray): Ray {
  const floor = fromView(view, ray.origin);
  return { ...ray, origin: { x: floor.x, y: ray.origin.y / view.scale, z: floor.z } };
}

/** То, что умеет любой объект three.js: положение и масштаб. */
interface Placeable {
  position: { set(x: number, y: number, z: number): unknown };
  scale: { set(x: number, y: number, z: number): unknown };
}

/**
 * Положить группу, построенную в метрах робота, на увеличенный пол. Высоты слоёв ужимаются во столько же раз, во
 * сколько растёт пол: слой в 5 см над полом из глаз кажется дальше, чем он есть, а в этом виде по нему сверяют карту
 * с картинкой камеры. Поворот группы вокруг вертикали (карта, костмап) сохраняется: масштаб по горизонтали одинаков,
 * а сдвиг three.js применяет после поворота.
 */
export function applyView(object: Placeable, view: WorldView): void {
  const origin = toView(view, { x: 0, z: 0 });
  object.scale.set(view.scale, 1 / view.scale, view.scale);
  object.position.set(origin.x, 0, origin.z);
}
