// Рамка наведения для КНОПОК.
//
// Видео-панели умеют подсвечиваться сами (VideoPanel.setHighlight), а кнопки
// меню и пультов — это прозрачные меши (opacity 0) поверх canvas-текстуры:
// попал в них луч или прошёл в сантиметре мимо, картинка была одна и та же.
// Отсюда и «ложные срабатывания»: промах оператор замечал только по
// результату клика.
//
// Рамка — один меш на всю сцену: он переезжает на наведённую цель, повторяя
// её позу и размер. Дешевле, чем держать по подсветке на каждую из десятков
// кнопок.

import * as THREE from "three";

const localSize = new THREE.Vector3();
const worldScale = new THREE.Vector3();
const worldBox = new THREE.Box3();

/**
 * Размер плоской цели в её собственной плоскости, м. `false` — размера нет.
 *
 * Мировой bbox (`Box3.setFromObject`) для этого не годится: он выровнен по
 * осям мира, и у кнопки на панели, повёрнутой на 80° или наклонённой к
 * глазам, сплющен по одной оси и раздут по другой — рамка выходила то узкой
 * щелью, то ниже кнопки. Берём bbox геометрии в её собственных осях и
 * умножаем на мировой масштаб (меню над пультом ужато).
 */
export function planarTargetSize(object: THREE.Object3D, out: THREE.Vector2): boolean {
  const geometry = (object as THREE.Mesh).geometry as THREE.BufferGeometry | undefined;
  if (geometry) {
    if (!geometry.boundingBox) geometry.computeBoundingBox();
    if (!geometry.boundingBox) return false;
    geometry.boundingBox.getSize(localSize);
    object.getWorldScale(worldScale);
    out.set(localSize.x * worldScale.x, localSize.y * worldScale.y);
  } else {
    // Цель без своей геометрии (группа): мировой bbox — что есть.
    worldBox.setFromObject(object, true);
    worldBox.getSize(localSize);
    out.set(localSize.x, localSize.y);
  }
  return out.x > 0 && out.y > 0;
}

export interface HoverFrameHandle {
  readonly object: THREE.Mesh;
  /** Поставить рамку на цель; `null` — спрятать. */
  place(target: THREE.Object3D | null): void;
  dispose(): void;
}

export function createHoverFrame(): HoverFrameHandle {
  // Один проход (`forceSinglePass`): прозрачный двусторонний материал three.js иначе рисует дважды — изнанку и
  // лицо, — и у каждого прохода своя программа шейдера. Рамка плоская, сама себя не перекрывает: второй проход
  // ничего не добавлял, а его программа собиралась при первом наведении луча на кнопку, посреди сеанса (#5805).
  const material = new THREE.MeshBasicMaterial({
    color: 0x8fd4ff,
    transparent: true,
    opacity: 0.22,
    depthTest: false,
    depthWrite: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
  const frame = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), material);
  frame.visible = false;
  frame.renderOrder = 29;
  const size = new THREE.Vector2();

  return {
    object: frame,
    place(target: THREE.Object3D | null): void {
      if (!target) {
        frame.visible = false;
        return;
      }
      target.updateWorldMatrix(true, false);
      if (!planarTargetSize(target, size)) {
        frame.visible = false;
        return;
      }
      target.getWorldPosition(frame.position);
      target.getWorldQuaternion(frame.quaternion);
      // Чуть больше кнопки — рамка читается как обводка, а не как заливка.
      frame.scale.set(size.x * 1.04 + 0.012, size.y * 1.04 + 0.012, 1);
      // Выносим на волос к оператору, чтобы не тонуть в текстуре панели.
      frame.translateZ(0.004);
      frame.visible = true;
    },
    dispose(): void {
      frame.geometry.dispose();
      material.dispose();
    }
  };
}
