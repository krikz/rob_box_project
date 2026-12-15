// Крылья ТАРС поверх слоёв пола (issue #5913).
//
// Слои пола — карта, скан лидара, путь и слои Nav2, метки — рисуются без проверки глубины (`depthTest: false`) в
// прозрачном проходе, после всего непрозрачного: иначе стены комнаты мостика (7×8 м) резали бы карту этажа (47×37 м)
// по своей границе (шапка `floor_overlay.ts`). Для такой карты крылья ТАРС — тоже стены: всё, что лежит на полу за
// крылом, светилось поверх нижней части его экрана («ЗАДАЧИ» и «ИСПОЛНЯЕТСЯ» головы, консоль ТАРС 1, графики ТАРС 2).
//
// Крыло переводится в прозрачный проход с порядком выше пола (слои пола — до 14): оно рисуется после пола и закрывает
// его там, где стоит. Глубина по-прежнему проверяется: комната, пульты и руки перед крылом его закрывают. Внутри крыла
// порядок — по удалению от плоскости экрана вдоль его нормали: основа, подсветка, слои, вкладка. У прозрачных мешей
// с одним порядком three.js сам решает, кто раньше (по расстоянию до центра меша), а слою с прозрачными пикселями
// нужна основа, уже нарисованная под ним.
//
// Двусторонний прозрачный материал three.js рисует двумя проходами (изнанка, потом лицо) — у плоского экрана это
// лишний вызов и лишняя программа шейдера; здесь он рисуется одним (`forceSinglePass`).
//
// Цена: столбик лидара, физически стоящий перед крылом, тоже окажется за ним — слои пола глубину не пишут. Крылья —
// у края комнаты, перед ними на полу бывает редко.

import * as THREE from "three";

/** Порядок основы крыла: выше слоёв пола (до 14). */
export const WING_RENDER_ORDER = 15;

/** Удаление меша от плоскости корня вдоль её нормали, м; округлено, чтобы слои одной глубины были одним уровнем. */
function depthInRoot(object: THREE.Object3D, toRoot: THREE.Matrix4, point: THREE.Vector3): number {
  point.setFromMatrixPosition(object.matrixWorld).applyMatrix4(toRoot);
  return Math.round(point.z * 1e5) / 1e5;
}

/**
 * Поднять крыло над слоями пола: все меши под `root` — в прозрачный проход, порядок — {@link WING_RENDER_ORDER} плюс
 * уровень глубины в плоскости крыла (дальний — раньше). Звать после того, как крыло собрано (меши, созданные позже,
 * останутся в непрозрачном проходе). Возвращает, сколько уровней получилось.
 */
export function liftOverFloor(root: THREE.Object3D): number {
  root.updateMatrixWorld(true);
  const toRoot = root.matrixWorld.clone().invert();
  const point = new THREE.Vector3();
  const meshes: { mesh: THREE.Mesh; depth: number }[] = [];
  root.traverse((object) => {
    if (object instanceof THREE.Mesh) meshes.push({ mesh: object, depth: depthInRoot(object, toRoot, point) });
  });
  const levels = [...new Set(meshes.map((item) => item.depth))].sort((a, b) => a - b);
  for (const { mesh, depth } of meshes) {
    mesh.renderOrder = WING_RENDER_ORDER + levels.indexOf(depth);
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const material of materials) {
      material.transparent = true;
      if (material.side === THREE.DoubleSide) material.forceSinglePass = true;
      material.needsUpdate = true;
    }
  }
  return levels.length;
}
