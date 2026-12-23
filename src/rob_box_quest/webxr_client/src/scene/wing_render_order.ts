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
//
// Экран-стена (камера во всю стену или вставкой на плане этажа, #5766) — та же беда: точки лидара, метки и подписи
// точек, лежащие на полу дальше экрана, светились поверх нижней половины видео и карточки «кто перед роботом» (запись
// шлема 18.12.2026, разбор bridgeqa, #5767). Его порядок — свой: выше пола (до 12) и плана этажа на той же стене
// (13–13,12, `map_panel.ts`) — вставка камеры лежит поверх плана, — но ниже вкладки «ПЛАН ЭТАЖА» (13,5), рамки вставки
// (13,6), строки статуса (14), крыльев и пультов (15 и выше): они ближе к оператору. Плоский пол перед экраном на экран
// не проецируется: луч глаза до него упирается в пол раньше, чем доходит до стены.

import * as THREE from "three";

/** Порядок основы крыла: выше слоёв пола (до 14). */
export const WING_RENDER_ORDER = 15;
/** Порядок видео экрана-стены: выше пола и плана этажа, ниже вкладки «ПЛАН ЭТАЖА» (13,5). */
export const WALL_SCREEN_RENDER_ORDER = 13.2;
/** Шаг порядка между уровнями экрана-стены: видео, глубина, рамки, подписи, галочки, карточка — до 13,25. */
export const WALL_SCREEN_LEVEL_STEP = 0.01;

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
  return liftByDepth(root, (level) => WING_RENDER_ORDER + level, false);
}

/**
 * Поднять экран-стену над слоями пола: все меши под `root` (видео и дочерние к нему рамки, глубина, галочки, карточка)
 * — в прозрачный проход, порядок — {@link WALL_SCREEN_RENDER_ORDER} плюс {@link WALL_SCREEN_LEVEL_STEP} на уровень
 * глубины. Непрозрачное (видео, рамки детекций) рисуется по-прежнему без смешивания и пишет глубину — на вид то же,
 * меняется только очередь. Туман экран не трогает: на стене его и так нет (начинается дальше), а в виде «глазами
 * робота» экран стоит в 13 м и выцветал бы. Звать, когда всё дочернее добавлено. Возвращает, сколько уровней
 * получилось.
 */
export function liftWallScreenOverFloor(root: THREE.Object3D): number {
  return liftByDepth(root, (level) => WALL_SCREEN_RENDER_ORDER + level * WALL_SCREEN_LEVEL_STEP, true);
}

function liftByDepth(root: THREE.Object3D, orderOf: (level: number) => number, keepOpaque: boolean): number {
  root.updateMatrixWorld(true);
  const toRoot = root.matrixWorld.clone().invert();
  const point = new THREE.Vector3();
  const meshes: { mesh: THREE.Mesh; depth: number }[] = [];
  root.traverse((object) => {
    if (object instanceof THREE.Mesh) meshes.push({ mesh: object, depth: depthInRoot(object, toRoot, point) });
  });
  const levels = [...new Set(meshes.map((item) => item.depth))].sort((a, b) => a - b);
  for (const { mesh, depth } of meshes) {
    mesh.renderOrder = orderOf(levels.indexOf(depth));
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const material of materials) {
      // Непрозрачный материал three.js и так рисует без смешивания; в прозрачном проходе — то же явно.
      if (keepOpaque && !material.transparent) material.blending = THREE.NoBlending;
      if (keepOpaque && "fog" in material) material.fog = false;
      material.transparent = true;
      if (material.side === THREE.DoubleSide) material.forceSinglePass = true;
      material.needsUpdate = true;
    }
  }
  return levels.length;
}
