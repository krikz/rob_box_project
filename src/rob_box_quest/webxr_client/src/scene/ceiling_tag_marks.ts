// Метки потолка на полу мостика (issue #5888): квадрат под каждой меткой раскладки, видимые сейчас — крупнее и ярче.
//
// Только рисование: точки уже в сцене, из `map` их перекладывает nav/nav_layer.ts. Два меша без текстур (все метки и
// видимые) — два вызова отрисовки на любое число меток; материал — тот же, что у слоёв навигации (`depthTest: false`,
// один проход, без тумана): новой программы шейдеров не нужно (#5805). Слой — над лидаром (10) и под метками точек
// навигации (11): таблички мест важнее.

import * as THREE from "three";
import type { SceneXz } from "../nav/nav_frames";
import { MAX_CEILING_TAGS } from "../nav/ceiling_tags";

/** Высота квадратов над полом: под стойками точек навигации (0.09), над слоями навигации (0.085). */
export const TAG_FLOOR_Y = 0.087;
/** Сторона квадрата метки на полу, м: больше самой метки (0,12 м), чтобы её было видно с места оператора. */
export const TAG_MARK_SIDE_M = 0.24;
/** Видимая сейчас — ромб покрупнее. */
export const SEEN_MARK_SIDE_M = 0.44;
const TAG_COLOR = 0x3fb6a8;
const SEEN_COLOR = 0xffc94d;

export interface CeilingTagMark {
  point: SceneXz;
  seen: boolean;
}

export interface CeilingTagMarksHandle {
  object: THREE.Group;
  /** Положить метки; пустой массив — убрать все. */
  set(marks: readonly CeilingTagMark[]): void;
  counts(): { all: number; seen: number };
  dispose(): void;
}

function material(color: number, opacity: number): THREE.MeshBasicMaterial {
  // Те же настройки, что у overlayMaterial слоёв навигации (scene/nav_overlay.ts), с обычным смешиванием.
  return new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity,
    depthTest: false,
    depthWrite: false,
    fog: false,
    toneMapped: false,
    side: THREE.DoubleSide,
    forceSinglePass: true
  });
}

function squares(count: number): THREE.BufferGeometry {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(count * 12), 3));
  const indices = new Uint16Array(count * 6);
  for (let q = 0; q < count; q += 1) indices.set([q * 4, q * 4 + 1, q * 4 + 2, q * 4, q * 4 + 2, q * 4 + 3], q * 6);
  geometry.setIndex(new THREE.BufferAttribute(indices, 1));
  geometry.setDrawRange(0, 0);
  return geometry;
}

/** Квадрат (или ромб) со стороной `side` вокруг точки на высоте `y`. */
function putSquare(array: Float32Array, index: number, p: SceneXz, side: number, diamond: boolean): void {
  const h = side / 2;
  const corners = diamond
    ? [p.x - h, p.z, p.x, p.z - h, p.x + h, p.z, p.x, p.z + h]
    : [p.x - h, p.z - h, p.x + h, p.z - h, p.x + h, p.z + h, p.x - h, p.z + h];
  for (let k = 0; k < 4; k += 1) array.set([corners[k * 2], TAG_FLOOR_Y, corners[k * 2 + 1]], index * 12 + k * 3);
}

export function createCeilingTagMarks(): CeilingTagMarksHandle {
  const object = new THREE.Group();
  object.name = "ceiling_tag_marks";
  const all = new THREE.Mesh(squares(MAX_CEILING_TAGS), material(TAG_COLOR, 0.55));
  all.name = "ceiling_tag_marks_all";
  all.renderOrder = 10.5;
  const seen = new THREE.Mesh(squares(MAX_CEILING_TAGS), material(SEEN_COLOR, 0.9));
  seen.name = "ceiling_tag_marks_seen";
  seen.renderOrder = 10.6;
  for (const mesh of [all, seen]) {
    mesh.frustumCulled = false; // метки этажа уходят за пределы комнаты
    mesh.visible = false;
    object.add(mesh);
  }
  let shownAll = 0;
  let shownSeen = 0;

  return {
    object,
    set(marks) {
      const allArray = all.geometry.attributes.position.array as Float32Array;
      const seenArray = seen.geometry.attributes.position.array as Float32Array;
      shownAll = 0;
      shownSeen = 0;
      for (const mark of marks.slice(0, MAX_CEILING_TAGS)) {
        putSquare(allArray, shownAll, mark.point, TAG_MARK_SIDE_M, false);
        shownAll += 1;
        if (!mark.seen) continue;
        putSquare(seenArray, shownSeen, mark.point, SEEN_MARK_SIDE_M, true);
        shownSeen += 1;
      }
      all.geometry.attributes.position.needsUpdate = true;
      all.geometry.setDrawRange(0, shownAll * 6);
      all.visible = shownAll > 0;
      seen.geometry.attributes.position.needsUpdate = true;
      seen.geometry.setDrawRange(0, shownSeen * 6);
      seen.visible = shownSeen > 0;
    },
    counts: () => ({ all: shownAll, seen: shownSeen }),
    dispose() {
      for (const mesh of [all, seen]) {
        mesh.geometry.dispose();
        (mesh.material as THREE.Material).dispose();
      }
    }
  };
}
