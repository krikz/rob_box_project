// Где стоят таблички с именами точек навигации (issue #5698). Чистая
// геометрия без three.js: scene/waypoint_marks.ts по ней строит вершины.
//
// Задача. Мостик эгоцентричен: карта лежит на полу в натуральную величину,
// оператор стоит в роботе. Точка в двадцати метрах — это двадцать метров
// пола под скользящим углом: подпись, лежащую на полу, не прочесть. Поэтому
// у точки стоит стойка, на стойке — табличка лицом к оператору.
//
// Правила:
//   * табличка одного углового размера на любом расстоянии (`LABEL_HEIGHT_DEG`)
//     — далёкое имя читается так же, как близкое;
//   * таблички не закрывают друг друга: ближняя стоит на своей высоте, дальняя,
//     если попадает на неё, поднимается выше (стойка становится длиннее);
//   * выше `LABEL_MAX_ELEVATION_DEG` табличку не поднимаем — её не видно;
//     точка под ногами оператора (робот стоит на ней) тоже без таблички.
//
// Стойка — не линия в один пиксель: её ширина тоже угловая (`STEM_WIDTH_DEG`),
// тонкая линия вдали мерцает при движении головы (#5539).

/** Высота глаз оператора над полом мостика, м (= EYE_HEIGHT_M в captain_bridge.ts). */
export const OPERATOR_EYE_M = 1.6;
/** Высота таблички, как её видит оператор. В шлеме Quest 2 — около 40 пикселей. */
export const LABEL_HEIGHT_DEG = 2.0;
/** Зазор между соседними табличками. */
export const LABEL_GAP_DEG = 0.3;
/** Высота центра таблички над полом, если ей никто не мешает, м. */
export const LABEL_BASE_HEIGHT_M = 0.55;
/** Ближе этого табличка не уменьшается: размер как на этом расстоянии, м. */
export const LABEL_NEAR_M = 1.2;
/** Точка ближе — под ногами оператора: таблички нет. */
export const LABEL_MIN_DISTANCE_M = 0.35;
/** Выше этого возвышения табличку не поднимаем. */
export const LABEL_MAX_ELEVATION_DEG = 24;
/** Ширина стойки, как её видит оператор. В шлеме — около 3 пикселей. */
export const STEM_WIDTH_DEG = 0.14;
/** Наименьшая ширина стойки, м. */
export const STEM_MIN_WIDTH_M = 0.012;
/** Дальше этого кружок у основания стойки не рисуем: под скользящим углом он мерцает. */
export const FOOT_MAX_DISTANCE_M = 6;
/** Радиус кружка у основания стойки, м. */
export const FOOT_RADIUS_M = 0.11;

const RAD = Math.PI / 180;

export interface LabelInput {
  /** Точка на полу сцены (оператор в начале координат, вперёд = −Z). */
  x: number;
  z: number;
  /** Ширина таблички к её высоте (длинное имя — широкая табличка). */
  aspect: number;
}

export interface LabelPlacement {
  /** Табличка и стойка видны. */
  visible: boolean;
  /** Центр таблички в сцене, м. */
  x: number;
  y: number;
  z: number;
  /** Размер таблички в сцене, м. */
  width: number;
  height: number;
  /** Вправо для оператора, смотрящего на табличку (единичный вектор на полу). */
  rightX: number;
  rightZ: number;
  /** Ширина стойки, м. */
  stemWidth: number;
  /** Рисовать кружок у основания. */
  foot: boolean;
  /** Расстояние до точки по полу, м. */
  distance: number;
  /** Куда смотреть на центр таблички: азимут (0 — вперёд, + вправо) и возвышение, рад. */
  azimuth: number;
  elevation: number;
}

function angleDelta(a: number, b: number): number {
  const d = a - b;
  return Math.atan2(Math.sin(d), Math.cos(d));
}

/** Разложить таблички: вход и выход идут в одном порядке. */
export function placeLabels(points: readonly LabelInput[]): LabelPlacement[] {
  const height = LABEL_HEIGHT_DEG * RAD;
  const gap = LABEL_GAP_DEG * RAD;
  const maxElevation = LABEL_MAX_ELEVATION_DEG * RAD;
  const out: LabelPlacement[] = points.map((p) => {
    const distance = Math.hypot(p.x, p.z);
    const sizeDistance = Math.max(distance, LABEL_NEAR_M);
    const dirX = distance > 1e-6 ? p.x / distance : 0;
    const dirZ = distance > 1e-6 ? p.z / distance : -1;
    const worldHeight = sizeDistance * Math.tan(height);
    return {
      visible: distance >= LABEL_MIN_DISTANCE_M,
      x: p.x,
      y: LABEL_BASE_HEIGHT_M,
      z: p.z,
      width: worldHeight * p.aspect,
      height: worldHeight,
      rightX: 0 - dirZ,
      rightZ: dirX,
      stemWidth: Math.max(STEM_MIN_WIDTH_M, distance * Math.tan(STEM_WIDTH_DEG * RAD)),
      foot: distance <= FOOT_MAX_DISTANCE_M,
      distance,
      azimuth: Math.atan2(p.x, 0 - p.z),
      elevation: Math.atan2(LABEL_BASE_HEIGHT_M - OPERATOR_EYE_M, sizeDistance)
    };
  });

  // Ближние первыми: они остаются на своей высоте, дальние поднимаются над ними.
  const order = out
    .map((_, index) => index)
    .filter((index) => out[index].visible)
    .sort((a, b) => out[a].distance - out[b].distance || a - b);
  const placed: number[] = [];
  for (const index of order) {
    const label = out[index];
    const halfWidth = (height * points[index].aspect) / 2;
    for (let guard = 0; guard <= placed.length; guard += 1) {
      let lifted = label.elevation;
      for (const other of placed) {
        const o = out[other];
        const otherHalfWidth = (height * points[other].aspect) / 2;
        if (Math.abs(angleDelta(label.azimuth, o.azimuth)) >= halfWidth + otherHalfWidth + gap) continue;
        if (Math.abs(label.elevation - o.elevation) >= height + gap) continue;
        lifted = Math.max(lifted, o.elevation + height + gap);
      }
      if (lifted === label.elevation) break;
      label.elevation = lifted;
    }
    if (label.elevation > maxElevation) {
      label.visible = false;
      continue;
    }
    const sizeDistance = Math.max(label.distance, LABEL_NEAR_M);
    label.y = OPERATOR_EYE_M + sizeDistance * Math.tan(label.elevation);
    placed.push(index);
  }
  return out;
}
