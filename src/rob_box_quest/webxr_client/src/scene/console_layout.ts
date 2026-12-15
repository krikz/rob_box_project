// Пульты мостика: где стоят панели управления (issue #5550).
//
// Панели управления («ГОЛОС», «ПОТОКИ», до #5844 и «РЕЖИМЫ») раньше висели за спиной
// оператора — на −100°, −145° и +145° по азимуту, в 2,4 м. Чтобы нажать
// кнопку, оператор оборачивался; текст был около 11 dmm при норме 20–24.
//
// Правила расположения взяты из практик VR-интерфейсов (Google I/O 2017
// «Designing Screen Interfaces for VR», Mike Alger «Visual Design Methods
// for VR», Meta spatial-layout):
//   • видео — в центре; управление — в нижней периферии, в досягаемости;
//   • расстояние до интерфейса 1–2 м, не ближе 0,5 м;
//   • панель перпендикулярна взгляду;
//   • голову удобно поворачивать на ±30°, предел ±55°; вниз — до −40°.
//
// Пульт — панель на расстоянии CONSOLE_DISTANCE_M от глаз, наклонённая к
// ним. По возвышению пульт занимает полосу ниже экрана-стены и крыльев
// ТАРС: нижняя кромка рамки экрана-стены видна под −17,9…−21°, крыльев —
// под −14…−18°. Центр по азимуту свободен: там пол перед роботом — карта,
// лидар и цель навигации.
//
// Высота. Экраны стоят в 4 м, и лишние 40 см роста оператора сдвигают их на
// 6°. Пульт стоит в 1,2 м — те же 40 см сдвигают его на 18°, и у сидящего
// оператора он закрыл бы низ экранов. Поэтому пульты привязаны не к полу, а
// к высоте глаз: якорь (`updateEyeAnchor`) следит, на какой высоте глаза
// держатся, и двигает за ними всю группу пультов.
//
// Чистая геометрия без Three.js — тестируется числами
// (tests/console_layout.test.ts, tests/bridge_layout.test.ts).

/** Высота глаз оператора над полом, под которую рассчитана сцена, м. */
export const OPERATOR_EYE_HEIGHT_M = 1.6;

/** От глаз до центра пульта, м. */
export const CONSOLE_DISTANCE_M = 1.2;
/**
 * Верхняя кромка пульта: возвышение от линии глаз, градусы. На −22° углы
 * пульта (они дальше от глаз, чем середина кромки, и потому видны выше)
 * остаются ниже рамки экрана-стены — проверяет bridge_layout.test.ts.
 */
export const CONSOLE_TOP_ELEVATION_DEG = -22;
/** Нижняя кромка пульта. Ниже −60° оператор смотрит себе под ноги. */
export const CONSOLE_BOTTOM_ELEVATION_DEG = -60;

const RAD = Math.PI / 180;

/** Возвышение центра пульта, градусы (отрицательное — ниже глаз). */
export const CONSOLE_CENTER_ELEVATION_DEG = (CONSOLE_TOP_ELEVATION_DEG + CONSOLE_BOTTOM_ELEVATION_DEG) / 2;

/** Высота пульта, м: полоса возвышений на расстоянии CONSOLE_DISTANCE_M. */
export const CONSOLE_HEIGHT_M =
  2 * CONSOLE_DISTANCE_M * Math.tan(((CONSOLE_TOP_ELEVATION_DEG - CONSOLE_BOTTOM_ELEVATION_DEG) / 2) * RAD);

/** Центр пульта: расстояние от оси оператора по горизонтали, м. */
export const CONSOLE_RADIUS_M = CONSOLE_DISTANCE_M * Math.cos(CONSOLE_CENTER_ELEVATION_DEG * RAD);
/** Центр пульта: высота над полом, м. */
export const CONSOLE_Y_M = OPERATOR_EYE_HEIGHT_M + CONSOLE_DISTANCE_M * Math.sin(CONSOLE_CENTER_ELEVATION_DEG * RAD);

/**
 * Азимуты пультов, градусы от «вперёд» (плюс — вправо).
 *
 * Спереди — то, что нужно в каждом сеансе: слева речь («ГОЛОС» под консолью
 * ТАРС 1). Справа спереди место свободно: там стоял пульт «РЕЖИМЫ» (+38°),
 * его убрали — ни одна кнопка ничего не делала, руль берётся взводом стика
 * (#5844). «ПОТОКИ» настраивают раз за сеанс, под канал связи, — они стоят
 * сбоку справа, под видеопанелью глубины (+108°).
 *
 * Почему не три в ряд. Пульт наклонён, и его нижняя кромка ближе к оси
 * оператора, чем верхняя: по азимуту пульт внизу занимает ±27°, вверху
 * ±16°. Соседи на 38° друг от друга перекрывались бы нижними углами, поэтому
 * пульт справа спереди (+38°) и «ПОТОКИ» стояли на 60° друг от друга. Центр
 * свободен: от ±22° у верхней кромки до ±10° у нижней.
 */
export const CONSOLE_AZIMUTH_DEG = {
  voice: -38,
  streams: 98
} as const;

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface FacingPose {
  /** Поворот вокруг вертикали (`rotation.y` при порядке YXZ). */
  yawRad: number;
  /** Наклон (`rotation.x` при порядке YXZ): отрицательный — лицом вверх, к глазам. */
  pitchRad: number;
}

export interface ConsolePose extends FacingPose {
  position: Vec3;
}

/**
 * Развернуть панель в точке `position` лицом к глазам `eye`.
 * Панель по умолчанию смотрит в +Z; порядок поворотов — YXZ.
 */
export function faceEye(position: Vec3, eye: Vec3 = { x: 0, y: OPERATOR_EYE_HEIGHT_M, z: 0 }): FacingPose {
  const dx = eye.x - position.x;
  const dy = eye.y - position.y;
  const dz = eye.z - position.z;
  const horizontal = Math.hypot(dx, dz);
  return {
    yawRad: Math.atan2(dx, dz),
    // Поворот вокруг X на φ уводит нормаль (0,0,1) в (0, −sin φ, cos φ).
    pitchRad: -Math.atan2(dy, horizontal || 1e-9)
  };
}

/** Поза пульта на азимуте `azimuthDeg`: центр, поворот и наклон к глазам. */
export function consolePose(azimuthDeg: number): ConsolePose {
  const azimuth = azimuthDeg * RAD;
  const position = {
    x: CONSOLE_RADIUS_M * Math.sin(azimuth),
    y: CONSOLE_Y_M,
    z: -CONSOLE_RADIUS_M * Math.cos(azimuth)
  };
  return { position, ...faceEye(position) };
}

/** Точка на плоскости пульта: смещение (вправо, вверх) в метрах от его центра. */
export function consolePoint(pose: ConsolePose, right: number, up: number): Vec3 {
  const cosYaw = Math.cos(pose.yawRad);
  const sinYaw = Math.sin(pose.yawRad);
  const cosPitch = Math.cos(pose.pitchRad);
  const sinPitch = Math.sin(pose.pitchRad);
  // Оси панели после поворота YXZ: X' = (cos yaw, 0, −sin yaw),
  // Y' = (sin yaw · sin pitch, cos pitch, cos yaw · sin pitch).
  return {
    x: pose.position.x + right * cosYaw + up * sinYaw * sinPitch,
    y: pose.position.y + up * cosPitch,
    z: pose.position.z - right * sinYaw + up * cosYaw * sinPitch
  };
}

/**
 * Ниже этой высоты центр пульта перетаскиванием не опустить, м над полом.
 * Общий предел видеопанелей (0,8 м) не годится: пульт стоит на 0,81 м, а у
 * сидящего оператора — на 0,4 м, и первое же перетаскивание подняло бы его.
 */
export const CONSOLE_DRAG_MIN_Y_M = 0.2;

/** Верхняя кромка пульта: расстояние от оси оператора по горизонтали, м. */
export const CONSOLE_TOP_EDGE_RADIUS_M =
  (CONSOLE_DISTANCE_M * Math.cos(CONSOLE_TOP_ELEVATION_DEG * RAD)) /
  Math.cos(((CONSOLE_TOP_ELEVATION_DEG - CONSOLE_BOTTOM_ELEVATION_DEG) / 2) * RAD);

/** Ширина пульта, м, для canvas с данным отношением сторон (ширина / высота). */
export function consoleWidthM(aspect: number): number {
  return CONSOLE_HEIGHT_M * aspect;
}

/** Половина углового размера пульта по азимуту, градусы. */
export function consoleHalfSpanDeg(widthM: number): number {
  return Math.atan2(widthM / 2, CONSOLE_DISTANCE_M) / RAD;
}

/**
 * Размер в dmm: миллиметры на расстоянии 1 м (Google Daydream). Текст
 * читается с 20–24 dmm, цель для луча — от 64 dmm.
 */
export function dmm(sizeM: number, distanceM: number): number {
  return (sizeM * 1000) / distanceM;
}

/** Куда смотреть на точку из глаз: азимут и возвышение, градусы. */
export function sightAngles(point: Vec3, eye: Vec3 = { x: 0, y: OPERATOR_EYE_HEIGHT_M, z: 0 }): { azimuthDeg: number; elevationDeg: number } {
  const dx = point.x - eye.x;
  const dy = point.y - eye.y;
  const dz = point.z - eye.z;
  return {
    azimuthDeg: Math.atan2(dx, -dz) / RAD,
    elevationDeg: Math.atan2(dy, Math.hypot(dx, dz)) / RAD
  };
}

// ── Меню пульта ─────────────────────────────────────────────────────────
// Меню, которое открывает кнопка пульта (выбор голоса), встаёт как экран
// над клавиатурой: вертикально, на азимуте пульта, от его верхней кромки
// вверх. Меню ужимается так, чтобы и самый длинный список кончался не выше
// удобного предела взгляда: оператор поднимает глаза от кнопки и видит его
// целиком, не задирая голову. Короткий список остаётся внизу, у пульта.

/** Зазор между верхней кромкой пульта и низом меню, градусы возвышения. */
export const CONSOLE_MENU_GAP_DEG = 3;
/** Верх меню при самом длинном списке: выше +22° голову приходится запрокидывать. */
export const CONSOLE_MENU_TOP_ELEVATION_DEG = 22;

export interface ConsoleMenuPlacement {
  /** Середина нижней кромки меню. */
  bottom: Vec3;
  /** Поворот вокруг вертикали: меню смотрит на ось оператора. */
  yawRad: number;
  /** Во сколько раз ужать меню, чтобы при высоте `menuMaxHeightM` оно вошло в полосу. */
  scale: number;
}

/** Где открыть меню пульта, стоящего на азимуте `azimuthDeg`. */
export function consoleMenuPlacement(azimuthDeg: number, menuMaxHeightM: number): ConsoleMenuPlacement {
  const azimuth = azimuthDeg * RAD;
  const radius = CONSOLE_TOP_EDGE_RADIUS_M;
  const topY = OPERATOR_EYE_HEIGHT_M + radius * Math.tan(CONSOLE_MENU_TOP_ELEVATION_DEG * RAD);
  const bottomY =
    OPERATOR_EYE_HEIGHT_M + radius * Math.tan((CONSOLE_TOP_ELEVATION_DEG + CONSOLE_MENU_GAP_DEG) * RAD);
  const bottom = { x: radius * Math.sin(azimuth), y: bottomY, z: -radius * Math.cos(azimuth) };
  return {
    bottom,
    yawRad: Math.atan2(-bottom.x, -bottom.z),
    scale: Math.min(1, (topY - bottomY) / menuMaxHeightM)
  };
}

// ── Якорь высоты глаз ───────────────────────────────────────────────────

/** Глаза «держатся на высоте», пока не уходят от неё дальше этого, м. */
export const EYE_ANCHOR_STABLE_BAND_M = 0.06;
/** Сколько глаза должны продержаться на новой высоте, чтобы пульты пошли за ними, мс. */
export const EYE_ANCHOR_HOLD_MS = 1500;
/**
 * Мёртвая зона, м: на меньшую разницу пульты не реагируют. Наклон к пульту
 * опускает глаза на 10–20 см — пульт не должен от этого уезжать; сел или
 * встал — это 35 см и больше.
 */
export const EYE_ANCHOR_DEADBAND_M = 0.25;
/** Мёртвая зона первой привязки после входа в шлем: подгоняем точно. */
export const EYE_ANCHOR_CALIBRATION_BAND_M = 0.03;
/**
 * Правдоподобная высота глаз, м. Ниже — шлем лежит на столе или потерял
 * пол; выше — сбой трекинга. Такие замеры якорь пропускает.
 */
export const EYE_ANCHOR_MIN_M = 0.9;
export const EYE_ANCHOR_MAX_M = 2.0;
/** Постоянная времени, с которой пульты доезжают до новой высоты, мс. */
export const EYE_ANCHOR_SETTLE_MS = 300;

export interface EyeAnchor {
  /** Высота глаз, под которую пульты стоят сейчас, м. */
  anchoredY: number;
  /** Высота глаз, к которой пульты доезжают, м. */
  targetY: number;
  /** Высота, на которой глаза держатся сейчас, и с какого момента. */
  candidateY: number;
  candidateSinceMs: number;
  /** Первая привязка после входа в шлем ещё впереди: мёртвая зона — CALIBRATION_BAND. */
  calibrating: boolean;
  lastUpdateMs: number | null;
}

export function createEyeAnchor(): EyeAnchor {
  return {
    anchoredY: OPERATOR_EYE_HEIGHT_M,
    targetY: OPERATOR_EYE_HEIGHT_M,
    candidateY: OPERATOR_EYE_HEIGHT_M,
    candidateSinceMs: 0,
    calibrating: false,
    lastUpdateMs: null
  };
}

/** Вход в шлем или выход из него: следующую устойчивую высоту глаз принять точно. */
export function recalibrateEyeAnchor(anchor: EyeAnchor): void {
  anchor.calibrating = true;
}

/**
 * Один кадр якоря: `eyeY` — высота глаз сейчас. Возвращает, на сколько
 * поднять группу пультов над расчётным положением, м (отрицательное — вниз).
 */
export function updateEyeAnchor(anchor: EyeAnchor, eyeY: number, nowMs: number): number {
  const plausible = Number.isFinite(eyeY) && eyeY >= EYE_ANCHOR_MIN_M && eyeY <= EYE_ANCHOR_MAX_M;
  if (plausible) {
    if (Math.abs(eyeY - anchor.candidateY) > EYE_ANCHOR_STABLE_BAND_M) {
      anchor.candidateY = eyeY;
      anchor.candidateSinceMs = nowMs;
    } else if (nowMs - anchor.candidateSinceMs >= EYE_ANCHOR_HOLD_MS) {
      const band = anchor.calibrating ? EYE_ANCHOR_CALIBRATION_BAND_M : EYE_ANCHOR_DEADBAND_M;
      if (Math.abs(anchor.candidateY - anchor.targetY) > band) anchor.targetY = anchor.candidateY;
      anchor.calibrating = false;
    }
  } else {
    // Неправдоподобный замер прерывает «держится на высоте»: отсчёт начнётся заново.
    anchor.candidateSinceMs = nowMs;
  }

  const elapsedMs = anchor.lastUpdateMs === null ? 0 : Math.max(0, nowMs - anchor.lastUpdateMs);
  anchor.lastUpdateMs = nowMs;
  const remaining = anchor.targetY - anchor.anchoredY;
  if (Math.abs(remaining) < 0.001) {
    anchor.anchoredY = anchor.targetY;
  } else {
    anchor.anchoredY += remaining * (1 - Math.exp(-elapsedMs / EYE_ANCHOR_SETTLE_MS));
  }
  return anchor.anchoredY - OPERATOR_EYE_HEIGHT_M;
}
