// Геометрия крыльев ТАРС (issue #2113) — отдельно от сцены мостика.
//
// Копии главного экрана по бокам, шарнирно прижаты к его вертикальным кромкам и отогнуты на 50° к оператору
// (меши ставит createCaptainBridge). Здесь только числа и чистые функции: их читают и сцена, и раскладка
// табличек мест (nav/waypoint_labels.ts, #5866), которая сцену импортировать не может — сцена сама строит слой
// навигации, и импорт был бы по кругу.

export const TARS_PANEL_SIZE = { width: 4.8, height: 2.7 } as const; // = как главный экран
export const TARS_PANEL_Y = 1.5; // = как главный экран
const TARS_MAIN_EDGE_X = 2.4; // край главного экрана (половина его 4.8 м)
/**
 * Зазор между вертикальной кромкой главного экрана и шарниром крыла, м.
 * Рамка главного экрана выступает за видео на ~0.05 м, поэтому 0.2 м
 * оставляют видимую щель ~0.15 м между рамкой и панелью ТАРС (раньше
 * крылья стояли вплотную и «торчали» в главный экран). Дальняя кромка
 * при этом уходит в |x| ≈ 5.69 < SHELL_HALF_W 5.8.
 */
export const TARS_WING_GAP_M = 0.2;
const TARS_HINGE_X = TARS_MAIN_EDGE_X + TARS_WING_GAP_M;
const TARS_MAIN_Z = -3.9; // плоскость главного экрана
/** Отгиб крыла от плоскости главного: 180° − 130° = 50°. */
export const TARS_FLARE_RAD = (50 * Math.PI) / 180;
// Центр крыла = кромка главного + половина ширины крыла вдоль отгиба.
export const TARS_WING_X = TARS_HINGE_X + (TARS_PANEL_SIZE.width / 2) * Math.cos(TARS_FLARE_RAD);
export const TARS_WING_Z = TARS_MAIN_Z + (TARS_PANEL_SIZE.width / 2) * Math.sin(TARS_FLARE_RAD);

/** Отрезок на полу сцены (вид сверху): x — вправо, z — назад; оператор в начале координат. */
export interface FloorSegment {
  x1: number;
  z1: number;
  x2: number;
  z2: number;
}

/** Шарнир правого крыла и его дальняя кромка на полу. */
function rightWingEnds(): { nearX: number; nearZ: number; farX: number; farZ: number } {
  return {
    nearX: TARS_HINGE_X,
    nearZ: TARS_MAIN_Z,
    farX: TARS_HINGE_X + TARS_PANEL_SIZE.width * Math.cos(TARS_FLARE_RAD),
    farZ: TARS_MAIN_Z + TARS_PANEL_SIZE.width * Math.sin(TARS_FLARE_RAD)
  };
}

/**
 * Сектор азимутов (градусы, 0 = прямо, модуль — в любую сторону), который
 * крыло TARS занимает из глаз оператора в (0, 0). Чистая функция: панели
 * на окружности вокруг оператора не должны заходить в этот сектор, иначе
 * они закрывают крыло (так было с depth −75° и «ГОЛОС» +60°).
 */
export function tarsWingSectorDeg(): { min: number; max: number } {
  const ends = rightWingEnds();
  const az = (x: number, z: number) => (Math.atan2(x, -z) * 180) / Math.PI;
  return { min: az(ends.nearX, ends.nearZ), max: az(ends.farX, ends.farZ) };
}

/**
 * Оба крыла на полу — отрезок от шарнира до дальней кромки, левое (ТАРС 1) и правое (ТАРС 2).
 * Крыло стоит от пола почти до потолка (0,15…2,85 м), поэтому из глаз оператора то, что за этим отрезком,
 * закрыто крылом на любой высоте, на которой стоят таблички мест.
 */
export function tarsWingFloorSegments(): readonly FloorSegment[] {
  const ends = rightWingEnds();
  return [
    { x1: -ends.nearX, z1: ends.nearZ, x2: -ends.farX, z2: ends.farZ },
    { x1: ends.nearX, z1: ends.nearZ, x2: ends.farX, z2: ends.farZ }
  ];
}
