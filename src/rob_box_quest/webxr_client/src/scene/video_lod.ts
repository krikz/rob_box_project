// Размер кадра видеопотока по размеру панели в кадре (issue #5788).
//
// Зачем. Кадр камеры 1280×720 — это заливка текстуры 3,7 МБ на каждый кадр потока. Замер 14.12.2026 (Quest 2,
// 90 Гц, отчёты шлема): с такой камерой шлем пропускает такт в 2,8 % кадров, с камерой 640×360 и без камер —
// в 0,6 %. При этом экран-стена (4,8 м в 3,9 м от оператора) занимает в буфере глаза около 800 точек по ширине:
// больше шлем показать не может, а уменьшение текстуры без мип-уровней ещё и мерцает на мелких деталях.
//
// Как. Страница считает, сколько точек буфера занимает панель по ширине, и просит у сервера кадр не шире ближайшей
// ступени (SUBSCRIBE.max_width, server/stream_size.py). Подошёл оператор к экрану — ступень выше, вплоть до кадра
// как есть. Ступеней немного и переход вверх с запасом: каждая смена — новая подписка и новая текстура.
//
// Чистая логика без Three.js: размеры и расстояния приходят числами.

/** Ступени ширины кадра, точек. Шире последней — кадр как есть (`null`). */
export const STREAM_WIDTH_STEPS: readonly number[] = [320, 480, 640, 800, 960, 1280];

/**
 * Какая доля точек панели в кадре должна быть покрыта точками потока. Буфер глаза в шлеме реже всего по центру
 * взгляда (проекция плоская, к краям точки гуще) — расчёт идёт по центру, и десятая часть сверху погоды не делает,
 * зато место оператора (≈800 точек) уверенно попадает на ступень 800, а не на границу со следующей.
 */
export const STREAM_WIDTH_MARGIN = 0.9;

/** Переход на ступень выше — когда нужная ширина превысила текущую на столько; вниз — как только хватает нижней. */
export const STREAM_WIDTH_HYSTERESIS = 0.1;

/** Ближе панель «не бывает»: голова в самой панели дала бы бесконечный размер. */
export const MIN_PANEL_DISTANCE_M = 0.3;

/** Как часто сцена пересчитывает размер, мс. Оператор ходит медленно, а переход — это новая подписка. */
export const STREAM_LOD_PERIOD_MS = 500;

/** Границы параметра адреса `cam_w` — как у сервера (stream_size.py MIN_MAX_WIDTH / MAX_MAX_WIDTH). */
export const MIN_STREAM_WIDTH = 160;
export const MAX_STREAM_WIDTH = 4096;

/**
 * Сколько точек буфера кадра панель занимает по ширине.
 *
 * `focalPx` — фокус проекции в точках буфера (элемент [0][0] матрицы проекции × половина ширины вьюпорта):
 * предмет шириной W на расстоянии D занимает `focalPx · W / D` точек. `distanceM` — до ближайшей точки панели.
 */
export function panelFootprintPx(panelWidthM: number, distanceM: number, focalPx: number): number {
  if (!(panelWidthM > 0) || !(focalPx > 0) || !Number.isFinite(distanceM)) return 0;
  return (focalPx * panelWidthM) / Math.max(distanceM, MIN_PANEL_DISTANCE_M);
}

/**
 * Расстояние от точки до ближайшей точки прямоугольника панели. Точка — в осях панели: центр в начале, панель
 * в плоскости XY, размеры `widthM` × `heightM`.
 */
export function distanceToPanel(local: { x: number; y: number; z: number }, widthM: number, heightM: number): number {
  const dx = Math.max(Math.abs(local.x) - widthM / 2, 0);
  const dy = Math.max(Math.abs(local.y) - heightM / 2, 0);
  return Math.hypot(dx, dy, local.z);
}

/** Наименьшая ступень не уже нужной ширины; `null` — нужен кадр как есть. */
function stepFor(needPx: number): number | null {
  for (const step of STREAM_WIDTH_STEPS) {
    if (step >= needPx) return step;
  }
  return null;
}

/**
 * Ширина потока для панели, которая занимает в кадре `footprintPx` точек.
 *
 * `current` — что выбрано сейчас: число, `null` (кадр как есть) или `undefined` (ещё не выбирали). Возвращает
 * новую ширину или ту же самую: вверх — только с запасом `STREAM_WIDTH_HYSTERESIS`, чтобы у границы ступени
 * размер не прыгал от покачивания головы.
 */
export function pickStreamWidth(footprintPx: number, current?: number | null): number | null {
  const need = Math.max(0, footprintPx) * STREAM_WIDTH_MARGIN;
  const ideal = stepFor(need);
  if (current === undefined || ideal === current) return ideal;
  const currentValue = current ?? Infinity;
  const idealValue = ideal ?? Infinity;
  if (idealValue > currentValue) {
    return need > currentValue * (1 + STREAM_WIDTH_HYSTERESIS) ? ideal : current;
  }
  return ideal;
}

/** Что просит адрес страницы: считать самим или держать заданную ширину. */
export type StreamWidthOverride = { mode: "auto" } | { mode: "fixed"; width: number | null };

/**
 * Параметр адреса `cam_w` — для опыта в шлеме (сравнить размеры по отчётам и на глаз): число — держать эту ширину
 * на всех видеопотоках, `full` — кадр как есть (как было до #5788). Нет параметра или мусор — считать самим.
 */
export function parseStreamWidthOverride(search: string): StreamWidthOverride {
  const raw = new URLSearchParams(search).get("cam_w");
  if (raw === null) return { mode: "auto" };
  if (raw === "full") return { mode: "fixed", width: null };
  if (!/^\d+$/.test(raw)) return { mode: "auto" };
  const width = Number(raw);
  if (width < MIN_STREAM_WIDTH || width > MAX_STREAM_WIDTH) return { mode: "auto" };
  return { mode: "fixed", width };
}

/** Панель с видеопотоком, как её видит оператор в этот момент. */
export interface StreamPanelView {
  topic: string;
  /** Ширина панели, м. */
  widthM: number;
  /** От головы до ближайшей точки панели, м. */
  distanceM: number;
}

/**
 * Выбор ширины по всем панелям сцены: раз в `STREAM_LOD_PERIOD_MS` пересчитывает, для каждой темы берёт самую
 * крупную в кадре панель и сообщает о перемене. Сам ничего не шлёт: куда нести ширину, решает вызывающий.
 */
export class StreamWidthSelector {
  private readonly chosen = new Map<string, number | null>();
  private lastUpdateMs = Number.NEGATIVE_INFINITY;

  constructor(
    private readonly onChange: (topic: string, maxWidth: number | null) => void,
    private readonly override: StreamWidthOverride = { mode: "auto" }
  ) {}

  /** Выбранная ширина темы; `undefined` — темы нет на экране. */
  widthFor(topic: string): number | null | undefined {
    return this.chosen.get(topic);
  }

  /** Пора ли пересчитывать: вызывающий спрашивает до того, как собирать панели (кадр — 90 раз в секунду). */
  due(nowMs: number): boolean {
    return nowMs - this.lastUpdateMs >= STREAM_LOD_PERIOD_MS;
  }

  /**
   * `focalPx` — фокус проекции в точках буфера кадра (см. `panelFootprintPx`). Нет проекции (`focalPx` не
   * положительный) — выбор не трогаем: размер считать не из чего.
   */
  update(nowMs: number, focalPx: number, panels: Iterable<StreamPanelView>): void {
    if (!this.due(nowMs)) return;
    this.lastUpdateMs = nowMs;
    if (this.override.mode === "auto" && !(focalPx > 0)) return;

    const footprints = new Map<string, number>();
    for (const panel of panels) {
      const footprint = panelFootprintPx(panel.widthM, panel.distanceM, focalPx);
      footprints.set(panel.topic, Math.max(footprints.get(panel.topic) ?? 0, footprint));
    }
    for (const [topic, footprint] of footprints) {
      const current = this.chosen.get(topic);
      const next = this.override.mode === "fixed" ? this.override.width : pickStreamWidth(footprint, current);
      if (current !== undefined && current === next) continue;
      this.chosen.set(topic, next);
      this.onChange(topic, next);
    }
    // Панель убрали со сцены: вернётся — выберем заново, с первого расчёта.
    for (const topic of [...this.chosen.keys()]) {
      if (!footprints.has(topic)) this.chosen.delete(topic);
    }
  }
}

// ── Кадр не заливается, пока на панель не смотрят (issue #5797) ─────────────────────────────────────────────────
//
// Зачем. Заливка текстуры не зависела от того, видит ли оператор панель: потолочный экран висит над головой, панель
// глубины стоит за правым плечом, а их кадры шли в видеопамять шлема наравне с экраном-стеной — у потолочной камеры
// это 2 МБ пять раз в секунду. Каждая заливка — риск пропущенного такта (#5788).
//
// Как. Сцена раз в `PANEL_VIEW_PERIOD_MS` проверяет, попадает ли прямоугольник панели в поле зрения. Панель вне его
// кадры по-прежнему получает и декодирует, но в текстуру не кладёт: держит последний и заливает его сразу, как
// только на неё посмотрят (`VideoPanel.setInView`).
//
// В шлеме поле зрения берётся уже настоящего, на `PANEL_VIEW_INSET_XR_DEG` с каждого края. Потолочный экран своим
// передним краем поднимается над горизонтом на 46° — это самый край линзы Quest 2 при взгляде прямо. Без сужения он
// «в поле зрения» всегда, и правка ничего не даёт; с сужением он оживает, когда оператор поднимет голову на
// десяток градусов, а до того у края линзы стоит последний залитый кадр. В окне браузера сужения нет: там край
// кадра виден так же резко, как середина.

/** Точка в осях наблюдателя: +X вправо, +Y вверх, взгляд вдоль −Z. */
export interface ViewPoint {
  x: number;
  y: number;
  z: number;
}

/** Поле зрения: тангенсы углов от оси взгляда до левого, правого, нижнего и верхнего края (все положительные). */
export interface ViewTangents {
  left: number;
  right: number;
  bottom: number;
  top: number;
}

/** На сколько градусов с каждого края поле зрения шлема считается уже настоящего. */
export const PANEL_VIEW_INSET_XR_DEG = 10;

/** Как часто сцена проверяет, какие панели в поле зрения, мс. Быстрый поворот головы — 200°/с: за это время 10°. */
export const PANEL_VIEW_PERIOD_MS = 50;

/** Уже этого половина поля зрения не делается: при любом сужении панель прямо по оси взгляда остаётся «на виду». */
const MIN_VIEW_HALF_ANGLE_DEG = 5;

/** Ближе этой плоскости к глазам прямоугольник не режется: панель вплотную к лицу и так на виду. */
const VIEW_NEAR_M = 0.05;

const DEG = Math.PI / 180;

/**
 * Поле зрения из матрицы проекции (16 чисел по столбцам, как `Matrix4.elements` в three.js). Проекция шлема
 * несимметрична — края считаются по отдельности. `null` — матрица не перспективная.
 */
export function viewTangentsFromProjection(elements: ArrayLike<number>): ViewTangents | null {
  const scaleX = elements[0];
  const scaleY = elements[5];
  const shiftX = elements[8];
  const shiftY = elements[9];
  if (!(scaleX > 0) || !(scaleY > 0) || !Number.isFinite(shiftX) || !Number.isFinite(shiftY)) return null;
  const view = {
    left: (1 - shiftX) / scaleX,
    right: (1 + shiftX) / scaleX,
    bottom: (1 - shiftY) / scaleY,
    top: (1 + shiftY) / scaleY
  };
  return view.left > 0 && view.right > 0 && view.bottom > 0 && view.top > 0 ? view : null;
}

/** Поле зрения, суженное на `insetDeg` с каждого края (отрицательное число — расширенное). */
export function insetView(view: ViewTangents, insetDeg: number): ViewTangents {
  const narrow = (tangent: number): number => {
    const angleDeg = Math.atan(tangent) / DEG - insetDeg;
    return Math.tan(Math.min(Math.max(angleDeg, MIN_VIEW_HALF_ANGLE_DEG), 89) * DEG);
  };
  return { left: narrow(view.left), right: narrow(view.right), bottom: narrow(view.bottom), top: narrow(view.top) };
}

/** Часть многоугольника, для которой `inside(p) >= 0` (отсечение полуплоскостью, значения вдоль ребра линейны). */
function clipPolygon(polygon: ViewPoint[], inside: (point: ViewPoint) => number): ViewPoint[] {
  const result: ViewPoint[] = [];
  for (let index = 0; index < polygon.length; index += 1) {
    const current = polygon[index];
    const next = polygon[(index + 1) % polygon.length];
    const currentValue = inside(current);
    const nextValue = inside(next);
    if (currentValue >= 0) result.push(current);
    if (currentValue >= 0 !== nextValue >= 0) {
      const t = currentValue / (currentValue - nextValue);
      result.push({
        x: current.x + (next.x - current.x) * t,
        y: current.y + (next.y - current.y) * t,
        z: current.z + (next.z - current.z) * t
      });
    }
  }
  return result;
}

/**
 * Попадает ли прямоугольник в поле зрения. `corners` — его углы в осях наблюдателя, по обходу. Считается честно,
 * отсечением: у большой панели рядом с головой все четыре угла могут быть за краями кадра, а середина — перед лицом.
 */
export function quadInView(corners: readonly ViewPoint[], view: ViewTangents): boolean {
  let polygon: ViewPoint[] = corners.map((corner) => ({ x: corner.x, y: corner.y, z: corner.z }));
  const planes: Array<(point: ViewPoint) => number> = [
    (point) => -point.z - VIEW_NEAR_M,
    (point) => -point.z * view.right - point.x,
    (point) => -point.z * view.left + point.x,
    (point) => -point.z * view.top - point.y,
    (point) => -point.z * view.bottom + point.y
  ];
  for (const plane of planes) {
    polygon = clipPolygon(polygon, plane);
    if (polygon.length === 0) return false;
  }
  return true;
}

/** Панель, которой сцена сообщает, смотрят на неё или нет. */
export interface PanelInView {
  /** Углы панели в осях наблюдателя, по обходу. */
  corners: readonly ViewPoint[];
  setInView(inView: boolean): void;
}

/**
 * Раз в `PANEL_VIEW_PERIOD_MS` сообщает каждой панели, в поле зрения она или нет. Нет проекции — панели не трогает:
 * решать не из чего, и лучше залить лишнее, чем заморозить экран перед оператором.
 */
export class PanelViewGate {
  private lastUpdateMs = Number.NEGATIVE_INFINITY;

  /** Пора ли проверять: вызывающий спрашивает до того, как считать углы панелей. */
  due(nowMs: number): boolean {
    return nowMs - this.lastUpdateMs >= PANEL_VIEW_PERIOD_MS;
  }

  /** `projection` — матрица проекции наблюдателя, `insetDeg` — сужение поля зрения (в шлеме `PANEL_VIEW_INSET_XR_DEG`). */
  update(nowMs: number, projection: ArrayLike<number>, insetDeg: number, panels: Iterable<PanelInView>): void {
    if (!this.due(nowMs)) return;
    this.lastUpdateMs = nowMs;
    const full = viewTangentsFromProjection(projection);
    if (full === null) return;
    const view = insetDeg === 0 ? full : insetView(full, insetDeg);
    for (const panel of panels) panel.setInView(quadInView(panel.corners, view));
  }
}
