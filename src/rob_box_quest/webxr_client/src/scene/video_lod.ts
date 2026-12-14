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
