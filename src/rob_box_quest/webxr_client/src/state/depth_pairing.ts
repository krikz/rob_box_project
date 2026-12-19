// Наложение глубины на экран-стену (#5785): какой кадр глубины лечь поверх кадра цвета и с какой прозрачностью.
//
// Слово владельца 14.12: «галочку и ползунок, чтоб накладывать глубину на видеопоток и менять прозрачность… или они
// могут запаздывать?» Могут: потоки цвета и глубины идут отдельно. Поэтому поверх кадра цвета ложится только кадр
// глубины, снятый не дальше `DEPTH_PAIR_MAX_GAP_S` от него (по штампам съёмки, `state/frame_stamp.ts`); пары нет —
// слой гаснет, а не показывает глубину от другого положения робота. Чистая логика; рисует `scene/depth_overlay.ts`.
//
// Кадр глубины приходит позже своего кадра цвета: замер на настоящей консоли 17.12 — штампы пары совпадают до 2 мс, а
// глубина доезжает на 60–130 мс позже (консоль перекодирует PNG глубины в JPEG). Поэтому пару ищут с обеих сторон:
// пришёл цвет — среди кадров глубины в запасе (`pickDepthFrame`), пришла глубина — к кадру цвета на экране
// (`depthJoinsColor`). Иначе на 5 кадрах в секунду пары не находилось никогда: к приходу цвета его глубины ещё нет, а
// прошлая отстаёт на 200 мс.

/** Разница штампов пары «цвет + глубина», с: при 5 кадрах в секунду соседние кадры — 200 мс. */
export const DEPTH_PAIR_MAX_GAP_S = 0.12;
/**
 * Показанная пара держится, пока разница с новым кадром цвета не больше этого, с: поток глубины может отстать на
 * кадр-два, и слой без запаса мигал бы на каждом отставании. Дальше — гаснет: глубина от другого положения робота.
 */
export const DEPTH_PAIR_KEEP_GAP_S = 0.25;
/** Кадров глубины в запасе: поток глубины может опережать цвет на пару кадров. */
export const DEPTH_FRAMES_KEPT = 4;
/** Ступени «ползунка» прозрачности (доля непрозрачности слоя глубины). */
export const DEPTH_OPACITY_STEPS = [0.2, 0.4, 0.6, 0.8, 1] as const;
/** По умолчанию — 40 %: видео под глубиной читается (60 % в симуляторе уже закрывали картинку). */
export const DEPTH_OPACITY_DEFAULT = 0.4;
/** Ключ localStorage: включено ли наложение и прозрачность. */
export const DEPTH_OVERLAY_STORAGE_KEY = "robbox.depth_overlay";

export interface StampedFrame<T> {
  stampS: number;
  frame: T;
}

/** Кадр глубины, снятый ближе всего к кадру цвета и не дальше `maxGapS`; у цвета нет штампа или пары нет — `null`. */
export function pickDepthFrame<T>(
  frames: readonly StampedFrame<T>[],
  colorStampS: number | null,
  maxGapS: number = DEPTH_PAIR_MAX_GAP_S
): StampedFrame<T> | null {
  if (colorStampS === null) return null;
  let best: StampedFrame<T> | null = null;
  for (const item of frames) {
    const gap = Math.abs(item.stampS - colorStampS);
    if (gap <= maxGapS && (best === null || gap < Math.abs(best.stampS - colorStampS))) best = item;
  }
  return best;
}

/**
 * Пришёл кадр глубины: ложится ли он поверх кадра цвета, что уже на экране. Да — если он пара этому кадру (не дальше
 * `DEPTH_PAIR_MAX_GAP_S`) или слой уже виден, а новый кадр к цвету ближе показанного и в пределах запаса
 * `DEPTH_PAIR_KEEP_GAP_S`. Штампа цвета нет (или камера замолчала) — нет.
 *
 * @param shownStampS штамп показанного кадра глубины; слой не виден — `null`.
 */
export function depthJoinsColor(depthStampS: number, colorStampS: number | null, shownStampS: number | null): boolean {
  if (colorStampS === null) return false;
  const gap = Math.abs(depthStampS - colorStampS);
  if (gap <= DEPTH_PAIR_MAX_GAP_S) return true;
  return shownStampS !== null && gap <= DEPTH_PAIR_KEEP_GAP_S && gap < Math.abs(shownStampS - colorStampS);
}

function nearestStepIndex(value: number): number {
  let best = 0;
  DEPTH_OPACITY_STEPS.forEach((s, i) => {
    if (Math.abs(s - value) < Math.abs(DEPTH_OPACITY_STEPS[best] - value)) best = i;
  });
  return best;
}

/** Ближайшая ступень прозрачности. */
export function snapOpacity(value: number): number {
  return DEPTH_OPACITY_STEPS[nearestStepIndex(Number.isFinite(value) ? value : DEPTH_OPACITY_DEFAULT)];
}

/** Следующая ступень прозрачности: `step` +1 — плотнее, −1 — прозрачнее; на краях остаётся край. */
export function stepOpacity(value: number, step: 1 | -1): number {
  const index = nearestStepIndex(value) + step;
  return DEPTH_OPACITY_STEPS[Math.min(DEPTH_OPACITY_STEPS.length - 1, Math.max(0, index))];
}

/** Подпись ступени: «60 %». */
export function opacityWords(value: number): string {
  return `${Math.round(value * 100)} %`;
}

export interface DepthOverlaySettings {
  on: boolean;
  opacity: number;
}

/** Сохранённые настройки наложения; битые или чужие — выключено и 40 %. */
export function parseDepthOverlaySettings(raw: string | null): DepthOverlaySettings {
  const fallback: DepthOverlaySettings = { on: false, opacity: DEPTH_OPACITY_DEFAULT };
  if (!raw) return fallback;
  try {
    const data = JSON.parse(raw) as { on?: unknown; opacity?: unknown };
    const opacity = DEPTH_OPACITY_STEPS.find((s) => typeof data.opacity === "number" && Math.abs(s - data.opacity) < 1e-6);
    return { on: data.on === true, opacity: opacity ?? DEPTH_OPACITY_DEFAULT };
  } catch {
    return fallback;
  }
}
