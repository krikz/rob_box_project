// Что известно о сеансе XR в момент отчёта — для сводки client_report
// (issues #5539, #5579).
//
// Читает только поля WebXR, без Three.js и DOM: проверяется на простых
// объектах (tests/xr_snapshot.test.ts). Чего шлем не отдаёт — того в снимке
// нет; гадать значения нельзя, по ним ищут причину ряби.

/** Сеанс XR глазами клиента. Вне VR — `{ active: false }`. */
export interface XrSnapshot {
  active: boolean;
  /** Частота дисплея, Гц (`XRSession.frameRate`), если шлем её отдаёт. */
  frameRateHz?: number;
  /** Фовеация слоя, 0..1 (`fixedFoveation`). */
  foveation?: number;
  /** Буфер кадра слоя XR, пиксели. */
  fbWidth?: number;
  fbHeight?: number;
  /** `XRSession.visibilityState`. */
  visibility?: XrVisibility;
}

export type XrVisibility = "visible" | "visible-blurred" | "hidden";

const VISIBILITY: ReadonlyArray<XrVisibility> = ["visible", "visible-blurred", "hidden"];

interface SessionLike {
  frameRate?: unknown;
  visibilityState?: unknown;
}

/** `XRWebGLLayer` отдаёт размер буфера кадра, `XRProjectionLayer` — размер текстуры. */
interface LayerLike {
  fixedFoveation?: unknown;
  framebufferWidth?: unknown;
  framebufferHeight?: unknown;
  textureWidth?: unknown;
  textureHeight?: unknown;
}

function positive(value: unknown): number | undefined {
  return typeof value === "number" && Number.isFinite(value) && value > 0 ? value : undefined;
}

/**
 * Снимок по сеансу и его слою. `session` — `null` вне VR; `layer` — то, что
 * вернул `renderer.xr.getBaseLayer()` (может не быть до первого кадра).
 */
export function readXrSnapshot(session: unknown, layer: unknown): XrSnapshot {
  if (!session) return { active: false };
  const xrSession = session as SessionLike;
  const xrLayer = (layer ?? {}) as LayerLike;
  const snapshot: XrSnapshot = { active: true };

  const frameRateHz = positive(xrSession.frameRate);
  if (frameRateHz !== undefined) snapshot.frameRateHz = frameRateHz;

  const foveation = xrLayer.fixedFoveation;
  if (typeof foveation === "number" && Number.isFinite(foveation)) {
    snapshot.foveation = Math.min(1, Math.max(0, foveation));
  }

  const width = positive(xrLayer.framebufferWidth) ?? positive(xrLayer.textureWidth);
  const height = positive(xrLayer.framebufferHeight) ?? positive(xrLayer.textureHeight);
  if (width !== undefined && height !== undefined) {
    snapshot.fbWidth = width;
    snapshot.fbHeight = height;
  }

  const visibility = VISIBILITY.find((state) => state === xrSession.visibilityState);
  if (visibility !== undefined) snapshot.visibility = visibility;
  return snapshot;
}
