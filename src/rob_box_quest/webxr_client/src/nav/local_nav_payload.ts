// Парсеры кадров местной навигации (issue #5660): локальный костмап
// (costmap_local, 0x1105) и траектория контроллера (nav_local_path, 0x1106).
// Сервер: rob_box_quest/streams/local_nav.py.
//
// Оба кадра — MessagePack-map и оба лежат в кадре локального костмапа
// (`odom`), а не в `map`. Чтобы положить их на эгоцентричный пол, в каждом
// едет поза робота в том же кадре (`rx`, `ry`, `ryaw`). Позы нет — сервер её
// не знает (одометрия в другом кадре): слой тогда класть некуда.
//
//   costmap_local:  {frame, res, w, h, ox, oy, cells: bin, rx, ry, ryaw, ts_ms}
//                   cells — w·h байт построчно от угла (ox, oy):
//                   0…100 — цена клетки, 255 — неизвестно;
//   nav_local_path: {frame, n, xy: bin (n пар float32 LE), rx, ry, ryaw, ts_ms}

import { decodeMsgpackMap } from "../wire/msgpack";
import type { Pose2D, Xy } from "./nav_frames";

/** Неизвестная клетка в `cells` (в OccupancyGrid это −1). */
export const COST_UNKNOWN = 255;
/** Сторона решётки больше — это не локальный костмап (сервер такое не шлёт). */
export const COSTMAP_MAX_SIDE = 256;

export interface LocalCostmapFrame {
  /** Кадр решётки (обычно `odom`). */
  frame: string;
  /** Метров на клетку. */
  resolution: number;
  width: number;
  height: number;
  /** Нижний левый угол решётки в кадре `frame`, м. */
  originX: number;
  originY: number;
  /** `width·height` байт построчно от (originX, originY). */
  cells: Uint8Array;
  /** Поза робота в кадре `frame`; `null` — сервер её не знает. */
  robot: Pose2D | null;
  tsMs: number;
}

export interface LocalPathFrame {
  frame: string;
  /** Точки траектории в кадре `frame`. */
  points: Xy[];
  robot: Pose2D | null;
  tsMs: number;
}

function num(v: unknown): number | null {
  return typeof v === "number" && Number.isFinite(v) ? v : null;
}

function side(v: unknown): number | null {
  return typeof v === "number" && Number.isInteger(v) && v > 0 && v <= COSTMAP_MAX_SIDE ? v : null;
}

function robotPose(map: Record<string, unknown>): Pose2D | null {
  const x = num(map.rx);
  const y = num(map.ry);
  const yaw = num(map.ryaw);
  return x !== null && y !== null && yaw !== null ? { x, y, yaw } : null;
}

/** `null` — кадр битый: вызывающий его пропускает. */
export function parseLocalCostmap(payload: Uint8Array): LocalCostmapFrame | null {
  const map = decodeMsgpackMap(payload);
  if (!map) return null;
  const frame = typeof map.frame === "string" ? map.frame : "";
  const resolution = num(map.res);
  const width = side(map.w);
  const height = side(map.h);
  const originX = num(map.ox);
  const originY = num(map.oy);
  const cells = map.cells instanceof Uint8Array ? map.cells : null;
  if (
    !frame ||
    resolution === null ||
    resolution <= 0 ||
    width === null ||
    height === null ||
    originX === null ||
    originY === null ||
    cells === null ||
    cells.length !== width * height
  ) {
    return null;
  }
  return {
    frame,
    resolution,
    width,
    height,
    originX,
    originY,
    cells,
    robot: robotPose(map),
    tsMs: num(map.ts_ms) ?? 0
  };
}

/** `null` — кадр битый. Траектория из одной точки линией не рисуется — тоже `null`. */
export function parseLocalPath(payload: Uint8Array): LocalPathFrame | null {
  const map = decodeMsgpackMap(payload);
  if (!map) return null;
  const frame = typeof map.frame === "string" ? map.frame : "";
  const n = typeof map.n === "number" && Number.isInteger(map.n) && map.n >= 2 ? map.n : null;
  const xy = map.xy instanceof Uint8Array ? map.xy : null;
  if (!frame || n === null || xy === null || xy.length !== n * 8) return null;
  // DataView, а не Float32Array: bin внутри msgpack не выровнен на 4 байта.
  const view = new DataView(xy.buffer, xy.byteOffset, xy.byteLength);
  const points: Xy[] = [];
  for (let i = 0; i < n; i += 1) {
    const x = view.getFloat32(i * 8, true);
    const y = view.getFloat32(i * 8 + 4, true);
    if (!Number.isFinite(x) || !Number.isFinite(y)) return null;
    points.push({ x, y });
  }
  return { frame, points, robot: robotPose(map), tsMs: num(map.ts_ms) ?? 0 };
}
