import type { MapItem, MapItemsFrame } from "../nav/map_items";
import type { projectGrid } from "./controls";

type View = ReturnType<typeof projectGrid>;

/** Цвет дерева — тот же, что у колец на плане в шлеме (scene/map_furniture.ts). */
export const ITEM_COLOR = "#dcb183";
const WALL_COLOR = "#8d9cc4";

/** Радиус предмета на плане, точек: половина его ширины, но не мельче, чем видно глазом. */
export function itemRadius(item: MapItem, view: View) {
  return Math.max(3, (item.width / 2) * view.pixels);
}

/** Мебель и стены карты под путём и роботом: предмет — круг своей ширины, пунктиром — если на месте его не нашли. */
export function drawMapItems(ctx: CanvasRenderingContext2D, frame: MapItemsFrame, view: View) {
  ctx.save();
  ctx.lineWidth = 2;
  ctx.strokeStyle = WALL_COLOR;
  ctx.beginPath();
  for (const [x1, y1, x2, y2] of frame.walls) {
    ctx.moveTo(...view.xy(x1, y1));
    ctx.lineTo(...view.xy(x2, y2));
  }
  ctx.stroke();
  ctx.lineWidth = 1.6;
  ctx.strokeStyle = ITEM_COLOR;
  ctx.fillStyle = ITEM_COLOR + "38";
  for (const item of frame.items) {
    ctx.setLineDash(item.stale ? [4, 4] : []);
    ctx.beginPath();
    ctx.arc(...view.xy(item.x, item.y), itemRadius(item, view), 0, 2 * Math.PI);
    if (!item.stale) ctx.fill();
    ctx.stroke();
  }
  ctx.restore();
}
