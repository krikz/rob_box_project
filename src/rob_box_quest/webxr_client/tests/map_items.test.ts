// Мебель и стены карты на мостике (issue #5473, ADR-0169): разбор события, план слоя навигации, рисунок, мок симулятора.

import { beforeAll, describe, expect, it } from "vitest";
import { drawMapItems } from "../src/desk/items";
import { projectGrid } from "../src/desk/controls";
import { MockRobot } from "../src/dev/mock_robot";
import { createDefaultWorld } from "../src/dev/sim_world";
import { MAX_MAP_ITEMS, MAX_MAP_WALLS, parseMapItemsEvent, type MapItem } from "../src/nav/map_items";
import { createNavLayer, type NavPlan } from "../src/nav/nav_layer";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

const COUCH: MapItem = { name: "диван Барсик", x: 1, y: 2, width: 1.6, stale: false };
const itemsEvent = (items: unknown, walls: unknown = []) => ({ type: "map_items", items, walls, ts_ms: 1 });

describe("parseMapItemsEvent", () => {
  it("мебель и стены; негодная запись пропускается, чужое событие — null", () => {
    const frame = parseMapItemsEvent(
      itemsEvent(
        [COUCH, { name: "стул", x: 3, y: 4, width: -1, stale: "да" }, { name: "без места" }, { x: 1, y: 2 }, null],
        [[0, 0, 4, 0], [0, 0, 4], [0, 0, 4, Infinity], "стена"]
      )
    );
    expect(frame).toEqual({ items: [COUCH, { name: "стул", x: 3, y: 4, width: 0, stale: false }], walls: [[0, 0, 4, 0]] });
    expect(parseMapItemsEvent({ ...itemsEvent([]), type: "nav_waypoints" })).toBeNull();
    expect(parseMapItemsEvent(itemsEvent("диван"))).toBeNull();
    expect(parseMapItemsEvent({ type: "map_items", items: [] })).toBeNull();
  });

  it("лишнее отбрасывается", () => {
    const frame = parseMapItemsEvent(
      itemsEvent(Array(MAX_MAP_ITEMS + 5).fill(COUCH), Array(MAX_MAP_WALLS + 5).fill([0, 0, 1, 1]))
    );
    expect(frame!.items).toHaveLength(MAX_MAP_ITEMS);
    expect(frame!.walls).toHaveLength(MAX_MAP_WALLS);
  });
});

describe("слой навигации: мебель и стены в плане", () => {
  it("битое событие прежних не стирает, пустое — стирает, без связи они остаются", () => {
    const plans: NavPlan[] = [];
    const nav = createNavLayer({ send: () => true, onPlan: (plan) => plans.push(plan), now: () => 1000 });
    const shown = () => plans[plans.length - 1].mapItems;
    nav.setPose({ x: 0, y: 0, yaw: 0 });
    expect(shown()).toBeNull();
    expect(nav.handleEvent(itemsEvent([COUCH], [[0, 0, 4, 0]]))).toBe(true);
    expect(shown()).toEqual({ items: [COUCH], walls: [[0, 0, 4, 0]] });
    expect([...nav.overlay.waypoints.atlas().planCells.keys()]).toEqual([COUCH.name]);
    nav.handleEvent(itemsEvent("битое"));
    nav.onDisconnected();
    expect(shown()?.items).toEqual([COUCH]);
    nav.handleEvent(itemsEvent([]));
    expect(shown()).toEqual({ items: [], walls: [] });
  });
});

describe("рисунок на плане пульта", () => {
  it("предмет — круг своей ширины; пропавший с места — пунктиром и без заливки; мелкий виден", () => {
    const calls: string[] = [];
    const ctx = new Proxy({} as Record<string, unknown>, {
      get: (target, key) => target[key as string] ?? ((...args: unknown[]) => calls.push(`${String(key)} ${args.join(" ")}`))
    });
    // Клетка 0,1 м, на клетку 2 точки: 20 точек на метр.
    const view = projectGrid({ width: 100, height: 50, resolution: 0.1, originX: 0, originY: 0 }, 200, 100);
    const items = [COUCH, { ...COUCH, x: 5, y: 1, stale: true }, { ...COUCH, x: 9, y: 4, width: 0 }];
    drawMapItems(ctx as unknown as CanvasRenderingContext2D, { items, walls: [[0, 1, 4, 1]] }, view);
    const drawn = calls.filter((call) => /^(moveTo|lineTo|setLineDash|arc|fill) /.test(call + " "));
    expect(drawn.map((call) => call.replace(/ 0 6\.28\d*$/, "").trim())).toEqual([
      "moveTo 0 80",
      "lineTo 80 80",
      "setLineDash",
      "arc 20 60 16",
      "fill",
      "setLineDash 4,4",
      "arc 100 80 16",
      "setLineDash",
      "arc 180 20 3",
      "fill"
    ]);
  });
});

describe("мок симулятора", () => {
  it("отдаёт мебель и стены мастерской тем же событием, что и сервер", () => {
    const world = createDefaultWorld();
    const frame = parseMapItemsEvent(new MockRobot().mapItemsEvent(5));
    expect(frame!.items).toEqual(world.furniture);
    expect(frame!.items.some((item) => item.stale)).toBe(true);
    expect(frame!.walls).toHaveLength(world.outline.length);
    expect(new MockRobot({ world: { ...world, furniture: undefined } }).mapItemsEvent(5).items).toEqual([]);
  });
});
