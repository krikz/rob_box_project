// Метки потолка на мостике (issue #5888): разбор события, пол (слой навигации), план этажа, мок симулятора.

import { beforeAll, describe, expect, it } from "vitest";
import { parseCeilingTagsEvent, MAX_CEILING_TAGS } from "../src/nav/ceiling_tags";
import { createNavLayer, type NavPlan } from "../src/nav/nav_layer";
import { SimCeilingTags, simCeilingLayout, SIM_TAG_SEEN_RADIUS_M } from "../src/dev/sim_ceiling_tags";
import { createDefaultWorld } from "../src/dev/sim_world";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

const tagsEvent = (tags: unknown, seen: unknown = []) => ({ type: "ceiling_tags", tags, seen, size: 0.119, source: "sim", ts_ms: 1 });

describe("parseCeilingTagsEvent", () => {
  it("метки и видимые; негодная метка пропускается, чужое событие — null", () => {
    const frame = parseCeilingTagsEvent(
      tagsEvent([{ id: 100, x: 1, y: 2, yaw: 0.5 }, { id: "x", x: 1, y: 2 }, { id: 101, x: 3, y: 4 }], [101, "a"])
    );
    expect(frame).toEqual({
      tags: [
        { id: 100, x: 1, y: 2, yaw: 0.5 },
        { id: 101, x: 3, y: 4, yaw: 0 }
      ],
      seen: [101],
      size: 0.119,
      source: "sim"
    });
    expect(parseCeilingTagsEvent({ type: "nav_waypoints", tags: [], seen: [] })).toBeNull();
    expect(parseCeilingTagsEvent({ type: "ceiling_tags", tags: "нет", seen: [] })).toBeNull();
    const many = Array.from({ length: MAX_CEILING_TAGS + 10 }, (_, i) => ({ id: i, x: i, y: 0 }));
    expect(parseCeilingTagsEvent(tagsEvent(many))!.tags).toHaveLength(MAX_CEILING_TAGS);
  });
});

describe("слой навигации: метки на полу и в плане этажа", () => {
  function setup() {
    const plans: NavPlan[] = [];
    const nav = createNavLayer({ send: () => true, onPlan: (plan) => plans.push(plan), now: () => 1000 });
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    return { nav, plans };
  }

  it("метки ложатся на пол по позе робота, видимые — отдельно; план получает их в map", () => {
    const { nav, plans } = setup();
    expect(nav.handleEvent(tagsEvent([{ id: 100, x: 10, y: 9 }, { id: 101, x: 13, y: 5 }], [101]))).toBe(true);
    expect(nav.overlay.ceilingTags.counts()).toEqual({ all: 2, seen: 1 });
    const plan = plans[plans.length - 1];
    expect(plan.ceilingTags?.tags.map((t) => t.id)).toEqual([100, 101]);
    expect(plan.ceilingTags?.seen).toEqual([101]);
  });

  it("пустой список — меток нет; битое событие прежних не стирает; без позы на полу пусто", () => {
    const { nav, plans } = setup();
    nav.handleEvent(tagsEvent([{ id: 100, x: 10, y: 9 }]));
    nav.handleEvent({ type: "ceiling_tags", tags: "битое", seen: [] });
    expect(nav.overlay.ceilingTags.counts().all).toBe(1);
    nav.handleEvent(tagsEvent([]));
    expect(nav.overlay.ceilingTags.counts().all).toBe(0);
    expect(plans[plans.length - 1].ceilingTags).toBeNull();
    nav.handleEvent(tagsEvent([{ id: 100, x: 10, y: 9 }]));
    nav.setPose(null);
    expect(nav.overlay.ceilingTags.counts().all).toBe(0);
  });
});

describe("мок симулятора", () => {
  it("раскладка — внутри помещения; видимые — у робота; повтор раз в 5 с", () => {
    const world = createDefaultWorld();
    const layout = simCeilingLayout(world);
    expect(layout.length).toBeGreaterThan(3);
    expect(new Set(layout.map((t) => t.id)).size).toBe(layout.length);
    const tags = new SimCeilingTags(world);
    const first = layout[layout.length - 1];
    const near = tags.poll({ x: first.x + SIM_TAG_SEEN_RADIUS_M / 2, y: first.y }, 0);
    expect(near?.type).toBe("ceiling_tags");
    expect(near?.seen).toContain(first.id);
    // Ничего не изменилось — повтор не раньше чем через 5 с.
    expect(tags.poll({ x: first.x + SIM_TAG_SEEN_RADIUS_M / 2, y: first.y }, 1000)).toBeNull();
    expect(tags.poll({ x: first.x + SIM_TAG_SEEN_RADIUS_M / 2, y: first.y }, 5000)).not.toBeNull();
    expect(parseCeilingTagsEvent(near)?.tags).toHaveLength(layout.length);
  });
});
