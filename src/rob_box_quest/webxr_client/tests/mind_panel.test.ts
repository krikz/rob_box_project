// Экран «ГОЛОВА» на крыле ТАРС 1 (issue #5895): раскладка, вкладка, перерисовка только по делу.
//
// jsdom не умеет canvas 2D — ставим заглушку контекста, которая запоминает, какой текст на каком холсте нарисован.

import { beforeAll, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import {
  MIND_REF_H,
  MIND_REF_W,
  MIND_TOGGLE_TARGET_ID,
  computeMindLayout,
  createMindPanel,
  type MindPanelHandle
} from "../src/scene/mind_panel";
import { MIND_BLOCKS, type MindEvent, type MindKind } from "../src/state/mind_feed";
import type { Rect } from "../src/state/tars1_layout";

const drawn = new WeakMap<HTMLCanvasElement, string[]>();
/** Где нарисован текст: x опорной сетки основы (с поправкой на масштаб холста не считаем — сравниваем в долях). */
const placed = new WeakMap<HTMLCanvasElement, { text: string; x: number; align: string }[]>();

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function (this: HTMLCanvasElement) {
    const texts: string[] = [];
    const spots: { text: string; x: number; align: string }[] = [];
    drawn.set(this, texts);
    placed.set(this, spots);
    const noop = (): void => {};
    const ctx = {
      fillStyle: "",
      strokeStyle: "",
      lineWidth: 1,
      font: "",
      textAlign: "",
      textBaseline: "",
      fillRect: noop,
      strokeRect: noop,
      clearRect: noop,
      save: noop,
      restore: noop,
      scale: noop,
      beginPath: noop,
      moveTo: noop,
      lineTo: noop,
      closePath: noop,
      fill: noop,
      fillText: (text: string, x: number) => {
        texts.push(text);
        spots.push({ text, x, align: ctx.textAlign });
      },
      measureText: (text: string) => ({ width: text.length * 12 })
    };
    return ctx as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const SIZE = { width: 4.8, height: 2.7 };
const T0 = 1_797_353_562.5;
let seq = 0;

function ev(kind: MindKind, fields: Partial<MindEvent> = {}): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn: "turn-1", kind, text: "", t: T0, data: {}, ...fields };
}

function layerTexts(panel: MindPanelHandle, name: string): string[] {
  const layer = panel.mesh.getObjectByName(name) as THREE.Mesh | undefined;
  const map = (layer?.material as THREE.MeshBasicMaterial | undefined)?.map;
  const canvas = map?.image as HTMLCanvasElement | undefined;
  return canvas ? drawn.get(canvas) ?? [] : [];
}

const overlaps = (a: Rect, b: Rect): boolean =>
  a.x < b.x + b.w && b.x < a.x + a.w && a.y < b.y + b.h && b.y < a.y + a.h;

describe("computeMindLayout", () => {
  it("блоки схемы в ряд, между ними место под стрелку; всё внутри экрана и без наложений", () => {
    const layout = computeMindLayout();
    const rects: Rect[] = [...MIND_BLOCKS.map((id) => layout.blocks[id]), layout.tasks, layout.running, layout.summary];
    for (const rect of rects) {
      expect(rect.x).toBeGreaterThanOrEqual(0);
      expect(rect.y).toBeGreaterThanOrEqual(0);
      expect(rect.x + rect.w).toBeLessThanOrEqual(MIND_REF_W);
      expect(rect.y + rect.h).toBeLessThanOrEqual(MIND_REF_H);
    }
    for (let i = 0; i < rects.length; i += 1) {
      for (let j = i + 1; j < rects.length; j += 1) expect(overlaps(rects[i], rects[j]), `${i}/${j}`).toBe(false);
    }
    for (let i = 1; i < MIND_BLOCKS.length; i += 1) {
      const left = layout.blocks[MIND_BLOCKS[i - 1]];
      expect(layout.blocks[MIND_BLOCKS[i]].x - (left.x + left.w)).toBeGreaterThanOrEqual(20);
    }
    for (const id of MIND_BLOCKS) {
      const body = layout.bodies[id];
      const block = layout.blocks[id];
      expect(body.y).toBeGreaterThan(block.y);
      expect(body.y + body.h).toBe(block.y + block.h);
    }
  });

  it("слой блока не больше 0,3 МБ — заливка не срывает такт шлема (#5788)", () => {
    const layout = computeMindLayout();
    for (const id of MIND_BLOCKS) expect(layout.bodies[id].w * layout.bodies[id].h * 4).toBeLessThan(300_000);
    expect(layout.summary.w * layout.summary.h * 4).toBeLessThan(300_000);
  });
});

describe("createMindPanel", () => {
  it("вкладка — в правом верхнем углу крыла, над схемой, перед экраном", () => {
    const panel = createMindPanel({ size: SIZE });
    const tab = panel.tab;
    const geometry = tab.geometry as THREE.PlaneGeometry;
    const { width, height } = geometry.parameters;
    expect(tab.position.x + width / 2).toBeLessThanOrEqual(SIZE.width / 2);
    expect(tab.position.x).toBeGreaterThan(0);
    expect(tab.position.y + height / 2).toBeLessThanOrEqual(SIZE.height / 2);
    expect(tab.position.z).toBeGreaterThan(0);
    // Нижний край вкладки в опорной сетке — выше ряда блоков.
    const bottomPx = ((SIZE.height / 2 - (tab.position.y - height / 2)) / SIZE.height) * MIND_REF_H;
    expect(bottomPx).toBeLessThan(computeMindLayout().blocks.heard.y);
    expect(panel.targets()).toEqual([{ id: MIND_TOGGLE_TARGET_ID, object: tab }]);
    panel.dispose();
  });

  it("вкладка переключает экран и текст ТАРС", () => {
    const onOpenChange = vi.fn();
    const panel = createMindPanel({ size: SIZE, onOpenChange });
    expect(panel.isOpen()).toBe(false);
    expect(panel.mesh.visible).toBe(false);
    expect(panel.select("plan:open")).toBe(false);
    expect(panel.select(MIND_TOGGLE_TARGET_ID)).toBe(true);
    expect(panel.isOpen()).toBe(true);
    expect(panel.mesh.visible).toBe(true);
    expect(onOpenChange).toHaveBeenLastCalledWith(true);
    panel.toggle();
    expect(panel.mesh.visible).toBe(false);
    expect(onOpenChange).toHaveBeenLastCalledWith(false);
    panel.dispose();
  });

  it("закрытый экран не рисует; открытый — один раз на изменение и не чаще 4 раз в секунду", () => {
    const panel = createMindPanel({ size: SIZE });
    panel.push(ev("user", { text: "отвези меня в 208-ю", data: { source: "voice" } }));
    panel.tick(1_000);
    expect(panel.getStats().redraws).toBe(0);

    panel.setOpen(true);
    panel.tick(2_000);
    const first = panel.getStats().redraws;
    expect(first).toBeGreaterThan(0);
    // Блок узкий — фраза переносится по словам.
    expect(layerTexts(panel, "mind-block-heard").join(" ")).toContain("отвези меня в 208-ю");
    expect(layerTexts(panel, "mind-block-addressee")).toContain("ЛИЧНОСТЬ");
    expect(panel.view()?.current).toBe("heard");

    panel.push(ev("speech", { text: "Еду.", t: T0 + 2 }));
    panel.tick(2_100); // рано: с прошлой перерисовки меньше 250 мс
    expect(panel.view()?.blocks.says.text).not.toBe("Еду.");
    panel.tick(2_300);
    expect(panel.view()?.blocks.says.text).toBe("Еду.");
    // Сменились только «ГОВОРИТ» и подсветка (меш) — перерисован один слой.
    expect(panel.getStats().redraws).toBe(first + 1);

    panel.tick(5_000);
    expect(panel.getStats().redraws).toBe(first + 1); // ничего не сменилось — ничего не залито
    panel.dispose();
  });

  it("подсветка — на блоке, где ход сейчас; итог хода её гасит", () => {
    const panel = createMindPanel({ size: SIZE });
    panel.setOpen(true);
    const highlight = panel.mesh.getObjectByName("mind-highlight") as THREE.Group;
    panel.push(ev("user", { turn: "turn-2", text: "статус" }));
    panel.tick(10_000);
    expect(highlight.visible).toBe(true);
    expect(highlight.userData.block).toBe("heard");
    panel.push(ev("command", { turn: "turn-2", t: T0 + 1, data: { valid: true } }));
    panel.tick(11_000);
    expect(highlight.userData.block).toBe("decided");
    expect(highlight.position.x).toBeGreaterThan(0);
    panel.push(ev("turn", { turn: "turn-2", t: T0 + 2, data: { status: "ok" } }));
    panel.tick(12_000);
    expect(highlight.visible).toBe(false);
    panel.dispose();
  });

  it("пока тул идёт, раз в секунду перерисовывается только «ИСПОЛНЯЕТСЯ»", () => {
    const panel = createMindPanel({ size: SIZE });
    panel.setOpen(true);
    panel.push(ev("action", { turn: "turn-3", data: { tool: "navigate_to_waypoint", status: "start" } }));
    panel.tick(20_000);
    const before = panel.getStats().redraws;
    expect(layerTexts(panel, "mind-running").some((line) => line.startsWith("▶ navigate_to_waypoint"))).toBe(true);
    const now = Date.now;
    try {
      Date.now = () => now() + 1_500;
      panel.tick(21_600);
    } finally {
      Date.now = now;
    }
    expect(panel.getStats().redraws).toBe(before + 1);
    panel.dispose();
  });
});

describe("createMindPanel на правом крыле (ТАРС 2)", () => {
  it("вкладка у шарнира — в левом верхнем углу; подписи свои", () => {
    const panel = createMindPanel({ size: SIZE, tabSide: "left", tabLabels: { open: "◂ ГРАФИКИ ТАРС", closed: "ГОЛОВА ▸" } });
    const geometry = panel.tab.geometry as THREE.PlaneGeometry;
    expect(panel.tab.position.x).toBeLessThan(0);
    expect(panel.tab.position.x - geometry.parameters.width / 2).toBeGreaterThanOrEqual(-SIZE.width / 2);
    panel.dispose();
  });

  it("заголовок «ГОЛОВА РОБОТА» — в углу без вкладки: вкладка его не закрывает (снимок консоли 15.12 22:34Z)", () => {
    // Ширина заголовка по-настоящему (жирный моноширинный 30 px): ~18 px на знак опорной сетки.
    const titleW = "ГОЛОВА РОБОТА".length * 18;
    for (const tabSide of ["left", "right"] as const) {
      const panel = createMindPanel({ size: SIZE, tabSide });
      const base = (panel.mesh.material as THREE.MeshBasicMaterial).map?.image as HTMLCanvasElement;
      const title = placed.get(base)?.find((spot) => spot.text === "ГОЛОВА РОБОТА");
      expect(title, tabSide).toBeDefined();
      const left = title!.align === "right" ? title!.x - titleW : title!.x;
      const geometry = panel.tab.geometry as THREE.PlaneGeometry;
      const toRef = (metres: number): number => (metres / SIZE.width + 0.5) * MIND_REF_W;
      const tabLeft = toRef(panel.tab.position.x - geometry.parameters.width / 2);
      const tabRight = toRef(panel.tab.position.x + geometry.parameters.width / 2);
      expect(left + titleW <= tabLeft || left >= tabRight, `${tabSide}: заголовок ${left}…${left + titleW}, вкладка ${tabLeft}…${tabRight}`).toBe(true);
      expect(left).toBeGreaterThanOrEqual(0);
      expect(left + titleW).toBeLessThanOrEqual(MIND_REF_W);
      panel.dispose();
    }
  });

  it("yieldFor: графики держат крыло, потом экран открывается сам; нажатие на вкладку возврат отменяет", () => {
    const onOpenChange = vi.fn();
    const panel = createMindPanel({ size: SIZE, tabSide: "left", onOpenChange });
    panel.setOpen(true);
    const realNow = Date.now;
    let clock = 1_000_000;
    Date.now = () => clock;
    try {
      panel.yieldFor(120_000);
      expect(panel.isOpen()).toBe(false);
      clock += 60_000;
      panel.tick(1);
      expect(panel.isOpen()).toBe(false);
      clock += 61_000;
      panel.tick(2);
      expect(panel.isOpen()).toBe(true);
      expect(onOpenChange).toHaveBeenLastCalledWith(true);
      // Оператор сам выбрал графики — сам и вернёт.
      panel.yieldFor(120_000);
      panel.select(MIND_TOGGLE_TARGET_ID);
      expect(panel.isOpen()).toBe(true);
      panel.select(MIND_TOGGLE_TARGET_ID);
      clock += 200_000;
      panel.tick(3);
      expect(panel.isOpen()).toBe(false);
    } finally {
      Date.now = realNow;
    }
    panel.dispose();
  });
});
