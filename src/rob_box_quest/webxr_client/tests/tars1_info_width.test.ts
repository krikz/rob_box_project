// Экран ТАРС: значение строки «СЛУЖЕБНОЕ» не шире своей колонки (issue #5837).
//
// На настоящей консоли 15.12.2026 строка «зовут» — список слов вызова робота («роб бокс, роббокс, робокс, rob box, …»)
// — выходила за рамку экрана: ширина значения не ограничивалась. Теперь длинное значение обрезается и кончается «…».

import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { computeTars1Layout, fitToWidth, INFO_LABEL_SAMPLE } from "../src/state/tars1_layout";
import { createTars1TextPanel } from "../src/scene/tars1_text_panel";

/** Ширина строки в тестах: 10 px на знак. */
const measure = (text: string): number => text.length * 10;

describe("fitToWidth", () => {
  it("помещается — без изменений", () => {
    expect(fitToWidth("руль мой · голос свободен", 400, measure)).toBe("руль мой · голос свободен");
    expect(fitToWidth("abc", 30, measure)).toBe("abc");
  });

  it("не помещается — самый длинный префикс с «…», не шире колонки", () => {
    const value = fitToWidth("роб бокс, роббокс, робокс, rob box, робакс", 160, measure);
    expect(value.endsWith("…")).toBe(true);
    expect(measure(value)).toBeLessThanOrEqual(160);
    // 16 знаков по 10 px: 15 знаков префикса и «…».
    expect(value).toBe("роб бокс, роббо…");
  });

  it("перед «…» нет хвоста из пробелов и запятых", () => {
    // Префикс в 10 знаков кончается запятой с пробелом: «роб бокс, » → «роб бокс…».
    expect(fitToWidth("роб бокс, роббокс", 110, measure)).toBe("роб бокс…");
  });

  it("колонка уже «…» — пусто", () => {
    expect(fitToWidth("что угодно", 5, measure)).toBe("");
  });
});

describe("экран ТАРС рисует значения не шире колонки", () => {
  let drawn: Array<{ text: string; x: number }> = [];
  let originalGetContext: HTMLCanvasElement["getContext"];

  beforeEach(() => {
    drawn = [];
    originalGetContext = HTMLCanvasElement.prototype.getContext;
    const recording = {
      fillStyle: "",
      font: "",
      textBaseline: "",
      globalAlpha: 1,
      shadowColor: "",
      shadowBlur: 0,
      fillRect: () => {},
      clearRect: () => {},
      beginPath: () => {},
      arc: () => {},
      stroke: () => {},
      fill: () => {},
      moveTo: () => {},
      lineTo: () => {},
      fillText: (text: string, x: number) => {
        drawn.push({ text, x });
      },
      measureText: (text: string) => ({ width: measure(text) })
    } as unknown as CanvasRenderingContext2D;
    HTMLCanvasElement.prototype.getContext = function () {
      return recording;
    } as unknown as HTMLCanvasElement["getContext"];
  });

  afterEach(() => {
    HTMLCanvasElement.prototype.getContext = originalGetContext;
  });

  it("длинный список слов вызова кончается «…» и не выходит за колонку; короткие значения — как есть", () => {
    const panel = createTars1TextPanel({ canvasWidth: 1280, canvasHeight: 720 });
    const words = Array.from({ length: 12 }, (_, index) => `робокс${index}`).join(", ");
    panel.setInfo({ wake: words, link: "есть" });
    panel.tick(1_000);

    const layout = computeTars1Layout(1280, 720);
    const columnRight = layout.service.x + layout.service.w;
    const wake = drawn.find((entry) => entry.text.startsWith("робокс0"));
    expect(wake, "значение «зовут» нарисовано").toBeDefined();
    expect(wake!.text.endsWith("…")).toBe(true);
    expect(wake!.x + measure(wake!.text)).toBeLessThanOrEqual(columnRight);
    // Колонка значений начинается за самой длинной подписью.
    expect(wake!.x).toBe(layout.service.x + measure(INFO_LABEL_SAMPLE) + 6);
    expect(drawn.map((entry) => entry.text)).toContain("есть");
    panel.dispose();
  });
});
