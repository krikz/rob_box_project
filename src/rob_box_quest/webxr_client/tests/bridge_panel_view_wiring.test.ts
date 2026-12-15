// Кадр не заливается, пока на панель не смотрят (issue #5797): проводка в сцене мостика.
//
// Логику проверяют video_lod.test.ts (поле зрения, сужение, период) и video_panel.test.ts (кадр ждёт и заливается
// по взгляду). Здесь — то, что их связывает: сцена спрашивает поле зрения до заливок кадра, у всех видеопанелей, и
// сужает его только в шлеме. Мостик создаётся только с WebGL, поэтому проводка читается из исходника
// (приём bridge_panel_stream_wiring.test.ts).

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const bridgeSource = readFileSync(join(here, "..", "src", "scene", "captain_bridge.ts"), "utf-8");

/** Исходник без комментариев: слово в пояснении не должно сходить за код. */
function codeOnly(source: string): string {
  return source
    .replace(/\/\*[\s\S]*?\*\//g, "")
    .split("\n")
    .map((line) => line.replace(/\/\/.*$/, ""))
    .join("\n");
}

/** Тело `{ ... }` сразу после первого совпадения `openPattern` (оно обязано кончаться на `{`). */
function bracedBlock(source: string, openPattern: RegExp): string {
  const match = openPattern.exec(source);
  if (!match) throw new Error(`pattern not found: ${openPattern}`);
  const start = match.index + match[0].length;
  let depth = 1;
  let index = start;
  for (; index < source.length && depth > 0; index += 1) {
    if (source[index] === "{") depth += 1;
    else if (source[index] === "}") depth -= 1;
  }
  if (depth !== 0) throw new Error(`unbalanced braces after: ${openPattern}`);
  return source.slice(start, index - 1);
}

describe("мостик: кадр панели, на которую не смотрят, не заливается", () => {
  const code = codeOnly(bridgeSource);

  it("поле зрения проверяется в каждом кадре до заливок: панель, на которую посмотрели, оживает в этом же кадре", () => {
    const frame = bracedBlock(code, /function renderFrame\(_time\?: number, xrFrame\?: unknown\): void \{/);
    const gate = frame.indexOf("updatePanelsInView(now);");
    const flush = frame.indexOf("uploads.flush(renderer);");
    const render = frame.indexOf("renderer.render(scene, camera);");
    expect(gate).toBeGreaterThan(-1);
    expect(flush).toBeGreaterThan(gate);
    expect(render).toBeGreaterThan(flush);
    // Кадр вне цикла XR ничего не рисует — и поле зрения по нему не считается.
    expect(frame.indexOf("isStrayRender(")).toBeLessThan(gate);
  });

  it("спрашивают все видеопанели: экран-стену, потолочный экран и панели менеджера", () => {
    const panels = bracedBlock(code, /function\* panelsInView\(\): Generator<PanelInView> \{/);
    expect(panels).toMatch(/for \(const panel of \[mainScreen, ceilingScreen, \.\.\.videoPanels\.values\(\)\]\)/);
    expect(panels).toMatch(/corners: panel\.cornersIn\(camera\.matrixWorldInverse\)/);
    expect(panels).toMatch(/setInView: \(inView\) => panel\.setInView\(inView\)/);
  });

  it("поле зрения сужается только в шлеме: в окне край кадра виден так же резко, как середина", () => {
    const update = bracedBlock(code, /function updatePanelsInView\(now: number\): void \{/);
    expect(update).toMatch(/if \(!panelViewGate\.due\(now\)\) return;/);
    expect(update).toMatch(/const insetDeg = renderer\.xr\.isPresenting \? PANEL_VIEW_INSET_XR_DEG : 0;/);
    expect(update).toMatch(
      /panelViewGate\.update\(now, camera\.projectionMatrix\.elements, insetDeg, panelsInView\(\)\);/
    );
  });
});
