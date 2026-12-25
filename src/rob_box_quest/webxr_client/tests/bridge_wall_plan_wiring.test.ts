// План этажа на экране-стене вшит в сцену мостика (issue #5766).
//
// Мостик создаётся только с WebGL, поэтому проводку тест читает из исходников (приём
// bridge_panel_stream_wiring.test.ts). Что делает сам план — в wall_plan.test.ts и map_panel.test.ts; здесь —
// что сцена его кормит (карта, план навигации, луч), слушает (цели луча, клавиша) и не забывает разобрать.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { DEFAULT_HOTKEYS } from "../src/ui/help_overlay";

const here = dirname(fileURLToPath(import.meta.url));
const src = join(here, "..", "src");
const bridgeSource = readFileSync(join(src, "scene", "captain_bridge.ts"), "utf-8");
const mainSource = readFileSync(join(src, "main.ts"), "utf-8");
const entrySource = readFileSync(join(src, "entry.ts"), "utf-8");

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

const bridgeCode = codeOnly(bridgeSource);

describe("мостик: план этажа стоит на месте экрана-стены", () => {
  const options = bracedBlock(bridgeCode, /const wallPlan: WallPlanHandle = createWallPlan\(\{/);

  it("план создаётся по месту и размеру экрана-стены, расстояние — до стены", () => {
    expect(options).toContain("center: MAIN_SCREEN_CENTER,");
    expect(options).toContain("size: MAIN_SCREEN_SIZE,");
    expect(options).toContain("distanceM: Math.abs(MAIN_SCREEN_CENTER.z),");
  });

  it("камеру экрана-стены двигает план: тот же поток, место и размер — от плана", () => {
    const place = bracedBlock(options, /mainScreen\.setState\(\{/);
    expect(place).toContain("topic: MAIN_SCREEN_TOPIC,");
    expect(place).toContain("position: { x: rect.x, y: rect.y, z: rect.z },");
    expect(place).toContain("size: { width: rect.width, height: rect.height },");
    expect(place).toContain("facing: { x: 0, z: 1 },");
  });

  it("«ЕХАТЬ» шлёт цель в кадре map, «ОТМЕНА» отменяет цель — через слой навигации", () => {
    expect(options).toContain("onGo: (goal) => navLayer.sendGoalMap(goal),");
    expect(options).toContain("onCancelGoal: () => navLayer.cancel()");
  });

  it("план в сцене, его шейдеры собираются заранее, все цели луча зарегистрированы", () => {
    expect(bridgeCode).toContain("scene.add(wallPlan.object);");
    // Заранее — вместе со всей сценой, одним вызовом после её сборки (issue #5805): он стоит позже, чем план
    // добавлен в сцену. Что вызов один и последний — в shader_precompile.test.ts.
    const added = bridgeCode.indexOf("scene.add(wallPlan.object);");
    expect(bridgeCode.indexOf("void precompileHidden(renderer, scene, camera, scene);")).toBeGreaterThan(added);
    const registration = bracedBlock(bridgeCode, /for \(const t of wallPlan\.targets\(\)\) \{/);
    expect(registration).toContain("pointer.addTarget({ id: t.id, object: t.object, draggable: false });");
  });
});

describe("мостик: чем сцена кормит план", () => {
  it("картинка карты — та же текстура, что на полу, с границами её решётки; карты нет — плану так и говорят", () => {
    expect(bridgeCode).toContain(
      "floorOverlay.onMapTexture((texture, grid) => wallPlan.panel.setMap(texture, grid ? gridRect(grid) : null));"
    );
  });

  it("план навигации и атлас подписей — от слоя навигации, на каждое его обновление", () => {
    const navOptions = bracedBlock(bridgeCode, /const navLayer: NavLayerHandle = createNavLayer\(\{/);
    expect(navOptions).toContain("onPlan: (plan) => showPlanOnWall(plan)");
    const show = bracedBlock(bridgeCode, /function showPlanOnWall\(plan: NavPlan\): void \{/);
    expect(show).toContain("const labels = navLayer.overlay.waypoints.atlas();");
    expect(show).toContain("wallPlan.panel.setLabelAtlas(labels.texture, labels.cells, labels.planCells);");
    expect(show).toContain("wallPlan.panel.setPlan(plan);");
  });

  it("кадр указателя доходит до плана после того, как указатель посчитал попадание", () => {
    const update = bracedBlock(bridgeCode, /function updatePointer\(ray: PointerRay \| null\): void \{/);
    const picked = update.indexOf("pointer.update(ray);");
    const fed = update.indexOf("wallPlan.pointer(pointer.getHit());");
    expect(picked).toBeGreaterThan(-1);
    expect(fed).toBeGreaterThan(picked);
  });

  it("нажатие цели плана разбирает план — раньше пультов, и подсветка обновляется", () => {
    const onSelect = bracedBlock(bridgeCode, /onSelect: \(id\) => \{/);
    const planBranch = bracedBlock(onSelect, /if \(wallPlan\.select\(id\)\) \{/);
    expect(planBranch).toContain("refreshHighlights();");
    expect(planBranch).toContain("return;");
    expect(onSelect.indexOf("wallPlan.select(id)")).toBeLessThan(onSelect.indexOf("consoleFolds.handleSelect(id)"));
  });

  it("рамка наведения область карты не обводит", () => {
    const hover = bracedBlock(bridgeCode, /function updateHoverFrame\(\): void \{/);
    expect(hover).toMatch(/id === MAP_AREA_TARGET_ID\) \{\s*hoverFrame\.place\(null\);/);
  });

  it("сцена разбирает план вместе с собой и отдаёт его наружу", () => {
    const dispose = bracedBlock(bridgeCode, /function dispose\(\): void \{/);
    expect(dispose).toContain("wallPlan.dispose();");
    expect(bridgeCode).toMatch(/return \{[\s\S]*\n    wallPlan,\n[\s\S]*\n  \};\n\}/);
  });
});

describe("страница: клавиша плана и отладочный хук", () => {
  const mainCode = codeOnly(mainSource);

  it("клавиша K переключает план; она же стоит в справке", () => {
    expect(mainCode).toMatch(/case "floor_plan":\s*bridge\.wallPlan\.toggle\(\);\s*break;/);
    const entry = DEFAULT_HOTKEYS.find((hotkey) => hotkey.key === "K");
    expect(entry?.category).toBe("Desktop");
    expect(entry?.description).toContain("План этажа");
  });

  it("сцена настоящей страницы доступна из удалённых DevTools шлема — как в симуляторе", () => {
    const hook = bracedBlock(codeOnly(entrySource), /__robBoxBridge = \{/);
    expect(hook).toContain("scene: handle.scene");
    expect(hook).toContain("uploadStats: () => handle.uploadStats()");
  });
});
