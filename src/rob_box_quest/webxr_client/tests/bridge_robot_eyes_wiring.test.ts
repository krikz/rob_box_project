// Вид «глазами робота» вшит в сцену мостика (issue #5796).
//
// Мостик создаётся только с WebGL, поэтому проводку тест читает из исходников (приём bridge_wall_plan_wiring.test.ts).
// Что делает сам вид — в robot_eyes.test.ts и world_view.test.ts, что делают слои — в их тестах; здесь — что сцена
// никого не забыла: слой пола, не узнавший о виде, лёг бы поверх увеличенной карты в старом масштабе.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const src = join(here, "..", "src");

/** Исходник без комментариев: слово в пояснении не должно сходить за код. */
function codeOnly(path: string): string {
  return readFileSync(join(src, path), "utf-8")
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

const bridge = codeOnly("scene/captain_bridge.ts");
const main = codeOnly("main.ts");

describe("мостик: кнопка «ГЛАЗАМИ РОБОТА»", () => {
  it("создаётся для экрана-стены, помнит выбор там же, где раскладка, и узнаёт про открытое пространство", () => {
    const options = bracedBlock(bridge, /const robotEyes = createRobotEyes\(\{/);
    expect(options).toContain("screen: mainScreen.mesh,");
    expect(options).toContain("center: MAIN_SCREEN_CENTER,");
    expect(options).toContain("size: MAIN_SCREEN_SIZE,");
    expect(options).toContain("openSpace: backdrop !== null,");
    expect(options).toContain("storage: layoutStorage");
  });

  it("на экране и под лучом — до того, как экран подняли над слоями пола", () => {
    const lift = bridge.indexOf("liftWallScreenOverFloor(mainScreen.mesh);");
    const added = bridge.indexOf("mainScreen.mesh.add(robotEyes.object);");
    expect(added).toBeGreaterThan(-1);
    expect(added).toBeLessThan(lift);
    const registration = bracedBlock(bridge, /for \(const t of robotEyes\.targets\(\)\) \{/);
    expect(registration).toContain("pointer.addTarget({ id: t.id, object: t.object, draggable: false });");
  });

  it("нажатие лучом доходит до неё", () => {
    expect(bridge).toContain("if (robotEyes.select(id)) return;");
  });

  it("смена вида остаётся в журнале сеанса", () => {
    const wired = bracedBlock(main, /if \("robotEyes" in bridge\) \{/);
    expect(wired).toContain("bridge.robotEyes.onToggle((on) => journal.note(");
  });

  it("разбирается вместе со сценой", () => {
    expect(bridge).toContain("robotEyes.dispose();");
  });
});

describe("мостик: о смене вида узнают все, кто лежит на полу или стоит на экране", () => {
  const apply = bracedBlock(bridge, /function applyRobotEyes\(\{ active, view \}: RobotEyesState\): void \{/);

  it("карта, скан и слой навигации получают вид, вкладка плана — экран", () => {
    expect(apply).toContain("lidar.setView(view);");
    expect(apply).toContain("floorOverlay.setView(view);");
    expect(apply).toContain("navLayer.setView(view);");
    expect(apply).toContain("wallPlan.placeTab(active ? mainScreen.mesh : null);");
  });

  it("рамка наведения переставляется последней — экран уже на новом месте", () => {
    const calls = apply.split("\n").map((line) => line.trim()).filter(Boolean);
    expect(calls.at(-1)).toBe("updateHoverFrame();");
  });

  it("сцена подписывается, когда все слои собраны: сохранённый выбор действует с первого кадра", () => {
    const start = bridge.indexOf("robotEyes.start(applyRobotEyes);");
    expect(start).toBeGreaterThan(bridge.indexOf("const wallPlan: WallPlanHandle = createWallPlan({"));
    expect(start).toBeGreaterThan(bridge.indexOf("const navLayer: NavLayerHandle = createNavLayer({"));
    expect(start).toBeGreaterThan(bridge.indexOf("const floorOverlay"));
    expect(start).toBeGreaterThan(bridge.indexOf("const lidar"));
  });

  it("план этажа открыли или закрыли — вид узнаёт об этом последним, когда место экрана уже задано", () => {
    const place = bracedBlock(bridge, /placeCamera: \(rect\) => \{/);
    const calls = place.split("\n").map((line) => line.trim()).filter(Boolean);
    expect(calls.at(-1)).toBe("robotEyes.setPlanOpen(wallPlan.isOpen());");
  });

  it("высота глаз — та же, что у пультов: её сообщает якорь", () => {
    const moved = bracedBlock(bridge, /if \(rigY !== consoleRig\.position\.y\) \{/);
    expect(moved).toContain("robotEyes.setEyeHeight(OPERATOR_EYE_HEIGHT_M + rigY);");
  });

  it("железная рамка экрана-стены в этом виде скрыта — и когда комната догрузилась позже", () => {
    expect(apply).toContain("if (frame) frame.visible = !active;");
    expect(bridge).toContain("g.heroScreen.visible = !robotEyes.active();");
  });

  it("подложка HUD-полосы видео не закрывает; в комнате оболочка — это стены, и она остаётся", () => {
    expect(apply).toContain("if (backdrop) shell.object.visible = !active;");
  });
});
