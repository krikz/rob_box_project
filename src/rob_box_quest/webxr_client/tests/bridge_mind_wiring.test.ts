// Экран «ГОЛОВА» вшит в мостик (issue #5895).
//
// Мостик создаётся только с WebGL, поэтому проводку тест читает из исходников (приём bridge_wall_plan_wiring.test.ts).
// Что делает сам экран — в mind_panel.test.ts и mind_feed.test.ts; здесь — что сцена его ставит на крыло ТАРС 1,
// слушает луч и клавишу, тикает и разбирает, а страница кормит его событиями узла консоли.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { DEFAULT_HOTKEYS } from "../src/ui/help_overlay";

const here = dirname(fileURLToPath(import.meta.url));
const src = join(here, "..", "src");

/** Исходник без комментариев: слово в пояснении не должно сходить за код. */
function codeOnly(file: string): string {
  return readFileSync(join(src, file), "utf-8")
    .replace(/\/\*[\s\S]*?\*\//g, "")
    .split("\n")
    .map((line) => line.replace(/\/\/.*$/, ""))
    .join("\n");
}

const bridge = codeOnly(join("scene", "captain_bridge.ts"));
const main = codeOnly("main.ts");

describe("экран «ГОЛОВА» в сцене мостика", () => {
  it("основной вид правого крыла (ТАРС 2): все разделы подключены к одному ряду вкладок", () => {
    expect(bridge).toContain("createWingTabs(mindPanel, tars2Panel.mesh, facesPanel, taskDraftPanel, observePanel, codePanel)");
    expect(bridge).toMatch(/mindPanel\.object\.position\.set\(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z\);/);
    expect(bridge).toMatch(/mindPanel\.object\.rotation\.y = -TARS_FLARE_RAD;/);
    expect(bridge).toMatch(/scene\.add\(mindPanel\.object\);/);
    expect(bridge).toContain("wing.sync()");
    expect(bridge.indexOf("const mindPanel")).toBeGreaterThan(bridge.indexOf("const tars2Panel"));
  });

  it("графики ТАРС 2 пришли — экран уступает крыло на время", () => {
    const yields = main.match(/bridge\.mind\.yieldFor\(MIND_YIELD_TO_METRICS_MS\);/g) ?? [];
    expect(yields).toHaveLength(2);
  });

  it("вкладка — цель луча; нажатие разбирает экран; тик и разбор есть", () => {
    expect(bridge).toContain("...wing.buttons");
    expect(bridge).toContain("if (wing.select(id))");
    expect(bridge).toMatch(/mindPanel\.tick\(now\);/);
    expect(bridge).toMatch(/mindPanel\.dispose\(\);/);
    expect(bridge).toMatch(/mind: mindPanel,/);
    // Экран добавлен до сборки шейдеров скрытого (#5579): иначе программа собралась бы при первом открытии.
    expect(bridge.indexOf("scene.add(mindPanel.object)")).toBeLessThan(bridge.indexOf("precompileHidden(renderer, scene"));
  });

  it("страница отдаёт экрану события узла и клавишу U", () => {
    expect(main).toMatch(/const mindEvent = parseMindEvent\(event\);\s*if \(mindEvent !== null\) \{\s*bridge\.mind\.push\(mindEvent\);\s*if \(startsRobotMove\(mindEvent\)\) bridge\.wing\.release\(\);\s*return;/);
    expect(main).toMatch(/const mindSnapshot = parseMindSnapshot\(event\);\s*if \(mindSnapshot !== null\) \{\s*bridge\.mind\.pushSnapshot\(mindSnapshot\);\s*return;/);
    expect(main).toMatch(/case "mind_panel":\s*bridge\.wing\.toggle\(\);/);
    expect(DEFAULT_HOTKEYS.find((hotkey) => hotkey.key === "U")?.description).toMatch(/ГОЛОВА/);
  });
});
