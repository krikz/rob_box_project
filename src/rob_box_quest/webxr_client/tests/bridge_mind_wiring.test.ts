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
  it("стоит на крыле ТАРС 1 и прячет текст ТАРС, пока открыт", () => {
    expect(bridge).toMatch(/const mindPanel = createMindPanel\(\{\s*size: TARS_PANEL_SIZE,/);
    expect(bridge).toMatch(/tars1Panel\.mesh\.visible = !open;/);
    expect(bridge).toMatch(/mindPanel\.object\.position\.set\(-TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z\);/);
    expect(bridge).toMatch(/mindPanel\.object\.rotation\.y = TARS_FLARE_RAD;/);
    expect(bridge).toMatch(/scene\.add\(mindPanel\.object\);/);
  });

  it("вкладка — цель луча; нажатие разбирает экран; тик и разбор есть", () => {
    expect(bridge).toMatch(/for \(const t of mindPanel\.targets\(\)\) \{\s*pointer\.addTarget\(\{ id: t\.id, object: t\.object, draggable: false \}\);/);
    expect(bridge).toMatch(/if \(mindPanel\.select\(id\)\) \{/);
    expect(bridge).toMatch(/mindPanel\.tick\(now\);/);
    expect(bridge).toMatch(/mindPanel\.dispose\(\);/);
    expect(bridge).toMatch(/mind: mindPanel,/);
    // Экран добавлен до сборки шейдеров скрытого (#5579): иначе программа собралась бы при первом открытии.
    expect(bridge.indexOf("scene.add(mindPanel.object)")).toBeLessThan(bridge.indexOf("precompileHidden(renderer, scene"));
  });

  it("страница отдаёт экрану события узла и клавишу U", () => {
    expect(main).toMatch(/const mindEvent = parseMindEvent\(event\);\s*if \(mindEvent !== null\) \{\s*bridge\.mind\.push\(mindEvent\);\s*return;/);
    expect(main).toMatch(/const mindSnapshot = parseMindSnapshot\(event\);\s*if \(mindSnapshot !== null\) \{\s*bridge\.mind\.pushSnapshot\(mindSnapshot\);\s*return;/);
    expect(main).toMatch(/case "mind_panel":\s*bridge\.mind\.toggle\(\);/);
    expect(DEFAULT_HOTKEYS.find((hotkey) => hotkey.key === "U")?.description).toMatch(/ГОЛОВА/);
  });
});
