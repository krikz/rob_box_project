// «Служба руля не видна»: проводка main.ts (issue #5817).
//
// 14.12.2026 после переподключения шлюза площадки консоль осталась без объявлений служб робота: в таблице статуса
// стояло «РОБОТ НА СВЯЗИ», «РУЛЬ свободен», а заявка на руль не проходила — и на мостике об этом ничего не говорило.
// Узел консоли теперь сам говорит, видит ли он службу руля и режимов (`robot_status.supervisor_service`), а страница
// показывает это ячейкой «РУЛЬ НЕТ СЛУЖБЫ» и строкой тревоги.
//
// main.ts — один bootstrap() на всю страницу, без обвязки для запуска в тесте (тот же приём, что в
// main_link_loss_wiring.test.ts): тест читает исходник и проверяет ровно те места, где тревога встаёт, гаснет и
// занимает своё место по старшинству. Сами ячейка и разбор поля покрыты в status_cells.test.ts и status_hud.test.ts.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const source = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");

/** Тело `{ ... }` сразу после первого совпадения `openPattern` (оно обязано кончаться на `{`). */
function bracedBlock(src: string, openPattern: RegExp): string {
  const match = openPattern.exec(src);
  if (!match) throw new Error(`pattern not found in main.ts: ${openPattern}`);
  const start = match.index + match[0].length;
  let depth = 1;
  let index = start;
  for (; index < src.length && depth > 0; index += 1) {
    if (src[index] === "{") depth += 1;
    else if (src[index] === "}") depth -= 1;
  }
  if (depth !== 0) throw new Error(`unbalanced braces after: ${openPattern}`);
  return src.slice(start, index - 1);
}

/** Строки кода без комментариев и пустых. */
function codeLines(block: string): string[] {
  return block
    .split("\n")
    .map((line) => line.trim())
    .filter((line) => line.length > 0 && !line.startsWith("//") && !line.startsWith("*") && !line.startsWith("/*"));
}

describe("main.ts: the alert follows what the console node says about the robot's service", () => {
  it("every robot_status goes through noteRobotStatus — the table is fed in one place only", () => {
    const direct = codeLines(source).filter((line) => line.includes("bridge.setRobotStatus("));
    expect(direct).toEqual(["bridge.setRobotStatus(status);"]);

    const calls = codeLines(source).filter((line) => /(^|[^.\w])noteRobotStatus\(/.test(line));
    expect(calls).toEqual([
      "function noteRobotStatus(status: RobotStatus | null): void {",
      "noteRobotStatus(null);",
      "noteRobotStatus(null);",
      "noteRobotStatus(parseRobotStatus(payload));"
    ]);
  });

  it("noteRobotStatus feeds the table first, then raises or clears the alert only when the answer changed", () => {
    const body = codeLines(bracedBlock(source, /function noteRobotStatus\([^)]*\): void \{/));

    expect(body).toEqual([
      "bridge.setRobotStatus(status);",
      // #6302: сервер стыковки — плитке «СТАНЦИЯ»; до раннего выхода, чтобы он не пропускал перемену.
      "dockServer = status?.dock_service ?? \"unknown\";",
      "const missing = serviceMissing(status);",
      "if (missing === robotServiceMissing) return;",
      "robotServiceMissing = missing;",
      "syncHudAlert();"
    ]);
  });

  it("the page starts without the alert: nothing is known until the first robot_status", () => {
    expect(source).toMatch(/\n {2}let robotServiceMissing = false;\n/);
    const writes = codeLines(source).filter((line) => /\brobotServiceMissing = /.test(line));
    expect(writes).toEqual(["let robotServiceMissing = false;", "robotServiceMissing = missing;"]);
  });

  it("a lost console clears the alert together with the robot's status (reconnecting and closed)", () => {
    // «Службы не видны» — слово узла консоли. Консоли не слышно — нет и этого слова: остаётся одна строка
    // «нет связи с консолью», а после входа тревога встаёт заново по первому же robot_status.
    for (const state of ["reconnecting", "closed"]) {
      const branch = codeLines(bracedBlock(source, new RegExp(`\\} else if \\(state === "${state}"\\) \\{`)));
      expect(branch, state).toContain("noteRobotStatus(null);");
    }
  });
});

describe("main.ts: where the alert stands among the others", () => {
  const sync = codeLines(bracedBlock(source, /function syncHudAlert\(\): void \{/));

  it("it is an error line with the text from supervisor_state", () => {
    const at = sync.indexOf("if (robotServiceMissing) {");
    expect(at).toBeGreaterThan(-1);
    expect(sync.slice(at, at + 4)).toEqual([
      "if (robotServiceMissing) {",
      'bridge.statusHud.setAlert({ text: SERVICE_MISSING_ALERT, level: "error" });',
      "return;",
      "}"
    ]);
    expect(source).toMatch(/import \{[^}]*\bSERVICE_MISSING_ALERT\b[^}]*\} from "\.\/state\/supervisor_state";/);
  });

  it("a lost link and a silent arbiter outrank it; the robot's own alerts and «link is back» do not", () => {
    const linkError = sync.indexOf('if (link !== null && link.level === "error") {');
    const arbiter = sync.indexOf("if (arbiterSilent) {");
    const service = sync.indexOf("if (robotServiceMissing) {");
    const robotAlerts = sync.indexOf("const worst = alertToast.worstActive;");
    const linkBack = sync.indexOf("if (link !== null) {");

    expect(linkError).toBeGreaterThan(-1);
    expect(arbiter).toBeGreaterThan(linkError);
    expect(service).toBeGreaterThan(arbiter);
    expect(robotAlerts).toBeGreaterThan(service);
    expect(linkBack).toBeGreaterThan(robotAlerts);
  });
});
