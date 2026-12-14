// Имя сборки страницы: проводка main.ts (issue #5721).
//
// main.ts — один bootstrap() на всю страницу, без обвязки для запуска в тесте (см. main_link_loss_wiring.test.ts —
// тот же приём): тест читает исходник и проверяет места, где имя сборки берётся, уходит в HELLO и сверяется с
// WELCOME. Поведение частей покрыто в page_build.test.ts.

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
    .filter((line) => line.length > 0 && !line.startsWith("//"));
}

describe("main.ts: страница знает свою сборку", () => {
  it("имя — из документа, если его не подставили (симулятор подставляет своё)", () => {
    expect(source).toContain(
      "const pageBuild = opts.pageBuild !== undefined ? opts.pageBuild : readPageBuild(document);"
    );
  });

  it("имя записано в журнал страницы — сервер получит его и от страницы, открытой до его замены", () => {
    expect(source).toContain('journal.note(`сборка страницы: ${pageBuild ?? "без имени"}`);');
  });

  it("имя уходит в HELLO: в параметрах соединения стоит build", () => {
    const options = codeLines(bracedBlock(source, /conn = new Connection\(\s*\{/));

    expect(options).toContain("build: pageBuild,");
  });
});

describe("main.ts: страница сверяет свою сборку с той, что отдаёт консоль", () => {
  const onWelcome = bracedBlock(source, /onWelcome: \([^)]*consoleBuild\) => \{/);
  const lines = codeLines(onWelcome);

  it("на каждом WELCOME считает, устарела ли она", () => {
    expect(lines).toContain("const stale = isPageStale(pageBuild, consoleBuild);");
  });

  it("смена признака — ячейка в таблице статуса и запись в журнал", () => {
    const changed = bracedBlock(onWelcome, /if \(stale !== pageStale\) \{/);

    expect(codeLines(changed).slice(0, 2)).toEqual(["pageStale = stale;", "bridge.statusHud.setPageStale(stale);"]);
    expect(changed).toContain("journal.note(");
    expect(changed).toContain("страница устарела: её сборка ${pageBuild}, консоль отдаёт ${consoleBuild}");
  });

  it("запись о смене уходит серверу тем же входом, а накопленный журнал — до сверки", () => {
    // Сначала уходит всё, что накопилось без связи (main_link_loss_wiring.test.ts), потом сверка.
    const backlog = lines.indexOf("flushJournal();");
    const check = lines.indexOf("const stale = isPageStale(pageBuild, consoleBuild);");
    expect(backlog).toBeGreaterThanOrEqual(0);
    expect(check).toBeGreaterThan(backlog);

    const changed = codeLines(bracedBlock(onWelcome, /if \(stale !== pageStale\) \{/));
    expect(changed[changed.length - 1]).toBe("flushJournal();");
    expect(changed.indexOf("journal.note(")).toBeLessThan(changed.length - 1);
  });

  it("сама сверка страницу не перезагружает: перезагрузка — отдельное правило (#5735, main_stale_reload_wiring)", () => {
    expect(onWelcome).not.toMatch(/location\.reload\(/);
    expect(onWelcome).not.toMatch(/staleReloader|considerReload/);
  });
});
