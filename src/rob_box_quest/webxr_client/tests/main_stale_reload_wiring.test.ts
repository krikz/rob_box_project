// Перезагрузка устаревшей страницы: проводка main.ts (issue #5735).
//
// main.ts — один bootstrap() на всю страницу, без обвязки для запуска в тесте (см. main_link_loss_wiring.test.ts —
// тот же приём): тест читает исходник и проверяет, какие признаки уходят в правило и что перезагрузить страницу
// больше неоткуда. Само правило — stale_reload.test.ts.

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

describe("main.ts: перезагрузить страницу может только правило", () => {
  const deps = bracedBlock(source, /const staleReloader = new StaleReloader\(\{/);

  it("location.reload в коде main.ts один — действие по умолчанию у StaleReloader", () => {
    const calls = source
      .split("\n")
      .map((line) => line.trim())
      .filter((line) => !line.startsWith("//") && !line.startsWith("*") && !line.startsWith("/*"))
      .filter((line) => /location\.reload\(/.test(line));

    expect(calls).toEqual(["reload: opts.pageReload?.reload ?? (() => location.reload()),"]);
    expect(deps).toContain("reload: opts.pageReload?.reload ?? (() => location.reload()),");
  });

  it("перед перезагрузкой страница запрашивает свой адрес мимо кэша, а ответ с ошибкой страницей не считает", () => {
    expect(deps).toContain('const response = await fetch(location.href, { cache: "no-store" });');
    expect(deps).toContain("return response.ok ? await response.text() : null;");
  });

  it("отметка «уже перезагружалась» лежит в хранилище вкладки, записи идут в журнал страницы", () => {
    const lines = codeLines(deps);

    expect(lines).toContain("storage: tabStorage(),");
    expect(lines).toContain("note: (text) => journal.note(text),");
    expect(lines).toContain("flushJournal: () => journal.flush()");
    expect(bracedBlock(source, /function tabStorage\(\): ReloadDeps\["storage"\] \{/)).toContain("window.sessionStorage");
  });
});

describe("main.ts: какие признаки видит правило", () => {
  const consider = bracedBlock(source, /const considerReload = \(\): void => \{/);
  const signals = codeLines(bracedBlock(consider, /\(\) => \(\{/));

  it("устарела ли страница, смотрит ли оператор, есть ли связь, взведён ли стик, обе сборки", () => {
    expect(signals).toEqual([
      "stale: pageStale,",
      "standby: subs.isStandby(),",
      "connected: !disconnected,",
      "armed,",
      "pageBuild,",
      "consoleBuild: consoleBuildNamed"
    ]);
  });

  it("связь отпущена в ожидании (#6221) — сверка без WELCOME: страница спрашивает свой адрес сама", () => {
    const lines = codeLines(consider);

    expect(lines.slice(0, 4)).toEqual([
      "if (conn?.isParked()) {",
      "void staleReloader.considerParked(parkedSignals, Date.now());",
      "return;",
      "}"
    ]);
    expect(source).toContain(
      "const parkedSignals = (): ParkedSignals => ({ standby: subs.isStandby(), armed, pageBuild });"
    );
  });

  it("сборку консоли запоминает каждый WELCOME", () => {
    const onWelcome = codeLines(bracedBlock(source, /onWelcome: \([^)]*consoleBuild\) => \{/));

    expect(onWelcome).toContain("consoleBuildNamed = consoleBuild;");
  });

  it("сверка идёт по тику, после сверки присутствия: вход в ожидание она видит той же секундой", () => {
    const ticker = codeLines(bracedBlock(source, /const subsTicker = setInterval\(\(\) => \{/));

    // Последним — такт карточки «кто перед роботом» (#5767): к сверке сборки не относится. Между присутствием и
    // сверкой — отпустить связь в ожидании (#6221): её сверка видит той же секундой.
    expect(ticker).toEqual([
      "subs.tick(Date.now());",
      "syncPresence();",
      "syncParking();",
      "considerReload();",
      "frontPerson.setAddressee(bridge.mind.addressee(), Date.now());",
      "frontPerson.tick(Date.now());"
    ]);
  });
});
