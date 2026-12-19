// Отказ консоли «нет источника» доходит до менеджера подписок (issue #5752).
//
// main.ts — один bootstrap() на страницу: тест читает исходник (приём bridge_mind_wiring.test.ts). Что делает менеджер
// с отказом — в subscription_manager.test.ts; здесь — что страница его туда отдаёт и больше ничего с ним не делает.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const main = readFileSync(join(here, "..", "src", "main.ts"), "utf-8")
  .replace(/\/\*[\s\S]*?\*\//g, "")
  .split("\n")
  .map((line) => line.replace(/\/\/.*$/, ""))
  .join("\n");

describe("main.ts: subscribe_nack{no_source}", () => {
  it("уходит в subs.markNoSource и дальше не разбирается", () => {
    expect(main).toMatch(
      /if \(t === "subscribe_nack"\) \{\s*const nack = event as \{[^}]*\};\s*if \(typeof nack\.topic === "string" && nack\.reason === "no_source"\) subs\.markNoSource\(nack\.topic\);\s*return;/
    );
  });
});
