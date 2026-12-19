// Пульт `?desk=1`: «ГОЛОВА» снимает законченное по сроку, как шлем (стенд 18.12.2026).
//
// Шлем зовёт `MindFeed.expire` при каждой перерисовке (`scene/mind_panel.ts`), пульт не звал вовсе: «✓ approach_person»
// висел в «В работе» пять минут, законченная вереница — в «ЗАДАЧАХ», адресат после доклада — на карточке «кто перед
// роботом». Тест читает исходник (`desk/panels.ts` — DOM-пульт без обвязки для запуска в тесте); сроки — mind_feed.test.ts.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { CHAIN_SHOW_MS, FINISHED_SHOW_MS, MindFeed, type MindEvent } from "../src/state/mind_feed";

const here = dirname(fileURLToPath(import.meta.url));
const source = readFileSync(join(here, "..", "src", "desk", "panels.ts"), "utf-8");

/** Тело `{ ... }` сразу после первого совпадения `openPattern` (оно обязано кончаться на `{`). */
function bracedBlock(src: string, openPattern: RegExp): string {
  const match = openPattern.exec(src);
  if (!match) throw new Error(`pattern not found: ${openPattern}`);
  const start = match.index + match[0].length;
  let depth = 1;
  let index = start;
  for (; index < src.length && depth > 0; index += 1) {
    if (src[index] === "{") depth += 1;
    else if (src[index] === "}") depth -= 1;
  }
  return src.slice(start, index - 1);
}

/** Строки кода без комментариев и пустых. */
function codeLines(block: string): string[] {
  return block
    .split("\n")
    .map((line) => line.trim())
    .filter((line) => line.length > 0 && !line.startsWith("//"));
}

describe("пульт: срок законченного на «ГОЛОВЕ»", () => {
  it("tick снимает просроченное первым делом — при любой вкладке, до рисования «ГОЛОВЫ»", () => {
    const tick = codeLines(bracedBlock(source, /tick\(active: Section\) \{/));
    expect(tick[0]).toBe("feed.expire(Date.now());");
    expect(tick.indexOf("feed.expire(Date.now());")).toBeLessThan(tick.indexOf('if (active !== "mind") return;'));
  });

  it("что снимает expire: законченный тул через 10 с, адресат доклада через 60 с", () => {
    const feed = new MindFeed();
    let seq = 0;
    const action = (status: string): MindEvent => ({
      seq: (seq += 1),
      agent: "personality",
      turn: "t1",
      kind: "action",
      text: "",
      t: 1_797_360_000,
      data: { tool: "approach_person", status, label: "Пётр Сергеевич" }
    });
    feed.apply(action("start"), 0);
    feed.apply(action("ok"), 20_000);
    expect(feed.view(20_000 + FINISHED_SHOW_MS).running[0]).toMatch(/^✓ approach_person: Пётр Сергеевич/);
    feed.expire(20_000 + FINISHED_SHOW_MS + 1);
    expect(feed.view(20_000 + FINISHED_SHOW_MS + 1).running).toEqual(["—"]);
    expect(feed.addressee()).toBe("Пётр Сергеевич");
    feed.expire(20_000 + CHAIN_SHOW_MS + 1);
    expect(feed.addressee()).toBeNull();
  });
});
