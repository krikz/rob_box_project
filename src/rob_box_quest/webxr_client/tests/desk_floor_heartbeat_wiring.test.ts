// Пульт ?desk=1 держит руль без нажатой стрелки (#6123): проводка main.ts.
//
// Стенд HIL 17.12.2026 18:48Z: «Взять руль» на пульте → `AcquireFloor granted=True`, через 0,55 с `dead_man_trip
// timeout_ms=500` у арбитра робота: пульт слал heartbeat только пока нажата стрелка (взвод), а между нажатиями руль
// просто держал. На симуляторе сторожа нет, поэтому это не было видно. Логика heartbeat — в TeleopFSM
// (tests/teleop_fsm.test.ts); здесь — что main.ts зовёт её с признаком «руль у пульта» и как этот признак считается.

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

function codeLines(block: string): string[] {
  return block
    .split("\n")
    .map((line) => line.trim())
    .filter((line) => line.length > 0 && !line.startsWith("//") && !line.startsWith("*") && !line.startsWith("/*"));
}

describe("main.ts: пульт держит руль heartbeat-ом (#6123)", () => {
  it("цикл ввода шлёт heartbeat с признаком «руль у пульта» (или руль держится под цель, #5766, или под стыковку, #6302), и только там", () => {
    const tick = codeLines(bracedBlock(source, /function tickTeleop\(\): void \{/));
    const call = "const hb = fsm.heartbeatCmd(Date.now(), deskHoldsFloor() || goalFloor.holding() || dockFloor.holding());";
    expect(tick).toContain(call);
    const calls = codeLines(source).filter((line) => line.includes("fsm.heartbeatCmd("));
    expect(calls).toEqual([call]);
  });

  it("«руль у пульта» — только пульт, только на экране и только свой руль", () => {
    const body = codeLines(bracedBlock(source, /function deskHoldsFloor\(\): boolean \{/));
    expect(body).toEqual(["return Boolean(opts.desk) && !document.hidden && currentClaim() === \"my\";"]);
  });
});
