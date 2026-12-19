// Пульт «РЕЖИМЫ» убран (issue #5844): проводка main.ts.
//
// На пульте были кнопки режима аватара, «Взять / Отдать руль», «Взять / Отдать голос» и тумблер «Диалог робота».
// Владелец 15.12.2026 не понял, зачем он. Руль берётся взводом стика, рация работает без захвата голоса,
// тумблер диалога не работал (уходил `off` → `respeaker`). Пульт убран целиком, ничего не перенесено.
//
// main.ts — один bootstrap() на всю страницу (тот же приём, что в main_service_missing_wiring.test.ts): тест читает
// исходник и проверяет, что страница пульт не строит и команд с него не шлёт, а отказ супервизора на заявку руля по
// стику, который раньше рисовал баннер пульта, не теряется — он идёт тостом.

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

const code = codeLines(source).join("\n");

describe("main.ts без пульта «РЕЖИМЫ» (#5844)", () => {
  it("страница пульт не строит и ничем его не кормит", () => {
    expect(code).not.toMatch(/supervisor_panel/);
    expect(code).not.toMatch(/onSupervisorAction|setSelfClientId|supervisorActionToCmd|voiceOffCached/);
  });

  it("команд режима и захвата голоса нет; заявка и отпускание — только руля, по стику", () => {
    expect(code).not.toMatch(/avatar_set_mode|supervisor_set_mode|supervisor_acquire_floor|supervisor_release_floor/);
    const floorCommands = codeLines(source).filter((line) => /cmd: "avatar_(acquire|release)_floor"/.test(line));
    expect(floorCommands.length).toBeGreaterThan(0);
    for (const line of floorCommands) expect(line, line).toMatch(/kind: "teleop"/);
  });

  it("отказ супервизора (avatar_state_nack) — тост с причиной, а не тишина", () => {
    const nack = codeLines(bracedBlock(source, /if \(t === "avatar_state_nack"\) \{/));
    expect(nack.some((line) => line.startsWith("toast.show(reason"))).toBe(true);
    expect(nack[nack.length - 1]).toBe("return;");
  });

  it("клавиша M ничего не открывает", () => {
    expect(code).not.toMatch(/KeyM|key === "m"|key === "M"/);
  });
});
