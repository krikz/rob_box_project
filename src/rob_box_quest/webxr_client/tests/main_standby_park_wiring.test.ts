// Шлем в ожидании отпускает связь с консолью: проводка main.ts (issue #6221). Плоская страница, которую давно не
// трогали, — тоже ожидание: браузер Quest не прячет её, когда шлем засыпает (правило — viewer_presence.test.ts).
//
// main.ts — один bootstrap() без обвязки для запуска в тесте (приём main_stale_reload_wiring.test.ts): тест читает
// исходник. Само правило — connection_park.test.ts (Connection.park/resume, StandbyParking), сверка сборки без
// WELCOME — stale_reload.test.ts.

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

describe("main.ts: когда страница отпускает связь", () => {
  it("по тику: ожидание (не пульт) и стик не взведён — park", () => {
    expect(codeLines(bracedBlock(source, /const syncParking = \(\): void => \{/))).toEqual([
      'if (parking.update({ standby: !opts.desk && subs.isStandby(), armed }, Date.now())) conn?.park("оператор не смотрит");'
    ]);
  });

  it("оператор вернулся — сначала resume отпущенной связи, иначе попытка без паузы (#6086)", () => {
    const presence = codeLines(bracedBlock(source, /const syncPresence = \(\): void => \{/));

    expect(presence.at(-1)).toBe('if (!standby && !conn?.resume("оператор вернулся")) conn?.retryNow("оператор вернулся");');
  });
});

describe("main.ts: отпущенная связь — не разрыв", () => {
  const reconnecting = codeLines(bracedBlock(source, /\} else if \(state === "reconnecting"\) \{/));

  it("руль и потоки снимаются, как при разрыве; строки «нет связи», толчка и оверлея нет", () => {
    const listener = codeLines(bracedBlock(source, /onStateChange: \(state, info\) => \{/));
    expect(listener[1]).toBe("const parked = info === PARKED_INFO;");
    expect(reconnecting).toContain("if (!parked) linkStatus.noteLost(Date.now());");
    expect(reconnecting).toContain('if (!armed && !parked) hapticCue("lost");');
    expect(reconnecting).toContain("if (!parked) watchdog.markDisconnected();");
    expect(reconnecting).toContain('else if (parked) setStatus("STANDBY", "connecting");');
    expect(reconnecting).toContain("subs.detach();");
    expect(reconnecting).toContain("disconnected = true;");
  });

  it("PARKED и RESUME — строка журнала, а не «ошибка сервера» и не номер попытки", () => {
    const onError = codeLines(bracedBlock(source, /onError: \(code, message\) => \{/));
    const at = onError.indexOf('if (code === "PARKED" || code === "RESUME") {');

    expect(at).toBeGreaterThanOrEqual(0);
    expect(onError.slice(at + 1, at + 3)).toEqual(["journal.note(message);", "return;"]);
    expect(at).toBeLessThan(onError.indexOf('if (code === "RECONNECT") {'));
  });
});

describe("main.ts: плоскую страницу давно не трогали — тоже ожидание (#6221)", () => {
  const presence = codeLines(bracedBlock(source, /const syncPresence = \(\): void => \{/));

  it("простой плоской страницы — признак присутствия; у пульта его нет; сцена XR и взвод стика — оператор здесь", () => {
    expect(presence).toContain("flatIdle: !opts.desk && flatActivity.update({ xr: xrVisibility, armed }, nowMs)");
    expect(presence).toContain("const standby = presence.update(signals, nowMs);");
  });

  it("строка журнала называет причину ожидания", () => {
    expect(presence).toContain('journal.note(standby ? standbyNote(signals) : "оператор вернулся — потоки возвращены");');
  });

  it("указка и клавиши: касание, а в ожидании — сверка сразу; слушатели снимаются вместе со страницей", () => {
    expect(codeLines(bracedBlock(source, /const onOperatorInput = \(\): void => \{/))).toEqual([
      "flatActivity.touch(Date.now());",
      "if (subs.isStandby()) syncPresence();"
    ]);
    const code = source.split("\n").map((line) => line.trim());
    expect(code).toContain(
      "for (const type of OPERATOR_INPUT_EVENTS) window.addEventListener(type, onOperatorInput, { capture: true, passive: true });"
    );
    expect(code).toContain(
      "for (const type of OPERATOR_INPUT_EVENTS) window.removeEventListener(type, onOperatorInput, { capture: true });"
    );
  });
});
