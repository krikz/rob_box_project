// Разрыв связи в шлеме: проводка main.ts (issue #5672).
//
// 13.12.2026 после закрытия сеанса сторожем сервера оператор в шлеме увидел замершие лучи, а шлем не вошёл заново.
// В main.ts нашлось три причины, каждая — одной строкой:
//   1) цикл ввода XR назначал следующий кадр последней строкой — исключение в теле останавливало его навсегда;
//   2) команды шли в `Connection.send` напрямую, под флагом `disconnected`, который во время переподключения
//      оставался `false`, — отпускание гриппа или снятие взвода бросало исключение в цикл ввода и в слушателя
//      состояния;
//   3) о разрыве в шлеме ничто не говорило.
//
// main.ts — один bootstrap() на всю страницу, без обвязки для запуска в тесте (см. voice_capture_wiring.test.ts —
// тот же приём): тест читает исходник и проверяет ровно эти три места. Поведение частей покрыто их тестами
// (connection_reconnect, loop_guard, link_status).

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

describe("main.ts: input loops survive an exception in a step", () => {
  it("the XR frame loop schedules the next frame before it runs any step", () => {
    const body = codeLines(bracedBlock(source, /const xrFrame = \([^)]*\): void => \{/));

    expect(body[0]).toBe("if (!xr.isActive()) return;");
    expect(body[1]).toBe("xrRafId = session.requestAnimationFrame(xrFrame);");
    // Каждый шаг — через своего стража: сбой в одном не отменяет остальные.
    const steps = body.slice(2).join(" ");
    expect(steps).toContain("inputGuards.teleop.run(tickTeleop);");
    expect(steps).toContain("inputGuards.navAim.run(pollXrNavAim);");
    expect(steps).toMatch(/inputGuards\.pointer\.run\(\(\) =>\s*bridge\.updatePointer\(/);
    expect(steps).not.toMatch(/(^|[^.\w])tickTeleop\(\)/);
  });

  it("the desktop loop schedules the next frame before it runs any step", () => {
    const body = codeLines(bracedBlock(source, /function teleopLoop\(\): void \{/));

    expect(body[0]).toBe("requestAnimationFrame(teleopLoop);");
    expect(body.join(" ")).toContain("inputGuards.teleop.run(tickTeleop);");
    expect(body.join(" ")).not.toMatch(/(^|[^.\w])tickTeleop\(\)/);
  });
});

describe("main.ts: a command without a link is not sent, and nobody is thrown out", () => {
  it("Connection.send is called in one place only — sendCmd", () => {
    const direct = source
      .split("\n")
      .map((line, index) => ({ line: line.trim(), number: index + 1 }))
      .filter(({ line }) => !line.startsWith("//") && !line.startsWith("*"))
      .filter(({ line }) => /\b(conn|c)!?\.send\(/.test(line));

    expect(direct.map(({ line }) => line)).toEqual(["return conn.send(cmd);"]);
    const sendCmd = bracedBlock(source, /function sendCmd\([^)]*\): boolean \{/);
    expect(sendCmd).toContain("if (!conn || disconnected) return false;");
    expect(sendCmd).toContain("return conn.send(cmd);");
  });

  it("the link is marked lost as soon as the connection starts reconnecting", () => {
    const branch = codeLines(bracedBlock(source, /\} else if \(state === "reconnecting"\) \{/));

    expect(branch[0]).toBe("disconnected = true;");
  });
});

describe("main.ts: the operator in the headset sees that the link is lost", () => {
  it("reconnecting puts the line on the status strip before anything else can fail", () => {
    const branch = codeLines(bracedBlock(source, /\} else if \(state === "reconnecting"\) \{/));

    expect(branch.slice(1, 3)).toEqual(["linkStatus.noteLost(Date.now());", "syncHudAlert();"]);
    // Стик не взведён — толчок в руку здесь; взведённому его даёт снятие взвода.
    expect(branch).toContain('if (!armed) hapticCue("lost");');
  });

  it("every scheduled retry updates the attempt number on the strip", () => {
    const onError = bracedBlock(source, /onError: \(code, message\) => \{/);
    const reconnect = bracedBlock(onError, /if \(code === "RECONNECT"\) \{/);

    expect(reconnect).toContain("linkStatus.noteAttempt(Date.now());");
    expect(reconnect).toContain("syncHudAlert();");
  });

  it("WELCOME replaces the red line with the outage length; a closed connection removes both", () => {
    const connected = codeLines(bracedBlock(source, /if \(state === "connected"\) \{/));
    expect(connected.slice(0, 3)).toEqual([
      "disconnected = false;",
      "linkStatus.noteRestored(Date.now());",
      "syncHudAlert();"
    ]);

    const closed = bracedBlock(source, /\} else if \(state === "closed"\) \{/);
    expect(closed).toContain("linkStatus.reset();");
    const authFailed = bracedBlock(source, /\} else if \(state === "auth_failed"\) \{/);
    expect(authFailed).toContain("linkStatus.reset();");
  });

  it("the link line outranks everything else on the strip while the link is lost", () => {
    const sync = codeLines(bracedBlock(source, /function syncHudAlert\(\): void \{/));

    expect(sync[0]).toBe("const link = linkStatus.alert(Date.now());");
    expect(sync[1]).toBe('if (link !== null && link.level === "error") {');
    expect(sync.indexOf("if (arbiterSilent) {")).toBeGreaterThan(1);
  });

  it("the strip is redrawn on a timer while the line is there, and the timer is cleared on dispose", () => {
    expect(source).toMatch(/const linkTicker = setInterval\(\(\) => \{/);
    const ticker = bracedBlock(source, /const linkTicker = setInterval\(\(\) => \{/);
    expect(ticker).toContain("if (showing || linkAlertShown) syncHudAlert();");
    expect(bracedBlock(source, /dispose\(\)\s*:\s*void\s*\{/)).toContain("clearInterval(linkTicker);");
  });
});
