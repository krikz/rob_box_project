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

    // Связь, отпущенная в ожидании (#6221), — не разрыв: строки и толчка нет (main_standby_park_wiring.test.ts).
    expect(branch.slice(1, 3)).toEqual(["if (!parked) linkStatus.noteLost(Date.now());", "syncHudAlert();"]);
    // Стик не взведён — толчок в руку здесь; взведённому его даёт снятие взвода.
    expect(branch).toContain('if (!armed && !parked) hapticCue("lost");');
  });

  it("reconnecting and closed blank what the console said about the robot (issue #5768)", () => {
    // «РОБОТ НА СВЯЗИ» приходит от консоли раз в секунду. Консоли не слышно — ячейка обязана стать прочерком,
    // иначе под плашкой «нет связи с консолью» в первом ряду стояло бы последнее «на связи».
    for (const state of ["reconnecting", "closed"]) {
      const branch = codeLines(bracedBlock(source, new RegExp(`\\} else if \\(state === "${state}"\\) \\{`)));
      const rtt = branch.indexOf("bridge.statusHud.setRtt(null);");
      expect(rtt, state).toBeGreaterThan(-1);
      expect(branch[rtt + 1], state).toBe("noteRobotStatus(null);");
    }
    // Статус идёт в таблицу через noteRobotStatus (#5817) — первой же строкой и без условий.
    const note = codeLines(bracedBlock(source, /function noteRobotStatus\([^)]*\): void \{/));
    expect(note[0]).toBe("bridge.setRobotStatus(status);");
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

describe("main.ts: the page journal reaches the server (issue #5672, part 2)", () => {
  it("every connection state goes into the journal, with what the connection said about it", () => {
    const listener = codeLines(bracedBlock(source, /onStateChange: \(state, info\) => \{/));

    expect(listener[0]).toBe("journal.note(info ? `связь: ${state} — ${info}` : `связь: ${state}`);");
  });

  it("WELCOME names the session in the journal and sends the backlog at once", () => {
    const welcome = codeLines(bracedBlock(source, /onWelcome: \([^)]*\) => \{/));

    expect(welcome.slice(0, 3)).toEqual([
      "welcomesTotal += 1;",
      "journal.note(`сеанс: ${sessionId.slice(0, 8)}`);",
      "flushJournal();"
    ]);
  });

  it("the backlog is also sent with every ten-second report", () => {
    const ticker = bracedBlock(source, /const reportTicker = setInterval\(\(\) => \{/);

    expect(ticker).toContain("flushJournal();");
    expect(ticker).toContain("errorsTotal: () => clientErrorsTotal");
    expect(ticker).toContain("reconnects: () => Math.max(0, welcomesTotal - 1)");
  });

  it("a batch is confirmed only when it went into the socket", () => {
    const flush = codeLines(bracedBlock(source, /function flushJournal\(\): void \{/)).join(" ");

    expect(flush).toMatch(
      /if \(!sendCmd\(\{ cmd: "client_journal", ts_ms: Date\.now\(\), entries: batch\.lines \}\)\) return; journal\.confirm\(batch\.through\);/
    );
  });

  it("uncaught page errors, rejected promises and page hide are journaled", () => {
    expect(source).toContain('window.addEventListener("error", onWindowError);');
    expect(source).toContain('window.addEventListener("unhandledrejection", onUnhandledRejection);');
    expect(source).toContain('window.addEventListener("pagehide", onPageHide);');
    const pageHide = bracedBlock(source, /const onPageHide = \(\): void => \{/);
    expect(pageHide).toContain("journal.flush();");
  });

  it("input-loop faults are counted and journaled, the XR session reports its start, end and visibility", () => {
    const options = bracedBlock(source, /const guardOptions = \{/);
    expect(options).toContain("clientErrorsTotal += 1;");
    expect(options).toContain('journal.note(line.replace("[quest] ", ""));');
    for (const name of ["teleop", "navAim", "pointer"]) {
      expect(source).toMatch(new RegExp(`${name}: createLoopGuard\\("[^"]+", guardOptions\\)`));
    }
    expect(source).toContain('journal.note("XR: сеанс начат");');
    expect(source).toContain('journal.note("XR: сеанс закончен");');
    expect(source).toContain("journal.note(`XR: видимость ${session.visibilityState}`)");
  });

  it("a server that does not know client_journal is not asked again", () => {
    const onError = bracedBlock(source, /onError: \(code, message\) => \{/);
    const unknown = bracedBlock(onError, /if \(code === "UNKNOWN_COMMAND" && message\.includes\("client_journal"\)\) \{/);

    expect(unknown).toContain("journalAccepted = false;");
    expect(bracedBlock(source, /function flushJournal\(\): void \{/)).toContain("if (!journalAccepted) return;");
  });
});

describe("main.ts: оператор не смотрит — потоки сняты (issue #5718)", () => {
  it("признаки берутся из сеанса XR, вкладки и простоя плоской страницы (#6221); сверка — по событию и раз в секунду", () => {
    const sync = bracedBlock(source, /const syncPresence = \(\): void => \{/);
    expect(sync).toContain('documentHidden: document.visibilityState === "hidden"');
    expect(sync).toContain("xr: xrVisibility");
    expect(sync).toContain("flatIdle: !opts.desk && flatActivity.update(");
    expect(sync).toContain("if (standby === subs.isStandby()) return;");
    expect(sync).toContain("subs.setStandby(standby);");
    // Строка ожидания называет причину (standbyNote, viewer_presence.test.ts).
    expect(sync).toMatch(/journal\.note\(standby \? standbyNote\(signals\) : "оператор вернулся[^"]+"\)/);

    expect(source).toContain('document.addEventListener("visibilitychange", syncPresence);');
    expect(source).toContain('document.removeEventListener("visibilitychange", syncPresence);');
    expect(bracedBlock(source, /const subsTicker = setInterval\(\(\) => \{/)).toContain("syncPresence();");
  });

  it("сеанс XR сообщает видимость при старте, при смене и при конце", () => {
    const enterVr = bracedBlock(source, /async function enterVr\(\): Promise<void> \{/);
    expect(enterVr.match(/syncPresence\(\);/g)).toHaveLength(3);
    expect(enterVr.match(/xrVisibility = \(session\.visibilityState as XrVisibility\) \?\? "visible";/g)).toHaveLength(2);
    expect(bracedBlock(enterVr, /session\.addEventListener\("end", \(\) => \{/)).toContain("xrVisibility = null;");
  });
});
