// Строка о связи на полосе статуса мостика (issue #5672): что оператор видит в шлеме, когда связи нет.

import { describe, expect, it } from "vitest";
import {
  LINK_RESTORED_NOTE_MS,
  createLinkStatus,
  linkLostText,
  linkRestoredText,
  outageSeconds
} from "../src/state/link_status";

/** Сколько знаков помещается в строку тревоги полосы статуса (тот же расчёт, что в supervisor_state.test.ts). */
const HUD_ALERT_CHARS = Math.floor((1536 - 40) / 21.6);

it("переход между комнатами не выдаёт тревогу, следующий обрыв показывает сразу", () => {
  let switching = true;
  const status = createLinkStatus(() => switching);
  status.noteLost(100);
  status.noteAttempt(200);
  expect(status.alert(250)).toBeNull();
  switching = false;
  status.noteRestored(1000);
  expect(status.alert(1100)).toBeNull();
  status.noteLost(1500);
  expect(status.alert(1501)?.level).toBe("error");
});

describe("link status: texts", () => {
  it("says there is no link, that the console is trying again, for how long and which attempt", () => {
    expect(linkLostText(7400, 3)).toBe("Нет связи с консолью — вхожу заново: 7 с, попытка 3");
  });

  it("the first second reads as attempt 1 even before the first retry is scheduled", () => {
    expect(linkLostText(0, 0)).toBe("Нет связи с консолью — вхожу заново: 0 с, попытка 1");
  });

  it("fits the status strip even after an hour of trying", () => {
    expect(linkLostText(3_600_000, 130).length).toBeLessThanOrEqual(HUD_ALERT_CHARS);
    expect(linkRestoredText(3_600_000).length).toBeLessThanOrEqual(HUD_ALERT_CHARS);
  });

  it("formats the outage with a decimal comma under ten seconds and whole seconds above", () => {
    expect(outageSeconds(1270)).toBe("1,3");
    expect(outageSeconds(9940)).toBe("9,9");
    expect(outageSeconds(12_600)).toBe("13");
    expect(linkRestoredText(1270)).toBe("Связь вернулась — разрыв длился 1,3 с");
  });
});

describe("link status: what the strip shows", () => {
  it("shows nothing before any outage, including after the first WELCOME", () => {
    const link = createLinkStatus();
    expect(link.alert(0)).toBeNull();

    link.noteRestored(500);

    expect(link.alert(600)).toBeNull();
  });

  it("an outage is a red line that counts seconds and attempts", () => {
    const link = createLinkStatus();

    // Порядок как у Connection: сначала назначена попытка, потом смена состояния.
    link.noteAttempt(10_000);
    link.noteLost(10_000);

    expect(link.alert(10_000)).toEqual({
      text: "Нет связи с консолью — вхожу заново: 0 с, попытка 1",
      level: "error"
    });
    link.noteAttempt(11_800);
    expect(link.alert(13_200)).toEqual({
      text: "Нет связи с консолью — вхожу заново: 3 с, попытка 2",
      level: "error"
    });
  });

  it("the outage clock starts at the first sign of it and is not moved by later ones", () => {
    const link = createLinkStatus();
    link.noteLost(10_000);

    link.noteLost(14_000);
    link.noteAttempt(15_000);

    expect(link.alert(16_000)?.text).toBe("Нет связи с консолью — вхожу заново: 6 с, попытка 1");
  });

  it("after the link is back: a yellow line with the outage length, gone after a few seconds", () => {
    const link = createLinkStatus();
    link.noteAttempt(10_000);
    link.noteLost(10_000);

    link.noteRestored(11_270);

    expect(link.alert(11_300)).toEqual({ text: "Связь вернулась — разрыв длился 1,3 с", level: "warn" });
    expect(link.alert(11_270 + LINK_RESTORED_NOTE_MS - 1)?.level).toBe("warn");
    expect(link.alert(11_270 + LINK_RESTORED_NOTE_MS)).toBeNull();
  });

  it("a second outage starts its own count of seconds and attempts", () => {
    const link = createLinkStatus();
    link.noteAttempt(10_000);
    link.noteAttempt(12_000);
    link.noteRestored(13_000);

    link.noteAttempt(60_000);

    expect(link.alert(61_500)).toEqual({
      text: "Нет связи с консолью — вхожу заново: 1 с, попытка 1",
      level: "error"
    });
  });

  it("reset (connection closed for good, wrong PIN) removes both lines", () => {
    const link = createLinkStatus();
    link.noteAttempt(10_000);

    link.reset();

    expect(link.alert(10_500)).toBeNull();
    link.noteAttempt(20_000);
    link.noteRestored(21_000);
    link.reset();
    expect(link.alert(21_100)).toBeNull();
  });
});
