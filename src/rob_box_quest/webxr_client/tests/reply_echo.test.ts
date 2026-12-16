// Голос повторяет ответ ТАРС — консоль печатает его один раз (#3296, сеанс 16.12).

import { describe, expect, it } from "vitest";
import { ReplyEcho, echoKey } from "../src/state/reply_echo";

describe("echoKey", () => {
  it("без ударений, разметки, регистра и лишних пробелов", () => {
    expect(echoKey("  Четы\u0301рнадцать **тридцать**\n шесть ")).toBe("четырнадцать тридцать шесть");
  });

  it("й и ё остаются буквами", () => {
    expect(echoKey("Мой ёж")).toBe("мой ёж");
  });
});

describe("ReplyEcho", () => {
  it("без ответа поток печатается", () => {
    const echo = new ReplyEcho();
    expect(echo.swallow("Привет")).toBe(false);
  });

  it("поток кусками повторяет ответ — не печатается ни один кусок", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Понял, мы не одни — снова по имени.");
    expect(echo.swallow("Понял, мы не од")).toBe(true);
    expect(echo.swallow("ни — снова ")).toBe(true);
    expect(echo.swallow("по имени.")).toBe(true);
    // Ответ сказан целиком — дальше снова печатаем.
    expect(echo.swallow("Ещё что-то")).toBe(false);
  });

  it("вслух сказано иначе — с расхождения поток печатается, ответ забыт", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Заряд восемьдесят процентов. Карта загружена, до кухни двенадцать метров.");
    expect(echo.swallow("Заряд восемьдесят процентов.")).toBe(true);
    expect(echo.swallow("Поехали?")).toBe(false);
    expect(echo.swallow("Карта загружена")).toBe(false);
  });

  it("reset: после фразы оператора прежний ответ не глотает поток", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Да.");
    echo.reset();
    expect(echo.swallow("Да.")).toBe(false);
  });
});
