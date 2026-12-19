// Голос повторяет ответ ТАРС — консоль печатает его один раз (#3296, сеанс 16.12).

import { describe, expect, it } from "vitest";
import { ReplyEcho, echoKey } from "../src/state/reply_echo";

describe("echoKey", () => {
  it("без ударений, разметки, маркеров списка, регистра и лишних пробелов", () => {
    expect(echoKey("  Четы\u0301рнадцать **тридцать**\n шесть ")).toBe("четырнадцать тридцать шесть");
    expect(echoKey("• первый\n- второй")).toBe("первый второй");
  });

  it("й и ё остаются буквами", () => {
    expect(echoKey("Мой ёж")).toBe("мой ёж");
  });
});

describe("ReplyEcho", () => {
  it("без ответа поток печатается как есть", () => {
    const echo = new ReplyEcho();
    expect(echo.feed("Привет")).toBe("Привет");
  });

  it("поток кусками повторяет ответ целиком — не печатается ничего", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Понял, мы не одни — снова по имени.");
    expect(echo.feed("Понял, мы не од")).toBe("");
    expect(echo.feed("ни — снова ")).toBe("");
    expect(echo.feed("по имени.")).toBe("");
    expect(echo.finish()).toBe("");
    // Ответ сказан — дальше поток снова печатается.
    expect(echo.feed("Ещё что-то")).toBe("Ещё что-то");
  });

  it("конечная точка и маркеры списка не мешают совпадению", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Понял.");
    expect(echo.feed("понял")).toBe("");
    expect(echo.finish()).toBe("");
    echo.noteReply("• первый\n• второй");
    expect(echo.feed("Первый второй")).toBe("");
    expect(echo.finish()).toBe("");
  });

  it("поток разошёлся с ответом — печатается придержанное и всё дальше", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Заряд восемьдесят процентов. Карта загружена, до кухни двенадцать метров.");
    expect(echo.feed("Заряд восемьдесят процентов. ")).toBe("");
    expect(echo.feed("Поехали?")).toBe("Заряд восемьдесят процентов. Поехали?");
    expect(echo.feed(" Жду.")).toBe(" Жду.");
  });

  it("голос сказал только начало ответа — на finish это начало печатается", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Заряд восемьдесят процентов. Карта загружена.");
    expect(echo.feed("Заряд восемьдесят процентов.")).toBe("");
    expect(echo.finish()).toBe("Заряд восемьдесят процентов.");
    expect(echo.finish()).toBe("");
  });

  it("finish до начала голоса ответ не забывает", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Да.");
    expect(echo.finish()).toBe("");
    expect(echo.feed("Да.")).toBe("");
  });

  it("reset: после фразы оператора прежний ответ не глотает поток", () => {
    const echo = new ReplyEcho();
    echo.noteReply("Да.");
    echo.reset();
    expect(echo.feed("Да.")).toBe("Да.");
  });
});
