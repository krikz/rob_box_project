// «ГОЛОВА» словами: источники ходов, пометки ядра себе и причины нарушений — не коды (стенд HIL 19.12.2026, экскурсия
// на ядре 0.7.178: «КОМУ: ЛИЧНОСТЬ / request», «УСЛЫШАЛ: [маршрут по просьбе кончился: …]», «✗ НАРУШЕНИЕ / speech_asked»).

import { describe, expect, it } from "vitest";
import { MindFeed, codeNoteText, type MindEvent, type MindKind } from "../src/state/mind_feed";

let seq = 0;
function ev(kind: MindKind, turn: string, data: Record<string, unknown> = {}, text = ""): MindEvent {
  seq += 1;
  return { seq, agent: "personality", turn, kind, text, t: 1_797_690_000 + seq, data };
}

const REQUEST_NOTE =
  "[маршрут по просьбе кончился: все точки пройдены. Просьба была: «ты сегодня гид. Сейчас в холл войдут двое гостей - " +
  "встреть их, поздоровайся и проведи по этажу». Если чего-то из неё маршрут не сделал (гостей встретил, а по местам не " +
  "провёл; узнал, а доложить не доехал), - остаток одной командой; сделано всё - passed]";

describe("codeNoteText: пометки ядра себе — без скобок и наставлений модели", () => {
  it("продолжение просьбы — итог маршрута и сама просьба", () => {
    expect(codeNoteText("request", REQUEST_NOTE)).toBe(
      "маршрут кончился: все точки пройдены.\nпросьба: «ты сегодня гид. Сейчас в холл войдут двое гостей - встреть их, поздоровайся и проведи по этажу»"
    );
    // Лента режет реплику до 300 знаков: просьба обрывается «…», закрывающей кавычки нет.
    const cut = REQUEST_NOTE.slice(0, 140) + "…";
    expect(codeNoteText("request", cut)).toBe(
      "маршрут кончился: все точки пройдены.\nпросьба: «ты сегодня гид. Сейчас в холл войдут двое гостей - встреть их, поздоровайся…»"
    );
  });

  it("продолжение задания оператора — какое продолжение и итог прошлой части", () => {
    const note =
      "[задание оператора идёт: продолжение 1 из 3. Итог прошлой части: все точки пройдены. Сделай следующую часть " +
      "задания одной командой - маршрут по точкам с поручениями на приезд; задание уже выполнено или его не выполнить - passed]";
    expect(codeNoteText("task", note)).toBe("задание: продолжение 1 из 3\nитог прошлой части: все точки пройдены.");
  });

  it("незнакомый вид пометки и слова человека — как есть; по приезде и «куда ещё» — как раньше", () => {
    expect(codeNoteText("request", "просто фраза")).toBe("просто фраза");
    expect(codeNoteText("voice", "[в скобках, но это человек]")).toBe("[в скобках, но это человек]");
    expect(codeNoteText("stop", "[приехал: холл]")).toBe("приехал: холл");
  });
});

describe("MindFeed: источники и причины словом", () => {
  it("ход продолжения просьбы — «КОМУ: продолжение просьбы», «УСЛЫШАЛ» без скобок", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "c1", { source: "request" }, REQUEST_NOTE), 0);
    const view = feed.view(100);
    expect(view.blocks.addressee.text).toBe("ЛИЧНОСТЬ\nпродолжение просьбы");
    expect(view.blocks.heard.text.startsWith("маршрут кончился: все точки пройдены.\nпросьба: «ты сегодня гид.")).toBe(true);
  });

  it("нарушение команды — словом: «просили рассказать — слов нет»; незнакомое — кодом", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "c2", { source: "voice" }, "расскажи про столовую"), 0);
    feed.apply(ev("command", "c2", { valid: false, reason: "speech_asked", provider: "deepseek" }), 100);
    expect(feed.view(200).blocks.decided.text).toBe("✗ НАРУШЕНИЕ\nпросили рассказать — слов нет\nмодель: deepseek");
    feed.apply(ev("command", "c2", { valid: false, reason: "sing_route", provider: "deepseek" }), 300);
    expect(feed.view(400).blocks.decided.text).toBe("✗ НАРУШЕНИЕ\nsing_route\nмодель: deepseek");
  });

  it("ответ на вопрос робота и задание оператора — словом в «КОМУ»", () => {
    const feed = new MindFeed();
    feed.apply(ev("user", "c3", { source: "ask_reply" }, "Пётр Сергеевич"), 0);
    expect(feed.view(100).blocks.addressee.text).toBe("ЛИЧНОСТЬ\nответ на вопрос");
    feed.apply(ev("user", "c4", { source: "operator" }, "объедь точки"), 200);
    expect(feed.view(300).blocks.addressee.text).toBe("ЛИЧНОСТЬ\nзадание оператора");
  });
});
