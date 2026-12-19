// Меню выбора голоса: проводка события voice_list в main.ts (issue #5831).
//
// Когда списка голосов нет не из-за провайдера, консоль называет причину (`voice_list.error`). main.ts обязан донести её
// до состояния меню — иначе оно напишет «провайдер не отдаёт список», хотя список не прислал робот. И пустое имя голоса
// («консоль не знает») не должно стирать голос, уже показанный на пульте «ГОЛОС». Что состояние делает с причиной —
// в tts_picker_state.test.ts; здесь — что main.ts её туда передаёт. Приём тот же, что в
// main_voice_style_wiring.test.ts: main.ts — один bootstrap() без обвязки для запуска, тест читает исходник.

import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const source = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");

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

function flat(block: string): string {
  return block
    .split("\n")
    .map((line) => line.trim())
    .filter((line) => line.length > 0 && !line.startsWith("//"))
    .join(" ");
}

describe("main.ts: событие voice_list", () => {
  const event = flat(bracedBlock(source, /case "voice_list": \{/));

  it("причина, по которой списка нет, уходит в состояние меню; пустая строка — не причина", () => {
    expect(event).toContain("error?: string");
    expect(event).toContain('error: typeof e.error === "string" && e.error ? e.error : null');
    expect(event).toContain('dispatchTts({ kind: "voice_list",');
  });

  it("пустое имя голоса не стирает подпись на пульте «ГОЛОС» и в менеджере режимов", () => {
    // На пульте — имя голоса словами оператора (#5837): display_name из пришедшего списка, без списка — id.
    expect(event).toContain(
      'if (typeof e.active_voice === "string" && e.active_voice !== "") { ' +
        "modeManager.setCurrentVoice(e.active_voice); " +
        "bridge.voicePipeline.setCurrentVoice(voiceName(ttsState.voices, e.active_voice)); }"
    );
  });

  it("список, провайдер и голос передаются как пришли — main.ts их не придумывает", () => {
    expect(event).toContain("voices: Array.isArray(e.voices) ? e.voices : [],");
    expect(event).toContain("activeVoice: e.active_voice ?? null,");
    expect(event).toContain("activeProvider: e.active_provider ?? null,");
  });
});
