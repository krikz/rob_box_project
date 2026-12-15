// Пульт «ГОЛОС»: проводка выбора стиля и языка в main.ts (issue #5680).
//
// Раньше клик по языку включал LLM с последним выбранным стилем, а «Без стиля» выключал LLM целиком — перевода без
// стиля не было. Логика выбора теперь в state/voice_style.ts (покрыта voice_style.test.ts); здесь — что main.ts
// действительно ведёт через неё все четыре клика, обе команды роботу и оба ответа сервера. Приём тот же, что в
// voice_capture_wiring.test.ts: main.ts — один bootstrap() без обвязки для запуска, тест читает исходник.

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

describe("main.ts: style, language, «Без стиля» and the LLM switch are one choice", () => {
  const clicks = flat(bracedBlock(source, /onPipelineAction: \(action\) => \{/));

  it("each of the four clicks goes through the style reducer", () => {
    expect(clicks).toContain('case "llm": applyVoiceStyle({ kind: "llm_toggle" }); return;');
    expect(clicks).toContain('case "style_off": applyVoiceStyle({ kind: "style_off" }); return;');
    expect(clicks).toContain('case "preset": applyVoiceStyle({ kind: "style", preset: action.preset }); return;');
    expect(clicks).toContain('case "lang": applyVoiceStyle({ kind: "lang", language: action.language }); return;');
  });

  it("without a link the choice does not change — it could not be told to the robot", () => {
    expect(clicks.startsWith("if (!conn || disconnected) { showVoiceStyle(); return; }")).toBe(true);
  });

  it("nothing in main.ts decides about the translation preset or switches the LLM on by itself", () => {
    expect(source).not.toContain("ensureLlmFormalize");
    expect(source).not.toMatch(/["']translate["']/);
  });
});

describe("main.ts: what the robot is told", () => {
  it("voice_pipeline carries the fields that follow from the choice", () => {
    const send = flat(bracedBlock(source, /function sendVoicePipeline\(\): void \{/));

    expect(send).toContain("const fields = voicePipelineFields(voiceStyle, voiceStyleDefaults);");
    expect(send).toContain("llmOn: fields.llmOn, preset: fields.preset, language: fields.language");
    expect(send).toContain("if (sendCmd(cmd)) voicePipelineAwaiting += 1;");
  });

  it("a click sends voice_mode only when the mode changed, and always the pipeline", () => {
    const apply = flat(bracedBlock(source, /function applyVoiceStyle\(action: VoiceStyleAction\): void \{/));

    expect(apply).toContain("voiceStyle = voiceStyleReducer(voiceStyle, action, voiceStyleDefaults);");
    expect(apply).toContain('if (modeNow !== modeBefore) sendCmd({ cmd: "voice_mode", ts_ms: Date.now(), mode: modeNow });');
    expect(apply.endsWith("sendVoicePipeline();")).toBe(true);
    // LLM работает по распознанному тексту: включённая ступень включает и STT.
    expect(apply).toContain("if (voiceStyle.llmOn && pipelineSttOn !== true) {");
  });

  it("the panel shows the choice and whether it is applied", () => {
    const show = flat(bracedBlock(source, /function showVoiceStyle\(\): void \{/));

    expect(show).toContain("bridge.voicePipeline.setCurrentPreset(voiceStyle.style);");
    expect(show).toContain("bridge.voicePipeline.setCurrentLanguage(voiceStyle.language);");
    expect(show).toContain("bridge.voicePipeline.setLlmOn(voiceStyle.llmOn);");
    expect(show).toContain("styleApplied: voiceStyle.llmOn || voiceStyle.style === null,");
    expect(show).toContain("languageApplied: voiceStyle.llmOn || voiceStyle.language === voiceStyleDefaults.language");
    expect(source).toMatch(/bridge\.initLayout\(\);\s*(\/\/[^\n]*\n\s*)*showVoiceStyle\(\);/);
  });
});

describe("main.ts: what the server answers", () => {
  it("the ack is applied when it answers the last command, and becomes the state to roll back to", () => {
    const ack = flat(bracedBlock(source, /if \(type === "voice_pipeline_ack"\) \{/));

    expect(ack.startsWith("voicePipelineAwaiting = Math.max(0, voicePipelineAwaiting - 1); if (voicePipelineAwaiting > 0) return;")).toBe(true);
    expect(ack).toContain("voiceStyle = voiceStyleFromAck(");
    expect(ack).toContain("ackedVoiceStyle = voiceStyle; showVoiceStyle(); return;");
  });

  it("a refusal returns the panel to the last confirmed choice", () => {
    const nack = flat(bracedBlock(source, /if \(type === "voice_pipeline_nack"\) \{/));

    expect(nack).toContain("voiceStyle = ackedVoiceStyle; showVoiceStyle();");
  });

  it("voice_mode_ack moves only the LLM switch; an unknown mode does not touch the choice", () => {
    const mode = flat(bracedBlock(source, /function applyVoiceModeToPipeline\(mode: string \| undefined\): void \{/));

    expect(mode).toContain('voiceStyle = voiceStyleReducer(voiceStyle, { kind: "llm_ack", on: llmOn }, voiceStyleDefaults);');
    expect(mode).toContain("if (llmOn === null) { pipelineLlmOn = null; bridge.voicePipeline.setLlmOn(null); return; }");
  });

  it("answers of the previous session are not awaited after the link is lost", () => {
    const reconnecting = flat(bracedBlock(source, /\} else if \(state === "reconnecting"\) \{/));

    expect(reconnecting).toContain("voicePipelineAwaiting = 0;");
  });
});
