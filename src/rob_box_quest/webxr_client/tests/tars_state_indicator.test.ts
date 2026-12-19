import { describe, it, expect } from "vitest";
import {
  formatTarsStatePresentation,
  normalizeTarsStage,
  parseTarsStateEvent,
  tarsIdleNote
} from "../src/ui/tars_state_indicator";

describe("tars_state_indicator — парсинг и маппинг", () => {
  it("валидный payload парсится в TarsStateEvent", () => {
    const event = parseTarsStateEvent({
      type: "tars_state",
      stage: "accepted",
      request_id: "req-1",
      text: "ТАРС, ты здесь",
      ts_ms: 1234567
    });
    expect(event).toEqual({
      stage: "accepted",
      requestId: "req-1",
      text: "ТАРС, ты здесь",
      tsMs: 1234567
    });
  });

  it("payload без type=tars_state → null", () => {
    expect(parseTarsStateEvent({ type: "operator_tts_audio" })).toBeNull();
    expect(parseTarsStateEvent({})).toBeNull();
    expect(parseTarsStateEvent(null)).toBeNull();
    expect(parseTarsStateEvent("строка")).toBeNull();
  });

  it("неизвестный stage нормализуется в idle", () => {
    expect(normalizeTarsStage("garbage")).toBe("idle");
    expect(normalizeTarsStage(null)).toBe("idle");
    expect(normalizeTarsStage(123)).toBe("idle");
  });

  it("presentation: accepted — голубой ACCEPTED", () => {
    expect(formatTarsStatePresentation("accepted")).toMatchObject({
      label: "ACCEPTED",
      color: "#3b8eea",
      ariaText: "ТАРС: команда принята"
    });
  });

  it("presentation: speaking — зелёный SPEAKING", () => {
    expect(formatTarsStatePresentation("speaking")).toMatchObject({
      label: "SPEAKING",
      color: "#2ec27e"
    });
  });

  it("presentation: thinking — оранжевый THINKING", () => {
    expect(formatTarsStatePresentation("thinking")).toMatchObject({
      label: "THINKING",
      color: "#f5a623"
    });
  });

  it("presentation: idle — серый IDLE", () => {
    expect(formatTarsStatePresentation("idle")).toMatchObject({
      label: "IDLE",
      color: "#8b98a5"
    });
  });
});

describe("tars_state idle: почему закончен ход (16.12, ход ТАРС без слов)", () => {
  it("reason читается из события; пустой и не строка — поля нет", () => {
    expect(
      parseTarsStateEvent({ type: "tars_state", stage: "idle", request_id: "r", reason: "no_speech", ts_ms: 5 })
    ).toEqual({ stage: "idle", requestId: "r", text: undefined, reason: "no_speech", tsMs: 5 });
    expect(parseTarsStateEvent({ type: "tars_state", stage: "idle", reason: "" })).not.toHaveProperty("reason");
    expect(parseTarsStateEvent({ type: "tars_state", stage: "idle", reason: 3 })).not.toHaveProperty("reason");
  });

  it("ход без реплики в шлем — строка на ТАРС 1; обычный конец и другие стадии — нет", () => {
    expect(tarsIdleNote({ stage: "idle", reason: "no_speech", tsMs: 0 })).toBe("ТАРС не ответил словами");
    expect(tarsIdleNote({ stage: "idle", reason: "done", tsMs: 0 })).toBeNull();
    expect(tarsIdleNote({ stage: "idle", tsMs: 0 })).toBeNull();
    expect(tarsIdleNote({ stage: "thinking", reason: "no_speech", tsMs: 0 })).toBeNull();
  });
});
