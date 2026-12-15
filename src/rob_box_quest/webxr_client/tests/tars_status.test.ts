import { describe, expect, it } from "vitest";
import { parseTarsStatus } from "../src/state/tars_status";
import { buildInfoRows, INFO_DASH } from "../src/state/tars1_layout";

describe("parseTarsStatus (#3253 Ш3)", () => {
  it("берёт tts/topic/nearby, остальное игнорирует", () => {
    const f = parseTarsStatus({
      type: "tars_status",
      tts: "minimax · voice1",
      topic: "DJ · рок",
      nearby: "Борис",
      ts_ms: 1,
      secret: "x"
    });
    expect(f).toEqual({ tts: "minimax · voice1", topic: "DJ · рок", nearby: "Борис" });
  });

  it("берёт llm и wake, если сервер их прислал", () => {
    const f = parseTarsStatus({
      type: "tars_status",
      llm: "minimax · MiniMax-M2",
      wake: "робот, робокс",
      ts_ms: 2
    });
    expect(f).toEqual({ llm: "minimax · MiniMax-M2", wake: "робот, робокс" });
    const rows = buildInfoRows({ ...f });
    const m = new Map([...rows.service, ...rows.context].map((x) => [x.label, x.value]));
    expect(m.get("модель")).toBe("minimax · MiniMax-M2");
    expect(m.get("зовут")).toBe("робот, робокс");
  });

  it("не tars_status и мусор → null", () => {
    expect(parseTarsStatus({ type: "tars1_text" })).toBeNull();
    expect(parseTarsStatus(null)).toBeNull();
    expect(parseTarsStatus("x")).toBeNull();
  });

  it("пустые и не-строки отбрасываются", () => {
    expect(parseTarsStatus({ type: "tars_status", tts: "  ", topic: 5, nearby: null })).toEqual({});
  });

  it("отсутствующие поля в панели — прочерк, в том числе llm и wake без источника", () => {
    const f = parseTarsStatus({ type: "tars_status", tts: "yandex" });
    const rows = buildInfoRows({ ...f });
    const m = new Map([...rows.service, ...rows.context].map((x) => [x.label, x.value]));
    expect(m.get("синтез")).toBe("yandex");
    for (const k of ["модель", "зовут", "тема", "рядом"]) expect(m.get(k)).toBe(INFO_DASH);
  });

  it("новый статус заменяет старый целиком: пропавшее поле снова прочерк", () => {
    const a = parseTarsStatus({ type: "tars_status", nearby: "Борис" });
    const b = parseTarsStatus({ type: "tars_status", tts: "yandex" });
    expect(a).toEqual({ nearby: "Борис" });
    expect(b).toEqual({ tts: "yandex" });
  });
});
