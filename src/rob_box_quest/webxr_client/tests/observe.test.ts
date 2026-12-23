// Панель «НАБЛЮДЕНИЕ» (#6158): разбор событий консоли, слова экрана, панель крыла, пульт, симулятор и проводка main.ts.

import { beforeAll, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import {
  OBSERVE_KEEP,
  addObserveResult,
  observeAnswerWords,
  observeDetails,
  observeReasonWords,
  parseObserveMosaic,
  parseObserveResult,
  parseObserveSnapshot,
  type ObserveResult
} from "../src/state/observe";
import { createObservePanel, observeHistoryLine } from "../src/scene/observe_panel";
import { createFacesPanel } from "../src/scene/faces_panel";
import { SIM_OBSERVE_AT_S, SIM_OBSERVE_EVERY_CYCLES, SimObserve, simObservationId } from "../src/dev/sim_observe";
import { SIM_MIND_CYCLE_S } from "../src/dev/sim_mind";
import { createDesk } from "../src/desk";

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function () {
    const store: Record<string | symbol, unknown> = {};
    const noop = (): void => {};
    return new Proxy(store, {
      get(target, prop) {
        if (prop in target) return target[prop];
        if (prop === "measureText") return (value: string) => ({ width: String(value).length * 12 });
        return noop;
      },
      set(target, prop, value) {
        target[prop] = value;
        return true;
      }
    }) as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const here = dirname(fileURLToPath(import.meta.url));
const ID = "20261217T211300Z_washroom";
const EVENT = {
  type: "observe_result",
  id: ID,
  ok: true,
  reason: "",
  question: "Курит ли человек?",
  answer: "yes",
  at_s: 6,
  evidence: "У лица дым, в руке сигарета.",
  frames: 16,
  batches: 2,
  video: true,
  ts_ms: Date.UTC(2026, 11, 17, 21, 13, 0)
};

function result(patch: Record<string, unknown> = {}): ObserveResult {
  return parseObserveResult({ ...EVENT, ...patch })!;
}

describe("события консоли «понаблюдай»", () => {
  it("итог: ответ, секунда, объяснение, кадры, ролик; отказ — с причиной, без ответа", () => {
    expect(result()).toEqual({
      id: ID,
      ok: true,
      reason: null,
      question: "Курит ли человек?",
      answer: "yes",
      atS: 6,
      evidence: "У лица дым, в руке сигарета.",
      frames: 16,
      batches: 2,
      video: true,
      atMs: EVENT.ts_ms
    });
    const refused = parseObserveResult({ type: "observe_result", id: null, ok: false, reason: "busy", ts_ms: 1 })!;
    expect(refused).toMatchObject({ ok: false, reason: "busy", answer: null, id: null });
    expect(parseObserveResult({ ...EVENT, answer: "maybe" })).toMatchObject({ ok: false, reason: "no_answer" });
    expect(parseObserveResult({ type: "face_list" })).toBeNull();
  });

  it("мозаика и снимок вошедшему позже: итоги от старых к новым", () => {
    expect(parseObserveMosaic({ type: "observe_mosaic", id: ID, jpeg_b64: "AAAA" })).toEqual({ id: ID, jpegB64: "AAAA" });
    expect(parseObserveMosaic({ type: "observe_mosaic", id: ID })).toBeNull();
    const snapshot = parseObserveSnapshot({
      type: "observe_snapshot",
      results: [{ ...EVENT, id: "a" }, { ...EVENT, id: "b" }],
      mosaic: { id: "b", jpeg_b64: "BBBB" }
    })!;
    expect(snapshot.results.map((item) => item.id)).toEqual(["a", "b"]);
    expect(snapshot.mosaic).toEqual({ id: "b", jpegB64: "BBBB" });
    expect(parseObserveSnapshot({ type: "observe_snapshot", results: [], mosaic: null })).toEqual({ results: [], mosaic: null });
  });

  it("история: новый первым, тот же id — заменяет, не больше пяти", () => {
    let list: ObserveResult[] = [];
    for (let n = 0; n < 7; n += 1) list = addObserveResult(list, result({ id: `id${n}` }));
    expect(list.map((item) => item.id)).toEqual(["id6", "id5", "id4", "id3", "id2"]);
    expect(OBSERVE_KEEP).toBe(5);
    list = addObserveResult(list, result({ id: "id4", answer: "no" }));
    expect(list.map((item) => item.id)).toEqual(["id4", "id6", "id5", "id3", "id2"]);
    expect(list[0].answer).toBe("no");
  });

  it("слова экрана: ответ, подробности, причина отказа", () => {
    expect(observeAnswerWords(result())).toEqual({ word: "ДА", tone: "yes" });
    expect(observeAnswerWords(result({ answer: "no" })).word).toBe("НЕТ");
    expect(observeAnswerWords(result({ answer: "unclear" })).word).toBe("НЕ ВИДНО");
    expect(observeAnswerWords(result({ ok: false, reason: "busy" }))).toEqual({ word: "НЕ ВЫШЛО", tone: "refused" });
    expect(observeDetails(result())).toBe("на 6-й с · 16 кадров · ролик есть");
    expect(observeDetails(result({ at_s: null, frames: 1, video: false }))).toBe("1 кадр · без ролика");
    expect(observeDetails(result({ ok: false, reason: "privacy_mode" }))).toBe("режим выставки: наблюдение выключено");
    expect(observeReasonWords("strange_code")).toBe("strange_code");
  });
});

describe("createObservePanel", () => {
  it("до итога — пусто; итог без мозаики — «ждём»; мозаика того же id — «есть»; история — прежние", () => {
    const panel = createObservePanel({ size: { width: 4.8, height: 2.7 } });
    expect(panel.available()).toBe(false);
    expect(panel.view()).toEqual({ answer: null, question: null, details: null, mosaic: null, history: [] });
    const older = result({ id: "20261217T210000Z_washroom", answer: "no", ts_ms: EVENT.ts_ms - 60_000 });
    panel.show({ results: [result(), older], mosaic: null });
    expect(panel.available()).toBe(true);
    expect(panel.view()).toMatchObject({ answer: "ДА", question: "Курит ли человек?", mosaic: "ждём" });
    expect(panel.view().history).toEqual([observeHistoryLine(older)]);
    expect(observeHistoryLine(older)).toMatch(/^\d\d:\d\d · НЕТ · Курит ли человек\?$/);
    const image = { width: 600, height: 300 } as unknown as ImageBitmap;
    panel.show({ results: [result(), older], mosaic: { id: older.id!, image } });
    expect(panel.view().mosaic).toBe("ждём"); // мозаика прошлого наблюдения к новому итогу не подходит
    panel.show({ results: [result(), older], mosaic: { id: ID, image } });
    expect(panel.view().mosaic).toBe("есть");
    panel.show({ results: [result({ ok: false, reason: "busy", id: null })], mosaic: null });
    expect(panel.view()).toMatchObject({ answer: "НЕ ВЫШЛО", mosaic: "нет", details: "робот уже наблюдает — повтори позже" });
    panel.dispose();
  });

  it("материал — как у экрана «ЛИЦА»: программа шейдера та же, карта с самого начала (#5805)", () => {
    const panel = createObservePanel({ size: { width: 4.8, height: 2.7 } });
    const faces = createFacesPanel({ size: { width: 4.8, height: 2.7 } });
    const mine = panel.mesh.material as THREE.MeshBasicMaterial;
    const theirs = faces.mesh.material as THREE.MeshBasicMaterial;
    expect(mine.map).not.toBeNull();
    for (const key of ["transparent", "depthWrite", "toneMapped", "side", "vertexColors"] as const) {
      expect(mine[key]).toBe(theirs[key]);
    }
    expect(panel.object.visible).toBe(false); // видимость — у ряда вкладок крыла
    panel.dispose();
    faces.dispose();
  });
});

describe("симулятор: робот наблюдает раз в три круга «ГОЛОВЫ»", () => {
  it("итог и мозаика на 40-й секунде; ответы по очереди; снимок вошедшему позже", () => {
    const start = Date.UTC(2026, 11, 17, 21, 0, 0);
    const sim = new SimObserve(start);
    expect(sim.due(start + (SIM_OBSERVE_AT_S - 1) * 1000)).toEqual([]);
    expect(sim.snapshot(start)).toBeNull();
    const first = sim.due(start + SIM_OBSERVE_AT_S * 1000);
    expect(first.map((event) => event.type)).toEqual(["observe_result", "observe_mosaic"]);
    expect(parseObserveResult(first[0])).toMatchObject({ answer: "yes", atS: 6, video: true });
    expect(parseObserveMosaic(first[1])?.id).toBe(first[0].id);
    expect(String(first[0].id)).toMatch(/^\d{8}T\d{6}Z_\w{1,24}$/); // как проверяет консоль (core/observe_feed.py)
    expect(simObservationId(start)).toBe("20261217T210000Z_washroom");
    const next = start + (SIM_OBSERVE_EVERY_CYCLES * SIM_MIND_CYCLE_S + SIM_OBSERVE_AT_S) * 1000;
    expect(parseObserveResult(sim.due(next)[0])?.answer).toBe("no");
    const snapshot = parseObserveSnapshot(sim.snapshot(next))!;
    expect(snapshot.results.map((item) => item.answer)).toEqual(["yes", "no"]);
    expect(snapshot.mosaic?.id).toBe(snapshot.results[1].id);
  });
});

describe("пульт ?desk=1: раздел «Наблюдение»", () => {
  it("ответ крупно, вопрос, объяснение, мозаика; вкладка открывается из main.ts", () => {
    const context = new Proxy({ measureText: () => ({ width: 10 }), drawImage: vi.fn() }, {
      get: (target, key) => Reflect.get(target, key) ?? (() => {})
    });
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(
      (() => context) as unknown as typeof HTMLCanvasElement.prototype.getContext
    );
    document.body.innerHTML = '<div id="hud"><span id="status"></span></div>';
    const state = { connected: true, floor: "my", stop: false, blocked: false, mic: false, wake: false };
    const desk = createDesk({ canvas: document.createElement("canvas") }, {
      state: () => state, drive: vi.fn(() => true), release: vi.fn(), floor: vi.fn(), microphone: async () => {},
      wake: vi.fn(), talk: () => true
    });
    expect(desk.observe.available()).toBe(false);
    expect(document.getElementById("d-observation")!.textContent).toContain("Наблюдений ещё не было");
    const image = { width: 600, height: 300 } as unknown as ImageBitmap;
    desk.observe.show({ results: [result()], mosaic: { id: ID, image } });
    const text = document.getElementById("d-observation")!.textContent!;
    expect(text).toContain("Курит ли человек?");
    expect(text).toContain("ДА");
    expect(text).toContain("У лица дым, в руке сигарета.");
    expect(document.querySelector("#d-observation .tone-yes")).not.toBeNull();
    expect(context.drawImage).toHaveBeenCalledWith(image, 0, 0);
    desk.wing.open("observe");
    expect(document.getElementById("d-observe")!.hidden).toBe(false);
    expect(document.getElementById("d-tab-observe")!.textContent).toContain("Наблюдение");
    desk.dispose();
    vi.restoreAllMocks();
  });

  it("раздел, открытый итогом сам, уступает «Голове», когда робот поехал; выбранный оператором — нет", () => {
    const context = new Proxy({ measureText: () => ({ width: 10 }), drawImage: vi.fn() }, {
      get: (target, key) => Reflect.get(target, key) ?? (() => {})
    });
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(
      (() => context) as unknown as typeof HTMLCanvasElement.prototype.getContext
    );
    document.body.innerHTML = '<div id="hud"><span id="status"></span></div>';
    const state = { connected: true, floor: "my", stop: false, blocked: false, mic: false, wake: false };
    const desk = createDesk({ canvas: document.createElement("canvas") }, {
      state: () => state, drive: vi.fn(() => true), release: vi.fn(), floor: vi.fn(), microphone: async () => {},
      wake: vi.fn(), talk: () => true
    });
    const shown = (): boolean => !document.getElementById("d-observe")!.hidden;
    desk.wing.openAuto("observe");
    expect(shown()).toBe(true);
    desk.wing.release("observe");
    expect(shown()).toBe(false);
    expect(document.getElementById("d-mind")!.hidden).toBe(false);
    // Оператор сам выбрал «Наблюдение» — поездка робота его не уводит.
    desk.wing.openAuto("observe");
    document.getElementById("d-tab-observe")!.click();
    desk.wing.release("observe");
    expect(shown()).toBe(true);
    // Открыто итогом, но оператор ушёл на другой раздел — release его не трогает.
    desk.wing.openAuto("observe");
    document.getElementById("d-tab-faces")!.click();
    desk.wing.release("observe");
    expect(document.getElementById("d-faces")!.hidden).toBe(false);
    desk.dispose();
    vi.restoreAllMocks();
  });
});

describe("проводка «НАБЛЮДЕНИЯ» в main.ts и сцене", () => {
  const main = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");
  const bridge = readFileSync(join(here, "..", "src", "scene", "captain_bridge.ts"), "utf-8");

  it("итог — в историю и на экран, открывает вкладку, если оператор не на «ЛИЦАХ»; мозаика и снимок — своими путями", () => {
    expect(main).toMatch(
      /const observed = parseObserveResult\(event\);\s*if \(observed !== null\) \{\s*observeResults = addObserveResult\(observeResults, observed\);\s*showObserve\(\);/
    );
    expect(main).toContain('if (!bridge.faces.isOpen()) bridge.wing.openAuto("observe");');
    // Робот снова поехал — открытая итогом вкладка уступает «ГОЛОВЕ» (state/wing_return.ts, стенд 18.12.2026).
    expect(main).toMatch(
      /bridge\.mind\.push\(mindEvent\);\s*(?:\/\/[^\n]*\n\s*)+if \(startsRobotMove\(mindEvent\)\) bridge\.wing\.release\(\);/
    );
    expect(main).toContain("setObserveMosaic(observeMosaicEvent.id, observeMosaicEvent.jpegB64);");
    expect(main).toContain("observeResults = [...observeSnapshot.results].reverse();");
    expect(main).toContain("const showObserve = (): void => bridge.observe.show({ results: observeResults, mosaic: observeMosaic });");
    expect(main).toMatch(/frontPerson\.reset\(\);\s*resetObserve\(\);\s*applyHil\(null\);\s*linkStatus\.reset\(\);/);
  });

  it("сцена: панель на позе крыла ТАРС 2, вкладка в общем ряду, над слоями пола", () => {
    expect(bridge).toContain("createWingTabs(mindPanel, tars2Panel.mesh, facesPanel, taskDraftPanel, observePanel, codePanel)");
    expect(bridge).toContain("observePanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);");
    expect(bridge).toContain("liftOverFloor(observePanel.object);");
    expect(bridge).toContain("observe: observePanel,");
  });
});
