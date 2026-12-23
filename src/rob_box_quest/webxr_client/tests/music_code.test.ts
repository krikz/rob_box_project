// Панель «КОД» (#6949, Ж4): разбор события консоли, слова экрана, панель крыла, пульт, симулятор и проводка main.ts.

import { beforeAll, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { codeTokens, parseMusicCode, sectionWords, type MusicCode } from "../src/state/music_code";
import { codeLayout, createCodePanel } from "../src/scene/code_panel";
import { createFacesPanel } from "../src/scene/faces_panel";
import {
  SIM_MUSIC_CARDS, SIM_MUSIC_EVERY_S, SIM_MUSIC_START_S, SIM_MUSIC_STEP_S, SimMusicCode
} from "../src/dev/sim_music_code";
import { createDesk } from "../src/desk";

/** Всё, что панель написала на холсте: по словам видно, что нарисовано на самом деле. */
const written: string[] = [];

beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = function () {
    const store: Record<string | symbol, unknown> = {
      measureText: (value: string) => ({ width: String(value).length * 12 }),
      fillText: (value: string) => { written.push(value); }
    };
    return new Proxy(store, {
      get: (target, key) => (key in target ? target[key] : () => {}),
      set(target, key, value) {
        target[key] = value;
        return true;
      }
    }) as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const EVENT = {
  type: "music_code",
  playing: true,
  set: "set14725",
  track: "set14725:01:A:4ad4a752",
  section: "drop",
  lines: ["Clock.bpm = 102", 'd1 >> play("X...X...X...X..X")', "p1 >> jbass(offbeat, amp=0.20)"],
  changed: [2],
  title: "ночной город · трек 1 из 6",
  ts_ms: 1
};

function card(patch: Record<string, unknown> = {}): MusicCode {
  return parseMusicCode({ ...EVENT, ...patch })!.card!;
}

describe("событие music_code", () => {
  it("карточка играющего трека; «не играет» — пустая; чужое и битое — не наше", () => {
    expect(card()).toEqual({
      set: "set14725",
      track: "set14725:01:A:4ad4a752",
      section: "drop",
      lines: EVENT.lines,
      changed: [2],
      title: "ночной город · трек 1 из 6"
    });
    expect(card({ set: null, section: null, title: undefined })).toMatchObject({ set: null, section: null, title: "" });
    expect(card({ changed: [0, 3, -1, 1.5, "2"] }).changed).toEqual([0]); // строк три: остальное — не номера строк
    expect(parseMusicCode({ type: "music_code", playing: false, ts_ms: 1 })).toEqual({ card: null });
    expect(parseMusicCode({ type: "face_list" })).toBeNull();
    for (const broken of [{ track: "" }, { lines: [] }, { lines: ["a", 1] }, { lines: "a" }]) {
      expect(parseMusicCode({ ...EVENT, ...broken })).toBeNull();
    }
  });

  it("часть формы словами; круг — по счёту робота; незнакомая — как есть", () => {
    expect(sectionWords("intro")).toBe("ВСТУПЛЕНИЕ");
    expect(sectionWords("drop~2")).toBe("ДРОП · круг 2");
    expect(sectionWords("drop2~3")).toBe("ДРОП 2 · круг 3");
    expect(sectionWords("interlude")).toBe("interlude");
    expect(sectionWords(null)).toBe("");
  });

  it("подсветка: плеер, знак, вызов, строка, число, примечание; склейка — исходная строка", () => {
    const tones = (line: string) => codeTokens(line).filter((t) => t.text.trim()).map((t) => [t.text.trim(), t.tone]);
    expect(tones('d2 >> play("x-o#")  # кит ride')).toEqual([
      ["d2", "player"], [">>", "sign"], ["play", "call"], ["(", "plain"], ['"x-o#"', "text"], [")", "plain"],
      ["# кит ride", "note"]
    ]);
    expect(tones("p1 >> jbass(offbeat, amp=0.20)")).toContainEqual(["0.20", "number"]);
    for (const line of [...SIM_MUSIC_CARDS.flatMap((c) => c.lines), 'x >> y("не закрыта', "", "  сдвиг\t1"]) {
      expect(codeTokens(line).map((token) => token.text).join("")).toBe(line);
    }
  });
});

describe("createCodePanel", () => {
  it("пока код не звучит — подсказка; карточка — строки, часть формы и сет; смолк — снова подсказка", () => {
    const panel = createCodePanel({ size: { width: 4.8, height: 2.7 } });
    expect(panel.available()).toBe(false);
    expect(panel.view()).toBeNull();
    expect(written.at(-1)).toContain("живой код не играет");
    written.length = 0;
    panel.show(card());
    expect(panel.available()).toBe(true);
    expect(panel.view()).toEqual({
      title: "ночной город · трек 1 из 6", section: "ДРОП", lines: EVENT.lines, changed: [2]
    });
    const screen = written.join("");
    for (const words of ["ДРОП", "ночной город · трек 1 из 6", ...EVENT.lines]) expect(screen).toContain(words);
    expect(written.at(-1)).toContain("жёлтым");
    panel.show(null);
    expect(panel.available()).toBe(false);
    expect(written.at(-1)).toContain("живой код не играет");
    // «Не играет» поверх «не играет» холст не заливает заново.
    written.length = 0;
    panel.show(null);
    expect(written).toEqual([]);
    panel.dispose();
  });

  it("строки не влезли — видно, сколько ещё; шрифт не мельче читаемого", () => {
    const width = (line: string, px: number): number => line.length * px * 0.6;
    const few = codeLayout(["p1 >> bass()"], 1100, 540, width);
    expect(few).toMatchObject({ px: 44, shown: 1 });
    const many = Array.from({ length: 60 }, (_, n) => `p${n} >> pads()`);
    const crowded = codeLayout(many, 1100, 540, width);
    expect(crowded.px).toBe(22);
    expect((crowded.shown + 1) * crowded.row).toBeLessThanOrEqual(540); // последняя строка — «… ещё N строк»
    expect(codeLayout(["x".repeat(120)], 1100, 540, width).px).toBe(22);
    const panel = createCodePanel({ size: { width: 4.8, height: 2.7 } });
    written.length = 0;
    panel.show(card({ lines: many, changed: [] }));
    expect(written.some((text) => /^… ещё \d+ строк$/.test(text))).toBe(true);
    panel.dispose();
  });

  it("материал — как у экрана «ЛИЦА»: программа шейдера та же, карта с самого начала (#5805)", () => {
    const panel = createCodePanel({ size: { width: 4.8, height: 2.7 } });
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

describe("симулятор: сет раз в пять кругов «ГОЛОВЫ»", () => {
  it("карточки по очереди, за последней — «не играет»; вошедшему — то, что верно сейчас", () => {
    const start = Date.UTC(2026, 11, 23, 9, 0, 0);
    const at = (seconds: number): number => start + seconds * 1000;
    const sim = new SimMusicCode(start);
    expect(sim.due(at(SIM_MUSIC_START_S - 1))).toEqual([]);
    expect(parseMusicCode(sim.snapshot(start))).toEqual({ card: null });
    const [first] = sim.due(at(SIM_MUSIC_START_S));
    expect(parseMusicCode(first)?.card).toMatchObject({ section: "intro", changed: [] });
    expect(parseMusicCode(sim.snapshot(at(SIM_MUSIC_START_S)))?.card?.section).toBe("intro");
    const rest = sim.due(at(SIM_MUSIC_START_S + SIM_MUSIC_CARDS.length * SIM_MUSIC_STEP_S)).map(parseMusicCode);
    expect(rest.map((event) => event!.card?.section ?? null)).toEqual(["build", "drop", "drop~2", null]);
    expect(parseMusicCode(sim.due(at(SIM_MUSIC_START_S + SIM_MUSIC_EVERY_S))[0])?.card?.section).toBe("intro");
  });

  it("номера переписанных строк — ровно те строки, что поменялись", () => {
    for (let n = 1; n < SIM_MUSIC_CARDS.length; n += 1) {
      const before = SIM_MUSIC_CARDS[n - 1].lines;
      const { lines, changed } = SIM_MUSIC_CARDS[n];
      expect(lines).toHaveLength(before.length);
      expect(lines.flatMap((line, i) => (line === before[i] ? [] : [i]))).toEqual(changed);
    }
  });
});

describe("пульт ?desk=1: раздел «Код»", () => {
  it("строки с подсветкой и полосой на переписанных; открытый событием уступает «Голове»", () => {
    document.body.innerHTML = '<div id="hud"><span id="status"></span></div>';
    const state = { connected: true, floor: "my", stop: false, blocked: false, mic: false, wake: false };
    const desk = createDesk({ canvas: document.createElement("canvas") }, {
      state: () => state, drive: vi.fn(() => true), release: vi.fn(), floor: vi.fn(), microphone: async () => {},
      wake: vi.fn(), talk: () => true
    });
    const root = document.getElementById("d-live-code")!;
    expect(desk.code.available()).toBe(false);
    expect(root.textContent).toContain("Живой код не играет");
    desk.code.show(card());
    expect(desk.code.available()).toBe(true);
    expect([...root.querySelectorAll("li")].map((row) => row.textContent)).toEqual(EVENT.lines);
    expect([...root.querySelectorAll("li.changed")].map((row) => row.textContent)).toEqual([EVENT.lines[2]]);
    expect(root.querySelector("li.changed .tone-call")!.textContent).toBe("jbass");
    expect(root.textContent).toContain("ночной город · трек 1 из 6");
    expect(root.textContent).toContain("ДРОП");
    expect(document.getElementById("d-tab-code")!.textContent).toContain("Код");
    const shown = (): boolean => !document.getElementById("d-code")!.hidden;
    expect(desk.wing.page()).toBe("tars");
    expect(desk.wing.vacant()).toBe(true); // раздел по умолчанию оператор не выбирал
    desk.wing.openAuto("code");
    expect(desk.wing.vacant()).toBe(true);
    expect(shown()).toBe(true);
    expect(desk.wing.page()).toBe("code");
    desk.wing.release("observe"); // чужой повод
    expect(shown()).toBe(true);
    desk.wing.release();
    expect(shown()).toBe(false);
    expect(document.getElementById("d-mind")!.hidden).toBe(false);
    document.getElementById("d-tab-code")!.click();
    desk.wing.release();
    expect(shown()).toBe(true); // выбрал оператор
    expect(desk.wing.vacant()).toBe(false);
    desk.code.show(null);
    expect(root.querySelector("li")).toBeNull();
    desk.dispose();
  });
});

describe("проводка «КОДА» в main.ts и сцене", () => {
  const src = join(dirname(fileURLToPath(import.meta.url)), "..", "src");
  const main = readFileSync(join(src, "main.ts"), "utf-8");
  const bridge = readFileSync(join(src, "scene", "captain_bridge.ts"), "utf-8");

  it("новый сет открывает вкладку только на свободном крыле, смолк — уступает; связь пропала — код гаснет", () => {
    expect(main).toMatch(
      /const musicCode = parseMusicCode\(event\);\s*if \(musicCode !== null\) \{\s*applyMusicCode\(musicCode\.card\);\s*return;/
    );
    expect(main).toContain('if (bridge.wing.vacant()) bridge.wing.openAuto("code");');
    expect(main).toMatch(/if \(card === null\) \{\s*bridge\.wing\.release\("code"\);/);
    expect(main).toMatch(/applyMusicCode\(null\);\s*frontPerson\.reset\(\);/);
  });

  it("сцена: панель на позе крыла ТАРС 2, над слоями пола", () => {
    expect(bridge).toContain("codePanel.object.position.set(TARS_WING_X, TARS_PANEL_Y, TARS_WING_Z);");
    expect(bridge).toContain("codePanel.object.rotation.y = -TARS_FLARE_RAD;");
    expect(bridge).toContain("liftOverFloor(codePanel.object);");
    expect(bridge).toContain("code: codePanel,");
    // До сборки шейдеров скрытого (#5579): программа не собирается при первом открытии вкладки.
    expect(bridge.indexOf("scene.add(codePanel.object)")).toBeLessThan(bridge.indexOf("precompileHidden(renderer, scene"));
  });
});
