// AV-27 / issue #1919: путь отрисовки 3D-меню TTS picker'а
// (src/scene/tts_picker_menu.ts).
//
// jsdom не реализует canvas 2D (см. bridge_environment.test.ts), поэтому
// подменяем `getContext("2d")` записывающим фейком: он собирает все
// `fillText` и кегли, и мы проверяем, что на плашках реально нарисовано —
// в частности текст пустого состояния («провайдер не отдаёт список голосов»,
// а не «голосов нет» — смысл из карточки), который ЛЕГКО потерять при
// рефакторинге, и что мёртвые кнопки не регистрируются как цели указателя.
//
// С issue #5827: слова меню — по-русски, размеры над пультом — по норме
// (цель луча от 64 dmm, текст от 20 dmm), одинаковая плашка не перерисовывается.

import { describe, it, expect, beforeEach, afterEach, vi } from "vitest";
import * as THREE from "three";
import {
  APPLY_LABEL,
  CLOSE_LABEL,
  CURRENT_VOICE_BADGE,
  LOADING_VOICES_TEXT,
  MAX_VISIBLE_ROWS,
  PREVIEW_LABEL,
  PREVIEW_PLAYING_LABEL,
  STOP_LABEL,
  TTS_MENU_HEIGHT_M,
  TTS_MENU_PX_PER_M,
  createTtsPickerMenu,
  ttsMenuMetrics
} from "../src/scene/tts_picker_menu";
import { CONSOLE_AZIMUTH_DEG, OPERATOR_EYE_HEIGHT_M, consoleMenuPlacement, dmm } from "../src/scene/console_layout";
import {
  APPLY_TARGET_ID,
  CLOSE_TARGET_ID,
  EMPTY_VOICES_TEXT,
  INITIAL_TTS_PICKER_STATE,
  NO_VOICE_LIST_TEXT,
  STOP_TARGET_ID,
  previewTargetId,
  selectTargetId,
  ttsPickerReducer,
  type TtsPickerAction,
  type TtsPickerState
} from "../src/state/tts_picker_state";
import type { VoiceInfo } from "../src/wire/messages";

/** Все строки, нарисованные через fillText с момента последнего сброса. */
let drawn: string[] = [];
/** Кегли (px текстуры), которыми рисовались эти строки, — в том же порядке. */
let drawnFontPx: number[] = [];
/** Где и в какую ширину рисовались эти строки (x, maxWidth, выравнивание), — в том же порядке. */
let drawnPlaces: Array<{ text: string; x: number; maxWidth: number; align: CanvasTextAlign; fontPx: number }> = [];
let originalGetContext: HTMLCanvasElement["getContext"];

/** Ширина моноширинной строки в фейке: 0,6 кегля на знак, как у настоящего monospace. */
function fakeTextWidth(text: string, fontPx: number): number {
  return text.length * fontPx * 0.6;
}

function fakeContext(): CanvasRenderingContext2D {
  let currentFont = "10px monospace";
  let currentAlign: CanvasTextAlign = "left";
  const currentFontPx = (): number => Number(/(\d+)px/.exec(currentFont)?.[1] ?? Number.NaN);
  return {
    clearRect: () => undefined,
    fillRect: () => undefined,
    fillText: (text: string, x: number, _y: number, maxWidth: number) => {
      drawn.push(text);
      drawnFontPx.push(currentFontPx());
      drawnPlaces.push({ text, x, maxWidth, align: currentAlign, fontPx: currentFontPx() });
    },
    measureText: (text: string) => ({ width: fakeTextWidth(text, currentFontPx()) }) as TextMetrics,
    set fillStyle(_v: unknown) {},
    get fillStyle() {
      return "#000";
    },
    set font(value: string) {
      currentFont = value;
    },
    get font() {
      return currentFont;
    },
    set textBaseline(_v: unknown) {},
    get textBaseline() {
      return "middle" as CanvasTextBaseline;
    },
    set textAlign(value: CanvasTextAlign) {
      currentAlign = value;
    },
    get textAlign() {
      return currentAlign;
    }
  } as unknown as CanvasRenderingContext2D;
}

beforeEach(() => {
  drawn = [];
  drawnFontPx = [];
  drawnPlaces = [];
  originalGetContext = HTMLCanvasElement.prototype.getContext;
  HTMLCanvasElement.prototype.getContext = vi.fn((kind: string) =>
    kind === "2d" ? fakeContext() : null
  ) as unknown as HTMLCanvasElement["getContext"];
});

afterEach(() => {
  HTMLCanvasElement.prototype.getContext = originalGetContext;
});

const VOICES: VoiceInfo[] = [
  { voice_id: "alena", display_name: "Алёна", language: "ru-RU", gender: "female", provider: "yandex" },
  { voice_id: "filipp", display_name: "Филипп", language: "ru-RU", gender: "male", provider: "yandex" }
];

function stateOf(actions: TtsPickerAction[]): TtsPickerState {
  return actions.reduce((st, a) => ttsPickerReducer(st, a), INITIAL_TTS_PICKER_STATE);
}

describe("tts_picker_menu — пустое состояние", () => {
  it("говорит, что список не отдаёт провайдер, когда voices: []", () => {
    const menu = createTtsPickerMenu();
    drawn = [];
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: [] }]));
    expect(drawn).toContain(EMPTY_VOICES_TEXT);
    expect(drawn).toContain("Провайдер не отдаёт список голосов");
    menu.dispose();
  });

  it("консоль назвала причину — пишет «Робот не прислал список голосов» и провайдера не винит (issue #5831)", () => {
    const menu = createTtsPickerMenu();
    drawn = [];
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: [], error: "tts_unreachable" }]));
    // Текст стоит и на месте списка, и в подвале: оба места говорят одно.
    expect(drawn.filter((t) => t === NO_VOICE_LIST_TEXT)).toHaveLength(2);
    expect(drawn).toContain("Робот не прислал список голосов");
    expect(drawn).not.toContain(EMPTY_VOICES_TEXT);
    menu.dispose();
  });

  it("причина сменилась — заглушка перерисована: «робот не прислал» → «провайдер не отдаёт»", () => {
    const menu = createTtsPickerMenu();
    const unavailable = stateOf([{ kind: "open" }, { kind: "voice_list", voices: [], error: "tts_unreachable" }]);
    menu.render(unavailable);
    drawn = [];
    menu.render(ttsPickerReducer(unavailable, { kind: "voice_list", voices: [] }));
    expect(drawn.filter((t) => t === EMPTY_VOICES_TEXT)).toHaveLength(2);
    expect(drawn).not.toContain(NO_VOICE_LIST_TEXT);
    menu.dispose();
  });

  it("не рисует ни одного voice_id, когда список пуст (ничего не выдумываем)", () => {
    const menu = createTtsPickerMenu();
    drawn = [];
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: [] }]));
    expect(drawn.some((t) => t.includes("alena") || t.includes("Алёна"))).toBe(false);
    menu.dispose();
  });

  it("в loading рисует заглушку загрузки, а не пустое состояние", () => {
    const menu = createTtsPickerMenu();
    drawn = [];
    menu.render(stateOf([{ kind: "open" }]));
    expect(drawn).toContain(LOADING_VOICES_TEXT);
    expect(LOADING_VOICES_TEXT).toBe("загружаю голоса…");
    expect(drawn).not.toContain(EMPTY_VOICES_TEXT);
    menu.dispose();
  });
});

describe("tts_picker_menu — наполненный список", () => {
  const ready = () =>
    stateOf([
      { kind: "open" },
      { kind: "voice_list", voices: VOICES, activeVoice: "alena", activeProvider: "yandex" }
    ]);

  it("рисует строки голосов, отметку текущего голоса и кнопки — по-русски", () => {
    const menu = createTtsPickerMenu();
    drawn = [];
    menu.render(ready());
    expect(drawn).toContain("Алёна · ru-RU");
    expect(drawn).toContain("Филипп · ru-RU");
    expect(drawn).toContain(CURRENT_VOICE_BADGE);
    expect(drawn).toContain(APPLY_LABEL);
    expect(drawn).toContain(STOP_LABEL);
    expect(drawn).toContain(CLOSE_LABEL);
    expect(drawn.filter((t) => t === PREVIEW_LABEL)).toHaveLength(2);
    expect([CURRENT_VOICE_BADGE, APPLY_LABEL, STOP_LABEL, CLOSE_LABEL, PREVIEW_LABEL, PREVIEW_PLAYING_LABEL]).toEqual([
      "СЕЙЧАС",
      "ПРИМЕНИТЬ",
      "СТОП",
      "ЗАКРЫТЬ",
      "▶ СЛУШАТЬ",
      "▮ ИГРАЕТ"
    ]);
    menu.dispose();
  });

  it("на строке текущего голоса подпись кончается до отметки «СЕЙЧАС», а не уходит под неё", () => {
    // Консоль площадки 16.12: «мужской · standard/friendly» шла на всю ширину строки, и «СЕЙЧАС» наезжала на неё.
    const voices: VoiceInfo[] = [
      { voice_id: "jovial", display_name: "Весельчак", language: "en", gender: "male", presets: ["standard", "friendly"] },
      { voice_id: "alena", display_name: "Алёна", language: "ru-RU", gender: "female", presets: ["standard", "friendly"] }
    ];
    const menu = createTtsPickerMenu();
    drawnPlaces = [];
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices, activeVoice: "jovial" }]));
    const badge = drawnPlaces.find((place) => place.text === CURRENT_VOICE_BADGE);
    const current = drawnPlaces.find((place) => place.text === "мужской · standard/friendly");
    const other = drawnPlaces.find((place) => place.text === "женский · standard/friendly");
    expect(badge?.align).toBe("right");
    expect(current?.align).toBe("left");
    const badgeLeft = (badge?.x ?? 0) - fakeTextWidth(CURRENT_VOICE_BADGE, badge?.fontPx ?? 0);
    expect((current?.x ?? 0) + (current?.maxWidth ?? Infinity)).toBeLessThan(badgeLeft);
    // На строке без отметки подпись — на всю ширину, как раньше.
    expect(other?.maxWidth).toBeGreaterThan(current?.maxWidth ?? Infinity);
    menu.dispose();
  });

  it("на плашках нет латиницы, кроме имён (провайдер, id голоса, язык)", () => {
    const menu = createTtsPickerMenu();
    const states = [
      stateOf([{ kind: "open" }]),
      stateOf([{ kind: "open" }, { kind: "voice_list", voices: [] }]),
      ready(),
      ttsPickerReducer(ready(), { kind: "select", voiceId: "filipp" }),
      ttsPickerReducer(ready(), { kind: "apply_sent", voiceId: "filipp" }),
      ttsPickerReducer(ready(), { kind: "preview_sent", requestId: "r1", voiceId: "alena" })
    ];
    drawn = [];
    for (const state of states) menu.render(state);
    expect(drawn.length).toBeGreaterThan(12);
    for (const text of drawn) {
      expect(text.replace(/\b(yandex|alena|filipp|ru-RU)\b/g, ""), text).not.toMatch(/[A-Za-z]/);
    }
    menu.dispose();
  });

  it("заголовок называет меню, провайдера и голос, которым робот говорит сейчас", () => {
    const menu = createTtsPickerMenu();
    drawn = [];
    menu.render(ready());
    expect(drawn).toContain("ГОЛОС РОБОТА · yandex · сейчас: Алёна");
    menu.dispose();
  });

  it("пока голос применяется, заголовок говорит об этом", () => {
    const menu = createTtsPickerMenu();
    const st = ttsPickerReducer(ready(), { kind: "apply_sent", voiceId: "filipp" });
    drawn = [];
    menu.render(st);
    expect(drawn).toContain("ПРИМЕНЯЮ: Филипп…");
    menu.dispose();
  });

  it("пока голос играет, его кнопка говорит «ИГРАЕТ»", () => {
    const menu = createTtsPickerMenu();
    menu.render(ready());
    drawn = [];
    menu.render(ttsPickerReducer(ready(), { kind: "preview_sent", requestId: "r1", voiceId: "alena" }));
    expect(drawn).toContain(PREVIEW_PLAYING_LABEL);
    menu.dispose();
  });

  it("список длиннее MAX_VISIBLE_ROWS обрезается (меню не выше человека)", () => {
    const many: VoiceInfo[] = Array.from({ length: MAX_VISIBLE_ROWS + 4 }, (_, i) => ({
      voice_id: `v${i}`,
      display_name: `V${i}`,
      language: "ru-RU",
      gender: "neutral" as const
    }));
    const menu = createTtsPickerMenu();
    menu.show(new THREE.Vector3(0, 1, -1), 0);
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: many }]));
    const rowTargets = menu.targets().filter((t) => t.id.startsWith("tts:voice:"));
    expect(rowTargets).toHaveLength(MAX_VISIBLE_ROWS);
    menu.dispose();
  });
});

describe("tts_picker_menu — цели указателя", () => {
  const ready = () =>
    stateOf([
      { kind: "open" },
      { kind: "voice_list", voices: VOICES, activeVoice: "alena", activeProvider: "yandex" }
    ]);

  it("скрытое меню не отдаёт ни одной цели (невидимое не кликается)", () => {
    const menu = createTtsPickerMenu();
    menu.render(ready());
    expect(menu.isVisible()).toBe(false);
    expect(menu.targets()).toEqual([]);
    menu.dispose();
  });

  it("открытое меню отдаёт строки, PREVIEW и CLOSE; мёртвый APPLY/STOP — нет", () => {
    const menu = createTtsPickerMenu();
    menu.show(new THREE.Vector3(0, 1, -1), 0);
    menu.render(ready());
    const ids = menu.targets().map((t) => t.id);
    expect(ids).toContain(selectTargetId("alena"));
    expect(ids).toContain(previewTargetId("filipp"));
    expect(ids).toContain(CLOSE_TARGET_ID);
    // Ничего не выбрано и preview не идёт → эти кнопки луч ловить не должны.
    expect(ids).not.toContain(APPLY_TARGET_ID);
    expect(ids).not.toContain(STOP_TARGET_ID);
    menu.dispose();
  });

  it("APPLY становится целью после выбора голоса", () => {
    const menu = createTtsPickerMenu();
    menu.show(new THREE.Vector3(0, 1, -1), 0);
    menu.render(ttsPickerReducer(ready(), { kind: "select", voiceId: "filipp" }));
    expect(menu.targets().map((t) => t.id)).toContain(APPLY_TARGET_ID);
    menu.dispose();
  });

  it("STOP становится целью, пока идёт preview, и пропадает после done", () => {
    const menu = createTtsPickerMenu();
    menu.show(new THREE.Vector3(0, 1, -1), 0);
    const running = ttsPickerReducer(ready(), {
      kind: "preview_sent",
      requestId: "r1",
      voiceId: "alena"
    });
    menu.render(running);
    expect(menu.targets().map((t) => t.id)).toContain(STOP_TARGET_ID);
    menu.render(ttsPickerReducer(running, { kind: "preview_done", requestId: "r1" }));
    expect(menu.targets().map((t) => t.id)).not.toContain(STOP_TARGET_ID);
    menu.dispose();
  });

  it("hide снимает все цели меню", () => {
    const menu = createTtsPickerMenu();
    menu.show(new THREE.Vector3(0, 1, -1), 0);
    menu.render(ready());
    expect(menu.targets().length).toBeGreaterThan(0);
    menu.hide();
    expect(menu.targets()).toEqual([]);
    menu.dispose();
  });
});

describe("tts_picker_menu — слой глубины (как у stream_menu)", () => {
  it("группа и плашки имеют renderOrder 20 и depthTest=false", () => {
    const menu = createTtsPickerMenu();
    expect(menu.object.renderOrder).toBe(20);
    const meshes = menu.object.children.filter((c) => (c as THREE.Mesh).isMesh) as THREE.Mesh[];
    expect(meshes.length).toBeGreaterThan(0);
    for (const m of meshes) {
      expect(m.renderOrder).toBe(20);
      expect((m.material as THREE.MeshBasicMaterial).depthTest).toBe(false);
    }
    menu.dispose();
  });

  it("show/hide переключают видимость группы", () => {
    const menu = createTtsPickerMenu();
    expect(menu.isVisible()).toBe(false);
    menu.show(new THREE.Vector3(1, 2, 3), Math.PI / 2);
    expect(menu.isVisible()).toBe(true);
    // Меню встаёт над точкой привязки, как stream_menu (+0.5 по Y).
    expect(menu.object.position.y).toBeCloseTo(2.5);
    expect(menu.object.rotation.y).toBeCloseTo(Math.PI / 2);
    menu.hide();
    expect(menu.isVisible()).toBe(false);
    menu.dispose();
  });

  /** Мировой bbox видимых плиток меню. */
  function visibleBox(menu: ReturnType<typeof createTtsPickerMenu>): THREE.Box3 {
    menu.object.updateMatrixWorld(true);
    const box = new THREE.Box3();
    menu.object.traverse((child) => {
      const mesh = child as THREE.Mesh;
      if (mesh.isMesh && mesh.visible) box.expandByObject(mesh, true);
    });
    return box;
  }

  function voicesOf(count: number): VoiceInfo[] {
    return Array.from({ length: count }, (_, i) => ({
      voice_id: `v${i}`,
      display_name: `Голос ${i}`,
      language: "ru-RU",
      gender: "female",
      provider: "yandex"
    }));
  }

  it("showAbove ставит НИЖНЮЮ кромку меню в точку и ужимает его целиком (меню над пультом)", () => {
    const menu = createTtsPickerMenu();
    // Список во всю длину: голосов на один больше страницы → полная страница строк и листание.
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: voicesOf(MAX_VISIBLE_ROWS + 1) }]));
    const scale = 0.4;
    menu.showAbove(new THREE.Vector3(-0.7, 1.2, -0.9), 0.6, scale);
    expect(menu.isVisible()).toBe(true);
    expect(menu.object.rotation.y).toBeCloseTo(0.6);
    expect(menu.object.scale.x).toBeCloseTo(scale);

    const full = visibleBox(menu);
    expect(full.min.y).toBeCloseTo(1.2, 6);
    expect(full.max.y - full.min.y).toBeCloseTo(TTS_MENU_HEIGHT_M * scale, 6);
    menu.dispose();
  });

  it("короткий список остаётся у пульта: низ на месте, меню просто ниже ростом", () => {
    const menu = createTtsPickerMenu();
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: voicesOf(MAX_VISIBLE_ROWS + 1) }]));
    menu.showAbove(new THREE.Vector3(-0.7, 1.2, -0.9), 0.6, 0.4);
    const full = visibleBox(menu);

    // Пришёл другой список — два голоса: перерисовка сама возвращает низ на место.
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: voicesOf(2) }]));
    const short = visibleBox(menu);
    expect(short.min.y).toBeCloseTo(1.2, 6);
    expect(short.max.y).toBeLessThan(full.max.y - 0.2);
    menu.dispose();
  });

  it("обычный show после меню над пультом — снова в полный размер и без привязки", () => {
    const menu = createTtsPickerMenu();
    menu.showAbove(new THREE.Vector3(-0.7, 1.2, -0.9), 0.6, 0.4);
    menu.show(new THREE.Vector3(1, 2, 3), 0);
    expect(menu.object.scale.x).toBe(1);
    expect(menu.object.position.y).toBeCloseTo(2.5);
    menu.render(stateOf([{ kind: "open" }, { kind: "voice_list", voices: voicesOf(2) }]));
    expect(menu.object.position.y).toBeCloseTo(2.5);
    menu.dispose();
  });
});

// ---------------------------------------------------------------------------
// Размеры над пультом (issue #5827). Меню выбора голоса открывается над пультом
// «ГОЛОС» и ужимается под удобный предел взгляда. С восемью строками на
// странице строка выходила 59 dmm, кнопки — 50 dmm, текст — 14–21 dmm; норма
// мостика (#5550) — цель луча от 64 dmm, текст от 20 dmm.
// ---------------------------------------------------------------------------

describe("tts_picker_menu — над пультом цели и текст по норме VR", () => {
  const placement = consoleMenuPlacement(CONSOLE_AZIMUTH_DEG.voice, TTS_MENU_HEIGHT_M);
  // Мерим с самой дальней от глаз точки меню: его верхняя или нижняя кромка.
  const radius = Math.hypot(placement.bottom.x, placement.bottom.z);
  const topY = placement.bottom.y + TTS_MENU_HEIGHT_M * placement.scale;
  const farthestM = Math.max(
    Math.hypot(radius, topY - OPERATOR_EYE_HEIGHT_M),
    Math.hypot(radius, placement.bottom.y - OPERATOR_EYE_HEIGHT_M)
  );
  const metrics = ttsMenuMetrics();

  it("страница списка — пять строк, и меню рисует ровно страницу", () => {
    expect(MAX_VISIBLE_ROWS).toBe(5);
  });

  it("меню ужато не сильнее, чем в 0,55 раза (с восемью строками было 0,44)", () => {
    expect(placement.scale).toBeGreaterThan(0.55);
    expect(placement.scale).toBeLessThanOrEqual(1);
  });

  it.each(Object.entries(metrics.targets))("цель «%s» — не меньше 64 dmm в обе стороны", (_name, size) => {
    expect(dmm(size.heightM * placement.scale, farthestM)).toBeGreaterThanOrEqual(64);
    expect(dmm(size.widthM * placement.scale, farthestM)).toBeGreaterThanOrEqual(64);
  });

  it.each(Object.entries(metrics.textM))("кегль «%s» — не мельче 20 dmm", (_name, sizeM) => {
    expect(dmm(sizeM * placement.scale, farthestM)).toBeGreaterThanOrEqual(20);
  });

  it("всё, что меню рисует на самом деле, набрано этими кеглями — мельче 20 dmm строки нет", () => {
    const menu = createTtsPickerMenu();
    const ready = stateOf([
      { kind: "open" },
      {
        kind: "voice_list",
        voices: Array.from({ length: MAX_VISIBLE_ROWS + 2 }, (_, i) => ({
          voice_id: `v${i}`,
          display_name: `Голос ${i}`,
          language: "ru-RU",
          gender: "female" as const,
          provider: "yandex"
        })),
        activeVoice: "v0",
        activeProvider: "yandex"
      }
    ]);
    drawn = [];
    drawnFontPx = [];
    for (const state of [
      stateOf([{ kind: "open" }]),
      stateOf([{ kind: "open" }, { kind: "voice_list", voices: [] }]),
      ready,
      ttsPickerReducer(ready, { kind: "select", voiceId: "v1" }),
      ttsPickerReducer(ready, { kind: "preview_sent", requestId: "r1", voiceId: "v1" }),
      ttsPickerReducer(ready, { kind: "apply_sent", voiceId: "v1" })
    ]) {
      menu.render(state);
    }
    // Заголовок, заглушка, строки с подписью и отметкой, кнопки, листание, подвал — десятки надписей.
    expect(drawnFontPx.length).toBeGreaterThan(30);
    const declared = new Set(Object.values(metrics.textM).map((sizeM) => Math.round(sizeM * TTS_MENU_PX_PER_M)));
    for (const [index, fontPx] of drawnFontPx.entries()) {
      expect(declared.has(fontPx), `«${drawn[index]}» набрано кеглем ${fontPx} px`).toBe(true);
      expect(dmm((fontPx / TTS_MENU_PX_PER_M) * placement.scale, farthestM)).toBeGreaterThanOrEqual(20);
    }
    menu.dispose();
  });

  it("плашки не сплющены: пикселей на метр одинаково по ширине и высоте", () => {
    const menu = createTtsPickerMenu();
    const meshes = menu.object.children.filter((child) => (child as THREE.Mesh).isMesh) as THREE.Mesh[];
    expect(meshes.length).toBeGreaterThan(10);
    for (const mesh of meshes) {
      const size = (mesh.geometry as THREE.PlaneGeometry).parameters;
      const canvas = ((mesh.material as THREE.MeshBasicMaterial).map as THREE.CanvasTexture).image as HTMLCanvasElement;
      expect(canvas.width).toBe(Math.round(size.width * TTS_MENU_PX_PER_M));
      expect(canvas.height).toBe(Math.round(size.height * TTS_MENU_PX_PER_M));
    }
    menu.dispose();
  });
});

describe("tts_picker_menu — одинаковая плашка заново не рисуется (issue #5539)", () => {
  const ready = () =>
    stateOf([
      { kind: "open" },
      { kind: "voice_list", voices: VOICES, activeVoice: "alena", activeProvider: "yandex" }
    ]);

  it("повторная отрисовка того же состояния не красит ничего", () => {
    const menu = createTtsPickerMenu();
    menu.render(ready());
    drawn = [];
    menu.render(ready());
    expect(drawn).toEqual([]);
    menu.dispose();
  });

  it("пока голос играет, с каждой порцией звука перерисовывается один подвал", () => {
    const menu = createTtsPickerMenu();
    const playing = ttsPickerReducer(ready(), { kind: "preview_sent", requestId: "r1", voiceId: "alena" });
    menu.render(playing);
    drawn = [];
    menu.render(ttsPickerReducer(playing, { kind: "preview_audio", requestId: "r1", seq: 0, total: 5 }));
    expect(drawn).toEqual(["играет Алёна: часть 1 из 5…"]);
    menu.dispose();
  });

  it("выбор голоса перерисовывает его строку, кнопку «ПРИМЕНИТЬ» и подвал — и только их", () => {
    const menu = createTtsPickerMenu();
    menu.render(ready());
    drawn = [];
    menu.render(ttsPickerReducer(ready(), { kind: "select", voiceId: "filipp" }));
    expect(drawn).toEqual(["Филипп · ru-RU", "yandex · мужской", APPLY_LABEL, "выбран Филипп — нажмите ПРИМЕНИТЬ"]);
    menu.dispose();
  });
});
