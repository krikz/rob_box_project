// Сворачивание пультов (issue #5550): кнопка «СКРЫТЬ» в углу пульта и
// вкладка «ПОКАЗАТЬ …» на её месте. Геометрия, подписи, разбор id и хранение —
// чистые функции; меши проверяем на заглушке canvas (jsdom не реализует
// getContext, как в streams_panel.test.ts).

import { describe, it, expect, beforeAll } from "vitest";
import * as THREE from "three";
import {
  CONSOLE_FOLD_H_M,
  CONSOLE_FOLD_STORAGE_KEY,
  CONSOLE_HIDE_W_M,
  CONSOLE_KEYS,
  CONSOLE_NAMES,
  CONSOLE_SHOW_W_M,
  consoleFoldLabel,
  consoleFoldOffset,
  consoleFoldTargetId,
  consoleFoldWidthM,
  consoleHideRectPx,
  consoleHideReservePx,
  createConsoleFolds,
  parseConsoleFoldTargetId,
  parseHiddenConsoles,
  serializeHiddenConsoles,
  type ConsoleKey,
  type FoldableConsole
} from "../src/scene/console_fold";
import { CONSOLE_DISTANCE_M, CONSOLE_HEIGHT_M, consoleWidthM, dmm } from "../src/scene/console_layout";
import { PointerSystem } from "../src/interaction/pointer";
import { computeButtonLayout, SUPERVISOR_PANEL_H_M, SUPERVISOR_PANEL_W_M } from "../src/scene/supervisor_panel";
import { computeStreamsLayout, STREAMS_PANEL_H_M, STREAMS_PANEL_W_M } from "../src/scene/streams_panel";
import {
  CANVAS_H as VOICE_CANVAS_H,
  CANVAS_W as VOICE_CANVAS_W,
  computePipelineLayout,
  VOICE_PIPELINE_H_M,
  VOICE_PIPELINE_W_M
} from "../src/scene/voice_pipeline_panel";

beforeAll(() => {
  const stubCtx = {
    fillStyle: "",
    strokeStyle: "",
    lineWidth: 1,
    font: "",
    textAlign: "",
    textBaseline: "",
    fillRect: () => {},
    fillText: () => {},
    clearRect: () => {},
    strokeRect: () => {},
    measureText: (t: string) => ({ width: t.length * 7 })
  } as unknown as CanvasRenderingContext2D;
  HTMLCanvasElement.prototype.getContext = function () {
    return stubCtx;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

const PANEL_W_M = consoleWidthM(512 / 640);
const PANEL_H_M = CONSOLE_HEIGHT_M;

/** Пульт-заглушка: группа с видимостью, как у настоящих панелей. */
function fakeConsole(): FoldableConsole {
  const object = new THREE.Group();
  return {
    object,
    widthM: PANEL_W_M,
    heightM: PANEL_H_M,
    setVisible: (visible) => {
      object.visible = visible;
    },
    isVisible: () => object.visible
  };
}

function fakeConsoles(): Record<ConsoleKey, FoldableConsole> {
  return { voice: fakeConsole(), modes: fakeConsole(), streams: fakeConsole() };
}

function memoryStorage(initial: Record<string, string> = {}) {
  const data = new Map(Object.entries(initial));
  return {
    data,
    getItem: (key: string) => data.get(key) ?? null,
    setItem: (key: string, value: string) => {
      data.set(key, value);
    },
    removeItem: (key: string) => {
      data.delete(key);
    }
  };
}

describe("target ids", () => {
  it("round-trip for every console and both actions", () => {
    for (const key of CONSOLE_KEYS) {
      for (const action of ["hide", "show"] as const) {
        expect(parseConsoleFoldTargetId(consoleFoldTargetId(key, action))).toEqual({ key, action });
      }
    }
  });

  it("foreign and malformed ids are not ours", () => {
    for (const id of ["sup:mode:off", "str:toggle:camera_rear", "vpl:drag", "fold:", "fold:voice", "fold:wat:hide", "fold:voice:flip", "fold:voice:hide:x"]) {
      expect(parseConsoleFoldTargetId(id), id).toBeNull();
    }
  });
});

describe("labels", () => {
  it("say what the press will do; the tab names its console", () => {
    for (const key of CONSOLE_KEYS) {
      expect(consoleFoldLabel(key, "hide")).toBe("СКРЫТЬ");
      expect(consoleFoldLabel(key, "show")).toBe(`ПОКАЗАТЬ ${CONSOLE_NAMES[key]}`);
    }
  });
});

describe("geometry on the console plane", () => {
  it("the button and the tab are ray targets of at least 64 dmm", () => {
    expect(dmm(CONSOLE_FOLD_H_M, CONSOLE_DISTANCE_M)).toBeGreaterThanOrEqual(64);
    expect(dmm(CONSOLE_HIDE_W_M, CONSOLE_DISTANCE_M)).toBeGreaterThanOrEqual(64);
  });

  it.each(["hide", "show"] as const)("%s stays inside the console rectangle, in its top right corner", (action) => {
    const offset = consoleFoldOffset(action, PANEL_W_M, PANEL_H_M);
    const halfW = consoleFoldWidthM(action) / 2;
    const halfH = CONSOLE_FOLD_H_M / 2;
    // Внутри прямоугольника пульта: над его верхней кромкой — рамка экрана и крылья ТАРС.
    expect(offset.right + halfW).toBeLessThan(PANEL_W_M / 2);
    expect(offset.up + halfH).toBeLessThan(PANEL_H_M / 2);
    expect(offset.right - halfW).toBeGreaterThan(-PANEL_W_M / 2);
    // Правый верхний угол.
    expect(offset.right).toBeGreaterThan(0);
    expect(PANEL_H_M / 2 - (offset.up + halfH)).toBeLessThan(0.01);
    expect(PANEL_W_M / 2 - (offset.right + halfW)).toBeLessThan(0.01);
  });

  it("the tab appears where the button was: it covers the button", () => {
    const hide = consoleFoldOffset("hide", PANEL_W_M, PANEL_H_M);
    const show = consoleFoldOffset("show", PANEL_W_M, PANEL_H_M);
    expect(show.up).toBeCloseTo(hide.up, 9);
    expect(show.right + CONSOLE_SHOW_W_M / 2).toBeCloseTo(hide.right + CONSOLE_HIDE_W_M / 2, 9);
    expect(show.right - CONSOLE_SHOW_W_M / 2).toBeLessThan(hide.right - CONSOLE_HIDE_W_M / 2);
  });

  it("the hide rect in canvas pixels matches the mesh offset", () => {
    const rect = consoleHideRectPx(512, 640, PANEL_W_M, PANEL_H_M);
    const offset = consoleFoldOffset("hide", PANEL_W_M, PANEL_H_M);
    const pxPerMetre = 640 / PANEL_H_M;
    expect(rect.x + rect.w / 2).toBeCloseTo(256 + offset.right * pxPerMetre, 6);
    expect(rect.y + rect.h / 2).toBeCloseTo(320 - offset.up * pxPerMetre, 6);
    expect(rect.x + rect.w).toBeLessThan(512);
    expect(rect.y).toBeGreaterThan(0);
    const reserve = consoleHideReservePx(640, PANEL_H_M);
    expect(reserve.w).toBeCloseTo(512 - rect.x, 6);
    expect(reserve.h).toBeCloseTo(rect.y + rect.h, 6);
  });
});

describe("console headers leave room for the hide button", () => {
  it("«ГОЛОС»: the header ends left of the button, the progress row starts below it", () => {
    const layout = computePipelineLayout(VOICE_CANVAS_W);
    const hide = consoleHideRectPx(VOICE_CANVAS_W, VOICE_CANVAS_H, VOICE_PIPELINE_W_M, VOICE_PIPELINE_H_M);
    expect(layout.header.x + layout.header.w).toBeLessThanOrEqual(hide.x);
    expect(layout.progress.y).toBeGreaterThanOrEqual(hide.y + hide.h);
  });

  it("«РЕЖИМЫ»: the header ends left of the button, the first mode button starts below it", () => {
    const layout = computeButtonLayout(512, 640);
    const hide = consoleHideRectPx(512, 640, SUPERVISOR_PANEL_W_M, SUPERVISOR_PANEL_H_M);
    expect(layout.header.x + layout.header.w).toBeLessThanOrEqual(hide.x);
    expect(layout.modeButtons[0].rect.y).toBeGreaterThanOrEqual(hide.y + hide.h);
    // Имя пульта (28 px, 6 букв) и режим (22 px, до 13 букв) помещаются в заголовок.
    expect(layout.header.w).toBeGreaterThan(6 * 28 * 0.6 + 13 * 22 * 0.6 + 12);
  });

  it("«ПОТОКИ»: the header ends left of the button, the profile row starts below it", () => {
    const layout = computeStreamsLayout(["camera_rear"], 512, 640);
    const hide = consoleHideRectPx(512, 640, STREAMS_PANEL_W_M, STREAMS_PANEL_H_M);
    expect(layout.header.x + layout.header.w).toBeLessThanOrEqual(hide.x);
    expect(layout.profiles[0].rect.y).toBeGreaterThanOrEqual(hide.y + hide.h);
  });
});

describe("hidden consoles storage", () => {
  it("round-trips in console order", () => {
    expect(parseHiddenConsoles(serializeHiddenConsoles(["streams", "voice"]))).toEqual(["voice", "streams"]);
    expect(parseHiddenConsoles(serializeHiddenConsoles([]))).toEqual([]);
  });

  it("empty or broken storage means every console is shown", () => {
    for (const raw of [null, "", "{", "null", "[]", '{"hidden":"voice"}', '{"hidden":["wat", 3]}']) {
      expect(parseHiddenConsoles(raw), String(raw)).toEqual([]);
    }
  });
});

describe("createConsoleFolds", () => {
  it("the hide button rides inside the console, the tab stands beside it", () => {
    const consoles = fakeConsoles();
    const folds = createConsoleFolds(consoles);
    const targets = folds.targets();
    expect(targets.map((t) => t.id)).toEqual(
      CONSOLE_KEYS.flatMap((key) => [consoleFoldTargetId(key, "hide"), consoleFoldTargetId(key, "show")])
    );
    for (const key of CONSOLE_KEYS) {
      const hide = targets.find((t) => t.id === consoleFoldTargetId(key, "hide"))?.object;
      const show = targets.find((t) => t.id === consoleFoldTargetId(key, "show"))?.object;
      expect(hide?.parent).toBe(consoles[key].object);
      expect(show?.parent).toBeNull();
      // Пульт показан — вкладка не нужна.
      expect(show?.visible).toBe(false);
    }
    expect(folds.tabs()).toHaveLength(CONSOLE_KEYS.length);
    folds.dispose();
  });

  it("hide and show by pointer target; other ids pass through", () => {
    const consoles = fakeConsoles();
    const storage = memoryStorage();
    const folds = createConsoleFolds(consoles, storage);
    const tab = folds.targets().find((t) => t.id === "fold:modes:show")?.object;

    expect(folds.handleSelect("sup:mode:off")).toBe(false);
    expect(folds.handleSelect("fold:modes:hide")).toBe(true);
    expect(folds.isVisible("modes")).toBe(false);
    expect(consoles.modes.object.visible).toBe(false);
    expect(tab?.visible).toBe(true);
    expect(parseHiddenConsoles(storage.getItem(CONSOLE_FOLD_STORAGE_KEY))).toEqual(["modes"]);
    // Остальные пульты не тронуты.
    expect(folds.isVisible("voice")).toBe(true);
    expect(folds.isVisible("streams")).toBe(true);

    expect(folds.handleSelect("fold:modes:show")).toBe(true);
    expect(folds.isVisible("modes")).toBe(true);
    expect(tab?.visible).toBe(false);
    expect(storage.getItem(CONSOLE_FOLD_STORAGE_KEY)).toBeNull();
    folds.dispose();
  });

  it("toggle returns the new state (desktop keys M and P)", () => {
    const folds = createConsoleFolds(fakeConsoles());
    expect(folds.toggle("streams")).toBe(false);
    expect(folds.toggle("streams")).toBe(true);
    folds.dispose();
  });

  it("consoles hidden in the previous session start hidden", () => {
    const consoles = fakeConsoles();
    const storage = memoryStorage({ [CONSOLE_FOLD_STORAGE_KEY]: serializeHiddenConsoles(["streams"]) });
    const folds = createConsoleFolds(consoles, storage);
    expect(folds.isVisible("streams")).toBe(false);
    expect(folds.isVisible("voice")).toBe(true);
    expect(folds.targets().find((t) => t.id === "fold:streams:show")?.object.visible).toBe(true);

    folds.showAll();
    for (const key of CONSOLE_KEYS) expect(folds.isVisible(key)).toBe(true);
    expect(storage.getItem(CONSOLE_FOLD_STORAGE_KEY)).toBeNull();
    folds.dispose();
  });

  it("the tab follows a console that was dragged elsewhere", () => {
    const consoles = fakeConsoles();
    const folds = createConsoleFolds(consoles);
    const tab = folds.targets().find((t) => t.id === "fold:voice:show")?.object as THREE.Mesh;
    const group = consoles.voice.object;
    group.position.set(-0.7, 0.9, -0.8);
    group.rotation.set(-0.6, 0.7, 0, "YXZ");
    folds.syncTab("voice");

    const offset = consoleFoldOffset("show", PANEL_W_M, PANEL_H_M);
    group.updateMatrixWorld(true);
    const expected = new THREE.Vector3(offset.right, offset.up, 0).applyMatrix4(group.matrixWorld);
    // Вкладка лежит на плоскости пульта (с точностью до подъёма над ней) и повёрнута так же.
    expect(tab.position.distanceTo(expected)).toBeLessThan(0.01);
    expect(tab.quaternion.angleTo(group.quaternion)).toBeCloseTo(0, 6);
    folds.dispose();
  });

  it("the pointer gives a press on the hide button to the button, not to the console drag handle", () => {
    const consoles = fakeConsoles();
    const group = consoles.voice.object;
    // Фон пульта — меш во всю панель, как у настоящего пульта «ГОЛОС».
    group.add(new THREE.Mesh(new THREE.PlaneGeometry(PANEL_W_M, PANEL_H_M), new THREE.MeshBasicMaterial()));
    group.position.set(0, 1.6, -1.2);
    const folds = createConsoleFolds(consoles);
    // Как на мостике: пульт и вкладки стоят в одной группе пультов.
    const rig = new THREE.Group();
    rig.add(group, ...folds.tabs());
    rig.updateMatrixWorld(true);

    const selected: string[] = [];
    const pointer = new PointerSystem({ handlers: { onSelect: (id) => selected.push(id) } });
    // Порядок как в captain_bridge.ts: кнопки раньше ручки перетаскивания.
    for (const t of folds.targets()) pointer.addTarget({ id: t.id, object: t.object, draggable: false });
    pointer.addTarget({ id: "vpl:drag", object: group, draggable: true });

    const offset = consoleFoldOffset("hide", PANEL_W_M, PANEL_H_M);
    const aim = new THREE.Vector3(offset.right, offset.up, 0).applyMatrix4(group.matrixWorld);
    const origin = { x: 0, y: 1.6, z: 0 };
    const direction = aim.clone().sub(new THREE.Vector3(origin.x, origin.y, origin.z)).normalize();
    const ray = (pressed: boolean) => ({ origin, direction: { x: direction.x, y: direction.y, z: direction.z }, pressed });
    pointer.update(ray(false));
    expect(pointer.getHovered()).toBe("fold:voice:hide");
    pointer.update(ray(true));
    pointer.update(ray(false));
    expect(selected).toEqual(["fold:voice:hide"]);

    // Пульт скрыт — ни кнопка, ни фон луч больше не ловят: под лучом вкладка.
    folds.handleSelect("fold:voice:hide");
    rig.updateMatrixWorld(true);
    pointer.update(ray(false));
    expect(pointer.getHovered()).toBe("fold:voice:show");
    // Второе нажатие в ту же точку возвращает пульт.
    pointer.update(ray(true));
    pointer.update(ray(false));
    expect(selected).toEqual(["fold:voice:hide", "fold:voice:show"]);
    folds.dispose();
  });
});
