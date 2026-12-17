// Глубина поверх главного экрана (#5785): штамп съёмки в JPEG, подбор пары «цвет + глубина», галочка и прозрачность,
// поток глубины по требованию слоя.

import { afterEach, beforeAll, describe, expect, it, vi } from "vitest";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { jpegStampSeconds, stampJpeg } from "../src/state/frame_stamp";
import {
  DEPTH_OPACITY_DEFAULT,
  DEPTH_OVERLAY_STORAGE_KEY,
  depthJoinsColor,
  opacityWords,
  parseDepthOverlaySettings,
  pickDepthFrame,
  snapOpacity,
  stepOpacity
} from "../src/state/depth_pairing";
import {
  DEPTH_COLOR_STALE_MS,
  DEPTH_LESS_TARGET_ID,
  DEPTH_MORE_TARGET_ID,
  DEPTH_TOGGLE_TARGET_ID,
  createDepthOverlay
} from "../src/scene/depth_overlay";
import { DETECTIONS_TOGGLE_TARGET_ID, createDetectionOverlay } from "../src/scene/detection_overlay";
import { SubscriptionManager, type SubscriptionTransport } from "../src/state/subscription_manager";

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

afterEach(() => {
  vi.unstubAllGlobals();
});

const SIZE = { width: 4.8, height: 2.7 };
/** Минимальный «JPEG»: SOI, немного данных, EOI — для штампа важны только первые байты. */
const BARE_JPEG = new Uint8Array([0xff, 0xd8, 0xff, 0xdb, 0x00, 0x04, 0x00, 0x00, 0xff, 0xd9]);

function jpegAt(seconds: number): Uint8Array {
  return stampJpeg(BARE_JPEG, seconds);
}

describe("штамп съёмки в JPEG (как у консоли, streams/frame_stamp.py)", () => {
  it("читается то, что кладёт консоль: «rbts:<секунды>» сразу после SOI", () => {
    const text = "rbts:1797468556.475123";
    const segment = [0xff, 0xfe, 0x00, text.length + 2, ...Array.from(text, (ch) => ch.charCodeAt(0))];
    const fromConsole = new Uint8Array([0xff, 0xd8, ...segment, ...BARE_JPEG.subarray(2)]);
    expect(jpegStampSeconds(fromConsole)).toBeCloseTo(1797468556.475123, 6);
    expect(jpegStampSeconds(jpegAt(12.5))).toBe(12.5);
    expect(jpegStampSeconds(BARE_JPEG)).toBeNull();
    expect(jpegStampSeconds(new Uint8Array([0x89, 0x50, 0x4e, 0x47]))).toBeNull();
    expect(stampJpeg(jpegAt(1), 2)).toEqual(jpegAt(1)); // второй штамп не ставится
  });
});

describe("пара «цвет + глубина» и прозрачность", () => {
  it("глубина — ближайшая по штампу и не дальше 120 мс; у цвета нет штампа — пары нет", () => {
    const frames = [
      { stampS: 10.0, frame: "a" },
      { stampS: 10.2, frame: "b" },
      { stampS: 10.4, frame: "c" }
    ];
    expect(pickDepthFrame(frames, 10.21)?.frame).toBe("b");
    expect(pickDepthFrame(frames, 10.31)?.frame).toBe("c");
    expect(pickDepthFrame(frames, 10.65)).toBeNull();
    expect(pickDepthFrame(frames, null)).toBeNull();
  });

  it("глубина пришла позже своего цвета — ложится к цвету на экране; к чужому — только ближе показанной и в запасе", () => {
    expect(depthJoinsColor(99.998, 100.0, null)).toBe(true); // пара кадру на экране
    expect(depthJoinsColor(99.8, 100.0, null)).toBe(false); // отстала на кадр, слой не виден — не встаёт
    expect(depthJoinsColor(99.8, 100.0, 99.6)).toBe(true); // слой виден со старой — новая ближе и в запасе 250 мс
    expect(depthJoinsColor(99.8, 100.0, 99.9)).toBe(false); // показанная ближе
    expect(depthJoinsColor(99.7, 100.0, 99.6)).toBe(false); // дальше запаса
    expect(depthJoinsColor(100.0, null, null)).toBe(false); // цвета на экране нет
  });

  it("«ползунок» — ступени 20…100 %, края держатся; сохранённое битое — выключено и 60 %", () => {
    expect(stepOpacity(0.6, 1)).toBe(0.8);
    expect(stepOpacity(1, 1)).toBe(1);
    expect(stepOpacity(0.2, -1)).toBe(0.2);
    expect(snapOpacity(0.55)).toBe(0.6);
    expect(opacityWords(0.4)).toBe("40 %");
    expect(parseDepthOverlaySettings('{"on":true,"opacity":0.8}')).toEqual({ on: true, opacity: 0.8 });
    expect(parseDepthOverlaySettings("{oops")).toEqual({ on: false, opacity: DEPTH_OPACITY_DEFAULT });
    expect(parseDepthOverlaySettings('{"on":1,"opacity":0.33}')).toEqual({ on: false, opacity: DEPTH_OPACITY_DEFAULT });
  });
});

function fakeBitmaps(): { closed: number } {
  const counter = { closed: 0 };
  vi.stubGlobal("createImageBitmap", async () => ({
    width: 640,
    height: 360,
    close: () => {
      counter.closed += 1;
    }
  }));
  return counter;
}

const flush = (): Promise<void> => new Promise((resolve) => setTimeout(resolve, 0));

describe("createDepthOverlay", () => {
  it("keeps depth on the inset and restores opacity controls on the main screen", () => {
    const overlay = createDepthOverlay({ size: SIZE });
    overlay.select(DEPTH_TOGGLE_TARGET_ID);
    overlay.setSize(1.44, 0.81);
    expect(Math.abs(overlay.toggle.position.x) + 0.45).toBeLessThan(0.72);
    expect(overlay.toggle.position.y).toBeLessThan(0);
    expect(Math.abs(overlay.toggle.position.y) + 0.08).toBeLessThan(0.405);
    expect(overlay.more.visible || overlay.less.visible).toBe(false);
    overlay.select(DEPTH_LESS_TARGET_ID);
    expect(overlay.opacity()).toBe(DEPTH_OPACITY_DEFAULT);
    overlay.setSize(SIZE.width, SIZE.height);
    expect(overlay.more.visible && overlay.less.visible).toBe(true);
    overlay.dispose();
  });

  it("галочка за «РАМКИ», прозрачность видна только при включённом слое, изменения уходят наружу", () => {
    const overlay = createDepthOverlay({ size: SIZE });
    const detections = createDetectionOverlay({ size: SIZE });
    const changes: Array<[boolean, number]> = [];
    overlay.onChange((on, opacity) => changes.push([on, opacity]));
    expect(overlay.toggle.position.x).toBeGreaterThan(detections.toggle.position.x + 0.9);
    expect(overlay.toggle.position.y).toBeCloseTo(detections.toggle.position.y, 6);
    expect(overlay.less.visible).toBe(false);
    expect(overlay.select(DEPTH_MORE_TARGET_ID)).toBe(true);
    expect(changes).toEqual([]); // выключенный слой прозрачность не крутит
    overlay.select(DEPTH_TOGGLE_TARGET_ID);
    expect([overlay.enabled(), overlay.less.visible, overlay.more.visible]).toEqual([true, true, true]);
    overlay.select(DEPTH_MORE_TARGET_ID);
    overlay.select(DEPTH_LESS_TARGET_ID);
    overlay.select(DEPTH_LESS_TARGET_ID);
    expect(changes).toEqual([
      [true, 0.4],
      [true, 0.6],
      [true, 0.4],
      [true, 0.2]
    ]);
    // Слой — раньше остальных прозрачных: кнопки и подписи поверх него.
    expect(overlay.mesh.renderOrder).toBeLessThan(overlay.toggle.renderOrder);
    expect(overlay.select(DETECTIONS_TOGGLE_TARGET_ID)).toBe(false);
    overlay.dispose();
    detections.dispose();
  });

  it("слой виден только с парой по штампам; кадры без пары или без цвета — гаснет", async () => {
    const counter = fakeBitmaps();
    const overlay = createDepthOverlay({ size: SIZE });
    overlay.setEnabled(true);
    overlay.noteColor(jpegAt(100.0), 0);
    expect(overlay.view().visible).toBe(false); // глубины ещё нет
    overlay.ingestDepth(jpegAt(100.02));
    await flush();
    overlay.noteColor(jpegAt(100.0), 10);
    expect(overlay.view()).toMatchObject({ visible: true, frames: 1, gapMs: 20 });
    overlay.noteColor(jpegAt(100.2), 15); // глубина отстала на кадр — показанная пара держится (запас 250 мс)
    expect(overlay.view()).toMatchObject({ visible: true, gapMs: 180 });
    overlay.noteColor(jpegAt(100.5), 20); // цвет ушёл далеко вперёд — глубина от другого положения робота
    expect(overlay.view().visible).toBe(false);
    overlay.noteColor(BARE_JPEG, 30); // цвет без штампа — пары нет
    expect(overlay.view().visible).toBe(false);
    overlay.noteColor(jpegAt(100.0), 40);
    expect(overlay.view().visible).toBe(true);
    overlay.noteColor(BARE_JPEG, 45); // и при показанной паре цвет без штампа гасит слой
    expect(overlay.view().visible).toBe(false);
    overlay.noteColor(jpegAt(100.0), 40);
    overlay.tick(40 + DEPTH_COLOR_STALE_MS + 1); // камера замолчала
    expect(overlay.view().visible).toBe(false);
    for (let i = 1; i <= 5; i += 1) {
      overlay.ingestDepth(jpegAt(100 + i * 0.2));
      await flush();
    }
    expect(overlay.view().frames).toBe(4); // в запасе — не больше четырёх, старые закрыты
    expect(counter.closed).toBeGreaterThanOrEqual(1);
    overlay.setEnabled(false);
    expect(overlay.view()).toMatchObject({ visible: false, frames: 0 });
    overlay.ingestDepth(jpegAt(200));
    await flush();
    expect(overlay.view().frames).toBe(0); // выключенный слой ничего не декодирует
    overlay.dispose();
  });

  it("глубина приходит на 80 мс позже своего цвета, как на роботе (замер 17.12): слой встаёт и не мигает", async () => {
    fakeBitmaps();
    const overlay = createDepthOverlay({ size: SIZE });
    overlay.setEnabled(true);
    const visible: boolean[] = [];
    for (let i = 0; i < 6; i += 1) {
      const colorS = 100 + i * 0.2; // 5 кадров в секунду
      overlay.noteColor(jpegAt(colorS), i * 200);
      visible.push(overlay.view().visible);
      overlay.ingestDepth(jpegAt(colorS - 0.002)); // штамп пары — на 2 мс раньше, приходит позже
      await flush();
      overlay.tick(i * 200 + 80);
      visible.push(overlay.view().visible);
      expect(overlay.view().gapMs).toBe(2);
    }
    // До первой глубины слоя нет; дальше между приходом цвета и его глубины держится прошлая пара (200 мс < 250).
    expect(visible).toEqual([false, ...Array<boolean>(11).fill(true)]);
    overlay.tick(1000 + 1500 + 1); // камера замолчала
    expect(overlay.view().visible).toBe(false);
    overlay.ingestDepth(jpegAt(101.2)); // запоздавшая глубина к замолчавшему цвету не ложится
    await flush();
    expect(overlay.view().visible).toBe(false);
    overlay.dispose();
  });

  it("кадр глубины без штампа не берётся — пары с ним не подобрать", async () => {
    fakeBitmaps();
    const overlay = createDepthOverlay({ size: SIZE });
    overlay.setEnabled(true);
    overlay.ingestDepth(BARE_JPEG);
    await flush();
    expect(overlay.view().frames).toBe(0);
    overlay.dispose();
  });
});

class FakeTransport implements SubscriptionTransport {
  calls: string[] = [];
  subscribe(topic: string): void {
    this.calls.push(`sub ${topic}`);
  }
  unsubscribe(topic: string): void {
    this.calls.push(`unsub ${topic}`);
  }
}

describe("поток глубины — пока слой включён", () => {
  it("выключенный на пульте поток подписан, пока нужен слою; ожидание его снимает", () => {
    const manager = new SubscriptionManager({
      topics: ["camera_rear", "camera_oak_depth", "robot_status"],
      mainVideoTopic: "camera_rear",
      serviceTopics: ["robot_status"]
    });
    manager.applyProfile("internet"); // глубина на пульте выключена
    const transport = new FakeTransport();
    manager.attach(transport);
    expect(transport.calls).not.toContain("sub camera_oak_depth");
    manager.setRequired("camera_oak_depth", true);
    expect(transport.calls).toContain("sub camera_oak_depth");
    expect(manager.config("camera_oak_depth")?.enabled).toBe(false); // пульт не тронут
    manager.setStandby(true);
    expect(transport.calls.at(-1)).toBe("unsub camera_oak_depth");
    manager.setStandby(false);
    expect(transport.calls.at(-1)).toBe("sub camera_oak_depth");
    manager.setRequired("camera_oak_depth", false);
    expect(transport.calls.at(-1)).toBe("unsub camera_oak_depth");
  });
});

describe("проводка", () => {
  const here = dirname(fileURLToPath(import.meta.url));
  const main = readFileSync(join(here, "../src/main.ts"), "utf8");
  const bridge = readFileSync(join(here, "../src/scene/captain_bridge.ts"), "utf8");

  it("мостик: слой на главном экране, цвет и глубина идут в него, луч и тик", () => {
    expect(bridge).toContain("mainScreen.mesh.add(depthOverlay.object);");
    expect(bridge).toContain("depthOverlay.noteColor(jpeg, performance.now());");
    expect(bridge).toContain("if (topic === DEPTH_OVERLAY_TOPIC) depthOverlay.ingestDepth(jpeg);");
    expect(bridge).toContain("depthOverlay.setSize(rect.width, rect.height);");
    expect(bridge).toContain("depthOverlay.tick(now);");
    expect(bridge.indexOf("detectionOverlay.select(id)")).toBeLessThan(bridge.indexOf("depthOverlay.select(id)"));
  });

  it("симулятор: глубина доезжает позже своего кадра цвета, как на роботе", () => {
    const mock = readFileSync(join(here, "../src/dev/mock_robot.ts"), "utf8");
    expect(mock).toContain('cameraStream(0x1004, "/camera/camera/depth/image_rect_raw", "глубина OAK-D", SIM_DEPTH_LAG_MS)');
    expect(mock).toContain("export const SIM_DEPTH_LAG_MS = 80;");
  });

  it("main: настройки в localStorage, поток глубины по требованию слоя", () => {
    expect(main).toContain("parseDepthOverlaySettings(browserStorage()?.getItem(DEPTH_OVERLAY_STORAGE_KEY) ?? null)");
    expect(main).toContain("subs.setRequired(DEPTH_OVERLAY_TOPIC, depthSettings.on);");
    expect(main).toContain("subs.setRequired(DEPTH_OVERLAY_TOPIC, on);");
    expect(DEPTH_OVERLAY_STORAGE_KEY).toBe("robbox.depth_overlay");
  });
});
