// Кто рисует кадр в сеансе XR (issue #5539): `scene/xr_render_loop.ts`.
//
// Настоящий WebGLRenderer в jsdom не поднять, поэтому циклы рендерера здесь —
// модель three.js r170 (WebGLRenderer.js): `setAnimationLoop(callback)`
// запускает оконный цикл всегда, начало сеанса XR его останавливает, конец
// сеанса — запускает снова.
//
// Сценарии:
//   - после передачи цикла оконный цикл рендерера в сеансе XR не идёт;
//   - прежний порядок (setSession → setAnimationLoop) оставлял его работать —
//     это и был дефект;
//   - свой десктопный цикл остановлен до того, как рендерер получил кадр;
//   - сеанс не поднялся — всё возвращено, ошибка дошла до вызывающего;
//   - конец сеанса: рисует только десктопный цикл мостика;
//   - вызов отрисовки без кадра XR в сеансе XR — чужой.

import { describe, it, expect } from "vitest";
import {
  handRenderLoopToXr,
  isStrayRender,
  takeRenderLoopFromXr,
  type RenderFrame,
  type XrLoopRenderer
} from "../src/scene/xr_render_loop";

class FakeRenderer implements XrLoopRenderer {
  /** Оконный цикл three.js (`animation` в WebGLRenderer.js) идёт. */
  windowLoopRunning = false;
  callback: RenderFrame | null = null;
  presenting = false;
  refuseSession = false;
  readonly calls: string[];

  constructor(calls: string[]) {
    this.calls = calls;
  }

  setAnimationLoop(callback: RenderFrame | null): void {
    this.calls.push(callback ? "setAnimationLoop(frame)" : "setAnimationLoop(null)");
    this.callback = callback;
    // WebGLRenderer.setAnimationLoop: (callback === null) ? animation.stop() : animation.start()
    this.windowLoopRunning = callback !== null;
  }

  readonly xr = {
    enabled: false,
    setSession: async (_session: XRSession | null): Promise<void> => {
      this.calls.push("setSession");
      await Promise.resolve();
      if (this.refuseSession) throw new Error("xr refused");
      this.presenting = true;
      // Событие sessionstart → onXRSessionStart → animation.stop()
      this.windowLoopRunning = false;
    }
  };

  /** Событие sessionend → onXRSessionEnd → animation.start() */
  endSession(): void {
    this.presenting = false;
    this.windowLoopRunning = true;
  }
}

function setup(): {
  renderer: FakeRenderer;
  calls: string[];
  desktop: { running: boolean; start(): void; stop(): void };
  renderFrame: RenderFrame;
} {
  const calls: string[] = [];
  const desktop = {
    running: true,
    start(): void {
      calls.push("desktop.start");
      desktop.running = true;
    },
    stop(): void {
      calls.push("desktop.stop");
      desktop.running = false;
    }
  };
  return { renderer: new FakeRenderer(calls), calls, desktop, renderFrame: () => undefined };
}

const SESSION = {} as XRSession;

describe("handRenderLoopToXr", () => {
  it("leaves no window loop running during the XR session", async () => {
    const { renderer, desktop, renderFrame } = setup();
    await handRenderLoopToXr(renderer, SESSION, renderFrame, desktop);
    expect(renderer.presenting).toBe(true);
    expect(renderer.xr.enabled).toBe(true);
    expect(renderer.callback).toBe(renderFrame);
    expect(renderer.windowLoopRunning).toBe(false);
    expect(desktop.running).toBe(false);
  });

  it("the old order (setSession, then setAnimationLoop) left the window loop running — the defect", async () => {
    const { renderer, renderFrame } = setup();
    renderer.xr.enabled = true;
    await renderer.xr.setSession(SESSION);
    renderer.setAnimationLoop(renderFrame);
    expect(renderer.presenting).toBe(true);
    expect(renderer.windowLoopRunning).toBe(true);
  });

  it("stops the desktop loop before the renderer gets the frame, and assigns it before the session", async () => {
    const { renderer, calls, desktop, renderFrame } = setup();
    await handRenderLoopToXr(renderer, SESSION, renderFrame, desktop);
    expect(calls).toEqual(["desktop.stop", "setAnimationLoop(frame)", "setSession"]);
  });

  it("restores everything and passes the error on when the session does not start", async () => {
    const { renderer, calls, desktop, renderFrame } = setup();
    renderer.refuseSession = true;
    await expect(handRenderLoopToXr(renderer, SESSION, renderFrame, desktop)).rejects.toThrow("xr refused");
    expect(renderer.xr.enabled).toBe(false);
    expect(renderer.callback).toBeNull();
    expect(renderer.windowLoopRunning).toBe(false);
    expect(desktop.running).toBe(true);
    expect(calls).toEqual([
      "desktop.stop",
      "setAnimationLoop(frame)",
      "setSession",
      "setAnimationLoop(null)",
      "desktop.start"
    ]);
  });
});

describe("takeRenderLoopFromXr", () => {
  it("after the session only the desktop loop of the bridge draws", async () => {
    const { renderer, desktop, renderFrame } = setup();
    await handRenderLoopToXr(renderer, SESSION, renderFrame, desktop);
    renderer.endSession();
    // Конец сеанса запустил оконный цикл three.js с прежним кадром.
    expect(renderer.windowLoopRunning).toBe(true);
    takeRenderLoopFromXr(renderer, desktop);
    expect(renderer.windowLoopRunning).toBe(false);
    expect(renderer.callback).toBeNull();
    expect(renderer.xr.enabled).toBe(false);
    expect(desktop.running).toBe(true);
  });
});

describe("isStrayRender", () => {
  it("a call without an XR frame during an XR session is stray", () => {
    expect(isStrayRender(true, undefined)).toBe(true);
    expect(isStrayRender(true, null)).toBe(true);
  });

  it("the XR loop passes the frame — that is the frame to draw", () => {
    expect(isStrayRender(true, {})).toBe(false);
  });

  it("outside VR the desktop loop draws without any XR frame", () => {
    expect(isStrayRender(false, undefined)).toBe(false);
    expect(isStrayRender(false, {})).toBe(false);
  });
});
