// Снимок сеанса XR для сводки client_report (issues #5539, #5579).
//
// Сценарии: вне VR; слой XRWebGLLayer (размер буфера кадра); слой
// XRProjectionLayer (размер текстуры); шлем не отдал частоту и фовеацию;
// мусор в полях не превращается в числа.

import { describe, it, expect } from "vitest";
import { readXrSnapshot } from "../src/diag/xr_snapshot";

describe("readXrSnapshot", () => {
  it("says the session is not active outside VR", () => {
    expect(readXrSnapshot(null, null)).toEqual({ active: false });
    expect(readXrSnapshot(undefined, { fixedFoveation: 1 })).toEqual({ active: false });
  });

  it("reads rate, foveation, framebuffer and visibility of an XRWebGLLayer session", () => {
    const snapshot = readXrSnapshot(
      { frameRate: 72, visibilityState: "visible" },
      { fixedFoveation: 1, framebufferWidth: 3616, framebufferHeight: 1920 }
    );
    expect(snapshot).toEqual({
      active: true,
      frameRateHz: 72,
      foveation: 1,
      fbWidth: 3616,
      fbHeight: 1920,
      visibility: "visible"
    });
  });

  it("takes the texture size of an XRProjectionLayer", () => {
    const snapshot = readXrSnapshot(
      { frameRate: 90, visibilityState: "visible-blurred" },
      { fixedFoveation: 0.5, textureWidth: 2064, textureHeight: 2208 }
    );
    expect(snapshot.fbWidth).toBe(2064);
    expect(snapshot.fbHeight).toBe(2208);
    expect(snapshot.foveation).toBe(0.5);
    expect(snapshot.visibility).toBe("visible-blurred");
  });

  it("leaves out what the headset does not give", () => {
    expect(readXrSnapshot({}, null)).toEqual({ active: true });
    expect(readXrSnapshot({ frameRate: undefined }, { fixedFoveation: null })).toEqual({ active: true });
  });

  it("does not turn junk into numbers", () => {
    const snapshot = readXrSnapshot(
      { frameRate: "fast", visibilityState: "sleeping" },
      { fixedFoveation: Number.NaN, framebufferWidth: 0, framebufferHeight: -5 }
    );
    expect(snapshot).toEqual({ active: true });
  });

  it("keeps foveation within 0..1", () => {
    expect(readXrSnapshot({}, { fixedFoveation: 3 }).foveation).toBe(1);
    expect(readXrSnapshot({}, { fixedFoveation: -1 }).foveation).toBe(0);
  });

  it("needs both sides of the framebuffer", () => {
    expect(readXrSnapshot({}, { framebufferWidth: 3616 })).toEqual({ active: true });
  });
});
