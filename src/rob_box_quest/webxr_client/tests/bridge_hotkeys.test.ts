import { describe, it, expect } from "vitest";
import { bridgeHotkey } from "../src/input/bridge_hotkeys";
import { WALK_KEYS } from "../src/input/desktop_walk";

const ev = (key: string, code: string, mods: Record<string, boolean> = {}) => ({ key, code, ...mods });

describe("bridgeHotkey", () => {
  it("uses physical R and V and respects browser shortcuts", () => {
    expect(bridgeHotkey(ev("к", "KeyR"))).toBe("reset_layout");
    expect(bridgeHotkey(ev("м", "KeyV"))).toBe("tts_picker");
    expect(bridgeHotkey(ev("r", "KeyR", { ctrlKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("v", "KeyV", { metaKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("g", "KeyG", { altKey: true }))).toBeNull();
  });

  it("maps R / V / G / Shift+G / P / K", () => {
    expect(bridgeHotkey(ev("r", "KeyR"))).toBe("reset_layout");
    expect(bridgeHotkey(ev("V", "KeyV"))).toBe("tts_picker");
    expect(bridgeHotkey(ev("g", "KeyG"))).toBe("nav_aim");
    expect(bridgeHotkey(ev("G", "KeyG", { shiftKey: true }))).toBe("nav_cancel");
    expect(bridgeHotkey(ev("p", "KeyP"))).toBe("streams_panel");
    expect(bridgeHotkey(ev("k", "KeyK"))).toBe("floor_plan");
    expect(bridgeHotkey(ev("K", "KeyK", { shiftKey: true }))).toBe("floor_plan");
  });

  it("G, P and K work in the Russian layout (by physical key)", () => {
    expect(bridgeHotkey(ev("п", "KeyG"))).toBe("nav_aim");
    expect(bridgeHotkey(ev("з", "KeyP"))).toBe("streams_panel");
    expect(bridgeHotkey(ev("л", "KeyK"))).toBe("floor_plan");
  });

  it("K (floor plan, issue #5766) with Ctrl/Cmd/Alt is left to the browser; autorepeat ignored", () => {
    expect(bridgeHotkey(ev("k", "KeyK", { ctrlKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("k", "KeyK", { metaKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("k", "KeyK", { altKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("k", "KeyK", { repeat: true }))).toBeNull();
    // Буква «k» с другой физической клавиши — не план.
    expect(bridgeHotkey(ev("k", "KeyL"))).toBeNull();
  });

  it("U — экран «ГОЛОВА» (#5895), в русской раскладке это «Г»; с Ctrl/Cmd/Alt и автоповтор — браузеру", () => {
    expect(bridgeHotkey(ev("u", "KeyU"))).toBe("mind_panel");
    expect(bridgeHotkey(ev("г", "KeyU"))).toBe("mind_panel");
    expect(bridgeHotkey(ev("U", "KeyU", { shiftKey: true }))).toBe("mind_panel");
    expect(bridgeHotkey(ev("u", "KeyU", { ctrlKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("u", "KeyU", { metaKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("u", "KeyU", { altKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("u", "KeyU", { repeat: true }))).toBeNull();
  });

  it("P with Ctrl/Cmd/Alt is left to the browser (print etc.); autorepeat ignored", () => {
    expect(bridgeHotkey(ev("p", "KeyP", { ctrlKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("p", "KeyP", { metaKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("p", "KeyP", { altKey: true }))).toBeNull();
    expect(bridgeHotkey(ev("p", "KeyP", { repeat: true }))).toBeNull();
  });

  it("does not steal walk / teleop / other panel keys", () => {
    for (const code of WALK_KEYS) {
      const key = code.startsWith("Key") ? code.slice(3).toLowerCase() : "Shift";
      expect(bridgeHotkey(ev(key, code))).toBeNull();
    }
    for (const [key, code] of [
      ["e", "KeyE"],
      ["m", "KeyM"],
      ["h", "KeyH"],
      [" ", "Space"],
      ["ArrowUp", "ArrowUp"]
    ]) {
      expect(bridgeHotkey(ev(key, code))).toBeNull();
    }
  });
});
