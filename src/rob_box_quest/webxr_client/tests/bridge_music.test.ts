import { describe, expect, it } from "vitest";
import { TurnCue } from "../src/ui/bridge_music";

describe("музыка манёвра по курсу робота", () => {
  it("не срабатывает на границе ±π, скачке позы или одном шумном отсчёте", () => {
    const cue = new TurnCue();
    [3.13, -3.13, -3.11, 0, 0.01, 0.15, 0.14].forEach((a, i) => cue.sample(a, 100 * i));
    expect(cue.active(650)).toBe(false);
  });
  it("разгоняет тему в обе стороны и отпускает при остановке и потере телеметрии", () => {
    for (const sign of [-1, 1]) {
      const cue = new TurnCue();
      for (let i = 0; i <= 6; i++) cue.sample(sign * 0.12 * i, i * 120);
      expect(cue.active(750)).toBe(true);
      expect(cue.active(3300)).toBe(false);
      cue.reset();
      expect(cue.active(750)).toBe(false);
    }
  });
});
