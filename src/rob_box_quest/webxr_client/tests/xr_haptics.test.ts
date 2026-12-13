// Отклик контроллера на события руля (#5550): толчки, выбор толчка и вызов привода.

import { describe, expect, it, vi } from "vitest";
import { HAPTIC_PATTERNS, armedCue, playHaptic, refusalCue } from "../src/input/xr_haptics";

function controller(handedness: string, actuator: unknown) {
  return { handedness, gamepad: { hapticActuators: actuator === undefined ? [] : [actuator] } };
}

describe("толчки", () => {
  it("каждый короче полусекунды, сила в пределах привода", () => {
    for (const [cue, pulse] of Object.entries(HAPTIC_PATTERNS)) {
      expect(pulse.durationMs, cue).toBeGreaterThanOrEqual(40);
      expect(pulse.durationMs, cue).toBeLessThanOrEqual(500);
      expect(pulse.intensity, cue).toBeGreaterThan(0);
      expect(pulse.intensity, cue).toBeLessThanOrEqual(1);
    }
  });

  it("три отклика различимы на ощупь: каждый следующий хотя бы втрое длиннее или вдвое сильнее", () => {
    const { armed, blocked, lost } = HAPTIC_PATTERNS;
    // «Есть» — самый короткий; «нельзя» — заметно длиннее; «потерял» — самый долгий и самый сильный.
    expect(blocked.durationMs).toBeGreaterThanOrEqual(armed.durationMs * 3);
    expect(lost.durationMs).toBeGreaterThanOrEqual(blocked.durationMs * 1.8);
    expect(lost.intensity).toBe(1);
    expect(lost.intensity).toBeGreaterThanOrEqual(blocked.intensity * 2);
    expect(blocked.intensity).toBeLessThan(armed.intensity);
  });
});

describe("armedCue: отклик на подтверждённый руль", () => {
  it("плитка перешла в ARM — один раз", () => {
    expect(armedCue("waiting", "armed")).toBe("armed");
    expect(armedCue("disarmed", "armed")).toBe("armed");
    expect(armedCue("armed", "armed")).toBeNull();
  });

  it("ожидание руля и снятие взвода сами по себе откликом не сопровождаются", () => {
    expect(armedCue("disarmed", "waiting")).toBeNull();
    expect(armedCue("armed", "disarmed")).toBeNull();
    expect(armedCue("waiting", "disarmed")).toBeNull();
    expect(armedCue("disarmed", "disarmed")).toBeNull();
  });
});

describe("refusalCue: взвод сняли или клик отклонили", () => {
  it("стик был взведён — руль потерян; взвода не было — отказ на клик", () => {
    expect(refusalCue(true)).toBe("lost");
    expect(refusalCue(false)).toBe("blocked");
  });
});

describe("playHaptic: вызов привода контроллера", () => {
  it("толкает только контроллер названной руки, одним вызовом привода", () => {
    const right = { pulse: vi.fn() };
    const left = { pulse: vi.fn() };

    const sent = playHaptic([controller("left", left), controller("right", right)], "lost", "right");

    expect(sent).toBe(1);
    expect(right.pulse).toHaveBeenCalledTimes(1);
    expect(right.pulse).toHaveBeenCalledWith(HAPTIC_PATTERNS.lost.intensity, HAPTIC_PATTERNS.lost.durationMs);
    expect(left.pulse).not.toHaveBeenCalled();
  });

  it("привод настольного Chrome (playEffect) получает ту же силу и длительность", () => {
    const vibration = { playEffect: vi.fn() };
    const source = { handedness: "right", gamepad: { hapticActuators: [], vibrationActuator: vibration } };

    expect(playHaptic([source], "blocked", "right")).toBe(1);

    const pulse = HAPTIC_PATTERNS.blocked;
    expect(vibration.playEffect).toHaveBeenCalledWith("dual-rumble", {
      duration: pulse.durationMs,
      strongMagnitude: pulse.intensity,
      weakMagnitude: pulse.intensity
    });
  });

  it("привода нет, контроллера нет или источник без геймпада — тихо ничего не делает", () => {
    expect(playHaptic([], "lost", "right")).toBe(0);
    expect(playHaptic([controller("right", undefined)], "lost", "right")).toBe(0);
    expect(playHaptic([{ handedness: "right" }], "lost", "right")).toBe(0);
    expect(playHaptic([{ handedness: "right", gamepad: null }], "lost", "right")).toBe(0);
    expect(playHaptic([controller("left", { pulse: vi.fn() })], "lost", "right")).toBe(0);
  });

  it("отказ привода — брошенная ошибка или отклонённое обещание — клиента не роняет", async () => {
    const throwing = {
      pulse: vi.fn(() => {
        throw new Error("controller asleep");
      })
    };
    const rejecting = { pulse: vi.fn(() => Promise.reject(new Error("not allowed"))) };

    expect(() => playHaptic([controller("right", throwing)], "armed", "right")).not.toThrow();
    expect(() => playHaptic([controller("right", rejecting)], "armed", "right")).not.toThrow();
    // Отклонённое обещание перехвачено: до конца теста необработанных отказов нет.
    await new Promise((resolve) => setTimeout(resolve, 0));
    expect(rejecting.pulse).toHaveBeenCalledTimes(1);
  });
});
