import { afterEach, describe, expect, it, vi } from "vitest";
import { createDesktopTeleop } from "../src/input/desktop_teleop";
import { TeleopFSM } from "../src/input/teleop_fsm";
import { createXrTeleop } from "../src/input/xr_teleop";

const key = (code: string, type = "keydown", repeat = false): void => {
  window.dispatchEvent(new KeyboardEvent(type, { code, repeat }));
};

describe("desktop stop", () => {
  let destroy: () => void;
  afterEach(() => destroy());

  function setup() {
    const fsm = new TeleopFSM();
    const onEmergency = vi.fn(() => fsm.triggerEmergency("ui_button"));
    const onRelease = vi.fn();
    const permissions = { allowed: true };
    const input = createDesktopTeleop({ fsm, onEmergency, onRelease, canDrive: () => permissions.allowed });
    destroy = input.destroy;
    return { input, fsm, onEmergency, onRelease, permissions };
  }

  it("sends E on keydown even if both edges occur between ticks, once per press", () => {
    const { onEmergency } = setup();
    key("KeyE");
    key("KeyE", "keydown", true);
    key("KeyE", "keyup");
    expect(onEmergency).toHaveBeenCalledTimes(1);
    key("KeyE");
    expect(onEmergency).toHaveBeenCalledTimes(2);
  });

  it("releasing E cannot re-arm held Space, even on keyboard repeat", () => {
    const { fsm } = setup();
    key("Space");
    key("ArrowUp");
    expect(fsm.tick(1000)?.type).toBe("twist");
    key("KeyE");
    key("KeyE", "keyup");
    key("Space", "keydown", true);
    key("ArrowUp", "keydown", true);
    expect(fsm.tick(5000)).toBeNull();
    expect(fsm.heartbeatCmd(5000)).toBeNull();
    key("Space", "keyup");
    key("Space");
    expect(fsm.tick(6000)?.cmd).toMatchObject({ linear: { x: 0 } });
  });

  it("drops motion on blur, sends stop promptly, needs a fresh press", () => {
    const { fsm, onRelease } = setup();
    key("ArrowUp");
    key("Space");
    window.dispatchEvent(new Event("blur"));
    expect(fsm.tick(1000)?.cmd).toMatchObject({ deadman: false, linear: { x: 0 } });
    expect(onRelease).toHaveBeenCalledOnce();
    key("Space", "keydown", true);
    expect(fsm.tick(1500)).toBeNull();
  });

  it("does not turn Space on a focused button into a drive command", () => {
    const { fsm } = setup();
    const button = document.createElement("button");
    document.body.appendChild(button);
    try {
      button.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", bubbles: true }));
      expect(fsm.tick(1000)).toBeNull();
    } finally {
      button.remove();
    }
  });

  it("a dialog blocks motion but never emergency stop", () => {
    const { fsm, permissions, onEmergency } = setup();
    permissions.allowed = false;
    key("ArrowUp");
    key("Space");
    expect(fsm.tick(1000)).toBeNull();
    key("KeyE");
    expect(onEmergency).toHaveBeenCalledOnce();
  });
});

describe("controller loss", () => {
  function setup() {
    const left = { handedness: "left", gamepad: { connected: false } };
    const right = { handedness: "right", gamepad: { connected: false } };
    const session = Object.assign(new EventTarget(), { inputSources: [left, right], visibilityState: "visible" });
    const onInterrupt = vi.fn();
    const handle = createXrTeleop({ session: session as unknown as XRSession, onInterrupt });
    return { left, right, session, handle, onInterrupt };
  }

  it.each([0, 1])("disarms synchronously with %i controllers remaining", (count) => {
    const { session, onInterrupt, handle } = setup();
    session.inputSources.splice(count);
    session.dispatchEvent(new Event("inputsourceschange"));
    expect(onInterrupt).toHaveBeenCalledOnce();
    expect(handle.isActive()).toBe(count > 0);
    handle.destroy();
  });

  it.each(["visible-blurred", "hidden"])("suspends input on %s and ignores ARM held on return", (visibility) => {
    const { session, onInterrupt, handle } = setup();
    session.visibilityState = visibility;
    session.dispatchEvent(new Event("visibilitychange"));
    expect(onInterrupt).toHaveBeenCalledOnce();
    expect(handle.isActive()).toBe(false);
    session.visibilityState = "visible";
    session.dispatchEvent(new Event("visibilitychange"));
    expect(handle.isActive()).toBe(true);
    expect(handle.armEdge(true)).toBe(false);
    expect(handle.armEdge(false)).toBe(false);
    expect(handle.armEdge(true)).toBe(true);
    expect(handle.armEdge(true)).toBe(false);
    handle.destroy();
  });

  it("cleans up on external end without waiting for another XR frame", () => {
    const { session, handle, onInterrupt } = setup();
    session.dispatchEvent(new Event("end"));
    expect(onInterrupt).toHaveBeenCalledOnce();
    expect(handle.isActive()).toBe(false);
    handle.destroy();
    session.dispatchEvent(new Event("inputsourceschange"));
    expect(onInterrupt).toHaveBeenCalledOnce();
  });
});
