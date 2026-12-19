import { describe, it, expect, beforeEach } from "vitest";
import {
  TeleopFSM,
  MAX_LINEAR,
  MAX_ANGULAR,
  THROTTLE_INTERVAL_MS,
  HEARTBEAT_INTERVAL_MS
} from "../src/input/teleop_fsm";

describe("TeleopFSM", () => {
  let fsm: TeleopFSM;
  beforeEach(() => {
    fsm = new TeleopFSM();
  });

  it("starts in idle and emits nothing", () => {
    expect(fsm.getState()).toBe("idle");
    expect(fsm.tick(1000, true)).toBeNull();
  });

  it("emits twist with scaled linear/angular when deadman pressed", () => {
    fsm.setLinear(1);
    fsm.setAngular(-0.5);
    fsm.setDeadman(true);
    const out = fsm.tick(1000, true);
    expect(out).not.toBeNull();
    expect(out!.type).toBe("twist");
    expect(out!.cmd.cmd).toBe("teleop_twist");
    if (out!.cmd.cmd === "teleop_twist") {
      expect(out!.cmd.linear.x).toBeCloseTo(MAX_LINEAR);
      expect(out!.cmd.angular.z).toBeCloseTo(-MAX_ANGULAR * 0.5);
      expect(out!.cmd.deadman).toBe(true);
    }
  });

  it("throttles to ~30 Hz (one per THROTTLE_INTERVAL_MS)", () => {
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    const t0 = 1000;
    expect(fsm.tick(t0, true)).not.toBeNull();
    expect(fsm.tick(t0 + 10, false)).toBeNull();
    // THROTTLE_INTERVAL_MS = 1000/30 ≈ 33.33... → округлим до 34 для теста.
    expect(fsm.tick(t0 + Math.ceil(THROTTLE_INTERVAL_MS), false)).not.toBeNull();
  });

  it("emits zero-twist stop on deadman release (deadman=false, twist=0)", () => {
    fsm.setLinear(0.5);
    fsm.setAngular(0.2);
    fsm.setDeadman(true);
    fsm.tick(1000, true); // active
    fsm.setDeadman(false); // → stopping
    const out = fsm.tick(1100, true);
    expect(out).not.toBeNull();
    expect(out!.type).toBe("stop");
    if (out!.cmd.cmd === "teleop_twist") {
      expect(out!.cmd.linear.x).toBe(0);
      expect(out!.cmd.angular.z).toBe(0);
      expect(out!.cmd.deadman).toBe(false);
    }
  });

  it("goes back to idle after STOP_DELAY_MS and emits nothing further", () => {
    fsm.setDeadman(true);
    fsm.tick(1000, true);
    fsm.setDeadman(false);
    fsm.tick(1050, true); // первый stop
    const later = 1050 + 100 + 50; // > STOP_DELAY_MS
    expect(fsm.tick(later, true)).toBeNull();
    expect(fsm.getState()).toBe("idle");
  });

  it("clamps input to [-1, 1]", () => {
    fsm.setLinear(5);
    fsm.setAngular(-10);
    fsm.setDeadman(true);
    const out = fsm.tick(1000, true);
    expect(out).not.toBeNull();
    if (out!.cmd.cmd === "teleop_twist") {
      expect(out!.cmd.linear.x).toBe(MAX_LINEAR);
      expect(out!.cmd.angular.z).toBe(-MAX_ANGULAR);
    }
  });

  it("seq is monotonically increasing", () => {
    fsm.setDeadman(true);
    fsm.tick(1000, true);
    fsm.tick(1100, true);
    fsm.tick(1200, true);
    expect(fsm.getSeq()).toBe(3);
  });

  it("triggerEmergency emits stop_emergency regardless of deadman", () => {
    const cmd = fsm.triggerEmergency("controller_b");
    expect(cmd.cmd).toBe("stop_emergency");
    expect(cmd.source).toBe("controller_b");
  });

  it("reset() returns to idle and clears deadman", () => {
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    fsm.reset();
    expect(fsm.getState()).toBe("idle");
    expect(fsm.tick(2000, true)).toBeNull();
  });
});

// AV-19 (issue #1911, ADR-0028 §4.4): floor gate + heartbeat + DISARM на потерю.
describe("TeleopFSM (AV-19 floor gate + heartbeat)", () => {
  let fsm: TeleopFSM;
  beforeEach(() => {
    fsm = new TeleopFSM();
  });

  it("default hasFloor=true (optimistic before first WELCOME)", () => {
    expect(fsm.hasFloor()).toBe(true);
  });

  it("deadman=true с hasFloor=true → state=armed, tick() шлёт twist", () => {
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed");
    const out = fsm.tick(1000, true);
    expect(out).not.toBeNull();
    expect(out!.cmd.cmd).toBe("teleop_twist");
  });

  it("deadman=true с hasFloor=false → state=armed_no_floor, tick() = null", () => {
    fsm.setHasFloor(false);
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed_no_floor");
    expect(fsm.tick(1000, true)).toBeNull();
    // И на forceSend=true всё равно null — gate абсолютный.
    expect(fsm.tick(1000, true)).toBeNull();
  });

  it("setHasFloor(false) на ARMED → forceDisarm → state=idle мгновенно", () => {
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed");
    fsm.setHasFloor(false);
    expect(fsm.getState()).toBe("idle");
    expect(fsm.tick(2000, true)).toBeNull();
  });

  it("setHasFloor(true) из armed_no_floor при deadman=true → state=armed", () => {
    fsm.setHasFloor(false);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed_no_floor");
    fsm.setHasFloor(true);
    expect(fsm.getState()).toBe("armed");
  });

  it("heartbeatCmd возвращает null в idle / armed_no_floor / stopping", () => {
    // idle
    expect(fsm.heartbeatCmd(1000)).toBeNull();
    // armed_no_floor
    fsm.setHasFloor(false);
    fsm.setDeadman(true);
    expect(fsm.heartbeatCmd(1000)).toBeNull();
  });

  it("heartbeatCmd возвращает cmd в armed и троттлит до 10 Hz", () => {
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed");
    const t0 = 1000;
    // Первый heartbeat — сразу проходит.
    const hb1 = fsm.heartbeatCmd(t0);
    expect(hb1).not.toBeNull();
    expect(hb1!.seq).toBe(1);
    expect(hb1!.cmd).toBe("teleop_heartbeat");
    // Внутри окна HEARTBEAT_INTERVAL_MS — null.
    expect(fsm.heartbeatCmd(t0 + 50)).toBeNull();
    expect(fsm.heartbeatCmd(t0 + HEARTBEAT_INTERVAL_MS - 1)).toBeNull();
    // На границе окна — снова проходит.
    const hb2 = fsm.heartbeatCmd(t0 + HEARTBEAT_INTERVAL_MS);
    expect(hb2).not.toBeNull();
    expect(hb2!.seq).toBe(2);
  });

  it("руль у пульта без взвода (holdingFloor): heartbeat 10 Гц без twist; без руля — нет (#6123, сторож арбитра 0,5 с)", () => {
    expect(fsm.getState()).toBe("idle");
    const t0 = 5000;
    const hb1 = fsm.heartbeatCmd(t0, true);
    expect(hb1).toMatchObject({ cmd: "teleop_heartbeat", seq: 1 });
    expect(fsm.heartbeatCmd(t0 + HEARTBEAT_INTERVAL_MS - 1, true)).toBeNull();
    expect(fsm.heartbeatCmd(t0 + HEARTBEAT_INTERVAL_MS, true)).toMatchObject({ seq: 2 });
    // Twist без взвода не уходит: пульт только держит руль.
    expect(fsm.tick(t0 + HEARTBEAT_INTERVAL_MS, true)).toBeNull();
    // Руль ушёл — heartbeat больше нет, даже если пульт ещё считает руль своим.
    fsm.setHasFloor(false);
    expect(fsm.heartbeatCmd(t0 + 10 * HEARTBEAT_INTERVAL_MS, true)).toBeNull();
    // Без флага всё как прежде: в idle heartbeat нет.
    fsm.setHasFloor(true);
    expect(fsm.heartbeatCmd(t0 + 20 * HEARTBEAT_INTERVAL_MS)).toBeNull();
  });

  it("forceDisarm сбрасывает state и deadman", () => {
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed");
    fsm.forceDisarm("test");
    expect(fsm.getState()).toBe("idle");
    // После forceDisarm tick() ничего не шлёт.
    expect(fsm.tick(2000, true)).toBeNull();
    // heartbeatCmd тоже null — мы уже не в armed.
    expect(fsm.heartbeatCmd(2000)).toBeNull();
  });

  it("reset() сохраняет optimistic hasFloor=true", () => {
    fsm.setHasFloor(false);
    fsm.reset();
    expect(fsm.hasFloor()).toBe(true);
  });

  it("triggerEmergency работает вне зависимости от hasFloor", () => {
    fsm.setHasFloor(false);
    fsm.setDeadman(true); // armed_no_floor
    const cmd = fsm.triggerEmergency("controller_b");
    expect(cmd.cmd).toBe("stop_emergency");
    // FSM после emergency → idle (тоже важно, чтобы не слать лишнее).
    expect(fsm.getState()).toBe("idle");
  });

  it("setHasFloor(true) повторно — no-op (state не меняется)", () => {
    fsm.setHasFloor(true); // уже true
    fsm.setLinear(0.5);
    fsm.setDeadman(true);
    expect(fsm.getState()).toBe("armed");
    fsm.setHasFloor(true); // повторно
    expect(fsm.getState()).toBe("armed");
  });
});