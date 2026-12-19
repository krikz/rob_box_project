import { describe, expect, it } from "vitest";
import { createSimRooms } from "../src/dev/sim_rooms";

describe("тессеракт симулятора", () => {
  it("оставляет позу и стоп у своего робота, гасит движение до смены сокета", () => {
    const rooms = createSimRooms({});
    try {
      const first = rooms.robot;
      first.state.x = 2.3;
      first.state.v = 0.4;
      first.teleopCommand(0.5, 0.6);
      first.nav.start({ seq: 1, x: 2, y: 1, yaw: 0 }, first.now());
      rooms.switchTo(1);
      expect(first.nav.activeGoal()).toBeFalsy();
      expect([first.state.v, first.state.w, first.state.cmdV, first.state.cmdW]).toEqual([0, 0, 0, 0]);
      const second = rooms.robot;
      expect(second).not.toBe(first);
      expect(second.state.x).toBeGreaterThan(14);
      second.emergencyStop({ sessionId: "test" } as Parameters<typeof second.emergencyStop>[0]);
      rooms.switchTo(0);
      expect(rooms.robot).toBe(first);
      expect(first.state.x).toBe(2.3);
      expect(first.isEmergency()).toBe(false);
      rooms.switchTo(1);
      expect(rooms.robot.isEmergency()).toBe(true);
    } finally { rooms.dispose(); }
  });
});
