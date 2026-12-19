// Сторож руля в симуляторе (как `dead_man_trip` арбитра робота): явная заявка руля держится, пока держатель шлёт
// heartbeat или twist; замолчал дольше 0,5 с — руль свободен. На стенде 17.12 пульт без heartbeat терял руль через
// 0,55 с (#6155), а симулятор этого не показывал: сторожа в моке не было.

import { describe, expect, it } from "vitest";
import { MockRobot, MockSession, SIM_DEAD_MAN_TIMEOUT_MS } from "../src/dev/mock_robot";

function attached(robot: MockRobot): MockSession {
  const session = new MockSession(robot, () => undefined, () => undefined);
  session.authenticated = true;
  robot.attach(session);
  return session;
}

function command(robot: MockRobot, session: MockSession, cmd: Record<string, unknown>): void {
  robot.dispatchCommand(session, { ts_ms: robot.now(), ...cmd });
}

describe("сторож руля в симуляторе", () => {
  it("руль «наш с начала сеанса» сторож не трогает; явная заявка без heartbeat — свободен через 0,5 с", () => {
    let clock = 1_000;
    const robot = new MockRobot({ now: () => clock });
    const session = attached(robot);
    const mine = `quest:${session.sessionId}`;
    expect(SIM_DEAD_MAN_TIMEOUT_MS).toBe(500);
    expect(robot.teleopHolderFor(session)).toBe(mine);
    clock += 5_000;
    robot.tick();
    expect(robot.teleopHolderFor(session)).toBe(mine);

    robot.supervisorCommand(session, "acquire_floor");
    clock += 450;
    robot.tick();
    expect(robot.teleopHolderFor(session)).toBe(mine);
    command(robot, session, { cmd: "teleop_twist", linear: { x: 0.3 }, angular: { z: 0 }, deadman: true });
    expect(robot.state.cmdV).toBeCloseTo(0.3);
    clock += 450;
    robot.tick();
    expect(robot.teleopHolderFor(session)).toBe(mine); // twist — тоже признак жизни, как у узла консоли
    clock += 100;
    robot.tick();
    expect(robot.teleopHolderFor(session)).toBeNull();
    expect(robot.state.cmdV).toBe(0);
  });

  it("heartbeat держит руль сколько угодно; отдача руля снимает сторож", () => {
    let clock = 1_000;
    const robot = new MockRobot({ now: () => clock });
    const session = attached(robot);
    const mine = `quest:${session.sessionId}`;
    robot.supervisorCommand(session, "acquire_floor");
    for (let step = 0; step < 30; step += 1) {
      clock += 100;
      command(robot, session, { cmd: "teleop_heartbeat", seq: step });
      robot.tick();
    }
    expect(robot.teleopHolderFor(session)).toBe(mine);
    robot.supervisorCommand(session, "release_floor");
    expect(robot.teleopHolderFor(session)).toBeNull();
    clock += 2_000;
    robot.tick();
    expect(robot.teleopHolderFor(session)).toBeNull();
  });

  it("сторож выключается опцией (0)", () => {
    let clock = 1_000;
    const robot = new MockRobot({ now: () => clock, deadManTimeoutMs: 0 });
    const session = attached(robot);
    robot.supervisorCommand(session, "acquire_floor");
    clock += 10_000;
    robot.tick();
    expect(robot.teleopHolderFor(session)).toBe(`quest:${session.sessionId}`);
  });
});
