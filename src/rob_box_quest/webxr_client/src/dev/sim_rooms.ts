import { createMockWebSocketCtor, MockRobot, type MockRobotOptions } from "./mock_robot";
import { createDefaultWorld } from "./sim_world";

/** Две машины в разных залах мастерской. Сокет закрепляется за одной машиной на весь сеанс. */
export function createSimRooms(opts: MockRobotOptions) {
  const east = createDefaultWorld();
  east.start = { x: 17.7, y: 3.3, yaw: Math.PI };
  const robots = [new MockRobot(opts), new MockRobot({ ...opts, world: east })];
  let active: 0 | 1 = 0;
  robots[active].start();
  return {
    get index() { return active; },
    get robot() { return robots[active]; },
    WebSocketCtor: createMockWebSocketCtor(() => robots[active]),
    switchTo(next: 0 | 1) {
      if (next === active) return;
      const previous = robots[active];
      previous.stop();
      previous.nav.cancel(previous.now());
      previous.teleopCommand(0, 0);
      previous.state.v = 0;
      previous.state.w = 0;
      active = next;
      // detach помечает старый MockSession закрытым, в том числе для кадров с sim_latency.
      // Connection повторяет HELLO и подписки, XR-сеанс и поза головы сохраняются.
      previous.setLinkDown(true);
      robots[active].setLinkDown(false);
      robots[active].start();
    },
    dispose() {
      for (const robot of robots) robot.stop();
    }
  };
}
