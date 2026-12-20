// Мок-робот симулятора (#3149) против НАСТОЯЩЕГО Connection: рукопожатие,
// подписки, стримы и команды идут по штатному wire-протоколу через шов
// `WebSocketCtor` — без форка логики соединения.

import { describe, it, expect, afterEach } from "vitest";
import { Connection } from "../src/wire/connection";
import {
  createMockWebSocketCtor,
  MockRobot,
  SIM_VOICES,
  type MockRobotOptions
} from "../src/dev/mock_robot";
import { PAGE_SIZE } from "../src/state/tts_picker_state";
import { parseLidar2d } from "../src/scene/lidar_payload";
import { parseMapFrame } from "../src/scene/map_payload";
import { parseLocalCostmap, parseLocalPath } from "../src/nav/local_nav_payload";
import { mapPoseToOdom } from "../src/dev/sim_local_nav";
import { parseRobotStatus } from "../src/scene/status_hud";
import { questServerClientId, sameFloorClient } from "../src/state/supervisor_state";
import { parseVoiceState } from "../src/ui/voice_state_indicator";
import { createDefaultWorld, isFree, ROBOT_RADIUS_M, stepRobot, createRobotState } from "../src/dev/sim_world";

function sleep(ms: number): Promise<void> {
  return new Promise((r) => setTimeout(r, ms));
}

async function until(cond: () => boolean, timeoutMs = 2000): Promise<void> {
  const t0 = Date.now();
  while (!cond()) {
    if (Date.now() - t0 > timeoutMs) throw new Error("timeout");
    await sleep(5);
  }
}

describe("MockRobot over the real Connection", () => {
  let conn: Connection | null = null;
  let robot: MockRobot | null = null;

  afterEach(() => {
    conn?.close();
    robot?.stop();
    conn = null;
    robot = null;
  });

  function connect(pin = "000000", robotPin: string | null = null, robotOpts: MockRobotOptions = {}) {
    robot = new MockRobot({ pin: robotPin, ...robotOpts });
    robot.start();
    const frames: Array<{ topic: string | undefined; payload: Uint8Array }> = [];
    const events: Array<Record<string, unknown>> = [];
    const errors: string[] = [];
    const supervisorErrors: Array<{ code: string; message: string }> = [];
    const states: string[] = [];
    let supervisorMode: string | null = null;
    let teleopHolder: string | null | undefined;
    let stateUpdates = 0;
    let welcomeHeldBy: string | null | undefined;
    let sessionId = "";
    conn = new Connection(
      {
        url: "sim://mock",
        clientVersion: "test",
        pin,
        autoReconnect: false,
        WebSocketCtor: createMockWebSocketCtor(robot)
      },
      {
        onStateChange: (s) => states.push(s),
        onBinaryFrame: (sid, payload) => frames.push({ topic: conn!.getTopicForStream(sid), payload }),
        onJsonEvent: (ev) => events.push(ev as Record<string, unknown>),
        onError: (code) => errors.push(code),
        onSupervisorError: (code, message) => supervisorErrors.push({ code, message }),
        onSupervisorState: (st) => {
          supervisorMode = st.mode;
          teleopHolder = st.teleopFloor.clientId;
          stateUpdates += 1;
        },
        onWelcome: (sid, _t, held) => {
          sessionId = sid;
          welcomeHeldBy = held;
        }
      }
    );
    conn.connect();
    return {
      frames,
      events,
      errors,
      supervisorErrors,
      states,
      get supervisorMode() {
        return supervisorMode;
      },
      /** Держатель руля из последнего STATE_UPDATE: `undefined` — состояния ещё не было, `null` — руль свободен. */
      get teleopHolder() {
        return teleopHolder;
      },
      /** Сколько STATE_UPDATE пришло. */
      get stateUpdates() {
        return stateUpdates;
      },
      get welcome() {
        return { sessionId, heldBy: welcomeHeldBy };
      }
    };
  }

  it("HELLO → WELCOME (v2, floor ours) + STATE_UPDATE", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    expect(conn!.getNegotiatedVersion()).toBe("v2");
    expect(h.welcome.sessionId).toMatch(/^sim-/);
    // Держателя мок называет как настоящий узел — `quest:<session_id>`: страница сравнивает его со своим именем
    // (floorLabel), и голый session_id давал в таблице статуса «РУЛЬ ЗАНЯТ» при своём руле.
    const mine = questServerClientId(h.welcome.sessionId);
    expect(h.welcome.heldBy).toBe(`quest:${h.welcome.sessionId}`);
    expect(sameFloorClient(h.welcome.heldBy ?? null, mine)).toBe(true);
    await until(() => h.teleopHolder !== undefined);
    expect(sameFloorClient(h.teleopHolder ?? null, mine)).toBe(true);
    await until(() => h.supervisorMode !== null);
    expect(h.supervisorMode).toBe("avatar_present");
  });

  it("desk: release frees the wheel and rejects motion until a fresh acquire", async () => {
    const h = connect();
    await until(() => h.teleopHolder !== undefined);
    const mine = h.teleopHolder;
    expect(mine).toBeTruthy();
    robot!.teleopCommand(0.3, 0);
    conn!.send({ cmd: "avatar_release_floor", ts_ms: Date.now(), kind: "teleop" });
    await until(() => h.teleopHolder === null);
    expect(robot!.state.cmdV).toBe(0);
    conn!.send({ cmd: "teleop_twist", ts_ms: Date.now(), linear: { x: 0.5, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: 0 }, deadman: true });
    conn!.send({ cmd: "avatar_acquire_floor", ts_ms: Date.now(), kind: "teleop" });
    await until(() => h.teleopHolder === mine);
    expect(robot!.state.cmdV).toBe(0);
  });

  it("wrong PIN → auth_failed when the robot has a PIN", async () => {
    const h = connect("111111", "222222");
    await until(() => conn!.getState() === "auth_failed");
    expect(h.errors).toContain("AUTH_FAIL");
  });

  it("ping → pong gives an RTT", async () => {
    connect();
    await until(() => conn!.getRttMs() !== null, 3000);
    expect(conn!.getRttMs()).toBeGreaterThanOrEqual(0);
  });

  it("subscribed streams arrive with real encodings", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    for (const t of ["lidar_2d", "map_2d", "robot_status", "voice_state"]) conn!.subscribe(t);
    await until(() => ["lidar_2d", "map_2d", "robot_status", "voice_state"].every((t) => h.frames.some((f) => f.topic === t)), 3000);
    const lidar = h.frames.find((f) => f.topic === "lidar_2d")!;
    expect(parseLidar2d(lidar.payload).header.n_points).toBe(360);
    const map = h.frames.find((f) => f.topic === "map_2d")!;
    const mf = parseMapFrame(map.payload)!;
    expect(mf.png).not.toBeNull(); // первый кадр подписки — полный
    expect(mf.robot).not.toBeNull();
    const st = parseRobotStatus(h.frames.find((f) => f.topic === "robot_status")!.payload)!;
    expect(st.mode).toBe("idle");
    expect(st.battery_pct).toBeGreaterThan(0);
    // Робот симулятора на связи всегда: ячейка «РОБОТ» в dev-режиме зелёная, а не прочерк (#5768).
    expect(st.robot_age_ms).toBe(0);
    const vs = parseVoiceState(h.frames.find((f) => f.topic === "voice_state")!.payload)!;
    expect(vs.state).toBe("idle");
    // Без canvas (jsdom) видеокадров нет — и мок этого не скрывает ошибкой.
    conn!.subscribe("camera_rear");
    await sleep(150);
    expect(h.frames.some((f) => f.topic === "camera_rear")).toBe(false);
    expect(h.errors).toEqual([]);
  });

  it("robot_status says whether the console node sees the robot's service; the field follows the robot on the fly (#5817)", async () => {
    const h = connect("000000", null, { supervisorService: "missing" });
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("robot_status");
    const statuses = () => h.frames.filter((f) => f.topic === "robot_status").map((f) => parseRobotStatus(f.payload)!);
    await until(() => statuses().length >= 1, 3000);
    expect(statuses()[0].supervisor_service).toBe("missing");
    // Робот при этом «на связи»: ровно тот случай, когда без поля таблица врёт.
    expect(statuses()[0].robot_age_ms).toBe(0);

    robot!.supervisorService = "ok";
    await until(() => statuses().some((st) => st.supervisor_service === "ok"), 4000);
    expect(h.errors).toEqual([]);
  });

  it("a console that started without the service: the wheel is free and cannot be taken (#5817)", async () => {
    const h = connect("000000", null, { supervisorService: "missing" });
    await until(() => conn!.getState() === "connected");
    await until(() => h.teleopHolder !== undefined);
    // Как 14.12.2026: снимок арбитра приходит, руль по нему свободен.
    expect(h.welcome.heldBy).toBeNull();
    expect(h.teleopHolder).toBeNull();

    // Заявка на руль, отдача руля и смена режима идут службой — узел отказывает сразу, своей причиной.
    conn!.send({ cmd: "avatar_acquire_floor", ts_ms: Date.now(), kind: "teleop" });
    conn!.send({ cmd: "avatar_release_floor", ts_ms: Date.now(), kind: "teleop" });
    conn!.send({ cmd: "avatar_set_mode", ts_ms: Date.now(), mode: "mixed" });
    await until(() => h.supervisorErrors.length >= 3);
    expect(h.supervisorErrors).toEqual([
      { code: "FLOOR_HELD", message: "supervisor_service_unavailable:acquire_floor" },
      { code: "FLOOR_HELD", message: "supervisor_service_unavailable:release_floor" },
      { code: "MODE_CONFLICT", message: "supervisor_service_unavailable:set_avatar_mode" }
    ]);
    expect(h.supervisorMode).toBe("avatar_present");
    expect(h.teleopHolder).toBeNull();

    // Цель без руля не принимается — как у настоящего сервера.
    const { x, y, yaw } = robot!.state;
    conn!.send({ cmd: "nav_goal", ts_ms: Date.now(), seq: 7, frame: "map", x: x + 1, y, yaw });
    await until(() => h.events.some((e) => e.type === "nav_goal_nack"));
    expect(h.events.find((e) => e.type === "nav_goal_nack")).toMatchObject({ seq: 7, reason: "floor_held" });

    // Состояние узел отдаёт из своей памяти — оно доходит и без службы.
    const before = h.stateUpdates;
    conn!.send({ cmd: "supervisor_get_state", ts_ms: Date.now() });
    await until(() => h.stateUpdates > before);
    expect(h.supervisorErrors).toHaveLength(3);
    expect(h.errors).toEqual([]);
  });

  it("the service is back: the wheel stays free until it is asked for, then it is ours (#5817)", async () => {
    const h = connect("000000", null, { supervisorService: "missing" });
    await until(() => conn!.getState() === "connected");
    await until(() => h.teleopHolder !== undefined);

    robot!.supervisorService = "ok";
    conn!.send({ cmd: "supervisor_get_state", ts_ms: Date.now() });
    await sleep(60);
    expect(h.teleopHolder).toBeNull();

    conn!.send({ cmd: "avatar_acquire_floor", ts_ms: Date.now(), kind: "teleop" });
    await until(() => h.teleopHolder === questServerClientId(h.welcome.sessionId));
    expect(h.supervisorErrors).toEqual([]);
  });

  it("the service disappears while the wheel is ours: it stays ours, new requests are refused (#5817)", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    await until(() => h.teleopHolder !== undefined);
    expect(h.teleopHolder).toBe(questServerClientId(h.welcome.sessionId));

    robot!.supervisorService = "missing";
    conn!.send({ cmd: "supervisor_get_state", ts_ms: Date.now() });
    conn!.send({ cmd: "avatar_set_mode", ts_ms: Date.now(), mode: "mixed" });
    await until(() => h.supervisorErrors.length >= 1);
    // Руль держится темами: служба для этого не нужна.
    expect(h.teleopHolder).toBe(questServerClientId(h.welcome.sessionId));
    expect(h.supervisorErrors).toEqual([{ code: "MODE_CONFLICT", message: "supervisor_service_unavailable:set_avatar_mode" }]);
    expect(h.supervisorMode).toBe("avatar_present");
  });

  it("by default the mock console sees the service", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("robot_status");
    await until(() => h.frames.some((f) => f.topic === "robot_status"), 3000);
    const st = parseRobotStatus(h.frames.find((f) => f.topic === "robot_status")!.payload)!;
    expect(st.supervisor_service).toBe("ok");
    // …и расхождений версий сообщений с «роботом» у неё нет (#6302).
    expect(st.type_mismatch_count).toBe(0);
  });

  it("robot_status carries how many topics have another message version; the field follows the robot on the fly (#6302)", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("robot_status");
    const statuses = () => h.frames.filter((f) => f.topic === "robot_status").map((f) => parseRobotStatus(f.payload)!);
    await until(() => statuses().length >= 1, 3000);
    robot!.typeMismatchCount = 3;
    await until(() => statuses().some((st) => st.type_mismatch_count === 3), 4000);
    robot!.typeMismatchCount = 0;
    await until(() => statuses()[statuses().length - 1].type_mismatch_count === 0, 4000);
    expect(h.errors).toEqual([]);
  });

  it("voices: the list is longer than a menu page, like a real provider's; the applied voice is remembered (#5827)", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    const lists = () => h.events.filter((e) => e.type === "voice_list");
    conn!.send({ cmd: "list_voices", ts_ms: Date.now() });
    await until(() => lists().length === 1);
    expect(SIM_VOICES).toHaveLength(11);
    expect(SIM_VOICES.length).toBeGreaterThan(PAGE_SIZE);
    expect((lists()[0].voices as unknown[]).length).toBe(11);
    expect(lists()[0].active_voice).toBe("sim_robot");
    expect(robot!.activeVoiceId).toBe(SIM_VOICES[0].voice_id);

    conn!.send({ cmd: "set_voice", ts_ms: Date.now(), voice_id: "sim_voice_7" });
    await until(() => h.events.some((e) => e.type === "voice_set_ack"));
    expect(h.events.find((e) => e.type === "voice_set_ack")).toMatchObject({ voice_id: "sim_voice_7" });
    conn!.send({ cmd: "list_voices", ts_ms: Date.now() });
    await until(() => lists().length === 2);
    expect(lists()[1].active_voice).toBe("sim_voice_7");

    // Голоса, которого нет в списке, робот не применяет — и говорит об этом.
    conn!.send({ cmd: "set_voice", ts_ms: Date.now(), voice_id: "ghost" });
    await until(() => h.events.some((e) => e.type === "voice_set_nack"));
    expect(h.events.find((e) => e.type === "voice_set_nack")).toMatchObject({ voice_id: "ghost", reason: "voice_unavailable" });
    expect(robot!.activeVoiceId).toBe("sim_voice_7");
  });

  it("voices: the console has no list from the robot → empty list with the reason, like the real node (#5831)", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    const lists = () => h.events.filter((e) => e.type === "voice_list");
    expect(robot!.voiceListKnown).toBe(true);

    robot!.voiceListKnown = false;
    conn!.send({ cmd: "list_voices", ts_ms: Date.now() });
    await until(() => lists().length === 1);
    expect(lists()[0]).toMatchObject({ voices: [], active_provider: "", active_voice: "", error: "tts_unreachable" });

    // Список дошёл — причины в ответе нет вовсе: пустой список провайдера от «робот не прислал» отличает она.
    robot!.voiceListKnown = true;
    conn!.send({ cmd: "list_voices", ts_ms: Date.now() });
    await until(() => lists().length === 2);
    expect((lists()[1].voices as unknown[]).length).toBe(SIM_VOICES.length);
    expect("error" in lists()[1]).toBe(false);
  });

  it("unknown topic → ERROR TOPIC_UNKNOWN; unknown cmd → UNKNOWN_COMMAND", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("no_such_topic");
    conn!.send({ cmd: "definitely_not_a_cmd", ts_ms: Date.now() });
    await until(() => h.errors.length >= 2);
    expect(h.errors).toEqual(["TOPIC_UNKNOWN", "UNKNOWN_COMMAND"]);
  });

  it("stream_list lists the simulated streams", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.requestStreamList();
    await until(() => h.events.some((e) => e.type === "stream_list"));
    const ev = h.events.find((e) => e.type === "stream_list")!;
    const topics = (ev.items as Array<{ topic: string }>).map((i) => i.topic);
    expect(topics).toEqual(expect.arrayContaining(["camera_rear", "camera_ceiling", "lidar_2d", "map_2d"]));
  });

  it("потоки без источника, как у настоящей консоли (#5752): подписка — subscribe_nack, в stream_list — has_source", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("camera_front");
    conn!.subscribe("camera_rear");
    await until(() => h.events.some((e) => e.type === "subscribe_nack"));
    await until(() => h.events.some((e) => e.type === "subscribe_ack" && e.topic === "camera_rear"));
    expect(h.events.find((e) => e.type === "subscribe_nack")).toMatchObject({
      type: "subscribe_nack",
      topic: "camera_front",
      reason: "no_source"
    });
    // Отказ не повисает «ожиданием ack»: повторная подписка уходит снова (и снова получает отказ).
    conn!.subscribe("camera_front");
    await until(() => h.events.filter((e) => e.type === "subscribe_nack").length === 2);
    conn!.requestStreamList();
    await until(() => h.events.some((e) => e.type === "stream_list"));
    const items = h.events.find((e) => e.type === "stream_list")!.items as Array<{ topic: string; has_source: boolean }>;
    const flags = Object.fromEntries(items.map((i) => [i.topic, i.has_source]));
    expect(flags.camera_front).toBe(false);
    expect(flags.camera_oak_color).toBe(false);
    expect(flags.camera_rear).toBe(true);
  });

  it("stream_list: voice_state собирается из контрактов диалога v2, а не из /voice/dialogue/state", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.requestStreamList();
    await until(() => h.events.some((e) => e.type === "stream_list"));
    const ev = h.events.find((e) => e.type === "stream_list")!;
    const items = ev.items as Array<{ topic: string; topic_id: number; source: string }>;
    const voice = items.find((i) => i.topic === "voice_state")!;
    expect(voice.topic_id).toBe(0x1202);
    expect(voice.source.split(", ").sort()).toEqual(["/dialog/session", "/dialog/turn_event", "/voice/speech/event"]);
    expect(items.map((i) => i.source)).not.toContain("/voice/dialogue/state");
  });

  it("teleop_twist with deadman drives the robot; deadman=false stops it", async () => {
    connect();
    await until(() => conn!.getState() === "connected");
    const x0 = robot!.state.x;
    const twist = (x: number, deadman: boolean) =>
      conn!.send({
        cmd: "teleop_twist",
        ts_ms: Date.now(),
        linear: { x, y: 0, z: 0 },
        angular: { x: 0, y: 0, z: 0 },
        deadman
      });
    for (let i = 0; i < 12; i += 1) {
      twist(0.5, true);
      await sleep(33);
    }
    expect(robot!.state.x).toBeGreaterThan(x0 + 0.05);
    twist(0, false);
    await sleep(700);
    expect(Math.abs(robot!.state.v)).toBeLessThan(0.01);
  });

  it("stop_emergency stays locked until a current button press, even across a new HELLO", async () => {
    let now = Date.now();
    const h = connect("000000", null, { now: () => now });
    await until(() => conn!.getState() === "connected");
    conn!.send({ cmd: "stop_emergency", ts_ms: Date.now(), source: "ui_button" });
    await until(() => robot!.isEmergency());
    expect(robot!.mode()).toBe("emergency");
    conn!.send({ cmd: "teleop_twist", ts_ms: Date.now(), linear: { x: 0.5, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 }, deadman: true });
    await sleep(100);
    expect(robot!.state.v).toBe(0);
    now += 60_000;
    expect(robot!.isEmergency()).toBe(true);
    const lock = h.events.find((event) => event.type === "emergency_lock");
    expect(lock?.stop_id).toBeTruthy();
    const other = new Connection({
      url: "sim://viewer", clientVersion: "test", pin: "000000", autoReconnect: false,
      WebSocketCtor: createMockWebSocketCtor(robot!)
    }, {});
    other.connect();
    try {
      await until(() => other.getState() === "connected");
      expect(robot!.isEmergency()).toBe(true);
      const stop_id = String(lock!.stop_id);
      conn!.send({ cmd: "reset_emergency", stop_id: "old", ts_ms: now });
      await sleep(50);
      expect(robot!.isEmergency()).toBe(true);
      conn!.send({ cmd: "reset_emergency", stop_id, ts_ms: now });
      await until(() => !robot!.isEmergency());
      expect(robot!.state.cmdV).toBe(0);
    } finally {
      other.close();
    }
  });

  it("costmap_local: окно вокруг робота в кадре odom с позой в нём (issue #5660)", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("costmap_local");
    await until(() => h.frames.some((f) => f.topic === "costmap_local"), 3000);
    const frame = parseLocalCostmap(h.frames.find((f) => f.topic === "costmap_local")!.payload)!;
    expect(frame.frame).toBe("odom");
    expect([frame.width, frame.height]).toEqual([100, 100]);
    const odom = mapPoseToOdom(robot!.state);
    expect(frame.robot!.x).toBeCloseTo(odom.x, 3);
    expect(frame.robot!.y).toBeCloseTo(odom.y, 3);
    // Робот стоит в комнате: стены в пределах 2,5 м дают препятствия и раздутие.
    expect(frame.cells.some((c) => c === 100)).toBe(true);
    expect(frame.cells.some((c) => c === 99)).toBe(true);
    expect(h.errors).toEqual([]);
  });

  it("nav_local_path: молчит без цели, идёт, пока робот едет к цели (issue #5660)", async () => {
    const h = connect();
    await until(() => conn!.getState() === "connected");
    conn!.subscribe("nav_local_path");
    await sleep(450);
    expect(h.frames.some((f) => f.topic === "nav_local_path")).toBe(false);
    const { x, y, yaw } = robot!.state;
    conn!.send({
      cmd: "nav_goal",
      ts_ms: Date.now(),
      seq: 1,
      frame: "map",
      x: x + 1.2 * Math.cos(yaw),
      y: y + 1.2 * Math.sin(yaw),
      yaw
    });
    await until(() => h.frames.some((f) => f.topic === "nav_local_path"), 4000);
    const frame = parseLocalPath(h.frames.find((f) => f.topic === "nav_local_path")!.payload)!;
    expect(frame.frame).toBe("odom");
    expect(frame.robot).not.toBeNull();
    expect(frame.points.length).toBeGreaterThanOrEqual(2);
    // Траектория начинается в роботе.
    expect(Math.hypot(frame.points[0].x - frame.robot!.x, frame.points[0].y - frame.robot!.y)).toBeLessThan(0.05);
  });

  it("close() detaches the session from the robot", async () => {
    connect();
    await until(() => conn!.getState() === "connected");
    expect(robot!.sessionCount()).toBe(1);
    conn!.close();
    await until(() => robot!.sessionCount() === 0);
  });
});

describe("sim world kinematics", () => {
  it("robot cannot drive through a wall (bump), but may turn", () => {
    const world = createDefaultWorld();
    const st = createRobotState(world);
    st.x = 1;
    st.y = 3;
    st.yaw = Math.PI; // на запад, стена x=0 в 1 м
    let now = 0;
    for (let i = 0; i < 200; i += 1) {
      now += 20;
      st.cmdV = 0.5;
      st.cmdW = 0;
      st.lastCmdMs = now;
      stepRobot(world, st, 0.02, now);
    }
    expect(st.x).toBeGreaterThanOrEqual(ROBOT_RADIUS_M - 1e-6);
    expect(st.bumped).toBe(true);
    expect(isFree(world, st.x, st.y, ROBOT_RADIUS_M)).toBe(true);
  });

  it("command times out → robot decelerates to zero", () => {
    const world = createDefaultWorld();
    const st = createRobotState(world);
    st.cmdV = 0.5;
    st.lastCmdMs = 0;
    stepRobot(world, st, 0.1, 50);
    expect(st.v).toBeGreaterThan(0);
    for (let t = 400; t < 2000; t += 20) stepRobot(world, st, 0.02, t);
    expect(st.v).toBe(0);
  });
});
