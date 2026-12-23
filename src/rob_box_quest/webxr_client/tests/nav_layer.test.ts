// nav_layer (issue #3151): жест лучом → nav_goal в map, события → HUD,
// кнопка отмены в слое указателя.

import { describe, it, expect, beforeAll } from "vitest";
import {
  LOCAL_COSTMAP_MAX_AGE_MS,
  LOCAL_PATH_MAX_AGE_MS,
  PATH_MAX_AGE_MS,
  createNavLayer,
  type NavPlan
} from "../src/nav/nav_layer";
import { encodeCostmapLocal, encodeLocalPath, encodeNavPath } from "../src/dev/sim_encoders";
import type { Pose2D, SceneXz } from "../src/nav/nav_frames";
import { PLAIN_VIEW, toView, type WorldView } from "../src/nav/world_view";
import { NAV_ACTIVITY_STALE_MS } from "../src/state/nav_activity";

// jsdom без npm-пакета canvas: getContext не реализован и шумит в stderr.
// nav_overlay без 2D-контекста рисует кнопку отмены однотонной — этого
// тестам достаточно.
beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});
import { PointerSystem } from "../src/interaction/pointer";
import { NAV_CANCEL_POS, NAV_CANCEL_SIZE, type NavPin } from "../src/scene/nav_overlay";
import { robotEyesView } from "../src/scene/robot_eyes";
import { MAIN_SCREEN_CENTER, MAIN_SCREEN_SIZE, EYE_HEIGHT_M } from "../src/scene/captain_bridge";
import type { StatusLine } from "../src/scene/status_hud";

function setup(poseAgeOk = true) {
  let t = 1000;
  const sent: Record<string, unknown>[] = [];
  const lines: (StatusLine | null)[] = [];
  const notes: string[] = [];
  const pointer = new PointerSystem();
  const nav = createNavLayer({
    send: (cmd) => {
      sent.push(cmd as unknown as Record<string, unknown>);
      return true;
    },
    onStatusLine: (l) => lines.push(l),
    notify: (text) => notes.push(text),
    pointer,
    now: () => t
  });
  // Робот в (10, 5), смотрит на север (yaw = +π/2).
  nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
  if (!poseAgeOk) t += 5000;
  return { nav, sent, lines, notes, pointer, advance: (ms: number) => (t += ms) };
}

const aimAt = (x: number, z: number, pressed: boolean) => {
  // Луч с высоты 1.6 м в точку пола (x, z).
  const d = { x, y: -1.6, z };
  return { origin: { x: 0, y: 1.6, z: 0 }, direction: d, pressed };
};

describe("nav_layer: цель лучом", () => {
  it("точка 2 м впереди робота → nav_goal в map (на север от робота)", () => {
    const { nav, sent } = setup();
    nav.toggleAim();
    nav.updatePointer(aimAt(0, -2, false), false);
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    expect(sent).toHaveLength(1);
    const cmd = sent[0];
    expect(cmd.cmd).toBe("nav_goal");
    expect(cmd.frame).toBe("map");
    expect(cmd.x as number).toBeCloseTo(10, 6);
    expect(cmd.y as number).toBeCloseTo(7, 6);
    // Без натяга курс = по ходу движения = курс робота.
    expect(cmd.yaw as number).toBeCloseTo(Math.PI / 2, 6);
    // Одна взводка — одна цель.
    expect(nav.isAiming()).toBe(false);
  });

  it("точка слева от робота → запад от него в map", () => {
    const { nav, sent } = setup();
    nav.toggleAim();
    nav.updatePointer(aimAt(-3, 0, true), false);
    nav.updatePointer(aimAt(-3, 0, false), false);
    expect(sent[0].x as number).toBeCloseTo(7, 6);
    expect(sent[0].y as number).toBeCloseTo(5, 6);
  });

  it("устаревшая поза — цель не уходит, оператору сказано почему", () => {
    const { nav, sent, notes } = setup(false);
    nav.toggleAim();
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    expect(sent).toHaveLength(0);
    expect(notes[0]).toMatch(/нет свежей позы/);
  });
});

describe("nav_layer: события и HUD", () => {
  it("ack → accepted → active → succeeded; кнопка отмены живёт, пока цель жива", () => {
    const { nav, sent, lines, pointer } = setup();
    nav.toggleAim();
    expect(lines.at(-1)?.value).toBe("ПРИЦЕЛ: пол");
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    const seq = sent[0].seq as number;
    expect(nav.handleEvent({ type: "nav_goal_ack", seq, ts_ms: 1 })).toBe(true);
    expect(pointer.getTarget("nav:cancel")).not.toBeNull();
    nav.handleEvent({ type: "nav_status", state: "accepted", seq, x: 10, y: 7, yaw: 1.57, ts_ms: 2 });
    nav.handleEvent({ type: "nav_status", state: "active", seq, x: 10, y: 7, yaw: 1.57, distance_remaining: 1.96, ts_ms: 3 });
    expect(lines.at(-1)?.value).toBe("ЕДЕТ 2.0 м");
    nav.handleSelect("nav:cancel");
    expect(sent.at(-1)?.cmd).toBe("nav_cancel");
    nav.handleEvent({ type: "nav_status", state: "canceled", seq, x: 10, y: 7, yaw: 1.57, ts_ms: 4 });
    expect(lines.at(-1)?.value).toBe("ОТМЕНЕНО");
    expect(pointer.getTarget("nav:cancel")).toBeNull();
  });

  it("nack → тост с причиной", () => {
    const { nav, sent, notes, lines } = setup();
    nav.toggleAim();
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    nav.handleEvent({ type: "nav_goal_nack", seq: sent[0].seq, reason: "emergency_active", ts_ms: 1 });
    expect(notes.at(-1)).toMatch(/аварийный стоп/);
    expect(lines.at(-1)?.value).toBe("НЕ ПРИНЯТО: аварийный стоп");
  });

  it("чужие события не трогает", () => {
    const { nav } = setup();
    expect(nav.handleEvent({ type: "voice_state" })).toBe(false);
    expect(nav.handleEvent(null)).toBe(false);
  });

  it("итог цели гаснет на HUD через 10 с", () => {
    const { nav, lines, advance } = setup();
    nav.handleEvent({ type: "nav_status", state: "succeeded", seq: 5, x: 0, y: 0, yaw: 0, ts_ms: 1 });
    expect(lines.at(-1)?.value).toBe("ПРИЕХАЛ");
    advance(11_000);
    nav.updatePointer(null, false);
    expect(lines.at(-1)).toBeNull();
  });
});

describe("nav cancel button placement", () => {
  const deg = (r: number) => (r * 180) / Math.PI;

  it("is below the bottom edge of the wall-screen video from the eyes", () => {
    const videoBottom = MAIN_SCREEN_CENTER.y - MAIN_SCREEN_SIZE.height / 2;
    const videoBottomDown = deg(Math.atan2(EYE_HEIGHT_M - videoBottom, -MAIN_SCREEN_CENTER.z));
    const btnTopDown = deg(
      Math.atan2(EYE_HEIGHT_M - (NAV_CANCEL_POS.y + NAV_CANCEL_SIZE.height / 2), -NAV_CANCEL_POS.z)
    );
    expect(btnTopDown).toBeGreaterThan(videoBottomDown);
  });

  it("stands outside the podium (radius 1 m) — not under the operator's feet", () => {
    expect(Math.hypot(NAV_CANCEL_POS.x, NAV_CANCEL_POS.z)).toBeGreaterThan(1.0);
  });
});

// ── issue #5660: путь любой цели и слои местной навигации ────────────────

const mapPath = (points: Array<{ x: number; y: number }>) => encodeNavPath({ frame: "map", points, tsMs: 1 });
const NORTH_PATH = [
  { x: 10, y: 5 },
  { x: 10, y: 8 }
];

describe("nav_layer: чей путь на полу (issue #5660)", () => {
  it("путь чужой цели виден без своей цели и живёт, пока идут пересчёты", () => {
    const { nav, advance } = setup();
    expect(nav.ingestPathPayload(mapPath(NORTH_PATH))).toBe(true);
    expect(nav.overlay.isPathVisible()).toBe(true);
    // Планировщик пересчитывает путь раз в секунду — линия не гаснет.
    for (let i = 0; i < 5; i += 1) {
      advance(1000);
      nav.ingestPathPayload(mapPath(NORTH_PATH));
      nav.updatePointer(null, false);
      expect(nav.overlay.isPathVisible()).toBe(true);
    }
  });

  it("чужой путь гаснет сам, когда кадры кончились", () => {
    const { nav, advance } = setup();
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    advance(PATH_MAX_AGE_MS - 100);
    nav.updatePointer(null, false);
    expect(nav.overlay.isPathVisible()).toBe(true);
    advance(200);
    nav.updatePointer(null, false);
    expect(nav.overlay.isPathVisible()).toBe(false);
  });

  it("путь своей цели живёт, пока жива цель, и гаснет с её концом", () => {
    const { nav, sent, advance } = setup();
    nav.toggleAim();
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    const seq = sent[0].seq as number;
    nav.handleEvent({ type: "nav_goal_ack", seq, ts_ms: 1 });
    nav.handleEvent({ type: "nav_status", state: "active", seq, x: 10, y: 7, yaw: 1.57, ts_ms: 2 });
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    advance(PATH_MAX_AGE_MS * 4);
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    nav.updatePointer(null, false);
    expect(nav.overlay.isPathVisible()).toBe(true);
    nav.handleEvent({ type: "nav_status", state: "succeeded", seq, x: 10, y: 7, yaw: 1.57, ts_ms: 3 });
    expect(nav.overlay.isPathVisible()).toBe(false);
  });

  it("пустой кадр гасит путь сразу", () => {
    const { nav } = setup();
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    nav.ingestPathPayload(mapPath([]));
    expect(nav.overlay.isPathVisible()).toBe(false);
  });

  it("без позы на карте путь класть некуда", () => {
    const { nav } = setup();
    nav.setPose(null);
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    expect(nav.overlay.isPathVisible()).toBe(false);
  });
});

describe("nav_layer: слои местной навигации (issue #5660)", () => {
  // Кадр odom не совпадает с map: робот на карте в (10, 5) носом на север,
  // а в odom — в (2, 1) носом на восток.
  const ODOM_POSE: Pose2D = { x: 2, y: 1, yaw: 0 };
  const localPath = (robot: Pose2D | null, frame = "odom") =>
    encodeLocalPath({
      frame,
      points: [
        { x: 2, y: 1 },
        { x: 3, y: 1 }
      ],
      robot,
      tsMs: 1
    });
  const costmap = (robot: Pose2D | null, frame = "odom") =>
    encodeCostmapLocal({
      frame,
      resolution: 0.05,
      width: 2,
      height: 2,
      originX: 1,
      originY: 0,
      cells: new Uint8Array([0, 100, 99, 40]),
      robot,
      tsMs: 1
    });

  function spies(nav: ReturnType<typeof setup>["nav"]) {
    const paths: SceneXz[][] = [];
    const places: Array<Pose2D | null> = [];
    const setLocalPath = nav.overlay.setLocalPath;
    nav.overlay.setLocalPath = (pts) => {
      paths.push([...pts]);
      setLocalPath(pts);
    };
    const place = nav.overlay.costmap.place;
    nav.overlay.costmap.place = (robot) => {
      places.push(robot);
      place(robot);
    };
    return { paths, places };
  }

  it("траектория кладётся по позе в своём кадре, а не по позе на карте", () => {
    const { nav } = setup();
    const { paths } = spies(nav);
    expect(nav.ingestLocalPath(localPath(ODOM_POSE))).toBe(true);
    expect(nav.overlay.isLocalPathVisible()).toBe(true);
    const drawn = paths.at(-1)!;
    // Метр по +x odom при курсе 0 — метр прямо перед роботом: −Z сцены.
    expect(drawn).toHaveLength(2);
    expect(drawn[0].x).toBeCloseTo(0, 6);
    expect(drawn[0].z).toBeCloseTo(0, 6);
    expect(drawn[1].x).toBeCloseTo(0, 6);
    expect(drawn[1].z).toBeCloseTo(-1, 6);
  });

  it("траектория гаснет через секунду без кадров", () => {
    const { nav, advance } = setup();
    nav.ingestLocalPath(localPath(ODOM_POSE));
    advance(LOCAL_PATH_MAX_AGE_MS - 100);
    nav.updatePointer(null, false);
    expect(nav.overlay.isLocalPathVisible()).toBe(true);
    advance(200);
    nav.updatePointer(null, false);
    expect(nav.overlay.isLocalPathVisible()).toBe(false);
  });

  it("костмап виден, пока идут кадры, и гаснет после трёх пропусков", () => {
    const { nav, advance } = setup();
    expect(nav.ingestLocalCostmap(costmap(ODOM_POSE))).toBe(true);
    expect(nav.overlay.costmap.isVisible()).toBe(true);
    advance(LOCAL_COSTMAP_MAX_AGE_MS - 100);
    nav.updatePointer(null, false);
    expect(nav.overlay.costmap.isVisible()).toBe(true);
    advance(200);
    nav.updatePointer(null, false);
    expect(nav.overlay.costmap.isVisible()).toBe(false);
  });

  it("между своими кадрами костмап едет по позе из кадров траектории", () => {
    const { nav, advance } = setup();
    const { places } = spies(nav);
    nav.ingestLocalCostmap(costmap(ODOM_POSE));
    expect(places.at(-1)).toEqual(ODOM_POSE);
    advance(200);
    const moved = { x: 2.06, y: 1, yaw: 0.05 };
    nav.ingestLocalPath(localPath(moved));
    expect(places.at(-1)).toEqual(moved);
    expect(nav.overlay.costmap.isVisible()).toBe(true);
  });

  it("кадр без позы рисовать некуда", () => {
    const { nav } = setup();
    expect(nav.ingestLocalCostmap(costmap(null))).toBe(true);
    expect(nav.ingestLocalPath(localPath(null))).toBe(true);
    expect(nav.overlay.costmap.isVisible()).toBe(false);
    expect(nav.overlay.isLocalPathVisible()).toBe(false);
  });

  it("поза из другого кадра слою не годится", () => {
    const { nav } = setup();
    nav.ingestLocalPath(localPath(ODOM_POSE, "odom"));
    nav.ingestLocalCostmap(costmap(null, "odom_combined"));
    expect(nav.overlay.costmap.isVisible()).toBe(false);
    expect(nav.overlay.isLocalPathVisible()).toBe(true);
  });

  it("местные слои не зависят от позы на карте", () => {
    const { nav } = setup();
    nav.setPose(null);
    nav.ingestLocalCostmap(costmap(ODOM_POSE));
    nav.ingestLocalPath(localPath(ODOM_POSE));
    expect(nav.overlay.costmap.isVisible()).toBe(true);
    expect(nav.overlay.isLocalPathVisible()).toBe(true);
  });

  it("битый кадр не роняет слой и не гасит прежний", () => {
    const { nav } = setup();
    nav.ingestLocalCostmap(costmap(ODOM_POSE));
    expect(nav.ingestLocalCostmap(new Uint8Array([1, 2, 3]))).toBe(false);
    expect(nav.ingestLocalPath(new Uint8Array([1, 2, 3]))).toBe(false);
    expect(nav.overlay.costmap.isVisible()).toBe(true);
  });

  it("обрыв связи гасит местные слои и путь чужой цели сразу", () => {
    const { nav } = setup();
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    nav.ingestLocalCostmap(costmap(ODOM_POSE));
    nav.ingestLocalPath(localPath(ODOM_POSE));
    nav.onDisconnected();
    expect(nav.overlay.isPathVisible()).toBe(false);
    expect(nav.overlay.costmap.isVisible()).toBe(false);
    expect(nav.overlay.isLocalPathVisible()).toBe(false);
  });
});

describe("nav_layer: сохранённые точки на карте (issue #5698)", () => {
  const waypointsEvent = (points: unknown) => ({ type: "nav_waypoints", map: "этаж", points, ts_ms: 1 });
  const twoPoints = [
    { name: "холл", x: 10, y: 9, yaw: 0 },
    { name: "вход", x: 13, y: 5, yaw: 0 }
  ];

  it("точки из map ложатся в сцену по позе робота и едут вместе с ней", () => {
    const { nav } = setup(); // робот в (10, 5), смотрит на север
    expect(nav.handleEvent(waypointsEvent(twoPoints))).toBe(true);
    const placed = nav.overlay.waypoints.placements();
    expect(placed).toHaveLength(2);
    // «холл» в 4 м к северу — это 4 м впереди робота (−Z); «вход» в 3 м к востоку — справа (+X).
    expect(placed[0].x).toBeCloseTo(0, 6);
    expect(placed[0].z).toBeCloseTo(-4, 6);
    expect(placed[1].x).toBeCloseTo(3, 6);
    expect(placed[1].z).toBeCloseTo(0, 6);
    expect(nav.overlay.waypoints.visibleCount()).toBe(2);

    // Робот проехал 2 м на север: «холл» стал ближе, «вход» ушёл назад.
    nav.setPose({ x: 10, y: 7, yaw: Math.PI / 2 });
    const moved = nav.overlay.waypoints.placements();
    expect(moved[0].z).toBeCloseTo(-2, 6);
    expect(moved[1].z).toBeCloseTo(2, 6);
  });

  it("пустой список убирает метки; битое событие прежних не стирает", () => {
    const { nav } = setup();
    nav.handleEvent(waypointsEvent(twoPoints));
    expect(nav.handleEvent(waypointsEvent("не список"))).toBe(true);
    expect(nav.overlay.waypoints.visibleCount()).toBe(2);
    nav.handleEvent(waypointsEvent([]));
    expect(nav.overlay.waypoints.visibleCount()).toBe(0);
  });

  it("без позы робота меток нет: класть их некуда; поза пришла — метки встают", () => {
    const nav = createNavLayer({ send: () => true });
    nav.handleEvent(waypointsEvent(twoPoints));
    expect(nav.overlay.waypoints.visibleCount()).toBe(0);
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    expect(nav.overlay.waypoints.visibleCount()).toBe(2);
    nav.setPose(null);
    expect(nav.overlay.waypoints.visibleCount()).toBe(0);
  });

  it("связь потеряна — метки остаются: это места, а не состояние робота", () => {
    const { nav } = setup();
    nav.handleEvent(waypointsEvent(twoPoints));
    nav.onDisconnected();
    expect(nav.overlay.waypoints.visibleCount()).toBe(2);
  });
});

// ── issue #5766: план для панели «КАРТА» и цель с неё ────────────────────

describe("nav_layer: план этажа и цель с него (issue #5766)", () => {
  function setupPlan(link = true) {
    let t = 1000;
    const sent: Record<string, unknown>[] = [];
    const notes: string[] = [];
    const plans: NavPlan[] = [];
    const nav = createNavLayer({
      send: (cmd) => {
        if (link) sent.push(cmd as unknown as Record<string, unknown>);
        return link;
      },
      notify: (text) => notes.push(text),
      onPlan: (plan) => plans.push(plan),
      now: () => t
    });
    return { nav, sent, notes, plans, advance: (ms: number) => (t += ms) };
  }
  const HALL = { name: "холл", x: 10, y: 9, yaw: 0.5 };
  const waypointsEvent = (points: unknown) => ({ type: "nav_waypoints", map: "этаж", points, ts_ms: 1 });

  it("план несёт позу, точки и путь в кадре map — как прислал робот, а не как лежит в сцене", () => {
    const { nav, plans } = setupPlan();
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    nav.handleEvent(waypointsEvent([HALL]));
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    const plan = plans.at(-1)!;
    expect(plan.robot).toEqual({ x: 10, y: 5, yaw: Math.PI / 2 });
    expect(plan.waypoints).toEqual([HALL]);
    expect(plan.path).toEqual(NORTH_PATH);
    expect(plan.goal).toBeNull();
    expect(plan.nav).toBeNull();
  });

  it("план приходит на каждое обновление слоя: позу, точки, путь", () => {
    const { nav, plans } = setupPlan();
    nav.setPose({ x: 10, y: 5, yaw: 0 });
    expect(plans).toHaveLength(1);
    nav.handleEvent(waypointsEvent([HALL]));
    expect(plans).toHaveLength(2);
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    expect(plans).toHaveLength(3);
    nav.setPose(null);
    expect(plans.at(-1)!.robot).toBeNull();
    // Без позы путь положить некуда — как на полу; точки остаются: это места, а не состояние робота.
    expect(plans.at(-1)!.path).toEqual([]);
    expect(plans.at(-1)!.waypoints).toEqual([HALL]);
  });

  it("цель с плана уходит как есть: точка и курс в map, без пересчёта через позу робота", () => {
    const { nav, sent } = setupPlan();
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    nav.sendGoalMap({ x: 22.5, y: -3, yaw: 1.2 });
    expect(sent).toHaveLength(1);
    expect(sent[0]).toMatchObject({ cmd: "nav_goal", frame: "map", x: 22.5, y: -3, yaw: 1.2, seq: 1 });
    // Следующая цель — следующий номер.
    nav.sendGoalMap({ x: 1, y: 2, yaw: 0 });
    expect(sent[1].seq).toBe(2);
  });

  it("курс цели приводится к (−π; π]", () => {
    const { nav, sent } = setupPlan();
    nav.setPose({ x: 0, y: 0, yaw: 0 });
    nav.sendGoalMap({ x: 1, y: 1, yaw: 4 });
    expect(sent[0].yaw as number).toBeCloseTo(4 - 2 * Math.PI, 9);
  });

  it("позы нет или она устарела — цель с плана не уходит, оператору сказано почему", () => {
    const { nav, sent, notes, advance } = setupPlan();
    nav.sendGoalMap({ x: 1, y: 1, yaw: 0 });
    expect(sent).toHaveLength(0);
    expect(notes.at(-1)).toMatch(/нет свежей позы/);
    nav.setPose({ x: 0, y: 0, yaw: 0 });
    advance(5000);
    nav.sendGoalMap({ x: 1, y: 1, yaw: 0 });
    expect(sent).toHaveLength(0);
    expect(notes).toHaveLength(2);
  });

  it("связи нет — цель не ушла, сказано; номер цели не занят живой целью", () => {
    const { nav, notes, plans } = setupPlan(false);
    nav.setPose({ x: 0, y: 0, yaw: 0 });
    nav.sendGoalMap({ x: 1, y: 1, yaw: 0 });
    expect(notes.at(-1)).toMatch(/нет связи/);
    expect(plans.at(-1)!.goal).toBeNull();
  });

  it("живая цель видна на плане с курсом; строка навигации — та же, что на статусе мостика", () => {
    const { nav, sent, plans } = setupPlan();
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    nav.sendGoalMap({ x: 10, y: 7, yaw: 0.3 });
    const seq = sent[0].seq as number;
    // Цель отправлена, ответа ещё нет: на плане она уже стоит.
    expect(plans.at(-1)!.goal).toEqual({ x: 10, y: 7, yaw: 0.3 });
    expect(plans.at(-1)!.nav?.live).toBe(true);
    nav.handleEvent({ type: "nav_goal_ack", seq, ts_ms: 1 });
    nav.handleEvent({ type: "nav_status", state: "active", seq, x: 10, y: 7, yaw: 0.3, distance_remaining: 1.96, ts_ms: 2 });
    expect(plans.at(-1)!.nav).toEqual({ text: "ЕДЕТ 2.0 м", live: true });
    expect(plans.at(-1)!.goal).toEqual({ x: 10, y: 7, yaw: 0.3 });
  });

  it("итог цели держится на плане столько же, сколько на статусе, и гаснет без новой позы", () => {
    const { nav, sent, plans, advance } = setupPlan();
    nav.setPose({ x: 10, y: 5, yaw: Math.PI / 2 });
    nav.sendGoalMap({ x: 10, y: 7, yaw: 0 });
    const seq = sent[0].seq as number;
    nav.handleEvent({ type: "nav_goal_ack", seq, ts_ms: 1 });
    nav.handleEvent({ type: "nav_status", state: "succeeded", seq, x: 10, y: 7, yaw: 0, ts_ms: 3 });
    expect(plans.at(-1)!.goal).toBeNull();
    expect(plans.at(-1)!.nav).toEqual({ text: "ПРИЕХАЛ", live: false });
    advance(9_000);
    nav.updatePointer(null, false);
    expect(plans.at(-1)!.nav).toEqual({ text: "ПРИЕХАЛ", live: false });
    const before = plans.length;
    advance(2_000);
    // Поз больше не было: итог гаснет по кадру указателя, как строка на статусе.
    nav.updatePointer(null, false);
    expect(plans.length).toBe(before + 1);
    expect(plans.at(-1)!.nav).toBeNull();
    // Дальше кадры указателя план не дёргают.
    nav.updatePointer(null, false);
    expect(plans.length).toBe(before + 1);
  });

  it("отказ сервера виден на плане причиной", () => {
    const { nav, sent, plans } = setupPlan();
    nav.setPose({ x: 0, y: 0, yaw: 0 });
    nav.sendGoalMap({ x: 1, y: 1, yaw: 0 });
    nav.handleEvent({ type: "nav_goal_nack", seq: sent[0].seq, reason: "emergency_active", ts_ms: 1 });
    expect(plans.at(-1)!.goal).toBeNull();
    expect(plans.at(-1)!.nav).toEqual({ text: "НЕ ПРИНЯТО: аварийный стоп", live: false });
  });

  it("путь чужой цели на плане — пока свежий", () => {
    const { nav, plans, advance } = setupPlan();
    nav.setPose({ x: 10, y: 5, yaw: 0 });
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    expect(plans.at(-1)!.path).toEqual(NORTH_PATH);
    advance(PATH_MAX_AGE_MS + 100);
    nav.updatePointer(null, false);
    expect(plans.at(-1)!.path).toEqual([]);
  });

  it("слой без слушателя плана работает как раньше", () => {
    const nav = createNavLayer({ send: () => true });
    nav.setPose({ x: 0, y: 0, yaw: 0 });
    expect(() => nav.sendGoalMap({ x: 1, y: 1, yaw: 0 })).not.toThrow();
  });
});

// ── «СТОП» общий: поездка, которую начал не пульт ────────────────────────

describe("nav_layer: чужая поездка — «ОТМЕНА» стоит и при ней", () => {
  const RIDE = { type: "nav_activity", active: true, target: "холл", x: 0, y: 0, distance_m: 4.24, recoveries: 0, age_s: 3 };

  function setupRide() {
    let t = 1000;
    const sent: Record<string, unknown>[] = [];
    const notes: string[] = [];
    const plans: NavPlan[] = [];
    const pointer = new PointerSystem();
    const nav = createNavLayer({
      send: (cmd) => {
        sent.push(cmd as unknown as Record<string, unknown>);
        return true;
      },
      notify: (text) => notes.push(text),
      onPlan: (plan) => plans.push(plan),
      pointer,
      now: () => t
    });
    nav.setPose({ x: 10, y: 5, yaw: 0 });
    const cancelShown = (): boolean => pointer.getTarget("nav:cancel") !== null;
    return { nav, sent, notes, plans, cancelShown, advance: (ms: number) => (t += ms) };
  }

  it("голос повёз робота: кнопка есть, на плане — куда едет; событие дальше читает «ГОЛОВА»", () => {
    const { nav, sent, plans, cancelShown } = setupRide();
    expect(cancelShown()).toBe(false);
    expect(nav.handleEvent(RIDE)).toBe(false);
    expect(cancelShown()).toBe(true);
    expect(plans.at(-1)!.nav).toEqual({ text: "ЕДЕТ → холл · 4,2 м", live: true });
    // Цель чужая: точки цели у пульта нет, на плане её не рисуем.
    expect(plans.at(-1)!.goal).toBeNull();
    nav.handleSelect("nav:cancel");
    expect(sent.at(-1)?.cmd).toBe("nav_cancel");
  });

  it("поездка кончилась — кнопки и строки нет", () => {
    const { nav, plans, cancelShown } = setupRide();
    nav.handleEvent(RIDE);
    nav.handleEvent({ type: "nav_activity", active: false });
    expect(cancelShown()).toBe(false);
    expect(plans.at(-1)!.nav).toBeNull();
  });

  it("консоль замолчала — кнопка гаснет по сроку, а каждая весть срок продлевает", () => {
    const { nav, plans, cancelShown, advance } = setupRide();
    nav.handleEvent(RIDE);
    advance(NAV_ACTIVITY_STALE_MS - 100);
    nav.handleEvent({ ...RIDE, distance_m: 2 });
    advance(NAV_ACTIVITY_STALE_MS);
    nav.updatePointer(null, false);
    expect(cancelShown()).toBe(true);
    advance(1);
    nav.updatePointer(null, false);
    expect(cancelShown()).toBe(false);
    expect(plans.at(-1)!.nav).toBeNull();
    // Погасла — кадры указателя план больше не дёргают.
    const before = plans.length;
    nav.updatePointer(null, false);
    expect(plans.length).toBe(before);
  });

  it("обрыв связи: чужая поездка больше не факт", () => {
    const { nav, cancelShown } = setupRide();
    nav.handleEvent(RIDE);
    nav.onDisconnected();
    expect(cancelShown()).toBe(false);
  });

  it("цель консоли («с пульта») — не чужая: о ней говорит nav_status", () => {
    const { nav, plans, cancelShown } = setupRide();
    nav.handleEvent({ ...RIDE, source: "console" });
    expect(cancelShown()).toBe(false);
    expect(plans.at(-1)!.nav).toBeNull();
  });

  it("своя живая цель главнее вести о чужой: на плане её строка и точка", () => {
    const { nav, sent, plans, cancelShown } = setupRide();
    nav.handleEvent(RIDE);
    nav.sendGoalMap({ x: 10, y: 7, yaw: 0 });
    const seq = sent[0].seq as number;
    nav.handleEvent({ type: "nav_goal_ack", seq, ts_ms: 1 });
    nav.handleEvent({ type: "nav_status", state: "active", seq, x: 10, y: 7, yaw: 0, distance_remaining: 1.96, ts_ms: 2 });
    expect(plans.at(-1)!.nav).toEqual({ text: "ЕДЕТ 2.0 м", live: true });
    expect(plans.at(-1)!.goal).toEqual({ x: 10, y: 7, yaw: 0 });
    expect(cancelShown()).toBe(true);
  });

  it("ответ на «ОТМЕНУ»: своей цели не было — сказать, что «стой» роботу ушло; своя снята — молчать", () => {
    const { nav, notes } = setupRide();
    nav.handleEvent({ type: "nav_cancel_ack", had_goal: false, stop_sent: true, ts_ms: 1 });
    expect(notes.at(-1)).toBe("Своей цели нет — роботу отправлено «стой»");
    nav.handleEvent({ type: "nav_cancel_ack", had_goal: false, stop_sent: false, ts_ms: 2 });
    expect(notes.at(-1)).toBe("Отменять нечего: активной цели нет");
    nav.handleEvent({ type: "nav_cancel_ack", had_goal: true, stop_sent: true, ts_ms: 3 });
    expect(notes).toHaveLength(2);
  });
});

// ── issue #5796: вид «глазами робота» ────────────────────────────────────

describe("nav_layer: вид «глазами робота» — цель и слои в метрах робота", () => {
  const EYES = robotEyesView(1.6);

  /** Луч из `origin` в точку пола сцены. */
  const rayTo = (origin: { x: number; y: number; z: number }, floor: SceneXz, pressed: boolean) => ({
    origin,
    direction: { x: floor.x - origin.x, y: -origin.y, z: floor.z - origin.z },
    pressed
  });

  /** Поставить цель: нажать в `target`, протянуть до `drag`, отпустить. Точки — пол робота (сцена метр в метр). */
  function sendGoal(view: WorldView, origin: { x: number; y: number; z: number }, target: SceneXz, drag: SceneXz) {
    const { nav, sent } = setup();
    nav.setView(view);
    nav.toggleAim();
    nav.updatePointer(rayTo(origin, toView(view, target), false), false);
    nav.updatePointer(rayTo(origin, toView(view, target), true), false);
    nav.updatePointer(rayTo(origin, toView(view, drag), true), false);
    nav.updatePointer(rayTo(origin, toView(view, drag), false), false);
    expect(sent).toHaveLength(1);
    return sent[0] as { x: number; y: number; yaw: number; frame: string };
  }

  it.each([
    ["из глаз", { x: 0, y: 1.6, z: 0 }],
    ["из правой руки", { x: 0.25, y: 1.1, z: -0.3 }]
  ])("цель лучом %s — та же точка карты и тот же курс в обоих видах", (_name, origin) => {
    for (const target of [{ x: 0, z: -2 }, { x: -3, z: -4.5 }, { x: 1.4, z: 1.2 }]) {
      for (const drag of [target, { x: target.x + 0.5, z: target.z - 0.2 }]) {
        const plain = sendGoal(PLAIN_VIEW, origin, target, drag);
        const eyes = sendGoal(EYES, origin, target, drag);
        expect(eyes.frame).toBe("map");
        expect(eyes.x).toBeCloseTo(plain.x, 6);
        expect(eyes.y).toBeCloseTo(plain.y, 6);
        expect(eyes.yaw).toBeCloseTo(plain.yaw, 6);
      }
    }
  });

  it("та же точка пола сцены в разных видах — разные места: увеличенный пол ближе к роботу", () => {
    // Два метра перед оператором: в обычном виде — два метра перед роботом, «глазами робота» — метра нет.
    const { nav, sent } = setup();
    nav.setView(EYES);
    nav.toggleAim();
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    const ahead = (sent[0].y as number) - 5;
    expect(ahead).toBeCloseTo(2 / EYES.scale - EYES.center.z, 6);
    expect(ahead).toBeLessThan(1);
  });

  it("прицел и пин натяга — под лучом, на увеличенном полу", () => {
    const { nav } = setup();
    nav.setView(EYES);
    const reticles: (SceneXz | null)[] = [];
    const previews: (NavPin | null)[] = [];
    nav.overlay.setReticle = (p) => reticles.push(p);
    nav.overlay.setPreview = (p) => previews.push(p);
    nav.toggleAim();
    nav.updatePointer(aimAt(1.5, -6, false), false);
    expect(reticles.at(-1)!.x).toBeCloseTo(1.5, 9);
    expect(reticles.at(-1)!.z).toBeCloseTo(-6, 9);
    nav.updatePointer(aimAt(1.5, -6, true), false);
    expect(previews.at(-1)!.point.x).toBeCloseTo(1.5, 9);
    expect(previews.at(-1)!.point.z).toBeCloseTo(-6, 9);
    nav.updatePointer(null, false);
    expect(reticles.at(-1)).toBeNull();
    expect(previews.at(-1)).toBeNull();
  });

  it("путь, цель, точки и метки потолка перекладываются сразу при смене вида; курс цели прежний", () => {
    const { nav, sent } = setup();
    const seen: Record<string, unknown> = {};
    const { overlay } = nav;
    overlay.setPath = (pts) => (seen.path = pts);
    overlay.setGoal = (pin) => (seen.goal = pin);
    overlay.waypoints.set = (marks) => (seen.waypoints = marks);
    overlay.ceilingTags.set = (marks) => (seen.ceiling = marks);
    nav.handleEvent({ type: "nav_waypoints", map: "этаж", points: [{ name: "кухня", x: 10, y: 8, yaw: 0 }], ts_ms: 1 });
    nav.toggleAim();
    nav.updatePointer(aimAt(0, -2, true), false);
    nav.updatePointer(aimAt(0, -2, false), false);
    nav.handleEvent({ type: "nav_goal_ack", seq: sent[0].seq, ts_ms: 1 });
    nav.ingestPathPayload(mapPath(NORTH_PATH));
    const plain = structuredClone(seen) as {
      path: SceneXz[];
      goal: NavPin;
      waypoints: { name: string; point: SceneXz }[];
    };
    expect(plain.path).toHaveLength(2);
    expect(plain.waypoints).toHaveLength(1);

    nav.setView(EYES);
    const eyes = seen as unknown as typeof plain;
    eyes.path.forEach((p, i) => {
      const expected = toView(EYES, plain.path[i]);
      expect(p.x).toBeCloseTo(expected.x, 9);
      expect(p.z).toBeCloseTo(expected.z, 9);
    });
    expect(eyes.goal.point.z).toBeCloseTo(toView(EYES, plain.goal.point).z, 9);
    expect(eyes.goal.rotY).toBeCloseTo(plain.goal.rotY, 9);
    expect(eyes.waypoints[0].point.z).toBeCloseTo(toView(EYES, plain.waypoints[0].point).z, 9);

    nav.setView(PLAIN_VIEW);
    expect((seen as unknown as typeof plain).path).toEqual(plain.path);
  });
});
