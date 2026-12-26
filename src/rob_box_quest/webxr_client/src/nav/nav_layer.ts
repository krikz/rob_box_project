// Навигационный слой мостика (issue #3151, Captain Bridge волна 2) — клей
// между данными (поза из map_2d, путь nav_path, события nav_*), жестом
// цели и отрисовкой (scene/nav_overlay.ts). Транспорта не знает: команды
// отдаёт через `send`, как остальные панели мостика (сцена про WSS не знает).
//
// Всё, что хранится, хранится в `map`; в сцену перекладывается по
// последней позе на каждом её обновлении (~5 Гц) — эгоцентричный мостик:
// оператор стоит в base_link, мир едет вокруг.
//
// Слои местной навигации (issue #5660) — локальный костмап и траектория
// контроллера — приходят в кадре `odom`, и поза робота в этом кадре едет
// в каждом их кадре. Они кладутся по ней, а не по позе из map_2d: так слой
// не зависит от того, как давно rtabmap уточнял положение на карте.
//
// Сохранённые точки (issue #5698) — места реестра навигации с именами:
// «холл», «аудитория 101». Приходят событием `nav_waypoints` в `map` и
// лежат на карте, пока сервер не пришлёт другой список; связь потеряна —
// точки остаются: это места, а не состояние робота.
//
// Чей путь. Сервер шлёт каждый план Nav2, чьей бы ни была цель: оператора,
// голосовой команды, маршрута. Путь своей цели живёт, пока жива цель.
// Чужой — пока свежий: планировщик пересчитывает путь раз в секунду.
//
// Чья поездка. «ОТМЕНА» останавливает робота, кто бы его ни вёл
// (robot_halt.py), поэтому она стоит и при чужой поездке: о ней говорит
// `nav_activity` — голос, ТАРС, поиск предмета своих `nav_status` не шлют.
//
// Вид «глазами робота» (issue #5796) увеличивает пол вокруг оператора (nav/world_view.ts). Слой об этом знает
// только на последнем шаге: хранит и считает всё в метрах робота, а на увеличенный пол переводит то, что отдаёт
// отрисовке. Обратный перевод один — луч указателя: цель, поставленная лучом, — та же точка карты в обоих видах.

import type { NavCancelCmd, NavGoalCmd } from "../wire/protocol_generated";
import type { StatusLine } from "../scene/status_hud";
import {
  NAV_CANCEL_TARGET_ID,
  createNavOverlay,
  type NavOverlayHandle,
  type NavPin
} from "../scene/nav_overlay";
import type { PointerSystem } from "../interaction/pointer";
import {
  mapToScene,
  mapYawToSceneRotY,
  sceneToMap,
  wrapAngle,
  type Pose2D,
  type SceneXz,
  type Xy
} from "./nav_frames";
import { NavGoalGesture, type GestureRay } from "./nav_goal_gesture";
import { parseLocalCostmap, parseLocalPath } from "./local_nav_payload";
import { parseNavPath } from "./nav_path_payload";
import {
  INITIAL_NAV_STATE,
  isGoalLive,
  navStatusLine,
  reasonText,
  reduceNav,
  type NavAction,
  type NavState
} from "./nav_state";
import { OdomTrail } from "./odom_trail";
import { NAV_ACTIVITY_STALE_MS, parseNavActivity, rideText, type NavActivity } from "../state/nav_activity";
import { MAX_WAYPOINT_MARKS, parseWaypointsEvent, type Waypoint } from "./waypoints";
import { parseCeilingTagsEvent, type CeilingTagsFrame } from "./ceiling_tags";
import { parseMapItemsEvent, type MapItemsFrame } from "./map_items";
import { PLAIN_VIEW, rayFromView, toView, type WorldView } from "./world_view";

/** Поза старше — цель из неё не считаем (робот мог уехать). */
export const POSE_MAX_AGE_MS = 1500;
/** Сколько держать на HUD итог цели («ПРИЕХАЛ», «ОТКАЗ…»), потом строка гаснет. */
export const TERMINAL_LINE_MS = 10_000;
/** Путь чужой цели гаснет без нового кадра за столько: пересчёт идёт раз в секунду. */
export const PATH_MAX_AGE_MS = 3000;
/** Траектория контроллера: кадры идут 5 раз в секунду, тишина дольше — контроллер стоит. */
export const LOCAL_PATH_MAX_AGE_MS = 1000;
/** Локальный костмап: кадр раз в секунду; три пропуска подряд — слой гаснет. */
export const LOCAL_COSTMAP_MAX_AGE_MS = 3500;

/** План для панели «КАРТА» (issue #5766): то же, что слой кладёт на пол, но в кадре `map`. */
export interface NavPlan {
  robot: Pose2D | null;
  /** Путь Nav2 — своей цели или чужой, пока свежий. */
  path: readonly Xy[];
  waypoints: readonly Waypoint[];
  /** Метки потолка (issue #5888): раскладка в `map` и номера видимых; `null` — источника нет. */
  ceilingTags: CeilingTagsFrame | null;
  /** Мебель и стены карты в `map` (issue #5473); `null` — слой карты молчит. */
  mapItems: MapItemsFrame | null;
  /** Живая цель оператора. */
  goal: (Xy & { yaw: number }) | null;
  /** Что с поездкой — своей целью (строка статуса мостика) или чужой — и едет ли робот; `null` — сказать нечего. */
  nav: { text: string; live: boolean } | null;
}

export interface NavLayerOptions {
  /** Отправить команду на сервер. `false` — связи нет, команда не ушла. */
  send(cmd: NavGoalCmd | NavCancelCmd): boolean;
  /** Строка NAV для status-HUD (`null` — убрать). */
  onStatusLine?(line: StatusLine | null): void;
  /** Короткое уведомление оператору (тост). */
  notify?(text: string, level: "info" | "warn"): void;
  /** Слой указателя — для кнопки отмены. */
  pointer?: PointerSystem;
  /** План для панели «КАРТА»: зовётся на каждое обновление слоя (поза, путь, точки, цель). */
  onPlan?(plan: NavPlan): void;
  /** Часы (тесты). */
  now?(): number;
}

export interface NavLayerHandle {
  readonly overlay: NavOverlayHandle;
  /** Новая поза робота из map_2d (`null` — позы нет). */
  setPose(pose: Pose2D | null): void;
  /** Вид пола: обычный или увеличенный «глазами робота» (issue #5796). */
  setView(view: WorldView): void;
  /** nav_path (0x1104). `false` — кадр битый. */
  ingestPathPayload(payload: Uint8Array): boolean;
  /** costmap_local (0x1105, issue #5660). `false` — кадр битый. */
  ingestLocalCostmap(payload: Uint8Array): boolean;
  /** nav_local_path (0x1106, issue #5660). `false` — кадр битый. */
  ingestLocalPath(payload: Uint8Array): boolean;
  /** JSON_EVENT nav_*: `true` — событие наше и обработано. */
  handleEvent(event: unknown): boolean;
  /** Кадр указателя. `blocked` — луч сейчас на панели/кнопке. */
  updatePointer(ray: GestureRay | null, blocked: boolean): void;
  /** Клик по цели указателя с prefix `nav:`. */
  handleSelect(id: string): void;
  toggleAim(): void;
  isAiming(): boolean;
  /** Цель в кадре `map` — с панели «КАРТА» (issue #5766): точка плана или сохранённая точка с её курсом. */
  sendGoalMap(goal: Xy & { yaw: number }): void;
  /** Отменить текущую цель (кнопка / клавиша). */
  cancel(): void;
  /** Связь потеряна: статус цели больше не факт. */
  onDisconnected(): void;
  state(): NavState;
  dispose(): void;
}

export function createNavLayer(opts: NavLayerOptions): NavLayerHandle {
  const now = opts.now ?? (() => Date.now());
  const overlay = createNavOverlay();
  const gesture = new NavGoalGesture();
  const trail = new OdomTrail();

  let pose: Pose2D | null = null;
  let poseAtMs = 0;
  let pathMap: Xy[] = [];
  /** Сохранённые точки реестра навигации, в `map` (issue #5698). */
  let waypoints: Waypoint[] = [];
  /** Метки потолка, в `map` (issue #5888). */
  let ceilingTags: CeilingTagsFrame | null = null;
  /** Мебель и стены карты, в `map` (issue #5473): места, а не состояние робота — без связи остаются. */
  let mapItems: MapItemsFrame | null = null;
  /** Когда пришёл последний непустой путь. */
  let pathAtMs = -Infinity;
  /** Последняя поза робота в кадре местных слоёв — из любого их кадра. */
  let localPose: { frame: string; pose: Pose2D; atMs: number } | null = null;
  let localPath: { frame: string; points: Xy[]; atMs: number } | null = null;
  let localCostmap: { frame: string; atMs: number } | null = null;
  /** Последняя весть о поездке Nav2 от любого источника (`nav_activity`). */
  let ride: { activity: NavActivity; atMs: number } | null = null;
  /** Сроки, когда погаснет то, что живёт по свежести кадров: путь чужой цели, местные слои, чужая поездка. */
  let pathExpiryMs = Infinity;
  let localExpiryMs = Infinity;
  let rideExpiryMs = Infinity;
  let state: NavState = INITIAL_NAV_STATE;
  let terminalAtMs: number | null = null;
  let aiming = false;
  let seq = 0;
  let cancelRegistered = false;
  let lastLineKey = "";
  let view: WorldView = PLAIN_VIEW;

  function dispatch(action: NavAction): void {
    const prev = state;
    state = reduceNav(state, action);
    if (state === prev) return;
    terminalAtMs = goalLive() ? null : now();
    if (!goalLive()) pathMap = [];
    refresh();
  }

  /** Точка карты → где она лежит на полу сцены при нынешнем виде. */
  function onFloor(from: Pose2D, p: Xy): SceneXz {
    return toView(view, mapToScene(from, p));
  }

  function pin(p: Xy, yawMap: number): NavPin | null {
    if (!pose) return null;
    return { point: onFloor(pose, p), rotY: mapYawToSceneRotY(pose, yawMap) };
  }

  function syncCancelTarget(visible: boolean): void {
    overlay.setCancelVisible(visible);
    if (!opts.pointer || visible === cancelRegistered) return;
    if (visible) {
      opts.pointer.addTarget({ id: NAV_CANCEL_TARGET_ID, object: overlay.cancelButton, draggable: false });
    } else {
      opts.pointer.removeTarget(NAV_CANCEL_TARGET_ID);
    }
    cancelRegistered = visible;
  }

  /** Строка навигации на статус мостика. `true` — строка изменилась. */
  function pushStatusLine(): boolean {
    const t = now();
    const stale = terminalAtMs !== null && t - terminalAtMs > TERMINAL_LINE_MS;
    const line = stale && !aiming ? null : navStatusLine(state, aiming);
    const key = line ? `${line.value}|${line.level}` : "";
    if (key === lastLineKey) return false;
    lastLineKey = key;
    opts.onStatusLine?.(line);
    return true;
  }

  /** Цель жива: принята, едет или её судьба ещё не известна. */
  function goalLive(): boolean {
    return isGoalLive(state) || state.phase === "unknown";
  }

  /** Поездка, которую начал не пульт; своя цель — впереди, весть без продолжения — уже не факт. */
  function foreignRide(t: number): NavActivity | null {
    if (!ride?.activity.active || ride.activity.fromConsole || goalLive()) return null;
    return t - ride.atMs <= NAV_ACTIVITY_STALE_MS ? ride.activity : null;
  }

  /** Путь на карте показывается: своей цели — пока она жива, чужой — пока свежий (см. шапку модуля). */
  function pathShown(t: number): boolean {
    return pose !== null && pathMap.length > 0 && (goalLive() || t - pathAtMs <= PATH_MAX_AGE_MS);
  }

  /** План для панели «КАРТА»: то же, что слой кладёт на пол, но в кадре `map`. */
  function pushPlan(): void {
    if (!opts.onPlan) return;
    const t = now();
    const live = goalLive();
    const foreign = foreignRide(t);
    const line = navStatusLine(state, false);
    // Итог цели («ПРИЕХАЛ», «НЕ ПРИНЯТО…») держится столько же, сколько на статусе мостика.
    const lineShown = line !== null && (live || (terminalAtMs !== null && t - terminalAtMs <= TERMINAL_LINE_MS));
    opts.onPlan({
      robot: pose,
      path: pathShown(t) ? pathMap : [],
      waypoints,
      ceilingTags,
      mapItems,
      goal: live && state.goal ? { x: state.goal.x, y: state.goal.y, yaw: state.goal.yaw } : null,
      nav: foreign ? { text: rideText(foreign), live: true } : lineShown && line ? { text: line.value, live } : null
    });
  }

  /** Поза робота в кадре `frame`, если она известна и не старше слоя. */
  function localPoseIn(frame: string, t: number): Pose2D | null {
    if (!localPose || localPose.frame !== frame || t - localPose.atMs > LOCAL_COSTMAP_MAX_AGE_MS) return null;
    return localPose.pose;
  }

  /**
   * Слои местной навигации: живут, пока идут кадры, и кладутся по позе
   * робота в их собственном кадре. Путь и след не трогает.
   */
  function refreshLocal(t: number): void {
    localExpiryMs = Infinity;
    const path = localPath;
    const pathPose = path && t - path.atMs <= LOCAL_PATH_MAX_AGE_MS ? localPoseIn(path.frame, t) : null;
    overlay.setLocalPath(path && pathPose ? path.points.map((q) => onFloor(pathPose, q)) : []);
    if (path && pathPose) localExpiryMs = path.atMs + LOCAL_PATH_MAX_AGE_MS;
    const grid = localCostmap;
    const gridPose = grid && t - grid.atMs <= LOCAL_COSTMAP_MAX_AGE_MS ? localPoseIn(grid.frame, t) : null;
    overlay.costmap.place(gridPose);
    if (grid && gridPose) localExpiryMs = Math.min(localExpiryMs, grid.atMs + LOCAL_COSTMAP_MAX_AGE_MS);
  }

  /** Переложить всё из `map` в сцену по текущей позе. */
  function refresh(): void {
    const t = now();
    const live = goalLive();
    const showPath = pathShown(t);
    if (!pose) {
      overlay.setPath([]);
      overlay.setTrail([]);
      overlay.setGoal(null);
      overlay.waypoints.set([]);
      overlay.ceilingTags.set([]);
    } else {
      const p = pose;
      overlay.waypoints.set(waypoints.map((w) => ({ name: w.name, point: onFloor(p, w) })));
      const seen = new Set(ceilingTags?.seen ?? []);
      overlay.ceilingTags.set(
        (ceilingTags?.tags ?? []).map((tag) => ({ point: onFloor(p, tag), seen: seen.has(tag.id) }))
      );
      overlay.setPath(showPath ? pathMap.map((q) => onFloor(p, q)) : []);
      overlay.setTrail(trail.samples(t).map((s) => ({ ...onFloor(p, s), freshness: s.freshness })));
      overlay.setGoal(live && state.goal ? pin(state.goal, state.goal.yaw) : null);
    }
    pathExpiryMs = showPath && !live ? pathAtMs + PATH_MAX_AGE_MS : Infinity;
    refreshLocal(t);
    const foreign = foreignRide(t) !== null;
    rideExpiryMs = foreign ? ride!.atMs + NAV_ACTIVITY_STALE_MS : Infinity;
    syncCancelTarget((live && state.goal !== null) || foreign);
    pushStatusLine();
    pushPlan();
  }

  /** Свежая поза робота или `null` с уведомлением: без неё цель не шлём — робот мог уехать или потерять связь. */
  function freshPose(): Pose2D | null {
    if (!pose || now() - poseAtMs > POSE_MAX_AGE_MS) {
      opts.notify?.("Nav-цель не отправлена: нет свежей позы робота", "warn");
      return null;
    }
    return pose;
  }

  function sendGoal(point: SceneXz, yawBase: number): void {
    const fresh = freshPose();
    if (!fresh) return;
    const m = sceneToMap(fresh, point);
    submitGoal({ x: m.x, y: m.y, yaw: wrapAngle(fresh.yaw + yawBase) });
  }

  function sendGoalMap(target: Xy & { yaw: number }): void {
    if (!freshPose()) return;
    submitGoal({ x: target.x, y: target.y, yaw: wrapAngle(target.yaw) });
  }

  function submitGoal(target: Xy & { yaw: number }): void {
    seq += 1;
    const goal = { seq, x: target.x, y: target.y, yaw: target.yaw };
    const cmd: NavGoalCmd = { cmd: "nav_goal", ts_ms: Date.now(), frame: "map", ...goal };
    if (!opts.send(cmd)) {
      opts.notify?.("Nav-цель не отправлена: нет связи", "warn");
      return;
    }
    dispatch({ kind: "sent", goal });
  }

  function cancel(): void {
    const cmd: NavCancelCmd = { cmd: "nav_cancel", ts_ms: Date.now() };
    if (!opts.send(cmd)) opts.notify?.("Отмена не отправлена: нет связи", "warn");
  }

  function handleEvent(event: unknown): boolean {
    const ev = event as Record<string, unknown> | null;
    const type = typeof ev?.type === "string" ? ev.type : "";
    if (!ev || (!type.startsWith("nav_") && type !== "ceiling_tags" && type !== "map_items")) return false;
    const num = (v: unknown): number | null => (typeof v === "number" && Number.isFinite(v) ? v : null);
    if (type === "nav_goal_ack") {
      const s = num(ev.seq);
      if (s !== null) dispatch({ kind: "ack", seq: s });
    } else if (type === "nav_goal_nack") {
      const reason = typeof ev.reason === "string" ? ev.reason : "unknown";
      dispatch({ kind: "nack", seq: num(ev.seq), reason });
      opts.notify?.(`Nav-цель не принята: ${reasonText(reason)}`, "warn");
    } else if (type === "nav_status") {
      const s = num(ev.seq);
      const x = num(ev.x);
      const y = num(ev.y);
      const yaw = num(ev.yaw);
      if (s === null || x === null || y === null || yaw === null || typeof ev.state !== "string") return true;
      dispatch({
        kind: "status",
        state: ev.state,
        seq: s,
        x,
        y,
        yaw,
        distanceM: num(ev.distance_remaining),
        reason: typeof ev.reason === "string" ? ev.reason : null
      });
    } else if (type === "nav_cancel_ack") {
      // Своей цели нет, но «стой» роботу сервер шлёт всегда: его мог вести кто-то другой.
      const stopped = ev.stop_sent === true ? "Своей цели нет — роботу отправлено «стой»" : "Отменять нечего: активной цели нет";
      if (ev.had_goal === false) opts.notify?.(stopped, "info");
    } else if (type === "nav_waypoints") {
      // Битое событие прежних точек не стирает; пустой список — стирает (источника нет).
      const frame = parseWaypointsEvent(ev);
      if (frame) {
        waypoints = frame.points.slice(0, MAX_WAYPOINT_MARKS);
        refresh();
      }
    } else if (type === "ceiling_tags") {
      // #5888: метки потолка; битое событие прежних не стирает, пустой список — стирает (раскладки нет).
      const frame = parseCeilingTagsEvent(ev);
      if (frame) {
        ceilingTags = frame.tags.length > 0 || frame.seen.length > 0 ? frame : null;
        refresh();
      }
    } else if (type === "map_items") {
      // #5473: мебель и стены карты — только на плане; битое событие прежних не стирает.
      const frame = parseMapItemsEvent(ev);
      if (frame) {
        mapItems = frame;
        overlay.waypoints.setPlanNames(frame.items.map((item) => item.name));
        pushPlan();
      }
    } else if (type === "nav_activity") {
      const activity = parseNavActivity(ev);
      if (activity) {
        ride = { activity, atMs: now() };
        refresh();
      }
      return false; // его же читает «ГОЛОВА» (main.ts)
    } else {
      return false;
    }
    return true;
  }

  return {
    overlay,
    setPose(next) {
      pose = next;
      if (next) {
        poseAtMs = now();
        trail.push(next, poseAtMs);
      }
      refresh();
    },
    setView(next) {
      view = next;
      overlay.setView(next);
      refresh();
    },
    ingestPathPayload(payload) {
      const frame = parseNavPath(payload);
      if (!frame) return false;
      pathMap = frame.points;
      if (frame.points.length > 0) pathAtMs = now();
      refresh();
      return true;
    },
    ingestLocalCostmap(payload) {
      const frame = parseLocalCostmap(payload);
      if (!frame) return false;
      const t = now();
      if (frame.robot) localPose = { frame: frame.frame, pose: frame.robot, atMs: t };
      overlay.costmap.setGrid(frame);
      localCostmap = { frame: frame.frame, atMs: t };
      refreshLocal(t);
      return true;
    },
    ingestLocalPath(payload) {
      const frame = parseLocalPath(payload);
      if (!frame) return false;
      const t = now();
      if (frame.robot) localPose = { frame: frame.frame, pose: frame.robot, atMs: t };
      localPath = { frame: frame.frame, points: frame.points, atMs: t };
      refreshLocal(t);
      return true;
    },
    handleEvent,
    updatePointer(ray, blocked) {
      const out = gesture.update({ armed: aiming, ray: ray && rayFromView(view, ray), blocked });
      overlay.setReticle(out.reticle && toView(view, out.reticle));
      const preview = out.preview ?? out.commit;
      overlay.setPreview(preview && pose ? { point: toView(view, preview.point), rotY: preview.yaw } : null);
      if (out.commit) {
        aiming = false; // одна взводка — одна цель
        overlay.setPreview(null);
        sendGoal(out.commit.point, out.commit.yaw);
      }
      // Итог цели гаснет по таймеру — проверяем в кадре указателя; на плане он гаснет вместе со статусом.
      if (terminalAtMs !== null && pushStatusLine()) pushPlan();
      // Слои, живущие по свежести кадров, гаснут здесь же.
      if (now() > Math.min(pathExpiryMs, localExpiryMs, rideExpiryMs)) refresh();
    },
    handleSelect(id) {
      if (id === NAV_CANCEL_TARGET_ID) cancel();
    },
    toggleAim() {
      aiming = !aiming;
      if (!aiming) gesture.reset();
      overlay.setReticle(null);
      overlay.setPreview(null);
      pushStatusLine();
    },
    isAiming: () => aiming,
    sendGoalMap,
    cancel,
    onDisconnected() {
      aiming = false;
      gesture.reset();
      // Кадров больше не будет: то, что живёт по их свежести, гасим сразу.
      localPath = null;
      localCostmap = null;
      localPose = null;
      ride = null;
      pathAtMs = -Infinity;
      dispatch({ kind: "disconnected" });
      refresh();
    },
    state: () => state,
    dispose() {
      if (cancelRegistered) opts.pointer?.removeTarget(NAV_CANCEL_TARGET_ID);
      overlay.dispose();
    }
  };
}
