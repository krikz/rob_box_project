// Мок-робот для симулятора мостика (issue #3149): серверная сторона
// НАСТОЯЩЕГО протокола rob_box_quest прямо в браузере, без бэкенда.
//
// Клиент подключается к нему обычным `Connection` — через штатный шов
// `ConnectionOptions.WebSocketCtor` (тот же, которым пользуются тесты с
// FakeWebSocket). Никакой логики соединения тут не дублируется: мок
// принимает кадры wire-формата (wire/protocol.ts) и отвечает кадрами того
// же формата, как ws_server.py.
//
// Что умеет (зеркало ws_server.py):
//   HELLO → WELCOME (или ERROR{AUTH_FAIL}, если задан `pin` и он не совпал);
//   JSON_CMD{cmd:ping} (и старый JSON_EVENT ping) → pong с эхом ts_ms;
//   SUBSCRIBE → subscribe_ack{stream_id} | ERROR{TOPIC_UNKNOWN};
//   UNSUBSCRIBE; JSON_CMD по таблице `commands` (unknown → ERROR{UNKNOWN_COMMAND});
//   SET_MODE / ACQUIRE_FLOOR / RELEASE_FLOOR → STATE_UPDATE;
//   SUBSCRIBE.max_hz (#3150) — прореживание стрима + эхо в subscribe_ack;
//   nav_goal / nav_cancel + стрим nav_path (#3151) — sim_nav.ts;
//   dock / dock_cancel (плитка «СТАНЦИЯ», #6302) — sim_dock.ts;
//   стримы costmap_local и nav_local_path (#5660) — sim_local_nav.ts.
//
// Расширение (Nav2, max_hz — отдельными карточками):
//   * новая команда — `robot.registerCommand("nav_goal", handler)`;
//   * новый стрим — `robot.registerStream("nav_path", source)`;
//   * частота стрима считается в одном месте — `subscriptionPeriodMs()`,
//     туда и ляжет `max_hz` из SUBSCRIBE (запись подписки уже хранит
//     исходное сообщение целиком).

import { encodeMsgpackMap } from "../wire/msgpack";
import { SIM_VASYA_PERSON_ID, simFaceList, simFaceMerge, simFacePhoto } from "./sim_faces";
import {
  decodeFrame,
  encodeFrame,
  encodeJsonFrame,
  FrameType,
  type DecodedFrame
} from "../wire/protocol";
import { decodeMsgpackMap } from "../wire/msgpack";
import {
  encodeLidar2d,
  encodeMap2d,
  encodeRobotStatus,
  encodeSupervisorState,
  encodeVoiceState,
  gridToPng
} from "./sim_encoders";
import {
  createDefaultWorld,
  createGrid,
  createRobotState,
  integrateScan,
  scanLidar,
  stepRobot,
  type SimGrid,
  type SimRobotState,
  type SimScan,
  type SimWorld
} from "./sim_world";
import { cameraKindForTopic, type CameraRenderer } from "./sim_camera";
import { stampJpeg } from "../state/frame_stamp";
import { SimNavigator } from "./sim_nav";
import { SimDock } from "./sim_dock";
import { SimMind } from "./sim_mind";
import { SimObserve } from "./sim_observe";
import { SimMusicCode } from "./sim_music_code";
import { SimTaskDraft } from "./sim_task_draft";
import { SimCeilingTags } from "./sim_ceiling_tags";
import { encodeCostmapLocal, encodeLocalPath, encodeNavPath } from "./sim_encoders";
import { mapPoseToOdom, simLocalCostmap, simLocalPlan } from "./sim_local_nav";

// ────────────────────────── типы расширения ──────────────────────────

export interface MockSubscription {
  topic: string;
  streamId: number;
  quality: string;
  /** Исходный SUBSCRIBE целиком. */
  request: Record<string, unknown>;
  /** SUBSCRIBE.max_hz после нормализации (parseMaxHz); null — без лимита. */
  maxHz: number | null;
  /** SUBSCRIBE.max_width после нормализации (parseMaxWidth); null — кадр как есть (issue #5788). */
  maxWidth: number | null;
  nextDueMs: number;
  /** Кадр ещё кодируется (async-камера) — следующий не начинаем. */
  busy: boolean;
  /** Память стрима между кадрами (например, какую ревизию карты уже слали). */
  memo: Record<string, unknown>;
}

export interface MockStreamSource {
  topicId: number;
  kind: "ros_topic" | "camera_direct";
  source: string;
  description: string;
  defaultQuality: "low" | "med" | "high";
  /** Номинальная частота, Гц; 0 — только по событию (onSubscribe/push). */
  rateHz: number;
  produce?(
    robot: MockRobot,
    sub: MockSubscription
  ): Uint8Array | null | Promise<Uint8Array | null>;
  /** Снапшот сразу после subscribe_ack (как voice_state у сервера). */
  onSubscribe?(robot: MockRobot, session: MockSession, sub: MockSubscription): void;
  /** У потока нет источника, как у настоящей консоли (issue #5752): подписка — subscribe_nack{no_source}. */
  noSource?: boolean;
}

export interface MockCommandContext {
  robot: MockRobot;
  session: MockSession;
  cmd: Record<string, unknown>;
}

export type MockCommandHandler = (ctx: MockCommandContext) => void;

export interface MockRobotOptions {
  world?: SimWorld;
  /** Часы (мс). По умолчанию Date.now. */
  now?: () => number;
  /** Рендер камер; `null` — видеокадров нет (jsdom). */
  cameraRenderer?: CameraRenderer | null;
  /** На пульте цвет и глубина с одинаковым штампом снимаются в одной позе. */
  alignDepth?: boolean;
  /** Если задан — HELLO с другим PIN получает AUTH_FAIL. По умолчанию любой. */
  pin?: string | null;
  /** Задержка доставки кадров в одну сторону, мс (для правдоподобного RTT). */
  latencyMs?: number;
  /** Шаг физики, мс. */
  physicsStepMs?: number;
  /** Имя сборки клиента для `WELCOME.client_build` (#5721); `null` — «консоль» её не называет. */
  clientBuild?: string | null;
  /** Что «узел консоли» говорит о службе руля и режимов (#5817); по умолчанию она видна. */
  supervisorService?: "ok" | "missing" | "unknown";
  /**
   * Сторож руля арбитра (`dead_man_timeout_ms` настоящего, 500 мс); 0 — без сторожа. Взводится явной заявкой руля:
   * руль держится, пока держатель шлёт `teleop_heartbeat` или `teleop_twist`.
   */
  deadManTimeoutMs?: number;
}

/** Сторож руля настоящего арбитра (`arbiter_node.py`, параметр `dead_man_timeout_ms`), мс. */
export const SIM_DEAD_MAN_TIMEOUT_MS = 500;

/** Команды супервизору, как их различает мок. */
export type SimSupervisorOp = "set_mode" | "acquire_floor" | "release_floor" | "get_state";

/** Причина отказа узла, когда служба руля и режимов ему не видна (supervisor_call.py, #5817). */
export const SIM_SERVICE_UNAVAILABLE = "supervisor_service_unavailable";

/** Код ошибки и имя вызова в причине отказа — как у настоящего узла (ws_server.py, quest_node.py). */
const SIM_SERVICE_REFUSALS: Record<Exclude<SimSupervisorOp, "get_state">, { code: string; service: string }> = {
  set_mode: { code: "MODE_CONFLICT", service: "set_avatar_mode" },
  acquire_floor: { code: "FLOOR_HELD", service: "acquire_floor" },
  release_floor: { code: "FLOOR_HELD", service: "release_floor" }
};

const SERVER_STREAM_ID_BASE = 0x1000;

// ────────────────────────── сессия (сервер одной вкладки) ──────────────────────────

export class MockSession {
  readonly sessionId: string;
  authenticated = false;
  /** Когда последний раз слали периодический STATE_UPDATE. */
  lastStateUpdateMs = 0;
  readonly subscriptions = new Map<string, MockSubscription>();
  private closed = false;

  constructor(
    private readonly robot: MockRobot,
    private readonly deliver: (bytes: Uint8Array) => void,
    private readonly closeSocket: (code: number, reason: string) => void
  ) {
    this.sessionId = `sim-${Math.random().toString(16).slice(2, 10)}`;
  }

  isClosed(): boolean {
    return this.closed;
  }

  /** Оборвать вкладку со стороны «консоли» (обрыв связи, #6086). */
  drop(code: number, reason: string): void {
    this.closeSocket(code, reason);
  }

  markClosed(): void {
    this.closed = true;
    this.subscriptions.clear();
  }

  sendFrame(type: FrameType, streamId: number, payload: Uint8Array): void {
    if (this.closed) return;
    this.deliver(encodeFrame(type, streamId, payload));
  }

  sendJson(type: FrameType, streamId: number, obj: unknown): void {
    if (this.closed) return;
    this.deliver(encodeJsonFrame(type, streamId, obj));
  }

  sendEvent(event: Record<string, unknown>): void {
    this.sendJson(FrameType.JSON_EVENT, 0, { ts_ms: this.robot.now(), ...event });
  }

  sendError(code: string, message: string): void {
    this.sendJson(FrameType.ERROR, 0, { code, message });
  }

  handleFrame(raw: Uint8Array): void {
    if (this.closed) return;
    let frame: DecodedFrame;
    try {
      frame = decodeFrame(raw);
    } catch (err) {
      this.sendError("BAD_PAYLOAD", (err as Error).message);
      return;
    }
    if (!this.authenticated) {
      if (frame.type !== FrameType.HELLO) {
        this.sendError("BAD_PAYLOAD", "expected HELLO");
        return;
      }
      this.onHello(frame);
      return;
    }
    switch (frame.type) {
      case FrameType.SUBSCRIBE:
        this.onSubscribe(parseJson(frame));
        return;
      case FrameType.UNSUBSCRIBE: {
        const topic = parseJson(frame).topic;
        if (typeof topic === "string") this.subscriptions.delete(topic);
        return;
      }
      case FrameType.JSON_EVENT: {
        const ev = parseJson(frame);
        if (ev.type === "ping") {
          this.sendEvent({ type: "pong", ts_ms: ev.ts_ms ?? null, server_ts_ms: this.robot.now() });
        }
        return;
      }
      case FrameType.JSON_CMD:
        this.robot.dispatchCommand(this, parseJson(frame));
        return;
      case FrameType.SET_MODE:
      case FrameType.ACQUIRE_FLOOR:
      case FrameType.RELEASE_FLOOR:
        this.robot.applySupervisorFrame(this, frame.type, decodeMsgpackMap(frame.payload) ?? {});
        return;
      case FrameType.VOICE_AUDIO:
        // Голос оператора симулятору некуда девать — молча глотаем, как
        // NoOpBridge сервера.
        return;
      case FrameType.GOODBYE:
        this.closeSocket(1000, "goodbye");
        return;
      default:
        this.sendError("BAD_PAYLOAD", `unexpected frame type 0x${frame.type.toString(16)}`);
    }
  }

  private onHello(frame: DecodedFrame): void {
    const hello = parseJson(frame);
    const pin = hello.session_pin;
    if (typeof pin !== "string" || pin.length === 0) {
      this.sendError("BAD_PAYLOAD", "session_pin required");
      return;
    }
    const expected = this.robot.pin;
    if (expected !== null && pin !== expected) {
      this.sendError("AUTH_FAIL", "wrong PIN");
      return;
    }
    this.authenticated = true;
    this.robot.onSessionHello(this);
    const welcome: Record<string, unknown> = {
      server_version: "sim-0.1.0",
      session_id: this.sessionId,
      server_time_ms: this.robot.now(),
      teleop_floor_held_by: this.robot.teleopHolderFor(this)
    };
    // Как узел: поле есть, только когда консоль знает сборку, которую отдаёт.
    if (this.robot.clientBuild !== null) welcome.client_build = this.robot.clientBuild;
    this.sendJson(FrameType.WELCOME, 0, welcome);
    if (this.robot.isEmergency()) this.sendEvent(this.robot.stopEvent());
    this.robot.sendSupervisorState(this);
  }

  private onSubscribe(msg: Record<string, unknown>): void {
    const topic = msg.topic;
    const source = typeof topic === "string" ? this.robot.getStream(topic) : undefined;
    if (typeof topic !== "string" || !source) {
      this.sendError("TOPIC_UNKNOWN", `topic '${String(topic)}' not in registry`);
      return;
    }
    // Как узел консоли (server/stream_sources.py, issue #5752): у потока без источника — отказ, а не ack без кадров.
    if (source.noSource) {
      this.sendEvent({ type: "subscribe_nack", topic, reason: "no_source" });
      return;
    }
    const q = msg.quality;
    const quality = q === "low" || q === "med" || q === "high" ? q : source.defaultQuality;
    // Как ws_server: повторный SUBSCRIBE идемпотентен по stream_id, но
    // обновляет лимит частоты (отсутствие max_hz = снять лимит).
    const maxHz = parseMaxHz(msg.max_hz);
    // Как ws_server: ширина кадра есть только у потоков камер (issue #5788).
    const maxWidth = topic.startsWith("camera_") ? parseMaxWidth(msg.max_width) : null;
    let sub = this.subscriptions.get(topic);
    if (!sub) {
      sub = {
        topic,
        streamId: this.robot.allocateStreamId(),
        quality,
        request: msg,
        maxHz,
        maxWidth,
        nextDueMs: 0,
        busy: false,
        memo: {}
      };
      this.subscriptions.set(topic, sub);
    } else {
      sub.request = msg;
      sub.maxHz = maxHz;
      sub.maxWidth = maxWidth;
      sub.quality = quality;
    }
    const ack: Record<string, unknown> = {
      type: "subscribe_ack",
      topic,
      stream_id: sub.streamId,
      quality,
      kind: source.kind
    };
    if (maxHz !== null) ack.max_hz = maxHz;
    if (maxWidth !== null) ack.max_width = maxWidth;
    this.sendEvent(ack);
    source.onSubscribe?.(this.robot, this, sub);
  }
}

function parseJson(frame: DecodedFrame): Record<string, unknown> {
  try {
    const v = JSON.parse(new TextDecoder().decode(frame.payload));
    return v && typeof v === "object" && !Array.isArray(v) ? (v as Record<string, unknown>) : {};
  } catch {
    return {};
  }
}

// ────────────────────────── робот ──────────────────────────

export class MockRobot {
  readonly world: SimWorld;
  readonly state: SimRobotState;
  readonly grid: SimGrid;
  readonly pin: string | null;
  readonly latencyMs: number;
  readonly now: () => number;
  cameraRenderer: CameraRenderer | null;
  private readonly alignDepth: boolean;
  private exposure?: { stampS: number; pose: SimRobotState };
  /**
   * Имя сборки клиента, которую «отдаёт консоль» (#5721). Поле можно менять на ходу: следующий WELCOME назовёт
   * новое — так симулятор показывает замену консоли при открытой странице.
   */
  clientBuild: string | null;
  /**
   * Видна ли «узлу консоли» служба руля и режимов робота (#5817): идёт в `robot_status.supervisor_service`.
   * Поле можно менять на ходу — так симулятор показывает, как служба пропала и вернулась.
   */
  supervisorService: "ok" | "missing" | "unknown";
  /**
   * Руль свободен (#5817). Арбитра мок не изображает, и обычно руль в симуляторе всегда у сеанса. «Консоль»,
   * запущенная без службы, руль не получала: он свободен и остаётся свободным, когда служба вернулась, — его
   * берут кликом стика, как у настоящего робота.
   */
  private floorFree: boolean;
  /**
   * Сколько тем и служб «консоль» и «робот» не слышат друг у друга из-за разных версий сообщения (#6302): идёт в
   * `robot_status.type_mismatch_count`. Поле можно менять на ходу — так симулятор показывает ячейку «ВЕРСИИ».
   */
  typeMismatchCount = 0;

  /** Голос, которым «робот» говорит сейчас: меняется командой `set_voice` (issue #5827). */
  activeVoiceId = "sim_robot";
  /** Голос ТАРС (issue #5827): null — ТАРС своего не выбирал и говорит голосом личности. */
  operatorVoiceId: string | null = null;
  /**
   * Получила ли «консоль» список голосов от «робота» (issue #5831). `false` — меню выбора голоса покажет «робот не
   * прислал список голосов»: `__robBoxSim.robot.voiceListKnown = false`.
   */
  voiceListKnown = true;
  /**
   * Связи с «консолью» нет (#6086): открытые вкладки рвутся с кодом 1006, новые не открываются, пока связь не вернут.
   * Так симулятор показывает обрыв и вход заново: `__robBoxSim.robot.setLinkDown(true)`.
   */
  linkDown = false;

  /** Последний скан лидара (обновляется в `tick` на 10 Гц). */
  lastScan: SimScan;
  batteryPct = 87;
  voiceState: "idle" | "listening" | "thinking" | "speaking" = "idle";
  private stopSequence = 0;
  private stopOwner: string | null = null;
  supervisorMode = "avatar_present";
  supervisorVersion = 1;
  supervisorSinceMs: number;
  /** Nav2 симулятора (sim_nav.ts): цель, план, pure-pursuit. */
  readonly nav: SimNavigator;
  /** Сервер стыковки симулятора (sim_dock.ts, #6302): шаги по времени. */
  readonly dock: SimDock;
  /**
   * Виден ли «узлу консоли» сервер стыковки (`robot_status.dock_service`, #6302). Проверить плитку без сервера:
   * `__robBoxSim.robot.dockService = "missing"` — кнопки «СТАНЦИИ» гаснут, строка «НЕТ СТЫКОВКИ».
   */
  dockService: "ok" | "missing" | "unknown" = "ok";
  /** Последний teleop_twist — телеоп перебивает навигацию (twist_mux 90 > 10). */
  lastTeleopMs = -Infinity;
  /**
   * Сторож руля (как `dead_man_trip` у арбитра робота): когда держатель последний раз подал признак жизни. `null` —
   * сторож не взведён: руль свободен или «наш с начала сеанса» (удобство симулятора, у настоящего узла руль сначала
   * свободен). Взводит явная заявка руля — так пульт без heartbeat терял руль через 0,55 с на стенде 17.12 (#6155), а в
   * симуляторе этого не было видно.
   */
  private deadManLifeMs: number | null = null;
  private readonly deadManTimeoutMs: number;
  /** События хода для экрана «ГОЛОВА» (sim_mind.ts, issue #5895). */
  readonly mind: SimMind;
  /** Итоги «понаблюдай» для панели «НАБЛЮДЕНИЕ» (sim_observe.ts, #6158). */
  readonly observe: SimObserve;
  /** Живой код диджей-сета для панели «КОД» (sim_music_code.ts, #6949). */
  readonly musicCode: SimMusicCode;
  /** Задание личности от ТАРС: черновик и «отправлено» (sim_task_draft.ts, issue #5917). */
  readonly taskDraft: SimTaskDraft;
  /** Метки потолка для пола и плана (sim_ceiling_tags.ts, issue #5888). */
  readonly ceilingTags: SimCeilingTags;
  /**
   * Стенд HIL (ADR-0178 §4, Э2): мир, как его называет узел сима; `null` — робот не на стенде. Включить на ходу:
   * `__robBoxSim.robot.hilWorld = "building_recess"` — «консоль» шлёт `hil_state` раз в 2 с, как настоящая.
   */
  hilWorld: string | null = null;
  private hilSentMs = Number.NEGATIVE_INFINITY;
  private hilSinceS: number | null = null;
  /** Поездка для «ГОЛОВЫ» (`nav_activity`, core/nav_activity.py): какая цель в работе, с какого момента, когда слали. */
  private navActivityGoal: object | null = null;
  /** Цель, которую дала консоль (`nav_goal`): у `nav_activity` она «с пульта» (`source: "console"`). */
  consoleNavGoal: object | null = null;
  private navActivitySinceMs = 0;
  private navActivitySentMs = Number.NEGATIVE_INFINITY;

  private readonly sessions = new Set<MockSession>();
  private readonly commands = new Map<string, MockCommandHandler>();
  private readonly streams = new Map<string, MockStreamSource>();
  private nextStreamId = SERVER_STREAM_ID_BASE;
  private timer: ReturnType<typeof setInterval> | null = null;
  private lastTickMs = 0;
  private lastScanMs = -Infinity;
  private readonly physicsStepMs: number;

  constructor(opts: MockRobotOptions = {}) {
    this.world = opts.world ?? createDefaultWorld();
    this.now = opts.now ?? (() => Date.now());
    this.state = createRobotState(this.world);
    this.grid = createGrid(this.world);
    this.pin = opts.pin ?? null;
    this.latencyMs = opts.latencyMs ?? 0;
    this.cameraRenderer = opts.cameraRenderer ?? null;
    this.alignDepth = !!opts.alignDepth;
    this.clientBuild = opts.clientBuild ?? null;
    this.supervisorService = opts.supervisorService ?? "ok";
    this.floorFree = this.supervisorService === "missing";
    this.deadManTimeoutMs = opts.deadManTimeoutMs ?? SIM_DEAD_MAN_TIMEOUT_MS;
    this.physicsStepMs = opts.physicsStepMs ?? 20;
    this.supervisorSinceMs = this.now();
    this.mind = new SimMind(this.now());
    this.observe = new SimObserve(this.now());
    this.musicCode = new SimMusicCode(this.now());
    this.taskDraft = new SimTaskDraft(this.now());
    this.ceilingTags = new SimCeilingTags(this.world);
    this.lastScan = scanLidar(this.world, this.state);
    integrateScan(this.grid, this.state, this.lastScan);
    this.nav = new SimNavigator({
      grid: this.grid,
      pose: () => this.state,
      drive: (v, w) => this.setCommandVelocity(v, w),
      // nav_status — только о цели консоли; чужая поездка видна в nav_activity.
      emit: (ev) => {
        if (this.nav.activeGoal() === this.consoleNavGoal) this.broadcastEvent(ev);
      }
    });
    this.dock = new SimDock((ev) => this.broadcastEvent(ev));
    for (const [name, h] of Object.entries(DEFAULT_COMMANDS)) this.commands.set(name, h);
    for (const [topic, s] of Object.entries(DEFAULT_STREAMS)) this.streams.set(topic, s);
  }

  // ── расширение ──
  registerCommand(name: string, handler: MockCommandHandler): void {
    this.commands.set(name, handler);
  }

  registerStream(topic: string, source: MockStreamSource): void {
    this.streams.set(topic, source);
  }

  getStream(topic: string): MockStreamSource | undefined {
    return this.streams.get(topic);
  }

  streamTopics(): string[] {
    return [...this.streams.keys()];
  }

  // Подписки работают с разным сдвигом. Оба датчика берут снимок первого из них в этом такте.
  cameraPose(stampS: number): SimRobotState {
    if (!this.alignDepth) return this.state;
    if (this.exposure?.stampS !== stampS) this.exposure = { stampS, pose: { ...this.state } };
    return this.exposure.pose;
  }

  // ── жизненный цикл ──
  start(): void {
    if (this.timer) return;
    this.lastTickMs = this.now();
    this.timer = setInterval(() => this.tick(), this.physicsStepMs);
  }

  stop(): void {
    this.exposure = undefined;
    if (this.timer) clearInterval(this.timer);
    this.timer = null;
  }

  attach(session: MockSession): void {
    this.sessions.add(session);
  }

  detach(session: MockSession): void {
    session.markClosed();
    this.sessions.delete(session);
  }

  sessionCount(): number {
    return this.sessions.size;
  }

  /** Пропала или вернулась связь «консоли» со страницей (#6086). */
  setLinkDown(down: boolean): void {
    this.linkDown = down;
    if (down) for (const session of [...this.sessions]) session.drop(1006, "link down");
  }

  /** Событие nav_waypoints: сохранённые точки помещения, в `map` (issue #5698). */
  waypointsEvent(now: number): Record<string, unknown> {
    const points = (this.world.waypoints ?? []).map((w) => ({ name: w.name, x: w.x, y: w.y, yaw: w.yaw }));
    return { type: "nav_waypoints", map: points.length > 0 ? "мастерская" : "", points, ts_ms: now };
  }

  /** Событие map_items: мебель помещения и его стены, в `map` (issue #5473). */
  mapItemsEvent(now: number): Record<string, unknown> {
    const walls = this.world.segments.filter((s) => s.kind === "wall").map((s) => [s.ax, s.ay, s.bx, s.by]);
    return { type: "map_items", items: this.world.furniture ?? [], walls, ts_ms: now };
  }

  /** JSON_EVENT всем подключённым сессиям (nav_status у сервера — так же). */
  broadcastEvent(event: Record<string, unknown>): void {
    for (const s of this.sessions) if (s.authenticated) s.sendEvent(event);
  }

  allocateStreamId(): number {
    const sid = this.nextStreamId;
    this.nextStreamId = sid >= 0xffff ? SERVER_STREAM_ID_BASE : sid + 1;
    return sid;
  }

  onSessionHello(session: MockSession): void {
    // Как узел консоли (core/mind_feed.py): вошедшему — последние события хода снимком, потом доска задач.
    const snapshot = this.mind.snapshot(this.now());
    if (snapshot) session.sendEvent(snapshot);
    session.sendEvent(this.mind.tasks(this.now()));
    // Как core/observe_feed.py: вошедшему — последние итоги «понаблюдай» и мозаика.
    const observed = this.observe.snapshot(this.now());
    if (observed) session.sendEvent(observed);
    // Как core/music_code_feed.py: вошедшему — код играющего трека или «не играет».
    session.sendEvent(this.musicCode.snapshot(this.now()));
  }

  isEmergency(): boolean {
    return this.stopOwner !== null;
  }

  mode(): string {
    if (this.isEmergency()) return "emergency";
    const moving = Math.abs(this.state.v) > 0.01 || Math.abs(this.state.w) > 0.01;
    // Едет Nav2, а не оператор — как у сервера (quest_node: teleop_active
    // только от телеопа), это не «teleop».
    if (moving && (this.teleopOverridesNav() || !this.nav.activeGoal())) return "teleop";
    return "idle";
  }

  /** RSSI падает с удалением от «точки доступа» в комнате A. */
  wifiRssi(): number {
    const d = Math.hypot(this.state.x - 4, this.state.y - 3);
    return Math.round(-38 - 18 * Math.log10(Math.max(1, d)) + (Math.random() - 0.5) * 3);
  }

  // ── команды ──
  dispatchCommand(session: MockSession, cmd: Record<string, unknown>): void {
    const name = cmd.cmd;
    const handler = typeof name === "string" ? this.commands.get(name) : undefined;
    if (!handler) {
      session.sendError("UNKNOWN_COMMAND", `unknown JSON_CMD: '${String(name)}' (sim)`);
      return;
    }
    handler({ robot: this, session, cmd });
  }

  setCommandVelocity(v: number, w: number): void {
    if (this.isEmergency()) return;
    this.state.cmdV = v;
    this.state.cmdW = w;
    this.state.lastCmdMs = this.now();
  }

  /** teleop_twist оператора (в отличие от команд навигатора). */
  teleopCommand(v: number, w: number): void {
    this.lastTeleopMs = this.now();
    this.setCommandVelocity(v, w);
  }

  /** Телеоп сейчас перебивает навигацию (twist_mux: quest timeout 0.5 с). */
  teleopOverridesNav(): boolean {
    return this.now() - this.lastTeleopMs <= TELEOP_MUX_TIMEOUT_MS;
  }

  stopEvent(): Record<string, unknown> {
    return {
      type: "emergency_lock",
      active: this.isEmergency(),
      stop_id: this.isEmergency() ? String(this.stopSequence) : "",
      owner: this.stopOwner ?? ""
    };
  }

  resetStop(session: MockSession, stopId: unknown): void {
    const client = `quest:${session.sessionId}`;
    if (!this.isEmergency() || stopId !== String(this.stopSequence)) {
      session.sendEvent({ ...this.stopEvent(), reason: "stale" });
    } else if (this.stopOwner !== client && this.teleopHolderFor(session) !== client) {
      session.sendEvent({ ...this.stopEvent(), reason: "forbidden" });
    } else {
      this.stopOwner = null;
      this.broadcastEvent(this.stopEvent());
    }
  }

  emergencyStop(session: MockSession): void {
    // quest_node.emergency_stop (#3151): аварийный стоп отменяет и nav-цель, и стыковку (#6302).
    this.nav.cancel(this.now());
    this.dock.cancel(this.now());
    this.stopOwner ??= `quest:${session.sessionId}`;
    this.stopSequence++;
    this.broadcastEvent(this.stopEvent());
    this.state.cmdV = 0;
    this.state.cmdW = 0;
    this.state.v = 0;
    this.state.w = 0;
  }

  // ── supervisor ──
  /**
   * Кто держит руль с точки зрения сеанса: он сам или никто (`null`). Сеанс назван так, как его называет настоящий
   * узел, — `quest:<session_id>` (`make_server_client_id`): голый session_id страница за свой руль не считает, и
   * таблица статуса симулятора писала «РУЛЬ ЗАНЯТ» при своём руле.
   */
  teleopHolderFor(session: MockSession): string | null {
    // У подключённых к одному симулятору зрителей только один руль.
    const driver = [...this.sessions].find((s) => s.authenticated) ?? session;
    return this.floorFree ? null : `quest:${driver.sessionId}`;
  }

  sendSupervisorState(session: MockSession): void {
    session.sendFrame(
      FrameType.STATE_UPDATE,
      0,
      encodeSupervisorState({
        mode: this.supervisorMode,
        teleopHolder: this.teleopHolderFor(session),
        voiceHolder: null,
        sinceMs: this.supervisorSinceMs,
        lastEvent: "sim",
        version: this.supervisorVersion
      })
    );
  }

  /**
   * Команда супервизору: режим, взять или отдать руль, спросить состояние.
   *
   * Режим и руль у настоящего узла идут службой робота. Пока «узел» её не видит (#5817), он отказывает сразу, не
   * дожидаясь ответа, — тем же кодом и той же причиной, что настоящий (ws_server.py, supervisor_call.py).
   * Состояние узел отдаёт из своей памяти: оно доходит и без службы.
   */
  supervisorCommand(session: MockSession, op: SimSupervisorOp, mode?: string): void {
    if (op !== "get_state" && this.supervisorService === "missing") {
      const refusal = SIM_SERVICE_REFUSALS[op];
      session.sendError(refusal.code, `${SIM_SERVICE_UNAVAILABLE}:${refusal.service}`);
      return;
    }
    if (op === "set_mode" && mode !== undefined) this.setSupervisorMode(mode);
    if (op === "acquire_floor") {
      this.floorFree = false;
      this.deadManLifeMs = this.deadManTimeoutMs > 0 ? this.now() : null;
    }
    if (op === "release_floor" && this.teleopHolderFor(session) === `quest:${session.sessionId}`) {
      this.floorFree = true;
      this.deadManLifeMs = null;
      this.teleopCommand(0, 0);
    }
    this.sendSupervisorState(session);
  }

  /** Признак жизни держателя руля (`teleop_heartbeat` или `teleop_twist`, как у узла консоли): сторож ждёт дальше. */
  noteTeleopLife(session: MockSession): void {
    if (this.deadManLifeMs === null || this.teleopHolderFor(session) !== `quest:${session.sessionId}`) return;
    this.deadManLifeMs = this.now();
  }

  /** Держатель молчит дольше срока — руль свободен, колёса стоят, всем — новое состояние (как `dead_man_trip`). */
  private checkDeadMan(now: number): void {
    if (this.deadManLifeMs === null || this.floorFree || now - this.deadManLifeMs <= this.deadManTimeoutMs) return;
    this.floorFree = true;
    this.deadManLifeMs = null;
    this.teleopCommand(0, 0);
    for (const session of this.sessions) if (session.authenticated) this.sendSupervisorState(session);
  }

  applySupervisorFrame(session: MockSession, type: FrameType, body: Record<string, unknown>): void {
    const op: SimSupervisorOp =
      type === FrameType.SET_MODE ? "set_mode" : type === FrameType.ACQUIRE_FLOOR ? "acquire_floor" : "release_floor";
    this.supervisorCommand(session, op, typeof body.mode === "string" ? body.mode : undefined);
  }

  setSupervisorMode(mode: string): void {
    this.supervisorMode = mode;
    this.supervisorVersion += 1;
    this.supervisorSinceMs = this.now();
  }

  // ── такт ──
  tick(): void {
    const now = this.now();
    const dt = Math.min(0.1, Math.max(0, (now - this.lastTickMs) / 1000));
    this.lastTickMs = now;
    this.checkDeadMan(now);
    if (this.isEmergency()) {
      this.state.cmdV = 0;
      this.state.cmdW = 0;
    } else {
      this.nav.step(now, this.teleopOverridesNav());
    }
    stepRobot(this.world, this.state, dt, now);
    const moving = Math.abs(this.state.v) + Math.abs(this.state.w) > 0.01;
    this.batteryPct = Math.max(5, this.batteryPct - dt * (moving ? 0.05 : 0.01));
    if (now - this.lastScanMs >= 100) {
      this.lastScanMs = now;
      this.lastScan = scanLidar(this.world, this.state);
      integrateScan(this.grid, this.state, this.lastScan);
    }
    for (const event of this.mind.due(now)) this.broadcastEvent(event);
    for (const event of this.taskDraft.due(now)) this.broadcastEvent(event);
    for (const event of this.observe.due(now)) this.broadcastEvent(event);
    for (const event of this.musicCode.due(now)) this.broadcastEvent(event);
    const tasks = this.mind.takeTasks(now);
    if (tasks) this.broadcastEvent(tasks);
    const tags = this.sessions.size > 0 ? this.ceilingTags.poll(this.state, now) : null;
    if (tags) this.broadcastEvent(tags);
    this.dock.step(now);
    this.pumpHil(now);
    this.pumpNavActivity(now);
    for (const session of this.sessions) this.pumpStreams(session, now);
  }

  /**
   * Куда робот едет (как core/nav_activity.py): цель в работе — раз в секунду имя точки у цели и остаток по прямой;
   * цели не стало — одно «не едет». Консоль шлёт то же для цели от любого источника.
   */
  private pumpNavActivity(now: number): void {
    const goal = this.nav.activeGoal();
    if (goal === null) {
      if (this.navActivityGoal === null) return;
      this.navActivityGoal = null;
      this.broadcastEvent({ type: "nav_activity", active: false });
      return;
    }
    if (goal !== this.navActivityGoal) {
      this.navActivityGoal = goal;
      this.navActivitySinceMs = now;
      this.navActivitySentMs = Number.NEGATIVE_INFINITY;
    }
    if (now - this.navActivitySentMs < 1000) return;
    this.navActivitySentMs = now;
    const near = (this.world.waypoints ?? []).find((point) => Math.hypot(point.x - goal.x, point.y - goal.y) <= 0.75);
    this.broadcastEvent({
      type: "nav_activity",
      active: true,
      target: near?.name ?? null,
      x: goal.x,
      y: goal.y,
      distance_m: Math.round(Math.hypot(goal.x - this.state.x, goal.y - this.state.y) * 10) / 10,
      age_s: Math.round((now - this.navActivitySinceMs) / 100) / 10,
      ...(goal === this.consoleNavGoal ? { source: "console" } : {})
    });
  }

  /** Стенд HIL: «включён» раз в 2 с, пока задан мир; сняли — одно «выключен» (как core/hil_state.py). */
  private pumpHil(now: number): void {
    if (this.hilWorld === null) {
      if (this.hilSinceS === null) return;
      this.hilSinceS = null;
      this.hilSentMs = Number.NEGATIVE_INFINITY;
      this.broadcastEvent({ type: "hil_state", on: false, world: null, since: null, rtf: null });
      return;
    }
    if (now - this.hilSentMs < 2000) return;
    this.hilSentMs = now;
    this.hilSinceS ??= Math.round(now / 100) / 10;
    this.broadcastEvent({ type: "hil_state", on: true, world: this.hilWorld, since: this.hilSinceS, rtf: 0.91 });
  }

  private pumpStreams(session: MockSession, now: number): void {
    for (const sub of session.subscriptions.values()) {
      const source = this.streams.get(sub.topic);
      if (!source?.produce) continue;
      const period = subscriptionPeriodMs(source, sub);
      if (period <= 0 || sub.busy || now < sub.nextDueMs) continue;
      sub.nextDueMs = now + period;
      const out = source.produce(this, sub);
      if (out instanceof Promise) {
        sub.busy = true;
        out.then(
          (bytes) => {
            sub.busy = false;
            if (bytes && session.subscriptions.get(sub.topic) === sub) {
              session.sendFrame(FrameType.BINARY_FRAME, sub.streamId, bytes);
            }
          },
          () => {
            sub.busy = false;
          }
        );
      } else if (out) {
        session.sendFrame(FrameType.BINARY_FRAME, sub.streamId, out);
      }
    }
    // Supervisor-снапшот раз в 5 с (как периодический STATE_UPDATE).
    if (now - session.lastStateUpdateMs >= 5000) {
      session.lastStateUpdateMs = now;
      this.sendSupervisorState(session);
      // Точки навигации, мебель и стены — тем же шагом, что у сервера (core/waypoints.py, core/map_items.py).
      session.sendEvent(this.waypointsEvent(now));
      session.sendEvent(this.mapItemsEvent(now));
    }
  }
}

/**
 * Период кадров подписки, мс. Единственное место, где считается частота:
 * номинал стрима, прореженный до SUBSCRIBE.max_hz (#3150), если лимит
 * строже номинала. Событийные стримы (rateHz = 0) лимит не включает.
 */
export function subscriptionPeriodMs(source: MockStreamSource, sub: MockSubscription): number {
  if (source.rateHz <= 0) return 0;
  const hz = sub.maxHz !== null ? Math.min(source.rateHz, sub.maxHz) : source.rateHz;
  return 1000 / hz;
}

/** Потолок max_hz (stream_rate.py MAX_HZ_CEILING). */
export const MAX_HZ_CEILING = 120;

/**
 * SUBSCRIBE.max_hz → Гц или null (без лимита) — зеркало stream_rate.py
 * parse_max_hz: null для отсутствия, bool, не-числа, NaN/inf, ≤ 0, > 120.
 */
export function parseMaxHz(raw: unknown): number | null {
  if (typeof raw !== "number" || !Number.isFinite(raw)) return null;
  if (raw <= 0 || raw > MAX_HZ_CEILING) return null;
  return raw;
}

/** Границы max_width (stream_size.py MIN_MAX_WIDTH / MAX_MAX_WIDTH). */
export const MIN_MAX_WIDTH = 160;
export const MAX_MAX_WIDTH = 4096;

/**
 * SUBSCRIBE.max_width → точки или null (кадр как есть) — зеркало stream_size.py
 * parse_max_width: null для отсутствия, bool, не-числа, NaN/inf и значения вне границ.
 */
export function parseMaxWidth(raw: unknown): number | null {
  if (typeof raw !== "number" || !Number.isFinite(raw)) return null;
  const width = Math.trunc(raw);
  if (width < MIN_MAX_WIDTH || width > MAX_MAX_WIDTH) return null;
  return width;
}

/** twist_mux: quest timeout 0.5 с — столько телеоп держит приоритет над nav. */
export const TELEOP_MUX_TIMEOUT_MS = 500;

// ────────────────────────── таблица команд ──────────────────────────

function num(v: unknown): number {
  return typeof v === "number" && Number.isFinite(v) ? v : 0;
}

/**
 * Голоса мок-«провайдера». Одиннадцать, как у настоящего (yandex — 11, minimax — 10): в меню выбора голоса
 * помещается страница из пяти, и листание в симуляторе должно быть видно так же, как у робота (issue #5827).
 */
export const SIM_VOICES: ReadonlyArray<{
  voice_id: string;
  display_name: string;
  language: string;
  gender: "female" | "male" | "neutral";
  provider: string;
}> = [
  { voice_id: "sim_robot", display_name: "Робот (sim)", language: "ru", gender: "neutral", provider: "sim" },
  { voice_id: "sim_alt", display_name: "Второй голос (sim)", language: "ru", gender: "female", provider: "sim" },
  ...Array.from({ length: 9 }, (_, index) => ({
    voice_id: `sim_voice_${index + 3}`,
    display_name: `Голос ${index + 3} (sim)`,
    language: "ru",
    gender: index % 2 === 0 ? ("male" as const) : ("female" as const),
    provider: "sim"
  }))
];

export const DEFAULT_COMMANDS: Readonly<Record<string, MockCommandHandler>> = Object.freeze({
  ping: ({ session, cmd }) => session.sendEvent({ type: "pong", ts_ms: cmd.ts_ms ?? null }),
  // Экран «ЛИЦА» (#6033, #6051): сегодня — восемь лиц, вся база — 42 (страницы по 30), у третьего снимка нет;
  // склейка отвечает через 0,6 с — видно «ОБЪЕДИНЯЮ…» (dev/sim_faces.ts).
  face_list: ({ session, cmd }) =>
    session.sendEvent(simFaceList(cmd.filter, Date.now(), typeof cmd.offset === "number" ? cmd.offset : 0)),
  face_photo: ({ session, cmd }) => session.sendEvent(simFacePhoto(String(cmd.person_id ?? ""), Date.now())),
  face_merge: ({ session, cmd }) => {
    const sources = Array.isArray(cmd.source_ids) ? cmd.source_ids.map(String) : [];
    const reply = simFaceMerge(String(cmd.target_id ?? ""), sources, Date.now());
    setTimeout(() => session.sendEvent(reply), 600);
  },
  stream_list: ({ robot, session }) =>
    session.sendEvent({
      type: "stream_list",
      items: robot.streamTopics().map((topic) => {
        const s = robot.getStream(topic)!;
        return {
          topic,
          topic_id: s.topicId,
          kind: s.kind,
          source: s.source,
          default_quality: s.defaultQuality,
          description: s.description,
          has_source: !s.noSource
        };
      })
    }),
  stream_select: ({ robot, session, cmd }) => {
    const topic = cmd.topic;
    const src = typeof topic === "string" ? robot.getStream(topic) : undefined;
    if (!src || typeof topic !== "string") {
      session.sendError("TOPIC_UNKNOWN", `topic '${String(topic)}' not in registry`);
      return;
    }
    session.sendEvent({
      type: "stream_select_ack",
      topic,
      stream_id: session.subscriptions.get(topic)?.streamId ?? null,
      kind: src.kind
    });
  },
  teleop_twist: ({ robot, session, cmd }) => {
    if (robot.teleopHolderFor(session) !== `quest:${session.sessionId}`) return;
    robot.noteTeleopLife(session);
    const lin = (cmd.linear ?? {}) as Record<string, unknown>;
    const ang = (cmd.angular ?? {}) as Record<string, unknown>;
    // deadman=false → стоп (FSM шлёт такой twist при отпускании Space).
    if (cmd.deadman === false) robot.teleopCommand(0, 0);
    else robot.teleopCommand(num(lin.x), num(ang.z));
  },
  teleop_heartbeat: ({ robot, session }) => robot.noteTeleopLife(session),
  stop_emergency: ({ robot, session }) => robot.emergencyStop(session),
  reset_emergency: ({ robot, session, cmd }) => robot.resetStop(session, cmd.stop_id),
  list_voices: ({ robot, session }) => {
    // «Консоль» списка от «робота» не получила (issue #5831): пусто и причина, как у настоящего узла.
    if (!robot.voiceListKnown) {
      session.sendEvent({ type: "voice_list", voices: [], active_provider: "", active_voice: "", error: "tts_unreachable" });
      return;
    }
    session.sendEvent({
      type: "voice_list",
      voices: SIM_VOICES,
      active_provider: "sim",
      active_voice: robot.activeVoiceId,
      // Мок различает голоса агентов, как робот с раздельными голосами (#5827): поле есть всегда, пусть null.
      operator_voice: robot.operatorVoiceId
    });
  },
  set_voice: ({ robot, session, cmd }) => {
    // Как настоящий узел: голоса, которого нет в списке, не бывает — отказ; применённый голос запоминается,
    // и следующий `voice_list` называет его активным. `agent: "operator"` — голос ТАРС; эхо агента — в ответе.
    const agent = cmd.agent === "operator" ? "operator" : undefined;
    const voiceId = String(cmd.voice_id ?? robot.activeVoiceId);
    if (!SIM_VOICES.some((voice) => voice.voice_id === voiceId)) {
      session.sendEvent({ type: "voice_set_nack", voice_id: voiceId, reason: "voice_unavailable", ...(agent ? { agent } : {}) });
      return;
    }
    if (agent === "operator") robot.operatorVoiceId = voiceId;
    else robot.activeVoiceId = voiceId;
    session.sendEvent({
      type: "voice_set_ack",
      voice_id: voiceId,
      preset: String(cmd.preset ?? "technical"),
      language: String(cmd.language ?? "ru"),
      ...(agent ? { agent } : {})
    });
  },
  preview_voice: ({ session, cmd }) =>
    session.sendEvent({
      type: "preview_voice_error",
      request_id: String(cmd.request_id ?? ""),
      reason: "sim: нет синтеза речи в симуляторе"
    }),
  voice_mode: ({ session, cmd }) => session.sendEvent({ type: "voice_mode_ack", mode: String(cmd.mode ?? "off") }),
  // Как настоящий сервер: в подтверждении — то, что применено (ws_server._json_cmd_voice_pipeline).
  voice_pipeline: ({ session, cmd }) =>
    session.sendEvent({
      type: "voice_pipeline_ack",
      llm_enabled: cmd.llm_enabled === true,
      preset: typeof cmd.preset === "string" ? cmd.preset : "",
      language: typeof cmd.language === "string" ? cmd.language : "ru"
    }),
  voice_listen_start: ({ session }) => session.sendEvent({ type: "voice_listen_ack", active: true }),
  voice_listen_stop: ({ session }) => session.sendEvent({ type: "voice_listen_ack", active: false }),
  voice_ptt_start: ({ robot, session }) => {
    robot.voiceState = "listening";
    session.sendEvent({ type: "voice_state", state: "listening", holder_id: session.sessionId });
  },
  voice_ptt_stop: ({ robot, session }) => {
    robot.voiceState = "idle";
    session.sendEvent({ type: "voice_state", state: "idle" });
  },
  supervisor_set_mode: supervisorCmd,
  supervisor_acquire_floor: supervisorCmd,
  supervisor_release_floor: supervisorCmd,
  supervisor_get_state: supervisorCmd,
  avatar_set_mode: supervisorCmd,
  avatar_acquire_floor: supervisorCmd,
  avatar_release_floor: supervisorCmd,
  nav_goal: navGoalCmd,
  // Как настоящая консоль: had_goal — о своей цели, а «стой» останавливает робота, кто бы его ни вёл (robot_halt.py).
  nav_cancel: ({ robot, session }) => {
    const goal = robot.nav.activeGoal();
    robot.nav.cancel(robot.now());
    const hadGoal = goal !== null && goal === robot.consoleNavGoal;
    session.sendEvent({ type: "nav_cancel_ack", had_goal: hadGoal, stop_sent: true });
  },
  dock: dockCmd,
  // Отмена — без руля, как nav_cancel (server/dock_cmd.py).
  dock_cancel: ({ robot, session }) => {
    const hadGoal = robot.dock.cancel(robot.now());
    session.sendEvent({ type: "dock_cancel_ack", had_goal: hadGoal });
  },
  // Сводка и журнал клиента: настоящий сервер пишет их в свой журнал и не отвечает; симулятору писать некуда.
  client_report: () => undefined,
  client_journal: () => undefined
});

/** Причины nav_goal_nack (core/nav_goal.py NACK_*). */
export const NAV_NACK = Object.freeze({
  badPayload: "bad_payload",
  badFrame: "bad_frame",
  floorHeld: "floor_held",
  emergency: "emergency_active"
});

/**
 * nav_goal (ws_server._json_cmd_nav_goal + parse_nav_goal): frame обязан
 * быть "map", seq — целое, x/y/yaw — конечные числа; цель без руля → nack
 * floor_held; E-STOP → nack. Руль у сессии симулятора свой всегда, кроме
 * «консоли», запущенной без службы руля (#5817).
 */
function navGoalCmd({ robot, session, cmd }: MockCommandContext): void {
  const rawSeq = cmd.seq;
  const seq = typeof rawSeq === "number" && Number.isInteger(rawSeq) ? rawSeq : null;
  const nack = (reason: string): void => {
    const ev: Record<string, unknown> = { type: "nav_goal_nack", reason };
    if (seq !== null) ev.seq = seq;
    session.sendEvent(ev);
  };
  if (cmd.frame !== "map") return nack(NAV_NACK.badFrame);
  const finite = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
  if (seq === null || !finite(cmd.x) || !finite(cmd.y) || !finite(cmd.yaw)) return nack(NAV_NACK.badPayload);
  if (robot.teleopHolderFor(session) !== `quest:${session.sessionId}`) return nack(NAV_NACK.floorHeld);
  if (robot.isEmergency()) return nack(NAV_NACK.emergency);
  const yaw = Math.atan2(Math.sin(cmd.yaw), Math.cos(cmd.yaw));
  robot.nav.start({ seq, x: cmd.x, y: cmd.y, yaw: yaw === -Math.PI ? Math.PI : yaw }, robot.now());
  robot.consoleNavGoal = robot.nav.activeGoal();
  session.sendEvent({ type: "nav_goal_ack", seq });
}

/**
 * dock (server/dock_cmd.py + QuestBridge.dock): seq — целое, action — dock | undock; без руля → floor_held; стоп →
 * emergency_active; идёт другая → dock_busy. Своя nav-цель снимается, как у настоящей консоли.
 */
function dockCmd({ robot, session, cmd }: MockCommandContext): void {
  const seq = typeof cmd.seq === "number" && Number.isInteger(cmd.seq) ? cmd.seq : null;
  const nack = (reason: string): void => {
    const ev: Record<string, unknown> = { type: "dock_nack", reason };
    if (seq !== null) ev.seq = seq;
    session.sendEvent(ev);
  };
  const action = cmd.action;
  if (seq === null || (action !== "dock" && action !== "undock")) return nack(NAV_NACK.badPayload);
  if (robot.teleopHolderFor(session) !== `quest:${session.sessionId}`) return nack(NAV_NACK.floorHeld);
  if (robot.isEmergency()) return nack(NAV_NACK.emergency);
  if (robot.dockService !== "ok") return nack("dock_unavailable");
  if (robot.dock.busy()) return nack("dock_busy");
  robot.nav.cancel(robot.now());
  // Как у консоли: «ушло в сервер стыковки» раньше, чем сервер ответил «принял».
  session.sendEvent({ type: "dock_ack", seq, action });
  robot.dock.start(seq, action, robot.now());
}

/** Какая это команда супервизору: имена v1 (`supervisor_*`) и v2 (`avatar_*`) значат одно и то же. */
export function simSupervisorOp(cmd: unknown): SimSupervisorOp {
  const name = typeof cmd === "string" ? cmd : "";
  if (name.endsWith("_set_mode")) return "set_mode";
  if (name.endsWith("_acquire_floor")) return "acquire_floor";
  if (name.endsWith("_release_floor")) return "release_floor";
  return "get_state";
}

function supervisorCmd({ robot, session, cmd }: MockCommandContext): void {
  robot.supervisorCommand(session, simSupervisorOp(cmd.cmd), typeof cmd.mode === "string" ? cmd.mode : undefined);
}

// ────────────────────────── таблица стримов ──────────────────────────

/**
 * Глубина в симуляторе доезжает позже своего кадра цвета, как на роботе: замер на консоли 17.12 — на 60–130 мс
 * (консоль перекодирует PNG глубины в JPEG). Наложение глубины на экран-стену (#5785) обязано это переживать.
 */
export const SIM_DEPTH_LAG_MS = 80;

function cameraStream(topicId: number, source: string, description: string, lagMs = 0): MockStreamSource {
  return {
    topicId,
    kind: "ros_topic",
    source,
    description: `SIM: ${description}`,
    defaultQuality: "med",
    rateHz: 10,
    produce(robot, sub) {
      const kind = cameraKindForTopic(sub.topic);
      if (!robot.cameraRenderer || !kind) return null;
      const nowMs = robot.now();
      // Время съёмки в JPEG, как у консоли (#5785): цвет и глубина «сняты» в одну десятую секунды — наложение
      // глубины на экран-стену подбирает их в пару.
      const stampS = Math.floor(nowMs / 100) / 10;
      return robot
        .cameraRenderer({
          world: robot.world,
          robot: kind === "ceiling" ? robot.state : robot.cameraPose(stampS),
          topic: sub.topic,
          kind,
          nowMs,
          mode: robot.mode(),
          maxWidth: sub.maxWidth
        })
        .then((jpeg) => (jpeg ? stampJpeg(jpeg, stampS) : null))
        .then((jpeg) =>
          jpeg && lagMs > 0 ? new Promise<Uint8Array | null>((resolve) => setTimeout(() => resolve(jpeg), lagMs)) : jpeg
        );
    }
  };
}

/**
 * Полный кадр карты (с PNG, ~336 КБ несжатого RGBA) — только при значимом
 * изменении и не чаще раза в 5 с (quest_node.py MAP_PNG_MIN_PERIOD_S = 5).
 */
export const MAP_PNG_MIN_PERIOD_MS = 5000;
/** «Значимо» — изменилось хотя бы столько клеток (5 см) с прошлого PNG. */
export const MAP_PNG_MIN_CHANGED_CELLS = 25;
/** Мелкие изменения всё же доезжают, но не чаще раза в 30 с. */
export const MAP_PNG_MINOR_PERIOD_MS = 30_000;
/** Без изменений — PNG раз в минуту (подписка и так начинается с PNG). */
export const MAP_PNG_KEEPALIVE_MS = 60_000;

/**
 * Нужен ли PNG в очередном кадре map_2d. Первый кадр подписки — всегда
 * (BINARY_FRAME не latched: иначе новый подписчик стоял бы на пустом полу).
 */
export function mapPngDue(
  now: number,
  last: { ms: number; changedCells: number } | null,
  changedCells: number
): boolean {
  if (!last) return true;
  const since = now - last.ms;
  const delta = changedCells - last.changedCells;
  if (delta >= MAP_PNG_MIN_CHANGED_CELLS) return since >= MAP_PNG_MIN_PERIOD_MS;
  if (delta > 0) return since >= MAP_PNG_MINOR_PERIOD_MS;
  return since >= MAP_PNG_KEEPALIVE_MS;
}

export const DEFAULT_STREAMS: Readonly<Record<string, MockStreamSource>> = Object.freeze({
  camera_rear: cameraStream(0x1001, "/camera/camera/color/image_raw", "OAK-D color — вид вперёд"),
  // У настоящей консоли этих двух потоков нет (#5752): передней камеры на роботе нет, depthai в образе — тоже.
  camera_front: { ...cameraStream(0x1002, "/camera/front/image_raw", "передняя камера"), noSource: true },
  camera_oak_color: { ...cameraStream(0x1003, "oak:color", "OAK-D color (depthai)"), noSource: true },
  camera_oak_depth: cameraStream(0x1004, "/camera/camera/depth/image_rect_raw", "глубина OAK-D", SIM_DEPTH_LAG_MS),
  camera_ceiling: cameraStream(0x1005, "/ceiling_camera/image_raw/compressed", "потолочная камера"),
  lidar_2d: {
    topicId: 0x1101,
    kind: "ros_topic",
    source: "/scan",
    description: "SIM: 2D LiDAR 360°, 10 Hz",
    defaultQuality: "high",
    rateHz: 10,
    produce: (robot) => encodeLidar2d(robot.lastScan)
  },
  map_2d: {
    topicId: 0x1103,
    kind: "ros_topic",
    source: "/rtabmap/map",
    description: "SIM: карта открывается по мере осмотра",
    defaultQuality: "low",
    rateHz: 5,
    produce(robot, sub) {
      const now = robot.now();
      const last = (sub.memo.png as { ms: number; changedCells: number } | undefined) ?? null;
      let png: Uint8Array | null = null;
      if (mapPngDue(now, last, robot.grid.changedCells)) {
        png = gridToPng(robot.grid);
        sub.memo.png = { ms: now, changedCells: robot.grid.changedCells };
      }
      const { x, y, yaw } = robot.state;
      return encodeMap2d({ grid: robot.grid, robot: { x, y, yaw }, tsMs: now, png });
    }
  },
  robot_status: {
    topicId: 0x1201,
    kind: "ros_topic",
    source: "aggregation",
    description: "SIM: 1 Hz battery/wifi/mode/vel/robot_age",
    defaultQuality: "med",
    rateHz: 1,
    produce: (robot) =>
      encodeRobotStatus({
        batteryPct: robot.batteryPct,
        batteryV: 22.2 + (robot.batteryPct / 100) * 3,
        wifiRssi: robot.wifiRssi(),
        mode: robot.mode(),
        velLinear: robot.state.v,
        velAngular: robot.state.w,
        tsMs: robot.now(),
        // Робот симулятора живёт в том же процессе, что и «консоль»: его одометрия всегда свежая.
        robotAgeMs: 0,
        supervisorService: robot.supervisorService,
        typeMismatchCount: robot.typeMismatchCount,
        dockService: robot.dockService
      })
  },
  // Рамки детекций (#6037): человек ходит по кадру главного экрана, чашка стоит на месте; 5 Гц, как консоль.
  // У лица — `pid`, полный id человека в базе лиц, как `embedding_id` у робота (#5767): по нему карточка «кто перед
  // роботом» берёт снимок и сводку «Васи» из базы симулятора (`sim_faces.ts`, id строки — первые 8 знаков).
  person_detections: {
    topicId: 0x1301,
    kind: "ros_topic",
    source: "phase2_source",
    description: "SIM: рамки детекций на кадре главного экрана (5 Гц)",
    defaultQuality: "low",
    rateHz: 5,
    produce(robot) {
      const t = robot.now() / 1000;
      return encodeMsgpackMap({
        ts_ms: robot.now(),
        detections: [
          { id: 0, cls: "person", x: 0.5 + 0.25 * Math.sin(t / 3), y: 0.55, z: 2.4, w: 0.16, h: 0.62, conf: 0.91 },
          { id: 1, cls: "cup", x: 0.22, y: 0.78, z: 1.1, w: 0.07, h: 0.1, conf: 0.66 },
          {
            id: 2,
            cls: "face",
            x: 0.5 + 0.25 * Math.sin(t / 3),
            y: 0.33,
            z: 2.4,
            w: 0.05,
            h: 0.08,
            conf: 0.8,
            name: "Вася",
            pid: SIM_VASYA_PERSON_ID
          }
        ]
      });
    }
  },
  nav_path: {
    topicId: 0x1104,
    kind: "ros_topic",
    source: "/plan",
    description: "SIM: глобальный план Nav2 (≤ 2 Гц)",
    defaultQuality: "low",
    // NAV_PATH_MIN_PERIOD_S = 0.5; кадр уходит только при смене плана
    // (пересчёт раз в 1 с) и один пустой (n = 0) по завершении цели.
    rateHz: 2,
    produce(robot, sub) {
      const rev = robot.nav.pathRevision;
      if (sub.memo.navRevision === rev) return null;
      const first = sub.memo.navRevision === undefined;
      sub.memo.navRevision = rev;
      const pts = robot.nav.currentPath();
      // Свежая подписка без цели — молчим, как сервер без /plan.
      if (first && pts.length === 0) return null;
      return encodeNavPath({ frame: "map", points: pts, tsMs: robot.now() });
    }
  },
  costmap_local: {
    topicId: 0x1105,
    kind: "ros_topic",
    source: "/local_costmap/costmap",
    description: "SIM: локальный костмап Nav2 (окно 5×5 м, ≤ 1 Гц)",
    defaultQuality: "low",
    // COSTMAP_MIN_PERIOD_S = 1.0 (streams/local_nav.py).
    rateHz: 1,
    produce(robot) {
      const odom = mapPoseToOdom(robot.state);
      return encodeCostmapLocal({
        frame: "odom",
        ...simLocalCostmap(odom, robot.lastScan),
        robot: odom,
        tsMs: robot.now()
      });
    }
  },
  nav_local_path: {
    topicId: 0x1106,
    kind: "ros_topic",
    source: "/local_plan",
    description: "SIM: траектория контроллера Nav2 (≤ 5 Гц)",
    defaultQuality: "low",
    // LOCAL_PATH_MIN_PERIOD_S = 0.2. Контроллер публикует траекторию, только
    // пока ведёт робота к цели: без цели и под телеопом кадров нет.
    rateHz: 5,
    produce(robot) {
      if (!robot.nav.activeGoal() || robot.teleopOverridesNav()) return null;
      const odom = mapPoseToOdom(robot.state);
      const points = simLocalPlan(odom, robot.state.v, robot.state.w);
      if (points.length < 2) return null;
      return encodeLocalPath({ frame: "odom", points, robot: odom, tsMs: robot.now() });
    }
  },
  voice_state: {
    topicId: 0x1202,
    kind: "ros_topic",
    // Зеркало STREAM_CATALOG["voice_state"].source (rob_box_core.bridge_protocol): состояние голоса сервер
    // складывает из TurnEvent, SpeechEvent и SessionState. Совпадение держит test_bridge_protocol.py.
    source: "/dialog/turn_event, /voice/speech/event, /dialog/session",
    description: "SIM: состояние голоса (idle)",
    defaultQuality: "med",
    rateHz: 0.2,
    produce: (robot) => encodeVoiceState(robot.voiceState, robot.now()),
    onSubscribe(robot, session, sub) {
      session.sendFrame(FrameType.BINARY_FRAME, sub.streamId, encodeVoiceState(robot.voiceState, robot.now()));
    }
  }
});

// ────────────────────────── WebSocket-шов ──────────────────────────

type Listener = (ev: unknown) => void;

/**
 * Конструктор, совместимый с `ConnectionOptions.WebSocketCtor`: каждый
 * `new` — новая «вкладка» у мок-робота. Реализует ровно то, чем
 * пользуется Connection: readyState, protocol, binaryType, send, close,
 * addEventListener(open|message|close|error).
 */
export function createMockWebSocketCtor(
  source: MockRobot | (() => MockRobot)
): new (url: string, protocols?: string | string[]) => WebSocket {
  class MockRobotSocket {
    readyState = 0;
    protocol = "";
    binaryType: BinaryType = "blob";
    readonly url: string;
    private readonly listeners = new Map<string, Set<Listener>>();
    private readonly session: MockSession;
    private readonly robot: MockRobot;

    constructor(url: string, protocols?: string | string[]) {
      const robot = this.robot = typeof source === "function" ? source() : source;
      this.url = url;
      const requested = Array.isArray(protocols) ? protocols : protocols ? [protocols] : [];
      this.session = new MockSession(
        robot,
        (bytes) => this.deliver(bytes),
        (code, reason) => this.finish(code, reason)
      );
      setTimeout(() => {
        if (this.readyState !== 0) return;
        if (robot.linkDown) {
          this.finish(1006, "link down");
          return;
        }
        this.readyState = 1;
        // Сервер выбирает v2, если клиент его предложил (как ws_server).
        this.protocol = requested.includes("robbox-quest-v2")
          ? "robbox-quest-v2"
          : requested[0] ?? "";
        robot.attach(this.session);
        this.emit("open", { type: "open" });
      }, robot.latencyMs);
    }

    addEventListener(name: string, fn: Listener): void {
      let set = this.listeners.get(name);
      if (!set) {
        set = new Set();
        this.listeners.set(name, set);
      }
      set.add(fn);
    }

    removeEventListener(name: string, fn: Listener): void {
      this.listeners.get(name)?.delete(fn);
    }

    send(data: ArrayBuffer | ArrayBufferView): void {
      if (this.readyState !== 1) throw new Error("InvalidStateError: socket not open");
      const bytes =
        data instanceof ArrayBuffer
          ? new Uint8Array(data.slice(0))
          : new Uint8Array(data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength));
      this.later(() => this.session.handleFrame(bytes));
    }

    close(code = 1000, reason = ""): void {
      if (this.readyState >= 2) return;
      this.readyState = 2;
      this.later(() => this.finish(code, reason));
    }

    private finish(code: number, reason: string): void {
      if (this.readyState === 3) return;
      this.readyState = 3;
      this.robot.detach(this.session);
      this.emit("close", { type: "close", code, reason, wasClean: true });
    }

    private deliver(bytes: Uint8Array): void {
      this.later(() => {
        if (this.readyState !== 1) return;
        // Connection читает ev.data как ArrayBuffer — отдаём ровно его.
        const buf = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
        this.emit("message", { type: "message", data: buf });
      });
    }

    private later(fn: () => void): void {
      if (this.robot.latencyMs > 0) setTimeout(fn, this.robot.latencyMs);
      else queueMicrotask(fn);
    }

    private emit(name: string, ev: unknown): void {
      for (const fn of [...(this.listeners.get(name) ?? [])]) fn(ev);
    }
  }
  return MockRobotSocket as unknown as new (url: string, protocols?: string | string[]) => WebSocket;
}
