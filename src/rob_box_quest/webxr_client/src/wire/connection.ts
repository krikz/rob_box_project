// WSS-клиент rob_box_quest.
//
// Lifecycle:
//   connecting → authenticating → connected → reconnecting → ...
//
// Handshake (api.md §3):
//   client HELLO      →
//   server WELCOME    → клиент сохраняет session_id и серверное время.
//   client SUBSCRIBE  → server subscribe_ack { stream_id }
//   ... loop data ...
//
// Подписки маппятся в topic через stream_id, потому что BINARY_FRAME несёт
// только stream_id в заголовке (api.md §4 обещал 4-байтовый topic_id, но
// реальный сервер шлёт JPEG/LiDAR as-is без префикса — см. protocol.ts TODO).

import {
  decodeFrame,
  encodeFrame,
  encodeJsonFrame,
  FrameType,
  type DecodedFrame
} from "./protocol";
import type {
  HelloMsg,
  JsonCmd,
  JsonEvent,
  StreamMeta,
  SubscribeMsg,
  UnsubscribeMsg
} from "./messages";
import { decodeMsgpackMap, encodeMsgpackMap } from "./msgpack";
import { normalizeBuild } from "../diag/page_build";
import { parseSupervisorState } from "../state/supervisor_state";
import type { SupervisorState } from "../state/supervisor_state";

export type ConnectionState =
  | "idle"
  | "connecting"
  | "authenticating"
  | "connected"
  | "reconnecting"
  | "closed"
  | "auth_failed";

/** Какая версия subprotocol реально выбрана сервером. */
export type NegotiatedSubprotocol = "v1" | "v2";

export interface ConnectionListeners {
  onStateChange?: (state: ConnectionState, info?: string) => void;
  onBinaryFrame?: (streamId: number, payload: Uint8Array) => void;
  onJsonEvent?: (event: JsonEvent) => void;
  /** Свежий round-trip из ping/pong — для HUD (Wave 3.A). */
  onRtt?: (rttMs: number) => void;
  onStreamList?: (items: StreamMeta[]) => void;
  /**
   * WELCOME от сервера. AV-19 (issue #1911): ``teleopFloorHeldBy`` —
   * server_client_id держателя teleop_floor (``quest:<uuid>``, #2190;
   * ``null`` если никто). Сверка с session_id — sameFloorClient,
   * не равенство строк (см. teleop_fsm.setHasFloor).
   *
   * ``arbiterSilent`` (#5621) — консоль не слышит арбитр робота: держателя назвать некому, руль неизвестен,
   * а ``teleopFloorHeldBy=null`` в этом случае «свободен» не означает.
   *
   * ``consoleBuild`` (#5721) — имя сборки клиента, которую отдаёт консоль; ``null`` — консоль её не назвала.
   */
  onWelcome?: (
    sessionId: string,
    serverTimeMs: number,
    teleopFloorHeldBy: string | null,
    arbiterSilent: boolean,
    consoleBuild: string | null
  ) => void;
  /**
   * Сервер прислал `STATE_UPDATE` (frame 0x33). Если сервер на v1 —
   * колбэк никогда не сработает (подробности в `meta-quest-api.md`
   * §11: v1 клиент `STATE_UPDATE` не получает).
   */
  onSupervisorState?: (state: SupervisorState) => void;
  /**
   * Сервер ответил `ERROR{FLOOR_HELD}` / `MODE_CONFLICT` на supervisor-
   * команду. Подробности в `meta-quest-api.md` §8.
   */
  onSupervisorError?: (code: "FLOOR_HELD" | "MODE_CONFLICT", message: string, meta?: Record<string, unknown>) => void;
  onError?: (code: string, message: string) => void;
}

export interface ConnectionOptions {
  url: string;
  /**
   * Subprotocol по умолчанию `"robbox-quest-v2"` (AV-17). Сервер на
   * v1 может быть принудительно выбран через опцию ниже — нужно для
   * отладки старого rob_box_quest без avatar_supervisor.
   */
  subprotocol?: string; // "robbox-quest-v1" | "robbox-quest-v2"
  /**
   * Если true — откатиться на v1 даже если subprotocol явно не задан.
   * Полезно для e2e со старым сервером; прод-код пусть оставляет false.
   */
  forceV1?: boolean;
  clientVersion: string;
  /** Имя сборки страницы для `HELLO.build` (#5721); `null` — не называть. */
  build?: string | null;
  capabilities?: string[];
  pin: string;
  // Сторож приёма: нет ничего на сокете дольше timeoutMs + pingIntervalMs → бросить сокет и войти заново.
  watchdogTimeoutMs?: number; // дефолт RX_WATCHDOG_MS
  // Срок на открытие сокета (DNS + TCP + TLS + апгрейд), дефолт CONNECT_TIMEOUT_MS. Отдельный от сторожа тишины.
  connectTimeoutMs?: number;
  // Клиентский keepalive. Сервер закрывает сессию, если нет
  // JSON_CMD{cmd:ping} дольше WATCHDOG_TIMEOUT_S (session.py, 1,5 с).
  // Интервал обязан быть строго меньше порога. setInterval первый кадр
  // не шлёт, поэтому startPing зовёт sendPing сразу (сокет уже OPEN).
  pingIntervalMs?: number; // дефолт 200 — меньше серверного порога.
  // Reconnect exponential backoff.
  reconnectInitialMs?: number; // 1000
  reconnectMaxMs?: number; // 30000
  // Флаг для тестов: пропускать реальные reconnect.
  autoReconnect?: boolean;
  // Опционально — конструктор WebSocket (для тестов с FakeWebSocket).
  WebSocketCtor?: new (url: string, protocols?: string | string[]) => WebSocket;
}

// Множество stream_id, занятых на сервере (см. session.py allocate_stream_id
// 0x0001..0x0FFF для client-initiated, 0x1000..0xFFFF для server-initiated).
// Для команд (HELLO/SUBSCRIBE) stream_id в диапазоне client-initiated:
//   HELLO = 0, SUBSCRIBE = следующий свободный.
export const STREAM_ID_HELLO = 0x0000;
// Control frames (HELLO/WELCOME/GOODBYE/ERROR) используют stream_id = 0.

/** Разбор кадров сервера за окно (`Connection.takeMessageTiming`, #5977). */
export interface MessageTiming {
  maxMs: number;
  /** Чей самый долгий разбор: топик потока, тип события (`tars_state`) или вид кадра (`welcome`); "" — кадров не было. */
  maxSource: string;
  totalMs: number;
  count: number;
}

export class Connection {
  private ws: WebSocket | null = null;
  private opts: Required<Omit<ConnectionOptions, "pin" | "WebSocketCtor">> & { pin: string };
  private WebSocketCtor: new (url: string, protocols?: string | string[]) => WebSocket;
  private listeners: ConnectionListeners;
  private state: ConnectionState = "idle";
  private nextClientStreamId = 1; // 0x0001..0x0FFF (control = 0)
  private readonly maxClientStreamId = 0x0fff;
  private pingTimer: ReturnType<typeof setInterval> | null = null;
  private watchdogTimer: ReturnType<typeof setTimeout> | null = null;
  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private reconnectAttempt = 0;
  /** До какого времени пауза между попытками не растёт (`retryNow`, RETURN_RETRY_WINDOW_MS); 0 — окна нет. */
  private returnRetryUntilMs = 0;
  private closedByUser = false;
  /** Связь отпущена, пока оператор не смотрит (`park`, #6221): входа заново нет до `resume`. */
  private parked = false;
  /**
   * Номер текущего сокета. Обработчики каждого сокета помнят свой номер и
   * молчат, если он уже не текущий: закрытие и сообщения брошенного сокета
   * не должны трогать тот, что открыт вместо него (issue #5579).
   */
  private socketGeneration = 0;
  // Последний измеренный round-trip (ping → pong), null пока pong не пришёл.
  private rttMs: number | null = null;
  // Пауза между тиками таймера ping (issue #5579). Таймер живёт в главном
  // потоке: по самой долгой паузе видно, молчал ли клиент сам, когда сервер
  // увидел тишину, или ping задержала сеть. Уходит на сервер в client_report.
  private lastPingTickMs: number | null = null;
  private pingGapMaxMs = 0;
  // Сколько главный поток стоит на разборе кадров сервера (#5977): долгие кадры в шлеме идут при заливках до 3 мс и
  // подготовке кадра до 9 мс — время уходит вне цикла кадра, и разбор сообщений — первый подозреваемый.
  private messageMaxMs = 0;
  private messageMaxSource = "";
  private messageTotalMs = 0;
  private messageCount = 0;
  /** Когда пришёл последний кадр сервера — для строки о входе заново (#5708). */
  private lastRxMs: number | null = null;
  /** Последние тики таймера ping, мс: по ним видно, стоял ли поток страницы (#5708). */
  private recentPingTicks: number[] = [];
  // stream_id → topic, присылается в subscribe_ack.
  private streamIdToTopic = new Map<number, string>();
  // topic → stream_id (для дедупа повторных SUBSCRIBE).
  private topicToStreamId = new Map<string, number>();
  // topic → quality
  private topicToQuality = new Map<string, string>();
  // topic → последний отправленный max_hz (null = без лимита), issue #3150.
  // Нужен, чтобы повторный subscribe() с другой частотой дошёл до сервера.
  private topicToMaxHz = new Map<string, number | null>();
  // topic → последняя отправленная max_width (null = кадр как есть), issue #5788.
  private topicToMaxWidth = new Map<string, number | null>();
  // SUBSCRIBE ушёл, subscribe_ack ещё нет (stream_id неизвестен).
  private pendingSubscribe = new Set<string>();
  // unsubscribe() пришёл раньше subscribe_ack: UNSUBSCRIBE шлём, как только
  // ack принесёт stream_id — иначе сервер так и лил бы «выключенный» поток.
  private unsubscribeAfterAck = new Set<string>();
  // Ack'и, которые придут на SUBSCRIBE, отменённый уже отправленным
  // UNSUBSCRIBE (смена частоты → выкл до ack) — их игнорируем.
  private staleAcks = new Set<string>();
  /**
   * Какая версия subprotocol реально выбрана сервером. До открытия
   * сокета = `null`; после — `"v1"` (наш v1 fallback) или `"v2"`.
   * Используется в guard'ах supervisor-методов: `sendAcquireFloor` etc.
   * работают только если `negotiatedVersion === "v2"`.
   */
  private negotiatedVersion: NegotiatedSubprotocol | null = null;

  constructor(opts: ConnectionOptions, listeners: ConnectionListeners = {}) {
    this.listeners = listeners;
    // По умолчанию — v2 (Phase 2). v1 — только если явно через forceV1
    // (e2e со старым rob_box_quest) или subprotocol=...v1.
    const requestedSubprotocol = opts.forceV1
      ? "robbox-quest-v1"
      : opts.subprotocol ?? "robbox-quest-v2";
    this.opts = {
      url: opts.url,
      subprotocol: requestedSubprotocol,
      forceV1: opts.forceV1 ?? false,
      clientVersion: opts.clientVersion,
      build: normalizeBuild(opts.build),
      capabilities: opts.capabilities ?? ["webxr"],
      pin: opts.pin,
      watchdogTimeoutMs: opts.watchdogTimeoutMs ?? RX_WATCHDOG_MS,
      connectTimeoutMs: opts.connectTimeoutMs ?? CONNECT_TIMEOUT_MS,
      pingIntervalMs: clampPingInterval(opts.pingIntervalMs),
      reconnectInitialMs: opts.reconnectInitialMs ?? 1000,
      reconnectMaxMs: opts.reconnectMaxMs ?? 30_000,
      autoReconnect: opts.autoReconnect ?? true
    };
    // Тесты могут подсунуть свой WebSocket-класс (FakeWebSocket).
    this.WebSocketCtor = opts.WebSocketCtor ?? (globalThis as unknown as { WebSocket: typeof WebSocket }).WebSocket;
  }

  getState(): ConnectionState {
    return this.state;
  }

  /** Последний RTT в мс (ping → pong), `null` пока pong не приходил. */
  getRttMs(): number | null {
    return this.rttMs;
  }

  /**
   * Самая долгая пауза между тиками таймера ping с прошлого вызова, мс;
   * отсчёт начинается заново. Пауза между сеансами (переподключение) в
   * счёт не идёт.
   */
  takePingGapMaxMs(): number {
    const gap = this.pingGapMaxMs;
    this.pingGapMaxMs = 0;
    return gap;
  }

  /**
   * Разбор кадров сервера с прошлого вызова: самый долгий и чей он (поток или тип события), сумма (мс) и число;
   * отсчёт начинается заново (#5977).
   */
  takeMessageTiming(): MessageTiming {
    const timing = {
      maxMs: this.messageMaxMs,
      maxSource: this.messageMaxSource,
      totalMs: this.messageTotalMs,
      count: this.messageCount
    };
    this.messageMaxMs = 0;
    this.messageMaxSource = "";
    this.messageTotalMs = 0;
    this.messageCount = 0;
    return timing;
  }

  private noteMessageTime(spentMs: number, source: string): void {
    if (this.messageCount === 0 || spentMs > this.messageMaxMs) {
      this.messageMaxMs = spentMs;
      this.messageMaxSource = source;
    }
    this.messageTotalMs += spentMs;
    this.messageCount += 1;
  }

  /**
   * Версия subprotocol, выбранная сервером после open. `null` до open.
   * Если клиент запрашивал v2, а сервер ответил v1 (Phase 1 fallback) —
   * вернётся `"v1"`, и supervisor-команды будут no-op.
   */
  getNegotiatedVersion(): NegotiatedSubprotocol | null {
    return this.negotiatedVersion;
  }

  // map доступен только для чтения (снаружи — для панелей / lidar).
  getTopicForStream(streamId: number): string | undefined {
    return this.streamIdToTopic.get(streamId);
  }

  listSubscribed(): Array<{ topic: string; stream_id: number; quality: string }> {
    const out: Array<{ topic: string; stream_id: number; quality: string }> = [];
    for (const [topic, sid] of this.topicToStreamId.entries()) {
      out.push({
        topic,
        stream_id: sid,
        quality: this.topicToQuality.get(topic) ?? "med"
      });
    }
    return out;
  }

  connect(): void {
    this.closedByUser = false;
    this.parked = false;
    this.openSocket();
  }

  close(): void {
    this.closedByUser = true;
    this.parked = false;
    this.clearTimers();
    this.dropSocket(1000, "client_close");
    this.setState("closed");
  }

  /**
   * Войти заново сейчас, не дожидаясь назначенной паузы (#6086): оператор вернулся к шлему, сеть вернулась. Пауза
   * между попытками растёт до `reconnectMaxMs` (30 с), и шлем, проспавший обрыв, ждал бы её конца со строкой «нет
   * связи» — в сеансах владельца 16.12 он перезагружал страницу сам. Действует, только когда попытка назначена.
   * Следующую минуту (RETURN_RETRY_WINDOW_MS) пауза между попытками не растёт — RETURN_RETRY_MS: разбуженный шлем
   * поднимает Wi-Fi не сразу, и вход должен случиться вскоре после сети, а не через 16–30 с паузы.
   *
   * @returns `true` — попытка пошла сейчас.
   */
  retryNow(reason: string): boolean {
    if (this.reconnectTimer === null || this.closedByUser || this.state !== "reconnecting") return false;
    clearTimeout(this.reconnectTimer);
    this.reconnectTimer = null;
    this.notifyError("RECONNECT", `${reason}: вход сейчас, без паузы (была попытка ${this.reconnectAttempt})`);
    // Не ноль: состояние остаётся «reconnecting» (строка «нет связи»), а не «connecting» первого входа.
    this.reconnectAttempt = 1;
    this.returnRetryUntilMs = Date.now() + RETURN_RETRY_WINDOW_MS;
    this.openSocket();
    return true;
  }

  /**
   * Отпустить связь, пока оператор не смотрит (#6221). Спящий шлем держал сеанс консоли часами: таймеры спящей
   * страницы заторможены, сторож моста закрывал сеанс, страница входила заново раз в 30–60 с — а выкатка и замена
   * консоли ждут 0 сеансов. Сокет закрывается штатно (1000, «standby»), попытка входа не назначается.
   * Состояние — «reconnecting» с пометкой PARKED_INFO: мостик снимает руль и потоки, как при разрыве, но без тревоги.
   *
   * @returns `true` — связь отпущена сейчас.
   */
  park(reason: string): boolean {
    if (this.parked || this.closedByUser || this.state === "idle" || this.state === "auth_failed") return false;
    this.parked = true;
    this.clearTimers();
    this.dropSocket(1000, "standby");
    this.notifyError("PARKED", `${reason}: связь отпущена до возвращения оператора`);
    this.setState("reconnecting", PARKED_INFO);
    return true;
  }

  /**
   * Вернуть связь после `park` (#6221): вход сейчас, следующую минуту пауза между попытками не растёт — как у
   * `retryNow`: разбуженный шлем поднимает Wi-Fi не сразу.
   *
   * @returns `true` — попытка пошла сейчас.
   */
  resume(reason: string): boolean {
    if (!this.parked || this.closedByUser) return false;
    this.parked = false;
    // Не RECONNECT: мостик не пишет «нет связи · попытка», пока идёт вход после ожидания — разрыва не было.
    this.notifyError("RESUME", `${reason}: вход после ожидания`);
    this.reconnectAttempt = 1;
    this.returnRetryUntilMs = Date.now() + RETURN_RETRY_WINDOW_MS;
    this.openSocket();
    return true;
  }

  /** Связь отпущена до возвращения оператора (`park`). */
  isParked(): boolean {
    return this.parked;
  }

  /**
   * JSON_CMD. `false` — сокет не открыт, команда не ушла.
   *
   * Раньше здесь было исключение `connection not open`. Сокет не открыт не только после разрыва: пока сервер
   * закрывает сеанс, сокет уже в CLOSING, а событие `close` ещё не пришло. Исключение в эти мгновения летело из
   * опроса контроллеров в цикл ввода XR и останавливало его до перезагрузки страницы, а из слушателя состояния —
   * в `scheduleReconnect`, и переподключение не назначалось вовсе (issue #5672).
   */
  send(cmd: JsonCmd): boolean {
    if (!this.ws || this.ws.readyState !== 1) return false;
    // JSON_CMD использует stream_id 0 (control), см. ws_server.py.
    const bytes = encodeJsonFrame(FrameType.JSON_CMD, 0, cmd);
    this.ws.send(bytes as unknown as ArrayBuffer);
    return true;
  }

  /**
   * VOICE_AUDIO frame (client→server): сырой int16 PCM 16 kHz mono.
   * ADR-0071 step 5a: один frame type, два stream_id:
   *   1 = ptt (default, существующее поведение — рация + робот-голос при грипе)
   *   2 = wake (новое — always-on поток через VAD-гейт)
   * Сервер маршрутизирует по stream_id: 1 → /avatar/voice_in, 2 → /audio/quest_wake.
   * @returns true если frame реально отправлен; false если сокет не открыт.
   */
  sendVoiceAudio(payload: Uint8Array, streamId: 1 | 2 = 1): boolean {
    // Используем numeric literal вместо WebSocket.OPEN: в jsdom/vitest
    // WebSocket — это наш FakeWebSocket без статической константы OPEN.
    if (!this.ws || this.ws.readyState !== 1) return false;
    const bytes = encodeFrame(FrameType.VOICE_AUDIO, streamId, payload);
    this.ws.send(bytes as unknown as ArrayBuffer);
    return true;
  }

  // ----------------------------------------------------------------
  // Supervisor-команды (Phase 2, subprotocol robbox-quest-v2).
  // API: meta-quest-api.md §3 (0x30–0x32) + ADR-0028 §4.4.
  //
  // Все три — no-op, если сервер не выбрал v2 (`negotiatedVersion`).
  // Это graceful degradation: v1 сервер (Phase 1 rob_box_quest без
  // avatar_supervisor) не понимает эти frame-типы, слать 0x30..0x32 —
  // шум в его логе + риск гонок.
  // ----------------------------------------------------------------

  /**
   * @returns `true` если команда реально отправлена; `false` если
   * сервер на v1 / сокет не открыт / state не готов.
   */
  private canSendSupervisor(): boolean {
    return (
      this.negotiatedVersion === "v2" &&
      this.ws !== null &&
      this.ws.readyState === 1
    );
  }

  /** `SET_MODE` (0x30). @returns true если отправлено. */
  sendSetMode(clientId: string, mode: string): boolean {
    if (!this.canSendSupervisor()) return false;
    const payload = encodeMsgpackMap({ client_id: clientId, mode });
    const bytes = encodeFrame(FrameType.SET_MODE, 0, payload);
    this.ws!.send(bytes as unknown as ArrayBuffer);
    return true;
  }

  /** `ACQUIRE_FLOOR` (0x31). @returns true если отправлено. */
  sendAcquireFloor(clientId: string, floor: "teleop" | "voice"): boolean {
    if (!this.canSendSupervisor()) return false;
    const payload = encodeMsgpackMap({ client_id: clientId, floor });
    const bytes = encodeFrame(FrameType.ACQUIRE_FLOOR, 0, payload);
    this.ws!.send(bytes as unknown as ArrayBuffer);
    return true;
  }

  /** `RELEASE_FLOOR` (0x32). @returns true если отправлено. */
  sendReleaseFloor(clientId: string, floor: "teleop" | "voice"): boolean {
    if (!this.canSendSupervisor()) return false;
    const payload = encodeMsgpackMap({ client_id: clientId, floor });
    const bytes = encodeFrame(FrameType.RELEASE_FLOOR, 0, payload);
    this.ws!.send(bytes as unknown as ArrayBuffer);
    return true;
  }

  // expose для тестов: getter последней применённой negotiated-версии.
  _peekNegotiatedVersion(): NegotiatedSubprotocol | null {
    return this.negotiatedVersion;
  }

  /**
   * expose для тестов: getter текущего WebSocket (нужен FakeWebSocket-
   * loopback, где `readyState` — primitive и не синхронизируется между
   * зарезервированным клиентом и фактически созданным сокетом).
   * В проде не использовать.
   */
  _peekWs(): WebSocket | null {
    return this.ws;
  }

  /**
   * Бросить текущий сокет: с этого момента его события — чужие (номер
   * поколения сменился), а сам он закрывается, если ещё открыт. Без этого
   * брошенный сокет оставался жить: сервер держал под него сеанс, а его
   * запоздалое `close` обнуляло уже новый сокет и назначало ещё одно
   * переподключение.
   */
  private dropSocket(code: number, reason: string): void {
    const ws = this.ws;
    this.socketGeneration += 1;
    this.ws = null;
    if (!ws) return;
    try {
      ws.close(code, reason);
    } catch {
      // ignore
    }
  }

  private openSocket(): void {
    this.clearTimers();
    // Сокет всегда один: прежний, если он ещё есть, бросаем до открытия нового.
    this.dropSocket(1000, "reopen");
    // Сброс подписок на новый сокет: после reconnect сервер создаёт НОВУЮ
    // сессию с пустым `subscribed`, старые stream_id/topic недействительны.
    // Иначе subscribe() увидит topicToStreamId и не отправит SUBSCRIBE,
    // и сессия останется без стримов (чёрный экран после реконнекта).
    this.streamIdToTopic.clear();
    this.topicToStreamId.clear();
    this.topicToQuality.clear();
    this.topicToMaxHz.clear();
    this.topicToMaxWidth.clear();
    this.pendingSubscribe.clear();
    this.unsubscribeAfterAck.clear();
    this.staleAcks.clear();
    // После разрыва связи STATE_UPDATE мы больше не получали → supervisor-
    // state неизвестен (UI должен показать `?`, не выдумывать). Новый
    // сокет = новый серверный цикл STATE_UPDATE → неизвестно сброшено.
    this.negotiatedVersion = null;
    this.setState(this.reconnectAttempt > 0 ? "reconnecting" : "connecting");

    let ws: WebSocket;
    try {
      ws = new this.WebSocketCtor(this.opts.url, this.opts.subprotocol);
    } catch (err) {
      this.scheduleReconnect(`socket construct failed: ${(err as Error).message}`);
      return;
    }
    ws.binaryType = "arraybuffer";
    this.ws = ws;
    const generation = this.socketGeneration;
    const stale = (): boolean => generation !== this.socketGeneration;
    const createdAtMs = Date.now();

    ws.addEventListener("open", () => {
      if (stale()) {
        // Открылся уже брошенный сокет: сеанс под него серверу не нужен.
        try {
          ws.close(1000, "stale");
        } catch {
          // ignore
        }
        return;
      }
      // Сервер выбирает subprotocol через Sec-WebSocket-Protocol; клиент
      // читает факт выбора из `ws.protocol` (MDN: «the name of the sub-
      // protocol the server selected»). Если сервер ответил v1, а мы
      // просили v2 — supervisor-команды (0x30–0x33) в этом сокете не
      // работают, см. meta-quest-api.md §11.
      const negotiatedRaw = ws.protocol ?? "";
      const negotiated: NegotiatedSubprotocol =
        negotiatedRaw === "robbox-quest-v1" ? "v1" : negotiatedRaw === "robbox-quest-v2" ? "v2" : this.negotiatedVersion ?? "v1";
      this.negotiatedVersion = negotiated;
      const openedInMs = Date.now() - createdAtMs;
      console.log("[quest] WS open: negotiated subprotocol =", negotiated, {
        url: this.opts.url,
        requested: this.opts.subprotocol,
        openedInMs
      });
      this.setState("authenticating", `socket opened in ${openedInMs} ms`);
      const hello: HelloMsg = {
        client_version: this.opts.clientVersion,
        capabilities: this.opts.capabilities,
        session_pin: this.opts.pin
      };
      if (this.opts.build !== null) hello.build = this.opts.build;
      const bytes = encodeJsonFrame(FrameType.HELLO, STREAM_ID_HELLO, hello);
      ws.send(bytes as unknown as ArrayBuffer);
      this.feedRx(); // HELLO — это тоже RX, watchdog можно сбросить.
    });

    ws.addEventListener("message", (ev) => {
      if (stale()) return;
      const started = performance.now();
      let source = "bad-frame";
      try {
        this.feedRx();
        const buf = ev.data as ArrayBuffer;
        const bytes = new Uint8Array(buf);
        let frame: DecodedFrame;
        try {
          frame = decodeFrame(bytes);
        } catch (err) {
          this.listeners.onError?.("BAD_PAYLOAD", (err as Error).message);
          return;
        }
        source = this.dispatchFrame(frame);
      } finally {
        this.noteMessageTime(performance.now() - started, source);
      }
    });

    ws.addEventListener("close", (ev) => {
      // Закрылся брошенный сокет — нового это не касается.
      if (stale()) return;
      this.clearTimers();
      this.ws = null;
      if (this.state === "auth_failed") {
        // terminal: не реконнектимся, юзер должен сменить PIN.
        return;
      }
      if (this.closedByUser) {
        this.setState("closed");
        return;
      }
      const why = ev.reason || `code=${ev.code}`;
      this.scheduleReconnect(`socket closed: ${why}`);
    });

    ws.addEventListener("error", () => {
      // close сам придёт следом.
    });

    this.startConnectTimer();
  }

  /** Разобрать кадр сервера; вернуть, чей он: поток, тип события или вид кадра — для времени разбора (#5977). */
  private dispatchFrame(frame: DecodedFrame): string {
    // Здесь нет строки в консоль на каждый кадр: видео, лидар и keepalive дают десятки кадров в секунду, и при
    // отладке со шлема через удалённые DevTools такая строка хоронила под собой всё остальное (#5579).
    if (frame.type === FrameType.WELCOME) {
      this.handleWelcome(frame);
      return "welcome";
    }
    if (frame.type === FrameType.GOODBYE) {
      this.ws?.close(1000, "goodbye");
      return "goodbye";
    }
    if (frame.type === FrameType.ERROR) {
      this.handleError(frame);
      return "error";
    }
    if (frame.type === FrameType.JSON_EVENT) {
      return this.handleJsonEvent(frame);
    }
    if (frame.type === FrameType.BINARY_FRAME) {
      this.listeners.onBinaryFrame?.(frame.streamId, frame.payload);
      return this.streamIdToTopic.get(frame.streamId) ?? `stream ${frame.streamId}`;
    }
    if (frame.type === FrameType.STATE_UPDATE) {
      this.handleSupervisorState(frame.payload);
      return "state";
    }
    // SUBSCRIBE / UNSUBSCRIBE / JSON_CMD от сервера не ожидаются в Phase 1.
    // SET_MODE / ACQUIRE_FLOOR / RELEASE_FLOOR — это client→server
    // команды; если сервер прислал их обратно, это баг протокола.
    if (
      frame.type === FrameType.SET_MODE ||
      frame.type === FrameType.ACQUIRE_FLOOR ||
      frame.type === FrameType.RELEASE_FLOOR
    ) {
      this.listeners.onError?.("BAD_PAYLOAD", `unexpected server→client supervisor frame 0x${frame.type.toString(16)}`);
      return "unexpected";
    }
    this.listeners.onError?.("BAD_PAYLOAD", `unexpected server frame type ${frame.type}`);
    return "unexpected";
  }

  private handleSupervisorState(payload: Uint8Array): void {
    const map = decodeMsgpackMap(payload);
    if (!map) {
      this.listeners.onError?.("BAD_PAYLOAD", "STATE_UPDATE not a msgpack map");
      return;
    }
    const state = parseSupervisorState(map);
    if (!state) {
      this.listeners.onError?.("BAD_PAYLOAD", "STATE_UPDATE missing required fields");
      return;
    }
    this.listeners.onSupervisorState?.(state);
  }

  private handleWelcome(frame: DecodedFrame): void {
    let obj: {
      session_id?: string;
      server_time_ms?: number;
      // AV-19: optional floor-claim, может отсутствовать у Phase 1
      // серверов (которые ещё не знают про AV-19). Тогда мы остаёмся
      // в оптимистичном default и ждём первого FLOOR_HELD/floor_lost.
      teleop_floor_held_by?: string | null;
      // #5621: консоль площадки не слышит арбитр робота. У консоли на роботе поле всегда false.
      arbiter_silent?: boolean;
      // #5721: имя сборки клиента, которую отдаёт консоль. Старый узел поля не шлёт.
      client_build?: unknown;
    };
    try {
      obj = JSON.parse(new TextDecoder().decode(frame.payload));
    } catch (err) {
      console.log("[quest] WELCOME parse error", err);
      this.listeners.onError?.("BAD_PAYLOAD", `welcome parse: ${(err as Error).message}`);
      return;
    }
    console.log("[quest] WELCOME received", obj);
    this.setState("connected");
    this.reconnectAttempt = 0;
    this.returnRetryUntilMs = 0;
    const heldBy = typeof obj.teleop_floor_held_by === "string" ? obj.teleop_floor_held_by : null;
    // Ping — до слушателя: сторож сеанса на сервере уже отсчитывает свой срок от
    // HELLO, и сбой в коде слушателя не должен оставить сеанс без ping.
    this.startPing();
    try {
      this.listeners.onWelcome?.(
        obj.session_id ?? "",
        obj.server_time_ms ?? 0,
        heldBy,
        obj.arbiter_silent === true,
        normalizeBuild(obj.client_build)
      );
    } catch (err) {
      // Раньше сбой слушателя назывался «welcome parse» — разбор тут ни при чём.
      console.log("[quest] WELCOME handler error", err);
      this.listeners.onError?.("INTERNAL", `welcome handler: ${(err as Error).message}`);
    }
  }

  private handleError(frame: DecodedFrame): void {
    let obj: { code?: string; message?: string; [k: string]: unknown } = {};
    try {
      obj = JSON.parse(new TextDecoder().decode(frame.payload));
    } catch {
      // ignore
    }
    const code = obj.code ?? "INTERNAL";
    const msg = obj.message ?? "unknown error";
    // Supervisor-ошибки — отдельный канал, чтобы UI мог показать
    // тост «руль сейчас у оператора Telegram», не путая с обычным
    // серверным error (meta-quest-api.md §8).
    if (code === "FLOOR_HELD" || code === "MODE_CONFLICT") {
      const meta: Record<string, unknown> = {};
      for (const [k, v] of Object.entries(obj)) {
        if (k !== "code" && k !== "message") meta[k] = v;
      }
      this.listeners.onSupervisorError?.(code, msg, meta);
      return;
    }
    this.listeners.onError?.(code, msg);
    if (code === "AUTH_FAIL") {
      this.closedByUser = true;
      this.clearTimers();
      try {
        this.ws?.close(4001, "auth_fail");
      } catch {
        // ignore
      }
      this.setState("auth_failed");
    }
  }

  /** Событие сервера; вернуть его тип (для времени разбора). */
  private handleJsonEvent(frame: DecodedFrame): string {
    let ev: JsonEvent;
    try {
      ev = JSON.parse(new TextDecoder().decode(frame.payload));
    } catch {
      return "bad-event";
    }
    const type = (ev as { type?: string }).type;
    if (type === "pong") {
      // RTT считаем по своим часам: сервер эхом возвращает наш ts_ms
      // (meta-quest-api.md §6/§7), поэтому рассинхрон часов не мешает.
      const sent = (ev as { ts_ms?: number }).ts_ms;
      if (typeof sent === "number" && Number.isFinite(sent)) {
        this.rttMs = Math.max(0, Date.now() - sent);
        this.listeners.onRtt?.(this.rttMs);
      }
    } else if (type === "subscribe_ack") {
      const ack = ev as { topic: string; stream_id: number; quality?: string };
      if (this.staleAcks.delete(ack.topic)) {
        // ack на SUBSCRIBE, за которым уже ушёл UNSUBSCRIBE: сервер этот
        // поток уже снял — не воскрешаем подписку на клиенте.
      } else {
        this.streamIdToTopic.set(ack.stream_id, ack.topic);
        this.topicToStreamId.set(ack.topic, ack.stream_id);
        this.topicToQuality.set(ack.topic, ack.quality ?? "med");
        this.pendingSubscribe.delete(ack.topic);
        if (this.unsubscribeAfterAck.delete(ack.topic)) this.unsubscribe(ack.topic);
      }
    } else if (type === "subscribe_nack") {
      // issue #5752: сервер отказал (у потока нет источника на консоли) — подписки нет и не будет: ждать ack
      // нечего, отписываться не от чего. Повторный SUBSCRIBE с теми же параметрами уйдёт заново.
      const nack = ev as { topic?: unknown };
      if (typeof nack.topic === "string") {
        this.pendingSubscribe.delete(nack.topic);
        this.unsubscribeAfterAck.delete(nack.topic);
        this.staleAcks.delete(nack.topic);
        this.topicToMaxHz.delete(nack.topic);
        this.topicToMaxWidth.delete(nack.topic);
      }
    } else if (type === "stream_list") {
      const items = (ev as { items?: Array<Record<string, unknown>> }).items ?? [];
      const meta: StreamMeta[] = items.map((it) => ({
        topic: String(it.topic ?? ""),
        topic_id: Number(it.topic_id ?? 0),
        kind: (it.kind as "ros_topic" | "camera_direct") ?? "ros_topic",
        source: String(it.source ?? ""),
        default_quality: String(it.default_quality ?? "med"),
        description: it.description ? String(it.description) : undefined,
        // issue #5752: признака нет (старая консоль) — неизвестно, не «нет».
        has_source: typeof it.has_source === "boolean" ? it.has_source : undefined
      }));
      this.listeners.onStreamList?.(meta);
    }
    this.listeners.onJsonEvent?.(ev);
    return typeof type === "string" && type !== "" ? type : "event";
  }

  // ----------------------------------------------------------------
  // Подписки: после успешного WELCOME.
  // ----------------------------------------------------------------

  /**
   * SUBSCRIBE. `opts.maxHz` (issue #3150): `undefined` — частота не важна
   * (повторный вызов на подписанный topic ничего не шлёт); `null` — без
   * лимита; число — лимит кадров/с. `opts.maxWidth` (issue #5788) — так же:
   * `null` — кадр как есть, число — не шире стольких точек. Если частота или
   * ширина изменились, SUBSCRIBE уходит повторно — сервер обновит их,
   * stream_id останется тем же.
   *
   * Сервер читает каждый SUBSCRIBE целиком: поля нет — ограничение снято.
   * Поэтому повторный SUBSCRIBE несёт и то, что не менялось.
   */
  subscribe(
    topic: string,
    quality?: "low" | "med" | "high",
    opts?: { maxHz?: number | null; maxWidth?: number | null }
  ): void {
    if (!this.ws || this.ws.readyState !== 1) return;
    const sentHz = this.topicToMaxHz.get(topic) ?? null;
    const sentWidth = this.topicToMaxWidth.get(topic) ?? null;
    const maxHz = opts?.maxHz === undefined ? sentHz : opts.maxHz;
    const maxWidth = opts?.maxWidth === undefined ? sentWidth : opts.maxWidth;
    if (this.topicToStreamId.has(topic) && maxHz === sentHz && maxWidth === sentWidth) {
      // уже подписаны — идемпотентно (см. ws_server._on_subscribe).
      return;
    }
    // Повторная подписка отменяет отложенную отписку (выкл → вкл до ack).
    this.unsubscribeAfterAck.delete(topic);
    this.pendingSubscribe.add(topic);
    const sid = this.allocateClientStreamId();
    const msg: SubscribeMsg = quality ? { topic, quality } : { topic };
    this.topicToMaxHz.set(topic, maxHz);
    if (maxHz !== null) msg.max_hz = maxHz;
    this.topicToMaxWidth.set(topic, maxWidth);
    if (maxWidth !== null) msg.max_width = maxWidth;
    const bytes = encodeJsonFrame(FrameType.SUBSCRIBE, sid, msg);
    this.ws.send(bytes as unknown as ArrayBuffer);
  }

  unsubscribe(topic: string): void {
    if (!this.ws || this.ws.readyState !== 1) return;
    const sid = this.topicToStreamId.get(topic);
    if (sid === undefined) {
      // SUBSCRIBE ещё без ack — отпишемся, когда ack придёт.
      if (this.pendingSubscribe.has(topic)) this.unsubscribeAfterAck.add(topic);
      return;
    }
    const msg: UnsubscribeMsg = { topic };
    const bytes = encodeJsonFrame(FrameType.UNSUBSCRIBE, sid, msg);
    this.ws.send(bytes as unknown as ArrayBuffer);
    this.topicToStreamId.delete(topic);
    this.topicToQuality.delete(topic);
    this.topicToMaxHz.delete(topic);
    this.topicToMaxWidth.delete(topic);
    this.streamIdToTopic.delete(sid);
    // Повторный SUBSCRIBE (смена max_hz) ещё без ack — его ack устарел.
    if (this.pendingSubscribe.delete(topic)) this.staleAcks.add(topic);
  }

  requestStreamList(): void {
    if (!this.ws || this.ws.readyState !== 1) return;
    const bytes = encodeJsonFrame(FrameType.JSON_CMD, 0, {
      cmd: "stream_list",
      ts_ms: Date.now()
    });
    this.ws.send(bytes as unknown as ArrayBuffer);
  }

  // ----------------------------------------------------------------
  // Watchdog + ping.
  // ----------------------------------------------------------------

  private feedRx(): void {
    this.lastRxMs = Date.now();
    if (this.watchdogTimer) clearTimeout(this.watchdogTimer);
    this.watchdogTimer = setTimeout(() => {
      // Сервер молчит дольше срока: бросаем сокет сами и переподключаемся.
      // Раньше сокет оставался открытым: ping по нему шёл дальше, сервер
      // закрывал его своим сторожем, и это запоздалое закрытие назначало
      // второе переподключение — два сокета разом и пауза 2, 4, 8, 16 с
      // вместо одной секунды (issue #5579, вход 12.12.2026 17:54Z).
      this.clearTimers();
      this.dropSocket(4000, "client_watchdog");
      this.scheduleReconnect("watchdog trip (no RX)");
    }, this.opts.watchdogTimeoutMs + this.opts.pingIntervalMs);
  }

  private startPing(): void {
    if (this.pingTimer) clearInterval(this.pingTimer);
    console.log("[quest] startPing: interval=", this.opts.pingIntervalMs, "ms");
    // Сразу, не ждя первый тик setInterval: сервер уже завёл
    // last_ping_monotonic на HELLO и закроет сессию через срок сторожа.
    // sendPing молчит, пока readyState не OPEN — на WELCOME он уже OPEN.
    this.lastPingTickMs = null;
    this.recentPingTicks = [];
    this.sendPing();
    this.pingTimer = setInterval(() => this.sendPing(), this.opts.pingIntervalMs);
  }

  private sendPing(): void {
    // Date.now(), как у RTT: шкала одна, а скачок часов на секунды за десять
    // секунд окна — не тот случай, который здесь ищут.
    const tickMs = Date.now();
    if (this.lastPingTickMs !== null) {
      this.pingGapMaxMs = Math.max(this.pingGapMaxMs, tickMs - this.lastPingTickMs);
    }
    this.lastPingTickMs = tickMs;
    this.recentPingTicks.push(tickMs);
    if (this.recentPingTicks.length > PING_TICKS_KEPT) this.recentPingTicks.shift();
    if (!this.ws || this.ws.readyState !== 1) return;
    // JSON_CMD{cmd:"ping"}: _json_cmd_ping кормит session.feed_ping и
    // bridge-watchdog и отвечает pong с эхом ts_ms.
    const bytes = encodeJsonFrame(FrameType.JSON_CMD, 0, {
      cmd: "ping",
      ts_ms: Date.now()
    });
    try {
      this.ws.send(bytes as unknown as ArrayBuffer);
    } catch {
      // ignore
    }
  }

  /**
   * Срок на открытие сокета. Сторож тишины (`feedRx`) заводится только после `open`: до него сторожить нечего.
   *
   * Раньше сторож тишины заводился сразу с `new WebSocket()`, и на весь вход — DNS, TCP, TLS, апгрейд, WELCOME —
   * было 0,8 с. В шлеме имя консоли `*.local` системный резолвер Android сначала ищет по mDNS и ждёт ответа до двух
   * секунд на каждый адрес рассылки (AOSP DnsResolver, `res_send.cpp`), и только потом идёт в DNS. Если на mDNS никто
   * не отвечает, а кэш имён браузера (60 с) истёк, вход дольше 0,8 с: каждая попытка снималась собственным сторожем,
   * пауза росла до 30 с — «шлем не вернулся» при живой сети (issue #5672; в шлеме гипотеза не проверена).
   */
  private startConnectTimer(): void {
    if (this.watchdogTimer) clearTimeout(this.watchdogTimer);
    this.watchdogTimer = setTimeout(() => {
      this.clearTimers();
      this.dropSocket(4000, "client_connect_timeout");
      this.scheduleReconnect(`socket not open in ${this.opts.connectTimeoutMs} ms`);
    }, this.opts.connectTimeoutMs);
  }

  // ----------------------------------------------------------------
  // Reconnect.
  // ----------------------------------------------------------------

  private scheduleReconnect(reason: string): void {
    if (!this.opts.autoReconnect || this.closedByUser || this.parked) return;
    if (this.state === "auth_failed" || this.state === "closed") return;
    // Переподключение уже назначено: второй повод (закрытие того же сокета)
    // не должен ни ставить второй таймер, ни удлинять паузу.
    if (this.reconnectTimer !== null) return;
    // В окне после возвращения оператора пауза не растёт (RETURN_RETRY_WINDOW_MS), дальше — как обычно.
    const returning = Date.now() < this.returnRetryUntilMs;
    const delay = returning
      ? Math.min(this.opts.reconnectMaxMs, RETURN_RETRY_MS)
      : Math.min(this.opts.reconnectMaxMs, this.opts.reconnectInitialMs * Math.pow(2, this.reconnectAttempt));
    this.reconnectAttempt += 1;
    // Таймер — раньше слушателей: что бы ни случилось в их коде, попытка войти заново уже назначена (#5672).
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      this.openSocket();
    }, delay);
    this.notifyError(
      "RECONNECT",
      `${reason} (attempt ${this.reconnectAttempt}, next ${delay}ms${this.takeLinkAges(Date.now())})`
    );
    this.setState("reconnecting");
  }

  /**
   * Что было со связью перед входом заново — для журнала страницы (#5708): давно ли был приём, давно ли тикал
   * таймер ping и каким был наибольший шаг между его тиками за последние секунды. Таймер тикал ровно, а приёма
   * не было — пауза в сети. Таймер стоял столько же, сколько не было приёма, — стоял поток страницы.
   *
   * Числа отдаются один раз: следующие попытки того же обрыва их не повторяют.
   */
  private takeLinkAges(nowMs: number): string {
    const parts: string[] = [];
    if (this.lastRxMs !== null) parts.push(`приём ${nowMs - this.lastRxMs} мс назад`);
    const ticks = this.recentPingTicks;
    if (ticks.length > 0) parts.push(`ping тикал ${nowMs - ticks[ticks.length - 1]} мс назад`);
    if (ticks.length > 1) {
      let step = 0;
      for (let i = 1; i < ticks.length; i += 1) step = Math.max(step, ticks[i] - ticks[i - 1]);
      parts.push(`шаг ping до ${step} мс`);
    }
    this.lastRxMs = null;
    this.recentPingTicks = [];
    return parts.length > 0 ? `; ${parts.join(", ")}` : "";
  }

  private clearTimers(): void {
    if (this.pingTimer) {
      clearInterval(this.pingTimer);
      this.pingTimer = null;
    }
    if (this.watchdogTimer) {
      clearTimeout(this.watchdogTimer);
      this.watchdogTimer = null;
    }
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  private setState(s: ConnectionState, info?: string): void {
    if (this.state === s) return;
    console.log("[quest] state:", this.state, "->", s, info ? `(${info})` : "");
    this.state = s;
    // Слушатель состояния — чужой код (весь мостик). Его сбой не должен менять ход соединения: после
    // `reconnecting` назначается попытка входа, после `authenticating` уходит HELLO, после `connected`
    // запускается ping, без которого сторож сервера закрывает сеанс через 1,5 с (#5672).
    try {
      this.listeners.onStateChange?.(s, info);
    } catch (err) {
      this.reportListenerFailure(`state ${s}`, err);
    }
  }

  /** Сообщить слушателю об ошибке; сбой самого слушателя наружу не выходит. */
  private notifyError(code: string, message: string): void {
    try {
      this.listeners.onError?.(code, message);
    } catch (err) {
      console.error("[quest] onError listener failed", code, err);
    }
  }

  private reportListenerFailure(where: string, err: unknown): void {
    const message = err instanceof Error ? err.message : String(err);
    console.error(`[quest] listener failed (${where})`, err);
    this.notifyError("INTERNAL", `listener ${where}: ${message}`);
  }

  private allocateClientStreamId(): number {
    const sid = this.nextClientStreamId;
    this.nextClientStreamId = sid >= this.maxClientStreamId ? 1 : sid + 1;
    return sid;
  }

  // expose для тестов: проверка распределения stream_id.
  _peekNextClientStreamId(): number {
    return this.nextClientStreamId;
  }
}

// Срок сторожа сеанса на сервере: session.py WATCHDOG_TIMEOUT_S = 1.5 (с 14.12.2026, решение владельца,
// issue #5579; до этого 0,6 с). Сервер закрывает сеанс, если ping нет дольше этого срока, поэтому интервал ping
// обязан быть строго меньше.
export const SESSION_WATCHDOG_MS = 1500;
// Сторож приёма клиента: столько (плюс интервал ping) без единого кадра от сервера — и клиент бросает сокет сам.
// С этого момента команды не уходят, взвод стика снят, в шлеме строка «нет связи» (main.ts, ветка `reconnecting`).
// Это предохранитель оператора (ADR-0027 §3.3, п. 4): картинка замерла — руль отпущен. Срок сеанса на сервере
// подняли до 1,5 с (#5579), этот срок остался прежним: он не про то, когда сервер рвёт сеанс, а про то, сколько
// оператор может вести робота вслепую. Заминку точки доступа (0,5–0,8 с) он, как и раньше, обычно переживает.
export const RX_WATCHDOG_MS = 600;
// Срок на открытие сокета: хватает на два ожидания mDNS по 2 с и вход после них (см. startConnectTimer).
export const CONNECT_TIMEOUT_MS = 10_000;
// Окно частых попыток после возвращения оператора или сети (`retryNow`): шлем, разбуженный после сна, поднимает
// Wi-Fi не сразу. Сеанс владельца 17.12.2026: вернулся в 16:41:03Z, попытки через 2, 4 и 8 с упали (сети ещё нет),
// следующая встала бы через 16 и 30 с; новая страница смогла загрузиться только к 16:41:52Z. В окне пауза между
// попытками не растёт: страница входит не позже чем через RETURN_RETRY_MS после того, как сеть поднялась.
export const RETURN_RETRY_MS = 2000;
export const RETURN_RETRY_WINDOW_MS = 60_000;
/** Пометка состояния «reconnecting» у отпущенной связи (`park`, #6221): мостик молчит о разрыве. */
export const PARKED_INFO = "parked";
const DEFAULT_PING_INTERVAL_MS = 200;
/** Сколько последних тиков ping помнить для строки о входе заново: 16 тиков — около трёх секунд. */
const PING_TICKS_KEPT = 16;

export function clampPingInterval(requested?: number): number {
  const interval = requested ?? DEFAULT_PING_INTERVAL_MS;
  if (!Number.isFinite(interval) || interval <= 0 || interval >= SESSION_WATCHDOG_MS) {
    return DEFAULT_PING_INTERVAL_MS;
  }
  return interval;
}

// Удобный парсер JSON в payload (используется в unit-тестах).
export function encodeJsonFrameForTest(type: FrameType, streamId: number, obj: unknown): Uint8Array {
  return encodeJsonFrame(type, streamId, obj);
}

export { encodeFrame };