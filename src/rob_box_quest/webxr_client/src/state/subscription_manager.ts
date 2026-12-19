// Менеджер подписок капитанского мостика (issue #3150).
//
// Оператор может сидеть не в LAN, а в интернете: ему нужно выбрать, на что
// подписываться и с какой частотой (SUBSCRIBE.max_hz, сервер режет кадры
// у себя — server/stream_rate.py), и видеть, сколько ест каждый поток.
//
// Чистая логика без DOM/Three.js/WS: транспорт инжектится
// (`SubscriptionTransport`), время — параметром, storage — интерфейсом.
// Сцена (streams_panel.ts) только рисует `view()` и сообщает клики.
//
// Профили:
//   «LAN»      — всё, полная частота;
//   «Интернет» — главная камера ~5 Гц, лидар 5 Гц, карта, статус, голос,
//                местные слои навигации (траектория 2 Гц); остальные камеры
//                выключены;
//   «Минимум»  — без видео: статус, лидар 2 Гц, карта, голос; локальный
//                костмап и траектория контроллера выключены;
//   «Свой»     — то, что оператор накрутил руками (любая ручная правка
//                переводит сюда).
//
// Служебные потоки (`serviceTopics`) — состояние робота и голоса: без них
// не живут HUD и индикатор голоса. Они подписаны всегда и без лимита, в
// любом профиле; строки на пульте у них нет, а трафик входит в сумму.
//
// Ожидание (issue #5718). Оператор не смотрит на мостик — шлем снят или
// страница в фоне (state/viewer_presence.ts): всё, кроме служебных потоков,
// на это время отписано. Настройки пульта при этом не меняются и не
// сохраняются как «выключено»: вернулся оператор — вернулись те же подписки.
//
// Тишина (issue #5889). Подписка подтверждена, а кадров нет: камера на роботе
// выключена или не отвечает (в HIL настоящую камеру гасит hil.sh, а камеры
// сима может не быть). Раньше экран оставался чёрным или с замёрзшим
// последним кадром. Теперь менеджер считает, сколько молчит каждый
// подписанный поток, и через `SILENT_PLACEHOLDER_AFTER_MS` на экранах
// видеопотока встаёт «НЕТ КАДРОВ». Считается только пока подписка стоит на
// сервере: выключенный поток, ожидание и разрыв связи тишиной не считаются.

import { streamTitle } from "./bridge_words";

export type ProfileId = "lan" | "internet" | "minimum" | "custom";

export const PROFILE_IDS: readonly ProfileId[] = ["lan", "internet", "minimum", "custom"];

export const PROFILE_LABELS: Record<ProfileId, string> = {
  lan: "LAN",
  internet: "Интернет",
  minimum: "Минимум",
  custom: "Свой"
};

/** `maxHz === null` — без лимита (поле max_hz в SUBSCRIBE не шлём). */
export interface StreamConfig {
  enabled: boolean;
  maxHz: number | null;
}

/** Шаги частоты, по которым крутит кнопка «rate» на панели. */
export const RATE_STEPS: readonly (number | null)[] = [null, 15, 10, 5, 2, 1];

/**
 * Включённый видеопоток молчит дольше — на его экранах «НЕТ КАДРОВ» (issue #5889). Самая редкая частота пульта —
 * 1 Гц (`RATE_STEPS`), так что живой поток сюда не попадает; камера, которая сама шлёт реже раза в 5 с, — уже беда.
 */
export const SILENT_PLACEHOLDER_AFTER_MS = 5000;

export interface SubscriptionTransport {
  /** `maxWidth === null` — кадр как есть (поле max_width в SUBSCRIBE не шлём), issue #5788. */
  subscribe(topic: string, maxHz: number | null, maxWidth: number | null): void;
  unsubscribe(topic: string): void;
}

/** Минимальный кусок `Storage`, который нужен менеджеру. */
export interface SubscriptionStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

export const SUBSCRIPTIONS_STORAGE_KEY = "robbox.quest.subscriptions.v1";

export interface StreamView {
  topic: string;
  video: boolean;
  enabled: boolean;
  maxHz: number | null;
  /** Входящий трафик потока, кбит/с (EMA). */
  kbps: number;
  /** Кадров в секунду (EMA). */
  fps: number;
  /**
   * Сколько подписанный поток уже молчит, мс (issue #5889). Нет поля или 0 — кадры идут, либо подписки сейчас нет
   * (поток выключен, ожидание, нет связи).
   */
  silentMs?: number;
  /** Когда началась тишина — время страницы, мс от эпохи; `null`/нет поля — поток не молчит. */
  silentSinceMs?: number | null;
  /** Консоль отказала в подписке: у потока нет источника (issue #5752). До нового соединения. */
  noSource?: boolean;
  /** Поток нужен слою (глубина на экране-стене, #5785): подписан, хотя на пульте выключен. */
  required?: boolean;
}

export interface SubscriptionsView {
  profile: ProfileId;
  /** Строки пульта: всё, кроме служебных потоков. */
  streams: StreamView[];
  /** Сумма по всем потокам, служебные тоже. */
  totalKbps: number;
}

export interface SubscriptionManagerOptions {
  /** Известные потоки, порядок = порядок строк на панели. */
  topics: readonly string[];
  /** Главная камера (для профиля «Интернет»). */
  mainVideoTopic: string;
  /** Служебные потоки: подписаны всегда, на пульте не показываются (см. шапку модуля). */
  serviceTopics?: readonly string[];
  /**
   * Слои поверх других экранов (глубина на экране-стене, #5785): в любом профиле выключены и подписываются, пока
   * слой нужен (`setRequired`). Отдельной панели у них нет, поэтому «включён на пульте» значило бы тянуть поток
   * с робота впустую. Руками на пульте включить можно, но сохранённая настройка «Своего» профиля их не включает.
   */
  layerTopics?: readonly string[];
  /** `null` — без персиста (тесты). */
  storage?: SubscriptionStorage | null;
  /** Вес нового замера в EMA (0..1]. */
  emaAlpha?: number;
}

export function isVideoTopic(topic: string): boolean {
  return topic.startsWith("camera_");
}

/** Конфиг потока в профиле. `custom` здесь не бывает. */
export function profileConfig(
  profile: Exclude<ProfileId, "custom">,
  topic: string,
  mainVideoTopic: string
): StreamConfig {
  if (profile === "lan") return { enabled: true, maxHz: null };
  if (isVideoTopic(topic)) {
    const on = profile === "internet" && topic === mainVideoTopic;
    return { enabled: on, maxHz: on ? 5 : null };
  }
  if (topic === "lidar_2d") return { enabled: true, maxHz: profile === "internet" ? 5 : 2 };
  // Местные слои навигации (issue #5660): в «Минимуме» их нет, в «Интернете»
  // траектория идёт реже (костмап сервер и так шлёт раз в секунду).
  if (topic === "nav_local_path") return { enabled: profile === "internet", maxHz: profile === "internet" ? 2 : null };
  if (topic === "costmap_local") return { enabled: profile === "internet", maxHz: null };
  return { enabled: true, maxHz: null };
}

/** Служебный поток: включён всегда, без лимита. */
const SERVICE_CONFIG: Readonly<StreamConfig> = Object.freeze({ enabled: true, maxHz: null });

/** «ЧЧ:ММ:СС» по часам страницы: время на заглушке не меняется каждую секунду — текстура не перезаливается. */
export function clockText(ms: number): string {
  const d = new Date(ms);
  const pad = (n: number): string => String(n).padStart(2, "0");
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`;
}

/**
 * Текст заглушки на экране видеопотока; `null` — показываем видео (или это не видео / топика нет). Первая строка —
 * крупно. Поток назван словами оператора (issue #5837), а не именем каталога.
 *
 * «ПОТОК ВЫКЛЮЧЕН» — поток выключен на пульте. «НЕТ КАДРОВ» — включён и подписан, но молчит дольше
 * `SILENT_PLACEHOLDER_AFTER_MS` (issue #5889). Выключенный поток важнее: его тишина ожидаема.
 */
export function videoPlaceholderLines(view: SubscriptionsView, topic: string, linkLost = false): string[] | null {
  const s = view.streams.find((x) => x.topic === topic);
  if (!s || !s.video) return null;
  if (!s.enabled) {
    return [
      "ПОТОК ВЫКЛЮЧЕН",
      `профиль «${PROFILE_LABELS[view.profile]}»`,
      streamTitle(topic),
      "включить: панель «ПОТОКИ» (клавиша P)"
    ];
  }
  if (linkLost) return ["СВЯЗЬ ПОТЕРЯНА", streamTitle(topic), "ждём новый кадр"];
  // issue #5752: консоль сказала, что у потока нет источника, — кадров не будет, и ждать их незачем.
  if (s.noSource) return ["НЕТ ИСТОЧНИКА", streamTitle(topic), "у консоли нет этого потока", "кадров не будет"];
  const since = s.silentSinceMs ?? null;
  if ((s.silentMs ?? 0) < SILENT_PLACEHOLDER_AFTER_MS || since === null) return null;
  return ["НЕТ КАДРОВ", streamTitle(topic), `молчит с ${clockText(since)}`, "поток включён: кадр появится сам"];
}

/** Следующий шаг частоты по кругу (неизвестное значение → «без лимита»). */
export function nextRate(current: number | null): number | null {
  const i = RATE_STEPS.indexOf(current);
  return RATE_STEPS[(i + 1) % RATE_STEPS.length];
}

interface Meter {
  bytes: number;
  frames: number;
  kbps: number;
  fps: number;
  /** Тишина подписанного потока, мс (issue #5889). */
  silentMs: number;
  /** Начало тишины, мс от эпохи; `null` — не молчит. */
  silentSinceMs: number | null;
}

/** Поток не молчит: кадр пришёл, подписки нет или она только что поставлена. */
function resetSilence(m: Meter): void {
  m.silentMs = 0;
  m.silentSinceMs = null;
}

interface Persisted {
  profile: ProfileId;
  custom: Record<string, StreamConfig>;
}

function sanitizeConfig(raw: unknown): StreamConfig | null {
  if (!raw || typeof raw !== "object") return null;
  const r = raw as Record<string, unknown>;
  if (typeof r.enabled !== "boolean") return null;
  const hz = r.maxHz;
  const maxHz = typeof hz === "number" && Number.isFinite(hz) && hz > 0 ? hz : null;
  return { enabled: r.enabled, maxHz };
}

export function parsePersisted(text: string | null): Persisted | null {
  if (!text) return null;
  let obj: unknown;
  try {
    obj = JSON.parse(text);
  } catch {
    return null;
  }
  if (!obj || typeof obj !== "object") return null;
  const o = obj as Record<string, unknown>;
  const profile = PROFILE_IDS.find((p) => p === o.profile);
  if (!profile) return null;
  const custom: Record<string, StreamConfig> = {};
  if (o.custom && typeof o.custom === "object") {
    for (const [topic, cfg] of Object.entries(o.custom as Record<string, unknown>)) {
      const c = sanitizeConfig(cfg);
      if (c) custom[topic] = c;
    }
  }
  return { profile, custom };
}

export class SubscriptionManager {
  private readonly order: string[] = [];
  private readonly configs = new Map<string, StreamConfig>();
  private readonly meters = new Map<string, Meter>();
  /** Что, по нашему мнению, уже подписано на сервере: topic → частота и ширина кадра. */
  private readonly applied = new Map<string, { maxHz: number | null; maxWidth: number | null }>();
  /** Потоки, на которые консоль ответила «нет источника» (issue #5752), — до нового соединения. */
  private readonly noSource = new Set<string>();
  /**
   * Ширина кадра видеопотока, точек (issue #5788): её считает сцена по размеру панели в кадре, оператор её
   * не настраивает, в профиль и в сохранённые настройки она не входит. Нет записи — кадр как есть.
   */
  private readonly widths = new Map<string, number>();
  private readonly listeners = new Set<() => void>();
  private readonly mainVideoTopic: string;
  private readonly service: ReadonlySet<string>;
  private readonly layers: ReadonlySet<string>;
  private readonly storage: SubscriptionStorage | null;
  private readonly alpha: number;
  private transport: SubscriptionTransport | null = null;
  private currentProfile: ProfileId = "lan";
  private lastTickMs: number | null = null;
  /** Оператор не смотрит: подписаны только служебные потоки (issue #5718). */
  private standby = false;
  /** Потоки, нужные слою поверх другой панели независимо от пульта (наложение глубины, #5785). */
  private readonly required = new Set<string>();

  constructor(opts: SubscriptionManagerOptions) {
    this.mainVideoTopic = opts.mainVideoTopic;
    this.service = new Set(opts.serviceTopics ?? []);
    this.layers = new Set(opts.layerTopics ?? []);
    this.storage = opts.storage ?? null;
    this.alpha = opts.emaAlpha ?? 0.5;
    for (const t of opts.topics) this.addTopic(t);
    this.restore();
  }

  // ─────────────── чтение ───────────────

  profile(): ProfileId {
    return this.currentProfile;
  }

  topics(): string[] {
    return [...this.order];
  }

  config(topic: string): StreamConfig | undefined {
    const c = this.configs.get(topic);
    return c ? { ...c } : undefined;
  }

  view(): SubscriptionsView {
    const streams: StreamView[] = this.order
      .filter((topic) => !this.service.has(topic))
      .map((topic) => {
        const c = this.configs.get(topic)!;
        const m = this.meters.get(topic)!;
        return {
          topic,
          video: isVideoTopic(topic),
          enabled: c.enabled,
          maxHz: c.maxHz,
          kbps: m.kbps,
          fps: m.fps,
          silentMs: m.silentMs,
          silentSinceMs: m.silentSinceMs,
          noSource: this.noSource.has(topic),
          required: this.required.has(topic)
        };
      });
    let totalKbps = 0;
    for (const m of this.meters.values()) totalKbps += m.kbps;
    return { profile: this.currentProfile, streams, totalKbps };
  }

  /** Страница в ожидании: потоки для глаз отписаны, пока оператор не смотрит. */
  isStandby(): boolean {
    return this.standby;
  }

  onChange(listener: () => void): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  // ─────────────── управление ───────────────

  applyProfile(profile: ProfileId): void {
    this.currentProfile = profile;
    if (profile !== "custom") {
      for (const t of this.order) this.configs.set(t, this.configFor(profile, t));
    }
    this.commit();
  }

  setEnabled(topic: string, enabled: boolean): void {
    this.editCustom(topic, (c) => ({ ...c, enabled }));
  }

  toggle(topic: string): void {
    this.editCustom(topic, (c) => ({ ...c, enabled: !c.enabled }));
  }

  setMaxHz(topic: string, maxHz: number | null): void {
    this.editCustom(topic, (c) => ({ ...c, maxHz }));
  }

  cycleRate(topic: string): void {
    this.editCustom(topic, (c) => ({ ...c, maxHz: nextRate(c.maxHz) }));
  }

  /**
   * Ширина кадра видеопотока (issue #5788); `null` — кадр как есть. Профиль не меняется и ничего не
   * сохраняется: это не настройка оператора, а размер панели в кадре. Подписка обновляется сразу.
   */
  setMaxWidth(topic: string, maxWidth: number | null): void {
    if (!isVideoTopic(topic)) return;
    const next = maxWidth !== null && Number.isFinite(maxWidth) && maxWidth > 0 ? Math.floor(maxWidth) : null;
    if ((this.widths.get(topic) ?? null) === next) return;
    if (next === null) this.widths.delete(topic);
    else this.widths.set(topic, next);
    this.sync();
  }

  /** Ширина кадра, которую сейчас просим у сервера; `null` — кадр как есть. */
  maxWidth(topic: string): number | null {
    return this.widths.get(topic) ?? null;
  }

  /**
   * Набор видеотопиков сцены сменился целиком (сброс раскладки — R):
   * новые топики добавляются с настройками текущего профиля, видеотопики,
   * которых сцена больше не показывает, убираются (их UNSUBSCRIBE уйдёт
   * в sync). Невидео-потоки не трогаем — их показывает не раскладка.
   */
  setVideoTopics(shown: readonly string[]): void {
    const want = new Set(shown.filter(isVideoTopic));
    let changed = false;
    for (const t of [...this.order]) {
      if (isVideoTopic(t) && !want.has(t)) {
        this.removeTopic(t);
        changed = true;
      }
    }
    // Новые видеотопики — в начало списка видео, в порядке сцены.
    let lastVideo: string | undefined;
    for (const t of shown) {
      if (!isVideoTopic(t)) continue;
      if (!this.configs.has(t)) {
        this.addVideoTopicAfter(t, lastVideo);
        changed = true;
      }
      lastVideo = t;
    }
    if (changed) this.commit();
  }

  /**
   * Поток нужен слою поверх другой панели (глубина на экране-стене, #5785), даже если на пульте «ПОТОКИ» он
   * выключен: подписан с частотой и шириной из пульта, пока нужен. Ожидание (#5718) его всё равно снимает; настройки
   * пульта не меняются и не сохраняются.
   */
  setRequired(topic: string, required: boolean): void {
    if (!this.configs.has(topic) || this.required.has(topic) === required) return;
    if (required) this.required.add(topic);
    else this.required.delete(topic);
    this.sync();
    this.emit();
  }

  /**
   * Ожидание: оператор не смотрит на мостик (issue #5718). Всё, кроме служебных потоков, отписывается; настройки
   * пульта и сохранённый профиль не трогаются. `false` возвращает подписки с теми же частотами.
   */
  setStandby(standby: boolean): void {
    if (this.standby === standby) return;
    this.standby = standby;
    this.sync();
    this.emit();
  }

  // ─────────────── транспорт ───────────────

  /** Новый сокет (после WELCOME): сервер ничего не помнит — подписываем заново. */
  attach(transport: SubscriptionTransport): void {
    this.transport = transport;
    this.applied.clear();
    // Новая консоль могла получить источник — отказы прошлого соединения забываются.
    this.noSource.clear();
    this.sync();
  }

  /**
   * Консоль ответила `subscribe_nack{reason:"no_source"}` (issue #5752): у потока нет источника. Подписка считается
   * отправленной (заново её не шлём до нового соединения), тишины у такого потока нет — на экране «НЕТ ИСТОЧНИКА».
   */
  markNoSource(topic: string): void {
    const m = this.meters.get(topic);
    if (!m || this.noSource.has(topic)) return;
    this.noSource.add(topic);
    resetSilence(m);
    this.emit();
  }

  /** Сокет упал: подписки на сервере пропали вместе с сессией. */
  detach(): void {
    this.transport = null;
    this.applied.clear();
    // Без связи молчит всё — это показывает строка связи, а не «НЕТ КАДРОВ» на каждом экране.
    for (const m of this.meters.values()) resetSilence(m);
  }

  // ─────────────── счётчик трафика ───────────────

  recordFrame(topic: string, bytes: number): void {
    const m = this.meters.get(topic);
    if (!m) return;
    m.bytes += bytes;
    m.frames += 1;
    // Кадр после долгой тишины снимает «НЕТ КАДРОВ» сразу, а не на следующем тике: пока заглушка висит, панель
    // отбрасывает кадры (VideoPanel.setPlaceholder), и первые кадры ожившей камеры пропали бы.
    const placeholderShown = m.silentMs >= SILENT_PLACEHOLDER_AFTER_MS;
    resetSilence(m);
    if (placeholderShown) this.emit();
  }

  /** Раз в ~секунду: пересчитать EMA по накопленному с прошлого тика и тишину подписанных потоков. */
  tick(nowMs: number): void {
    const prev = this.lastTickMs;
    this.lastTickMs = nowMs;
    if (prev === null || nowMs <= prev) return;
    const dt = (nowMs - prev) / 1000;
    for (const [topic, m] of this.meters) {
      const kbps = (m.bytes * 8) / 1000 / dt;
      const fps = m.frames / dt;
      m.kbps = this.alpha * kbps + (1 - this.alpha) * m.kbps;
      m.fps = this.alpha * fps + (1 - this.alpha) * m.fps;
      this.noteSilence(topic, m, prev, nowMs);
      m.bytes = 0;
      m.frames = 0;
    }
    this.emit();
  }

  // ─────────────── внутреннее ───────────────

  /**
   * Тишина потока за интервал тика (issue #5889): только пока подписка стоит на сервере. Начало тишины — начало
   * первого интервала без кадров: точнее страница не знает, кадр мог прийти в любой момент прошлого интервала.
   */
  private noteSilence(topic: string, m: Meter, fromMs: number, toMs: number): void {
    if (m.frames > 0 || !this.applied.has(topic) || this.noSource.has(topic)) {
      resetSilence(m);
      return;
    }
    if (m.silentSinceMs === null) m.silentSinceMs = fromMs;
    m.silentMs += toMs - fromMs;
  }

  private addTopic(topic: string, after?: string): void {
    if (this.configs.has(topic)) return;
    const idx = after !== undefined ? this.order.indexOf(after) : -1;
    if (idx >= 0) this.order.splice(idx + 1, 0, topic);
    else this.order.push(topic);
    const base = this.currentProfile === "custom" ? "lan" : this.currentProfile;
    this.configs.set(topic, this.configFor(base, topic));
    this.meters.set(topic, { bytes: 0, frames: 0, kbps: 0, fps: 0, silentMs: 0, silentSinceMs: null });
  }

  /** Конфиг потока в профиле; служебный поток от профиля не зависит, слой выключен в любом профиле. */
  private configFor(profile: Exclude<ProfileId, "custom">, topic: string): StreamConfig {
    if (this.service.has(topic)) return { ...SERVICE_CONFIG };
    const config = profileConfig(profile, topic, this.mainVideoTopic);
    return this.layers.has(topic) ? { ...config, enabled: false } : config;
  }

  private addVideoTopicAfter(topic: string, after: string | undefined): void {
    if (after !== undefined) {
      this.addTopic(topic, after);
      return;
    }
    // Первый видеотопик сцены — перед всеми остальными строками.
    this.addTopic(topic);
    this.order.splice(this.order.indexOf(topic), 1);
    this.order.unshift(topic);
  }

  private removeTopic(topic: string): void {
    const i = this.order.indexOf(topic);
    if (i >= 0) this.order.splice(i, 1);
    this.configs.delete(topic);
    this.meters.delete(topic);
  }

  private editCustom(topic: string, fn: (c: StreamConfig) => StreamConfig): void {
    const c = this.configs.get(topic);
    // Служебный поток руками не настраивается: кнопок у него нет.
    if (!c || this.service.has(topic)) return;
    this.configs.set(topic, fn(c));
    this.currentProfile = "custom";
    this.commit();
  }

  private commit(): void {
    this.sync();
    this.persist();
    this.emit();
  }

  /** Нужна ли подписка прямо сейчас: поток включён на пульте (или нужен слою) и не снят ожиданием. */
  private wanted(topic: string): boolean {
    const c = this.configs.get(topic);
    if (!c || !(c.enabled || this.required.has(topic))) return false;
    return !this.standby || this.service.has(topic);
  }

  private sync(): void {
    const t = this.transport;
    if (!t) return;
    for (const topic of [...this.applied.keys()]) {
      if (this.wanted(topic)) continue;
      t.unsubscribe(topic);
      this.applied.delete(topic);
      const m = this.meters.get(topic);
      if (m) resetSilence(m);
    }
    for (const topic of this.order) {
      const c = this.configs.get(topic)!;
      if (!this.wanted(topic)) continue;
      const maxWidth = this.widths.get(topic) ?? null;
      const sent = this.applied.get(topic);
      if (sent && sent.maxHz === c.maxHz && sent.maxWidth === maxWidth) continue;
      // Источника нет: новая частота или ширина кадра его не появит — второй отказ не нужен.
      if (sent && this.noSource.has(topic)) continue;
      // Новая подписка — тишина с нуля. Смена частоты или ширины кадра (сцена меняет её по размеру панели,
      // issue #5788) тишину не сбрасывает: иначе у мёртвой камеры заглушка мигала бы от каждого поворота головы.
      if (!sent) {
        const m = this.meters.get(topic);
        if (m) resetSilence(m);
      }
      t.subscribe(topic, c.maxHz, maxWidth);
      this.applied.set(topic, { maxHz: c.maxHz, maxWidth });
    }
  }

  private emit(): void {
    for (const l of this.listeners) {
      try {
        l();
      } catch {
        // слушатель UI не должен ломать менеджер подписок
      }
    }
  }

  private persist(): void {
    if (!this.storage) return;
    const custom: Record<string, StreamConfig> = {};
    for (const [t, c] of this.configs) custom[t] = { ...c };
    const data: Persisted = { profile: this.currentProfile, custom };
    try {
      this.storage.setItem(SUBSCRIPTIONS_STORAGE_KEY, JSON.stringify(data));
    } catch {
      // квота / приватный режим — живём без персиста
    }
  }

  private restore(): void {
    if (!this.storage) return;
    let text: string | null = null;
    try {
      text = this.storage.getItem(SUBSCRIPTIONS_STORAGE_KEY);
    } catch {
      return;
    }
    const saved = parsePersisted(text);
    if (!saved) return;
    if (saved.profile !== "custom") {
      this.currentProfile = saved.profile;
      for (const t of this.order) this.configs.set(t, this.configFor(saved.profile, t));
      return;
    }
    this.currentProfile = "custom";
    for (const t of this.order) {
      // Сохранённую настройку служебного потока не берём: раньше у него были
      // кнопки, и выключенный тогда статус остался бы выключенным навсегда.
      // Слоя (глубина, #5785) — тоже: до него у глубины была своя панель, и «включено» тянуло бы поток зря.
      const c = this.service.has(t) || this.layers.has(t) ? undefined : saved.custom[t];
      if (c) this.configs.set(t, c);
    }
  }
}
