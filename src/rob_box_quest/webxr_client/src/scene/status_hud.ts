// Таблица статуса мостика: шесть крупных значений над экраном-стеной (issue #5762, часть #5550).
//
// РУЛЬ, СВЯЗЬ, РОБОТ в первом ряду; ЗАРЯД, ХОД и шестая ячейка (ЦЕЛЬ → СБОРКА → КАДРЫ, по важности) — во втором.
// Живёт в «шапке» над экраном-стеной: левый слот HUD-полосы мостика (справа от неё — голос и взвод, см. HUD_STRIP
// в captain_bridge.ts). Sprite всегда повёрнут к оператору.
//
// Разделение как в остальном клиенте: что показывать и где — чистая логика (status_cells.ts, тестируется без
// Three.js и DOM), здесь — разбор robot_status и рисование: canvas + CanvasTexture.

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { decodeMsgpackMap } from "../wire/msgpack";
import { floorLabel, type FloorLabel, type SupervisorState } from "../state/supervisor_state";
import {
  FPS_SHOW_STEP,
  STATUS_CELL_TEXT_GAP,
  STATUS_CELL_TEXT_RIGHT,
  STATUS_CELL_TEXT_X,
  STATUS_HUD_CANVAS_H,
  STATUS_HUD_CANVAS_W,
  STATUS_LABEL_PX,
  STATUS_VALUE_MIN_PX,
  STATUS_VALUE_PX,
  WARN_PLAQUE_MS,
  fitText,
  formatStatusCells,
  layoutStatusCells,
  plaqueCoversRow,
  robotLinkLevel,
  rttShowStep,
  serviceMissing,
  typeMismatchCount,
  steadyShown,
  type StatusLine
} from "./status_cells";

export {
  BATTERY_LOW_PCT,
  PAGE_STALE_LINE,
  RTT_BAD_MS,
  RTT_WARN_MS,
  STATUS_HUD_CANVAS_H,
  STATUS_HUD_CANVAS_W,
  type StatusLine
} from "./status_cells";

/**
 * robot_status (0x1201), meta-quest-api.md §4 + поля battery_v (Wave 3.A), robot_age_ms (#5768),
 * supervisor_service (#5817), type_mismatch_count и dock_service (#6302).
 */
export interface RobotStatus {
  battery_pct: number;
  battery_v: number | null;
  /** Уровень сигнала Wi-Fi машины, где работает узел консоли; у консоли площадки источника нет — 0. В таблице не показывается. */
  wifi_rssi: number;
  mode: string;
  vel_linear: number;
  vel_angular: number;
  ts_ms: number;
  /** Сколько миллисекунд назад узел консоли получил одометрию робота; −1 — ещё не получал или узел поля не шлёт. */
  robot_age_ms: number;
  /**
   * Видна ли узлу консоли служба робота, через которую идут руль и режимы (#5817): `missing` — робот слышен, а
   * службы нет, руль с мостика не возьмётся; `unknown` — робот не слышен, узел не проверял или поля не шлёт.
   */
  supervisor_service: SupervisorService;
  /**
   * Сколько тем и служб консоль и робот не слышат друг у друга из-за разных версий сообщения (#6302): образ консоли
   * собран не с того коммита, что платы. 0 — расхождений нет или узел поля не шлёт. Имена — в `/healthz` узла.
   */
  type_mismatch_count: number;
  /**
   * Виден ли узлу консоли сервер стыковки робота (#6302, плитка «СТАНЦИЯ»): те же слова, что у `supervisor_service`.
   * Поля нет — узел старше; плитка тогда кнопки не гасит.
   */
  dock_service?: SupervisorService;
}

export type SupervisorService = "ok" | "missing" | "unknown";

// Плашка тревоги: robot_alert, «нет связи с консолью», «робот не отвечает». Встаёт на место второго ряда во всю
// ширину и держится, пока тревога активна; предупреждение (жёлтое) через WARN_PLAQUE_MS уступает ряду место и
// остаётся жёлтым кантом таблицы. Текст — тот, что дала страница (main.ts: syncHudAlert).
const ALERT_BG = "rgba(225, 27, 36, 0.92)";
const ALERT_BG_WARN = "rgba(245, 194, 17, 0.92)";
const ALERT_TEXT_COLOR = "#0a0d11";
const ALERT_PADDING_X = 20;

/** Размер спрайта по умолчанию, м. Пропорции = пропорции канваса. */
export const STATUS_HUD_SIZE_M = { x: 3.0, y: 0.5 } as const;

/**
 * Разобрать msgpack-payload robot_status. `null` — кадр битый или не map;
 * отсутствующие поля заполняются sentinel'ами сервера (-1 / 0), чтобы UI
 * ниже мог отличить «нет источника» от реального значения.
 */
export function parseRobotStatus(payload: Uint8Array): RobotStatus | null {
  const map = decodeMsgpackMap(payload);
  if (!map) return null;
  const num = (v: unknown, fallback: number): number =>
    typeof v === "number" && Number.isFinite(v) ? v : fallback;
  return {
    battery_pct: num(map.battery_pct, -1),
    battery_v: typeof map.battery_v === "number" ? map.battery_v : null,
    wifi_rssi: num(map.wifi_rssi, 0),
    mode: typeof map.mode === "string" ? map.mode : "unknown",
    vel_linear: num(map.vel_linear, 0),
    vel_angular: num(map.vel_angular, 0),
    ts_ms: num(map.ts_ms, 0),
    robot_age_ms: num(map.robot_age_ms, -1),
    supervisor_service: supervisorService(map.supervisor_service),
    type_mismatch_count: Math.max(0, Math.floor(num(map.type_mismatch_count, 0))),
    ...(map.dock_service !== undefined ? { dock_service: supervisorService(map.dock_service) } : {})
  };
}

/** Поле `supervisor_service`: знанием считаются только «ok» и «missing»; нет поля или другое слово — «unknown». */
function supervisorService(raw: unknown): SupervisorService {
  return raw === "ok" || raw === "missing" ? raw : "unknown";
}

const LEVEL_COLORS: Record<StatusLine["level"], string> = {
  ok: "#2ec27e",
  warn: "#f5c211",
  bad: "#e01b24",
  unknown: "#8b98a5"
};
const FRAME_COLOR = "rgba(68, 221, 255, 0.55)";

/**
 * Плавные показатели (заряд, задержка, кадры, ход) перерисовывают таблицу не
 * чаще раза в секунду: каждая перерисовка — заливка 1,5 МБ на GPU, а таких
 * вызовов было 8 в секунду (issue #5539). То, что оператор сделал или
 * должен увидеть сразу, — руль, тревога, навигация, аварийный
 * стоп — рисуется немедленно.
 */
export const STATUS_HUD_MIN_REDRAW_MS = 1000;

export interface StatusHud {
  readonly sprite: THREE.Sprite;
  /** Новый robot_status с сервера (или `null` — данных ещё нет). */
  setStatus(status: RobotStatus | null): void;
  /** Задержка до консоли из ping/pong (`null` — pong ещё не приходил). */
  setRtt(rttMs: number | null): void;
  /** Кадров в секунду из цикла сцены (`null` — данных ещё нет). */
  setFps(fps: number | null): void;
  /**
   * Снимок арбитра. `null` = снимок ещё не пришёл
   * (или сервер на v1 — тогда `degraded=true`).
   */
  setSupervisor(
    state: SupervisorState | null,
    myClientId: string | null,
    options?: { degraded?: boolean }
  ): void;
  /** Плашка тревоги на месте второго ряда. `null` — убрать. */
  setAlert(alert: { text: string; level: "warn" | "error" } | null): void;
  /**
   * #3151: строка навигации (nav/nav_state.ts: navStatusLine) — она занимает шестую ячейку под подписью «ЦЕЛЬ».
   * `null` — цели нет.
   */
  setNav(line: StatusLine | null): void;
  /** #5721: страница устарела — шестая ячейка «СБОРКА старая», если её не занимает цель. */
  setPageStale(stale: boolean): void;
  /**
   * Робот на стенде HIL (ADR-0178 §4, Э2): ячейка «РОБОТ» — «СТЕНД HIL», пока робот на связи. `text` — пояснение
   * («колёса стоят, руль и цели — в симуляторе»); таблице хватает факта, пульт пишет пояснение строкой.
   */
  setHil(text: string | null): void;
  /** Сколько раз таблица перерисована (для тестов и замеров). */
  redrawCount(): number;
  dispose(): void;
}

export interface StatusHudOptions {
  /** Позиция спрайта в сцене (по умолчанию — левый верх стены-экрана). */
  position?: { x: number; y: number; z: number };
  /** Размер спрайта в метрах (default STATUS_HUD_SIZE_M). */
  scale?: { x: number; y: number };
}

export function createStatusHud(opts: StatusHudOptions = {}): StatusHud {
  const canvas = document.createElement("canvas");
  canvas.width = STATUS_HUD_CANVAS_W;
  canvas.height = STATUS_HUD_CANVAS_H;
  const ctx2d = canvas.getContext("2d");
  if (!ctx2d) {
    throw new Error("status_hud: failed to acquire 2D context");
  }
  // Явный const после guard: TS не переносит narrowing внутрь замыкания draw().
  const ctx: CanvasRenderingContext2D = ctx2d;
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "status";
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;

  const sprite = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: texture, depthTest: false, transparent: true })
  );
  // Поверх карты/лидара (renderOrder 5–10, тоже без depth-теста): иначе
  // точки скана, лежащие «за» полосой, прорисовывались бы по тексту.
  sprite.renderOrder = 14;
  const pos = opts.position ?? { x: -0.95, y: 3.35, z: -3.85 };
  const scale = opts.scale ?? STATUS_HUD_SIZE_M;
  sprite.position.set(pos.x, pos.y, pos.z);
  sprite.scale.set(scale.x, scale.y, 1);

  let status: RobotStatus | null = null;
  let rttMs: number | null = null;
  let fps: number | null = null;
  // Снимок арбитра. `null` = неизвестно (снимок ещё не пришёл).
  let supervisor: SupervisorState | null = null;
  let supervisorDegraded = false;
  // Чей руль — зависит от myClientId; пересчитываем при смене снимка, не на каждый draw().
  let teleopLabel: FloorLabel = "unknown";
  let alert: { text: string; level: "warn" | "error" } | null = null;
  // Когда нынешняя плашка появилась: предупреждение закрывает второй ряд только первые WARN_PLAQUE_MS.
  let alertSinceMs = 0;
  let plaqueTimer: ReturnType<typeof setTimeout> | null = null;
  let navLine: StatusLine | null = null;
  let pageStale = false;
  let hil = false;

  /** Шесть ячеек таблицы в том порядке, в каком они рисуются. */
  function currentLines(): StatusLine[] {
    return formatStatusCells({
      status,
      rttMs,
      fps,
      supervisorKnown: supervisor !== null,
      supervisorDegraded,
      teleopLabel,
      navLine,
      pageStale,
      hil
    });
  }

  let drawnKey: string | null = null;
  let lastDrawMs = Number.NEGATIVE_INFINITY;
  let redraws = 0;
  let timer: ReturnType<typeof setTimeout> | null = null;
  let disposed = false;

  /**
   * Перерисовать, если картинка изменилась. `urgent` — сейчас; иначе не
   * чаще `STATUS_HUD_MIN_REDRAW_MS` (последнее значение дорисует таймер).
   */
  function invalidate(urgent: boolean): void {
    if (disposed) return;
    const now = performance.now();
    const wait = STATUS_HUD_MIN_REDRAW_MS - (now - lastDrawMs);
    if (urgent || wait <= 0) {
      if (timer !== null) {
        clearTimeout(timer);
        timer = null;
      }
      draw(now);
      return;
    }
    if (timer === null) {
      timer = setTimeout(() => {
        timer = null;
        if (!disposed) draw(performance.now());
      }, wait);
    }
  }

  /** Текст в прямоугольник шириной room: кегль по расчёту, а если шрифт шлема шире расчётного — сжать по ширине. */
  function fillFitted(text: string, x: number, y: number, room: number, fullPx: number, minPx: number): void {
    const fitted = fitText(text, room, fullPx, minPx);
    ctx.font = `bold ${fitted.px}px monospace`;
    ctx.fillText(fitted.text, x, y, room);
  }

  function draw(now: number): void {
    const lines = currentLines();
    const plaque = plaqueCoversRow(alert, now - alertSinceMs);
    // Та же картинка — ни перерисовки, ни заливки.
    const key = JSON.stringify([lines, alert, plaque]);
    if (key === drawnKey) return;
    drawnKey = key;
    lastDrawMs = now;
    redraws += 1;
    const W = canvas.width;
    const H = canvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = "rgba(10, 13, 17, 0.82)";
    ctx.fillRect(0, 0, W, H);
    // Кант полосы — тот же holo, что у рамок мостика. Предупреждение, чья плашка уже уступила место второму
    // ряду, остаётся жёлтым кантом: оно всё ещё активно.
    const reminder = alert !== null && !plaque;
    ctx.strokeStyle = reminder ? LEVEL_COLORS.warn : FRAME_COLOR;
    ctx.lineWidth = reminder ? 6 : 3;
    ctx.strokeRect(1.5, 1.5, W - 3, H - 3);
    ctx.textBaseline = "middle";

    const layout = layoutStatusCells(lines, plaque, W, H);
    layout.cells.forEach((cell) => {
      const { line } = cell;
      const cy = cell.y + cell.h / 2;
      ctx.fillStyle = "rgba(28, 33, 39, 0.9)";
      ctx.fillRect(cell.x, cell.y, cell.w, cell.h);
      // Цветная метка уровня слева — видно и без чтения значения.
      ctx.fillStyle = LEVEL_COLORS[line.level];
      ctx.fillRect(cell.x, cell.y, 6, cell.h);
      ctx.fillStyle = "#8b98a5";
      ctx.font = `bold ${STATUS_LABEL_PX}px monospace`;
      ctx.textAlign = "left";
      ctx.fillText(line.label, cell.x + STATUS_CELL_TEXT_X, cy);
      const labelWidth = ctx.measureText(line.label).width;
      // Значение — у правого края ячейки, крупно; длинное ужимается не ниже STATUS_VALUE_MIN_PX.
      const room = cell.w - STATUS_CELL_TEXT_X - labelWidth - STATUS_CELL_TEXT_GAP - STATUS_CELL_TEXT_RIGHT;
      ctx.fillStyle = LEVEL_COLORS[line.level];
      ctx.textAlign = "right";
      fillFitted(line.value, cell.x + cell.w - STATUS_CELL_TEXT_RIGHT, cy, room, STATUS_VALUE_PX, STATUS_VALUE_MIN_PX);
    });
    if (layout.plaque !== null && alert !== null) {
      const box = layout.plaque;
      ctx.fillStyle = alert.level === "error" ? ALERT_BG : ALERT_BG_WARN;
      ctx.fillRect(box.x, box.y, box.w, box.h);
      ctx.fillStyle = ALERT_TEXT_COLOR;
      ctx.textAlign = "left";
      fillFitted(
        alert.text,
        box.x + ALERT_PADDING_X,
        box.y + box.h / 2,
        box.w - ALERT_PADDING_X * 2,
        STATUS_VALUE_PX,
        STATUS_VALUE_MIN_PX
      );
    }
    ctx.textAlign = "left";
    markTextureDirty(texture);
  }

  draw(performance.now());

  return {
    sprite,
    setStatus(next: RobotStatus | null): void {
      // Смена режима (аварийный стоп), связи с роботом (на связи → молчит), видимости службы руля (#5817) и
      // числа тем с другой версией сообщения (#6302) — сразу; цифры — по темпу.
      const modeChanged = (next?.mode ?? null) !== (status?.mode ?? null);
      const linkChanged = robotLinkLevel(next, hil) !== robotLinkLevel(status, hil);
      const serviceChanged = serviceMissing(next) !== serviceMissing(status);
      const versionsChanged = typeMismatchCount(next) !== typeMismatchCount(status);
      status = next;
      invalidate(modeChanged || linkChanged || serviceChanged || versionsChanged);
    },
    setRtt(next: number | null): void {
      // Число на экране меняется, когда ушло от показанного на шаг (#5782): pong приходит пять раз в секунду.
      rttMs = steadyShown(rttMs, next, rttShowStep(rttMs));
      invalidate(false);
    },
    setFps(next: number | null): void {
      fps = steadyShown(fps, next, FPS_SHOW_STEP);
      invalidate(false);
    },
    setSupervisor(
      next: SupervisorState | null,
      myClientId: string | null,
      options?: { degraded?: boolean }
    ): void {
      // Снимок арбитра приходит раз в секунду, и почти всегда руль в нём тот же. Срочно рисуем, только когда
      // ячейка «РУЛЬ» изменилась: иначе каждый снимок дорисовывал бы плавные показатели, не дав им отстоять
      // свою секунду, и таблица заливалась бы вдвое чаще задуманного (#5782).
      const wheelBefore = `${supervisor !== null}|${supervisorDegraded}|${teleopLabel}`;
      supervisor = next;
      supervisorDegraded = options?.degraded ?? false;
      teleopLabel = next === null ? "unknown" : floorLabel(next, "teleop", myClientId);
      invalidate(`${supervisor !== null}|${supervisorDegraded}|${teleopLabel}` !== wheelBefore);
    },
    setNav(next: StatusLine | null): void {
      // Строка появилась, пропала или сменила уровень (цель принята,
      // достигнута, сорвана) — сразу; остаток пути в метрах — по темпу.
      const urgent = (next === null) !== (navLine === null) || next?.level !== navLine?.level;
      navLine = next;
      invalidate(urgent);
    },
    setPageStale(next: boolean): void {
      const changed = next !== pageStale;
      pageStale = next;
      invalidate(changed);
    },
    setHil(text: string | null): void {
      const next = text !== null;
      const changed = next !== hil;
      hil = next;
      invalidate(changed);
    },
    setAlert(next: { text: string; level: "warn" | "error" } | null): void {
      // Та же тревога, присланная ещё раз, отсчёт плашки не начинает заново; «тревоги нет» поверх «тревоги нет» —
      // тоже не перемена.
      const same =
        (next === null && alert === null) ||
        (next !== null && alert !== null && next.text === alert.text && next.level === alert.level);
      alert = next;
      if (same) return;
      if (plaqueTimer !== null) {
        clearTimeout(plaqueTimer);
        plaqueTimer = null;
      }
      alertSinceMs = performance.now();
      if (next !== null && next.level === "warn") {
        // Предупреждение отстояло своё — вернуть второй ряд.
        plaqueTimer = setTimeout(() => {
          plaqueTimer = null;
          invalidate(true);
        }, WARN_PLAQUE_MS);
      }
      invalidate(true);
    },
    redrawCount: () => redraws,
    dispose(): void {
      disposed = true;
      if (timer !== null) clearTimeout(timer);
      if (plaqueTimer !== null) clearTimeout(plaqueTimer);
      texture.dispose();
      (sprite.material as THREE.SpriteMaterial).dispose();
    }
  };
}
