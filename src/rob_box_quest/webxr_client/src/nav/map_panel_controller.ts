// Поведение панели «КАРТА» (issue #5766): что делает луч на карте и что делают кнопки.
// Чистая логика без three.js и без сокета — сцена приносит сюда точку луча, навигационный слой уносит цель.
//
// Цель ставится в два шага, чтобы робот не уехал от случайного щелчка: курок по карте ставит булавку-кандидата,
// «ЕХАТЬ» отправляет цель. Курок рядом с подписью сохранённой точки берёт саму точку — с её курсом; в произвольном
// месте курс цели — «по ходу от робота к точке». Нажал и потащил — карта едет за лучом, булавка не ставится.

import type { Pose2D, Xy } from "./nav_frames";
import {
  ZOOM_STEP,
  clampView,
  fitView,
  headingTo,
  insidePanel,
  mapToPanel,
  nearestOnPanel,
  panBy,
  panelToMap,
  robotView,
  zoomAt,
  type MapRect,
  type MapView,
  type PanelPoint,
  type PanelSize
} from "./map_panel_view";
import type { MapButtonId } from "./map_panel_layout";

/** Сохранённая точка на карте (nav/waypoints.ts). */
export interface MapWaypoint extends Xy {
  name: string;
  yaw: number;
}

/** Булавка-кандидат: куда поедет робот, если нажать «ЕХАТЬ». */
export interface MapCandidate extends Xy {
  yaw: number;
  /** Имя сохранённой точки; `null` — произвольное место на карте. */
  name: string | null;
}

/** Что панель просит сделать снаружи. */
export type MapPanelCommand =
  | { kind: "go"; goal: MapCandidate }
  | { kind: "cancel_goal" }
  | { kind: "close" };

export interface MapPanelControllerOptions {
  /** Размер области карты на панели, м. */
  size: PanelSize;
  /** Курок ближе этого к подписи точки берёт саму точку, м панели (половина цели для луча). */
  reachM: number;
  /** Луч ушёл от места нажатия дальше — это протяжка, а не щелчок, м панели. */
  dragSlopM: number;
}

export interface MapPanelSnapshot {
  /** Вид карты; `null` — карты ещё нет. */
  view: MapView | null;
  rect: MapRect | null;
  candidate: MapCandidate | null;
  /** Сохранённая точка под лучом. */
  hoverWaypoint: string | null;
  /** Идёт протяжка карты. */
  dragging: boolean;
}

export class MapPanelController {
  private readonly size: PanelSize;
  private readonly reachM: number;
  private readonly dragSlopM: number;
  private rect: MapRect | null = null;
  private view: MapView | null = null;
  private robot: Pose2D | null = null;
  private waypoints: readonly MapWaypoint[] = [];
  private candidate: MapCandidate | null = null;
  private hoverWaypoint: string | null = null;
  private goalLive = false;
  /** Нажатие, которое началось на карте: где и при каком виде. */
  private press: { at: PanelPoint; view: MapView } | null = null;
  private dragging = false;
  private wasPressed = false;

  constructor(opts: MapPanelControllerOptions) {
    this.size = opts.size;
    this.reachM = opts.reachM;
    this.dragSlopM = opts.dragSlopM;
  }

  // ─────────────── данные ───────────────

  /**
   * Границы карты. Первая карта — показываем весь этаж; карта выросла (робот открыл новое) — вид остаётся, где
   * был, только не выезжает за новые края. `null` — карты нет.
   */
  setMapRect(rect: MapRect | null): void {
    if (rect === null) {
      this.rect = null;
      this.view = null;
      this.press = null;
      this.dragging = false;
      return;
    }
    const first = this.view === null;
    this.rect = rect;
    this.view = first ? fitView(rect, this.size) : clampView(this.view!, rect, this.size);
  }

  setRobot(pose: Pose2D | null): void {
    this.robot = pose;
  }

  setWaypoints(waypoints: readonly MapWaypoint[]): void {
    this.waypoints = waypoints;
    // Точки с таким именем больше нет — кандидат на неё снимается: ехать «в аудиторию 101», которой нет, нельзя.
    if (this.candidate?.name && !waypoints.some((w) => w.name === this.candidate!.name)) this.candidate = null;
  }

  /** Жива ли цель робота (едет или ждёт ответа Nav2) — от этого зависит, что делает «ОТМЕНА». */
  setGoalLive(live: boolean): void {
    this.goalLive = live;
  }

  // ─────────────── луч ───────────────

  /**
   * Кадр указателя. `point` — точка луча в области карты (м от её центра) или `null`, если луч не на карте;
   * `pressed` — зажат ли курок.
   */
  pointer(point: PanelPoint | null, pressed: boolean): void {
    const onMap = point !== null && this.view !== null && insidePanel(this.size, point);
    const justPressed = pressed && !this.wasPressed;
    const justReleased = !pressed && this.wasPressed;
    this.wasPressed = pressed;

    if (justPressed) {
      this.press = onMap ? { at: point!, view: this.view! } : null;
      this.dragging = false;
    } else if (pressed && this.press && point !== null && this.rect) {
      const du = point.u - this.press.at.u;
      const dv = point.v - this.press.at.v;
      if (!this.dragging && Math.hypot(du, dv) > this.dragSlopM) this.dragging = true;
      // Сдвиг считается от вида в момент нажатия: точка под лучом не уплывает от накопления ошибок.
      if (this.dragging) this.view = panBy(this.press.view, this.rect, this.size, du, dv);
    } else if (justReleased) {
      if (this.press && !this.dragging && onMap) this.click(point!);
      this.press = null;
      this.dragging = false;
    }

    this.hoverWaypoint =
      onMap && !this.dragging
        ? (nearestOnPanel(this.view!, this.size, this.waypoints, point!, this.reachM)?.name ?? null)
        : null;
  }

  private click(point: PanelPoint): void {
    if (!this.view || !this.rect) return;
    const waypoint = nearestOnPanel(this.view, this.size, this.waypoints, point, this.reachM);
    if (waypoint) {
      this.candidate = { x: waypoint.x, y: waypoint.y, yaw: waypoint.yaw, name: waypoint.name };
      return;
    }
    const at = panelToMap(this.view, this.size, point);
    // За краем карты ехать некуда: там робот ничего не знает.
    if (at.x < this.rect.minX || at.x > this.rect.maxX || at.y < this.rect.minY || at.y > this.rect.maxY) return;
    const yaw = this.robot ? headingTo(this.robot, at, this.robot.yaw) : 0;
    this.candidate = { x: at.x, y: at.y, yaw, name: null };
  }

  // ─────────────── кнопки ───────────────

  /** Можно ли нажать кнопку сейчас (неактивная рисуется приглушённо и на нажатие не отвечает). */
  enabled(id: MapButtonId): boolean {
    switch (id) {
      case "zoom_in":
      case "zoom_out":
      case "fit":
        return this.view !== null;
      case "robot":
        return this.view !== null && this.robot !== null;
      case "go":
        return this.candidate !== null;
      case "cancel":
        return this.candidate !== null || this.goalLive;
      case "close":
        return true;
    }
  }

  button(id: MapButtonId): MapPanelCommand | null {
    if (!this.enabled(id)) return null;
    switch (id) {
      case "zoom_in":
        this.zoom(ZOOM_STEP);
        return null;
      case "zoom_out":
        this.zoom(1 / ZOOM_STEP);
        return null;
      case "fit":
        this.view = fitView(this.rect!, this.size);
        return null;
      case "robot":
        this.view = robotView(this.robot!, this.rect!, this.size);
        return null;
      case "go": {
        const goal = this.candidate!;
        this.candidate = null;
        return { kind: "go", goal };
      }
      case "cancel":
        // Сначала снимается булавка: «ОТМЕНА» не должна останавливать робота, когда оператор всего лишь передумал.
        if (this.candidate !== null) {
          this.candidate = null;
          return null;
        }
        return { kind: "cancel_goal" };
      case "close":
        return { kind: "close" };
    }
  }

  /** Вокруг чего приближать: булавка, если она на панели; иначе робот; иначе середина панели. */
  private zoom(factor: number): void {
    if (!this.view || !this.rect) return;
    let anchor: PanelPoint = { u: 0, v: 0 };
    for (const point of [this.candidate, this.robot]) {
      if (!point) continue;
      const onPanel = mapToPanel(this.view, this.size, point);
      if (insidePanel(this.size, onPanel)) {
        anchor = onPanel;
        break;
      }
    }
    this.view = zoomAt(this.view, this.rect, this.size, factor, anchor);
  }

  // ─────────────── чтение ───────────────

  snapshot(): MapPanelSnapshot {
    return {
      view: this.view,
      rect: this.rect,
      candidate: this.candidate,
      hoverWaypoint: this.hoverWaypoint,
      dragging: this.dragging
    };
  }

  /** По прямой от робота до булавки, м; `null` — позы робота или булавки нет. */
  candidateDistanceM(): number | null {
    if (!this.candidate || !this.robot) return null;
    return Math.hypot(this.candidate.x - this.robot.x, this.candidate.y - this.robot.y);
  }
}

/** Расстояние для подсказки: «12,4 м», ближе десяти сантиметров — «рядом». */
export function formatDistance(meters: number): string {
  if (meters < 0.1) return "рядом";
  return `${meters.toFixed(1).replace(".", ",")} м`;
}

/**
 * Строка подсказки панели: что выбрано и что нажать. `nav` — о поездке: своя цель — строкой статуса мостика
 * («ЕДЕТ 8.3 м», «ПРИЕХАЛ»), чужая — «ЕДЕТ → холл · 4,2 м»; `live` — едет ли робот. `null` — сказать нечего.
 */
export function mapPanelHint(
  snapshot: MapPanelSnapshot,
  distanceM: number | null,
  nav: { text: string; live: boolean } | null
): string {
  if (snapshot.view === null) return "Карты этажа пока нет: робот её ещё не прислал";
  if (snapshot.candidate) {
    const what = snapshot.candidate.name ?? "точка на карте";
    const far = distanceM === null ? "" : ` · ${formatDistance(distanceM)} по прямой`;
    return `Цель: ${what}${far} — нажмите ЕХАТЬ`;
  }
  if (nav?.live) return `${nav.text} — ОТМЕНА остановит робота`;
  if (snapshot.hoverWaypoint) return `${snapshot.hoverWaypoint} — курок выберет эту точку`;
  // Итог прошлой цели («ПРИЕХАЛ», «НЕ ПРИНЯТО: …») — пока оператор не навёл луч на что-то новое.
  if (nav) return nav.text;
  return "Наведите луч на кабинет или любое место и нажмите курок. Зажать и вести — двигать карту";
}
