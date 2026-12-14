// Таблица статуса мостика: шесть крупных значений (issue #5762, часть #5550).
//
// Чистая логика без Three.js и canvas: что показывает каждая ячейка, что из трёх занимает шестую, где ячейки
// лежат на канвасе и каким кеглем влезает значение. Рисование — в status_hud.ts.
//
// Почему шесть. Таблица висит в 4,33 м от глаз; пиксель канваса — 0,45 dmm (миллиметр на расстоянии 1 м).
// Двенадцать ячеек в четыре колонки давали подписи 12 dmm и значения 17 dmm при норме текста от 20, а половина
// ячеек повторяла пульты или была написана словами разработчика (`FLOOR T: my`). Шесть ячеек в два ряда —
// подписи 45 px (20 dmm), значения 58 px (26 dmm), по-русски.

import type { FloorLabel } from "../state/supervisor_state";
import type { RobotStatus } from "./status_hud";

export interface StatusLine {
  label: string;
  value: string;
  /** "ok" | "warn" | "bad" | "unknown" — цвет значения в таблице. */
  level: "ok" | "warn" | "bad" | "unknown";
}

/** Порог «низкий заряд» (robot_alert BATTERY_LOW, meta-quest-api.md §6). */
export const BATTERY_LOW_PCT = 20;
/** Порог «слабый Wi-Fi» (robot_alert WIFI_WEAK). */
export const WIFI_WEAK_DBM = -75;
/** Задержка до консоли выше — телеоп уже некомфортный (ADR-0027 §2). */
export const RTT_WARN_MS = 200;
export const RTT_BAD_MS = 400;
/** Кадров в секунду в шлеме меньше — жёлтый; меньше второго порога — красный. */
export const FPS_WARN = 30;
export const FPS_BAD = 15;

/** Канвас таблицы: 6:1, как спрайт 3,0 × 0,5 м (слот status HUD-полосы мостика). */
export const STATUS_HUD_CANVAS_W = 1536;
export const STATUS_HUD_CANVAS_H = 256;
/** Раскладка: три колонки, два ряда — шесть ячеек. */
export const STATUS_CELL_COLUMNS = 3;
export const STATUS_CELL_ROWS = 2;
/** Зазор между ячейками и поле у края канваса, px. */
export const STATUS_CELL_GAP = 8;
/** Кегль подписи, px канваса: 20 dmm с места оператора — нижняя граница нормы текста. */
export const STATUS_LABEL_PX = 45;
/** Кегль значения, px канваса: 26 dmm. Длинное значение ужимается, но не ниже STATUS_VALUE_MIN_PX. */
export const STATUS_VALUE_PX = 58;
export const STATUS_VALUE_MIN_PX = 45;
/** Ширина знака моноширинного шрифта в долях кегля: расчёт места без canvas. */
export const MONO_CHAR_EM = 0.6;
/** Поля текста в ячейке: слева (за цветной меткой), между подписью и значением, справа, px. */
export const STATUS_CELL_TEXT_X = 18;
export const STATUS_CELL_TEXT_GAP = 14;
export const STATUS_CELL_TEXT_RIGHT = 14;

/** Ячейка «страница устарела» (#5721): консоль отдаёт другую сборку клиента, чем открыта на странице. */
export const PAGE_STALE_LINE: StatusLine = { label: "СБОРКА", value: "старая", level: "warn" };
/** Руль без арбитра: сервер на v1, рулём никто не распоряжается. */
export const WHEEL_NO_ARBITER = "БЕЗ АРБИТРА";

/**
 * Сколько плашка предупреждения закрывает второй ряд, мс. Предупреждение (заряд, Wi-Fi) бывает надолго, а под
 * плашкой лежат живые значения — ход, Wi-Fi, цель. Тревога (уровень error) стоит, пока активна.
 */
export const WARN_PLAQUE_MS = 8000;

export interface StatusCellsInput {
  status: RobotStatus | null;
  /** Задержка до консоли из ping/pong; null — ответа ещё не было. */
  rttMs: number | null;
  /** Кадров в секунду в шлеме; null — счётчик ещё молчит. */
  fps: number | null;
  /** Снимок арбитра пришёл. false — о руле ничего не известно. */
  supervisorKnown: boolean;
  /** Сервер на v1: арбитра нет. */
  supervisorDegraded: boolean;
  /** Чей руль по снимку арбитра. */
  teleopLabel: FloorLabel;
  /** Строка навигации (nav/nav_state.ts: navStatusLine); null — цели нет. */
  navLine: StatusLine | null;
  /** Страница устарела (#5721). */
  pageStale: boolean;
}

function wheelCell(input: StatusCellsInput): StatusLine {
  // Аварийный стоп старше всего: рулём сейчас не распоряжается никто.
  if (input.status?.mode === "emergency") return { label: "РУЛЬ", value: "СТОП", level: "bad" };
  if (input.supervisorDegraded) return { label: "РУЛЬ", value: WHEEL_NO_ARBITER, level: "warn" };
  if (!input.supervisorKnown) return { label: "РУЛЬ", value: "?", level: "unknown" };
  switch (input.teleopLabel) {
    case "my":
      return { label: "РУЛЬ", value: "МОЙ", level: "ok" };
    case "free":
      return { label: "РУЛЬ", value: "СВОБОДЕН", level: "ok" };
    case "other":
      return { label: "РУЛЬ", value: "ЗАНЯТ", level: "warn" };
    default:
      return { label: "РУЛЬ", value: "?", level: "unknown" };
  }
}

function linkCell(rttMs: number | null): StatusLine {
  if (rttMs === null || !Number.isFinite(rttMs)) return { label: "СВЯЗЬ", value: "—", level: "unknown" };
  return {
    label: "СВЯЗЬ",
    value: `${Math.round(rttMs)} мс`,
    level: rttMs >= RTT_BAD_MS ? "bad" : rttMs >= RTT_WARN_MS ? "warn" : "ok"
  };
}

function batteryCell(status: RobotStatus | null): StatusLine {
  // Проценты, если источник есть; иначе вольты; иначе прочерк: «0%» и «нет данных о заряде» — разные вещи.
  if (status && status.battery_pct >= 0) {
    return {
      label: "ЗАРЯД",
      value: `${Math.round(status.battery_pct)}%`,
      level: status.battery_pct <= BATTERY_LOW_PCT ? "bad" : "ok"
    };
  }
  if (status && status.battery_v !== null) {
    return { label: "ЗАРЯД", value: `${status.battery_v.toFixed(1)} В`, level: "ok" };
  }
  return { label: "ЗАРЯД", value: "—", level: "unknown" };
}

function speedCell(status: RobotStatus | null): StatusLine {
  if (!status) return { label: "ХОД", value: "—", level: "unknown" };
  return { label: "ХОД", value: `${status.vel_linear.toFixed(2)} м/с`, level: "ok" };
}

function wifiCell(status: RobotStatus | null): StatusLine {
  // 0 — источника нет (плата, где уровень сигнала не читается).
  if (!status || status.wifi_rssi === 0) return { label: "WI-FI", value: "—", level: "unknown" };
  return {
    label: "WI-FI",
    value: `${Math.round(status.wifi_rssi)} дБм`,
    level: status.wifi_rssi <= WIFI_WEAK_DBM ? "warn" : "ok"
  };
}

function framesCell(fps: number | null): StatusLine {
  if (fps === null || !Number.isFinite(fps) || fps <= 0) return { label: "КАДРЫ", value: "—", level: "unknown" };
  return {
    label: "КАДРЫ",
    value: `${Math.round(fps)}`,
    level: fps < FPS_BAD ? "bad" : fps < FPS_WARN ? "warn" : "ok"
  };
}

/**
 * Шестая ячейка — по важности: цель навигации (пока строка навигации есть), иначе «страница устарела», иначе
 * кадры в секунду. Строку навигации берём как есть, меняется только подпись.
 */
function sixthCell(input: StatusCellsInput): StatusLine {
  if (input.navLine !== null) return { ...input.navLine, label: "ЦЕЛЬ" };
  if (input.pageStale) return PAGE_STALE_LINE;
  return framesCell(input.fps);
}

/** Шесть ячеек таблицы по порядку: первый ряд — руль, связь, заряд; второй — ход, Wi-Fi и шестая. */
export function formatStatusCells(input: StatusCellsInput): StatusLine[] {
  return [
    wheelCell(input),
    linkCell(input.rttMs),
    batteryCell(input.status),
    speedCell(input.status),
    wifiCell(input.status),
    sixthCell(input)
  ];
}

/** Ширина строки моноширинным шрифтом данного кегля, px (оценка без canvas). */
export function monoTextWidth(text: string, px: number): number {
  return [...text].length * px * MONO_CHAR_EM;
}

/** Сколько места под значение в ячейке шириной cellWidth с подписью label, px. */
export function valueRoomPx(cellWidth: number, label: string): number {
  return (
    cellWidth -
    STATUS_CELL_TEXT_X -
    monoTextWidth(label, STATUS_LABEL_PX) -
    STATUS_CELL_TEXT_GAP -
    STATUS_CELL_TEXT_RIGHT
  );
}

export interface FittedText {
  text: string;
  px: number;
}

/**
 * Кегль, которым текст влезает в roomPx: от fullPx вниз, но не ниже minPx — мельче в шлеме не прочесть.
 * Не влез и на minPx — хвост обрезается многоточием.
 */
export function fitText(text: string, roomPx: number, fullPx = STATUS_VALUE_PX, minPx = STATUS_VALUE_MIN_PX): FittedText {
  const chars = [...text];
  if (chars.length === 0) return { text, px: fullPx };
  const wanted = Math.floor(roomPx / (chars.length * MONO_CHAR_EM));
  if (wanted >= minPx) return { text, px: Math.min(fullPx, wanted) };
  const keep = Math.max(1, Math.floor(roomPx / (minPx * MONO_CHAR_EM)) - 1);
  return { text: `${chars.slice(0, keep).join("")}…`, px: minPx };
}

export interface GridCell {
  x: number;
  y: number;
  w: number;
  h: number;
}

export interface PlacedCell extends GridCell {
  line: StatusLine;
}

export interface StatusLayout {
  cells: PlacedCell[];
  /** Место плашки тревоги; null — плашки нет. */
  plaque: GridCell | null;
}

/**
 * Где лежат ячейки на канвасе.
 *
 * Обычно — три колонки, два ряда. Длинная шестая ячейка («НЕ ДОЕХАЛ: 5.4 м», «НЕ ПРИНЯТО: руль у другого») и на
 * наименьшем кегле в одну колонку не влезает — тогда она занимает две, а Wi-Fi на это время уступает место:
 * слабый сигнал оператору и так покажет плашка. С плашкой (plaqueOverRow) второй ряд целиком отдан ей, первый —
 * руль, связь, заряд — остаётся в полный размер: раньше тревога сжимала всю таблицу до 8–12 dmm.
 */
export function layoutStatusCells(
  lines: StatusLine[],
  plaqueOverRow: boolean,
  width = STATUS_HUD_CANVAS_W,
  height = STATUS_HUD_CANVAS_H
): StatusLayout {
  const gap = STATUS_CELL_GAP;
  const cellW = (width - gap * (STATUS_CELL_COLUMNS + 1)) / STATUS_CELL_COLUMNS;
  const cellH = (height - gap * (STATUS_CELL_ROWS + 1)) / STATUS_CELL_ROWS;
  const columnX = (column: number): number => gap + column * (cellW + gap);
  const rowY = (row: number): number => gap + row * (cellH + gap);
  const place = (line: StatusLine, column: number, row: number, span = 1): PlacedCell => ({
    line,
    x: columnX(column),
    y: rowY(row),
    w: cellW * span + gap * (span - 1),
    h: cellH
  });

  const cells: PlacedCell[] = lines.slice(0, STATUS_CELL_COLUMNS).map((line, column) => place(line, column, 0));
  if (plaqueOverRow) {
    return { cells, plaque: { x: gap, y: rowY(1), w: width - gap * 2, h: cellH } };
  }
  const second = lines.slice(STATUS_CELL_COLUMNS, STATUS_CELL_COLUMNS * STATUS_CELL_ROWS);
  const last = second[second.length - 1];
  const lastIsLong =
    second.length === STATUS_CELL_COLUMNS &&
    monoTextWidth(last.value, STATUS_VALUE_MIN_PX) > valueRoomPx(cellW, last.label);
  if (lastIsLong) {
    cells.push(place(second[0], 0, 1), place(last, 1, 1, 2));
  } else {
    second.forEach((line, column) => cells.push(place(line, column, 1)));
  }
  return { cells, plaque: null };
}

/** Закрывает ли плашка второй ряд: тревога — пока активна, предупреждение — первые WARN_PLAQUE_MS. */
export function plaqueCoversRow(alert: { level: "warn" | "error" } | null, shownForMs: number): boolean {
  if (alert === null) return false;
  return alert.level === "error" || shownForMs < WARN_PLAQUE_MS;
}
