// Раскладка панели «КАРТА» (issue #5766): где на панели карта, где строка подсказки и где кнопки.
// Чистая геометрия в метрах панели — scene/map_panel.ts по ней ставит меши и рисует холст управления.
//
// Панель — прямоугольник с началом в центре (+x вправо, +y вверх). Сверху вниз: карта, строка подсказки во всю
// ширину («что выбрано, сколько до него и что нажать»), полоса кнопок — слева масштаб, справа действия.
// Размеры считаются от расстояния до глаз: цель для луча — не меньше 64 dmm, текст — от 20 dmm
// (dmm — миллиметры на расстоянии 1 м, нормы мостика из console_layout.ts).

import type { PanelSize } from "./map_panel_view";

/** Высота кнопки — она же цель для луча, dmm. */
export const MAP_BUTTON_DMM = 64;
/** Высота строки подсказки, dmm: текст 22 dmm и поля. */
export const MAP_HINT_DMM = 34;
/** Кегль подсказки и надписей на кнопках, dmm. */
export const MAP_TEXT_DMM = 22;
/** Зазор между частями панели и между кнопками, dmm. */
export const MAP_GAP_DMM = 7;

export type MapButtonId = "zoom_out" | "zoom_in" | "fit" | "robot" | "go" | "cancel" | "close";

/** Кнопки слева направо: масштаб слева, действия справа. */
export const MAP_BUTTONS_LEFT: readonly MapButtonId[] = ["zoom_out", "zoom_in", "fit", "robot"];
export const MAP_BUTTONS_RIGHT: readonly MapButtonId[] = ["go", "cancel", "close"];

export const MAP_BUTTON_LABELS: Record<MapButtonId, string> = {
  zoom_out: "−",
  zoom_in: "+",
  fit: "ЭТАЖ",
  robot: "РОБОТ",
  go: "ЕХАТЬ",
  cancel: "ОТМЕНА",
  close: "КАМЕРА"
};

/** Ширина кнопки в её высотах: значки — квадратные, слова — по длине. */
export const MAP_BUTTON_ASPECT: Record<MapButtonId, number> = {
  zoom_out: 1,
  zoom_in: 1,
  fit: 2.0,
  robot: 2.2,
  go: 2.3,
  cancel: 2.6,
  close: 2.6
};

/** Прямоугольник на панели: центр и размер, м. */
export interface PanelRect {
  x: number;
  y: number;
  width: number;
  height: number;
}

export interface MapPanelLayout {
  /** Вся панель. */
  panel: PanelSize;
  /** Область карты. */
  map: PanelRect;
  /** Строка подсказки. */
  hint: PanelRect;
  /** Полоса кнопок. */
  bar: PanelRect;
  buttons: Array<{ id: MapButtonId; rect: PanelRect }>;
  /** Кегль текста подсказки и кнопок, м. */
  textHeight: number;
}

/** Разложить панель размером `panel`, на которую смотрят с расстояния `distanceM`. */
export function layoutMapPanel(panel: PanelSize, distanceM: number): MapPanelLayout {
  const unit = distanceM / 1000; // 1 dmm в метрах панели
  const gap = MAP_GAP_DMM * unit;
  const buttonHeight = MAP_BUTTON_DMM * unit;
  const hintHeight = MAP_HINT_DMM * unit;
  const left = -panel.width / 2;
  const right = panel.width / 2;
  const top = panel.height / 2;
  const bottom = -panel.height / 2;
  const innerWidth = Math.max(0, panel.width - 2 * gap);

  const bar: PanelRect = { x: 0, y: bottom + gap + buttonHeight / 2, width: innerWidth, height: buttonHeight };
  const hint: PanelRect = { x: 0, y: bar.y + buttonHeight / 2 + gap + hintHeight / 2, width: innerWidth, height: hintHeight };
  const mapBottom = hint.y + hintHeight / 2 + gap;
  const mapHeight = Math.max(0, top - gap - mapBottom);
  const map: PanelRect = { x: 0, y: mapBottom + mapHeight / 2, width: innerWidth, height: mapHeight };

  const buttons: Array<{ id: MapButtonId; rect: PanelRect }> = [];
  let cursor = left + gap;
  for (const id of MAP_BUTTONS_LEFT) {
    const width = buttonHeight * MAP_BUTTON_ASPECT[id];
    buttons.push({ id, rect: { x: cursor + width / 2, y: bar.y, width, height: buttonHeight } });
    cursor += width + gap;
  }
  cursor = right - gap;
  const rightButtons: Array<{ id: MapButtonId; rect: PanelRect }> = [];
  for (const id of [...MAP_BUTTONS_RIGHT].reverse()) {
    const width = buttonHeight * MAP_BUTTON_ASPECT[id];
    rightButtons.unshift({ id, rect: { x: cursor - width / 2, y: bar.y, width, height: buttonHeight } });
    cursor -= width + gap;
  }
  buttons.push(...rightButtons);
  return { panel, map, hint, bar, buttons, textHeight: MAP_TEXT_DMM * unit };
}

/** Наименьшая ширина панели, на которой все кнопки стоят в один ряд без наложения, м. */
export function minPanelWidth(distanceM: number): number {
  const unit = distanceM / 1000;
  const all = [...MAP_BUTTONS_LEFT, ...MAP_BUTTONS_RIGHT];
  const buttonsWidth = all.reduce((sum, id) => sum + MAP_BUTTON_DMM * unit * MAP_BUTTON_ASPECT[id], 0);
  // Зазоры: по краям, между кнопками и один — между левой и правой группой.
  return buttonsWidth + MAP_GAP_DMM * unit * (all.length + 2);
}
