// TTS picker: 3D-меню выбора голоса на слое указателя (AV-27 / issue #1919).
//
// Визуально и по механике — тот же приём, что `scene/stream_menu.ts`:
// каждая интерактивная зона — отдельный маленький меш с canvas-текстурой,
// зарегистрированный в PointerSystem как цель `tts:*`. Попадание считает
// сам raycaster, UV-координаты разбирать не нужно.
//
// Почему не DOM: в immersive-vr DOM не виден вообще (см. комментарий в
// stream_menu.ts), а голос оператор выбирает именно в VR.
//
// Состав меню (сверху вниз):
//   [заголовок]                       — «ГОЛОС РОБОТА», провайдер и голос, которым робот говорит сейчас
//                                       (робот различает голоса агентов — вместо заголовка переключатель
//                                       [ЛИЧНОСТЬ · голос] [ТАРС · голос]: чей голос меняем, слово владельца 15.12)
//   [строка + СЛУШАТЬ] × N            — голоса; строка = выбрать, кнопка = прослушать
//   [заглушка]                        — пока список грузится или пуст, вместо строк
//   [◀] [N–M из K] [▶]                — листание, если голосов больше страницы
//   [ПРИМЕНИТЬ] [СТОП] [ЗАКРЫТЬ]      — панель кнопок
//   [подвал]                          — прослушивание / ошибка / подсказка
//
// Всё состояние живёт в `state/tts_picker_state.ts` (чистый редьюсер);
// здесь только отрисовка и геометрия — как status_hud поверх status_cells.
//
// Размеры (issue #5827). Меню открывается над пультом «ГОЛОС» и ужимается так, чтобы полная страница кончалась
// не выше удобного предела взгляда (`consoleMenuPlacement`). С восемью строками на странице оно ужималось в 0,44
// раза: строка — 59 dmm, кнопки — 50 dmm, текст — 14–21 dmm при норме 64 и 20 (#5550). Теперь строк на странице
// пять (`PAGE_SIZE`), и после ужатия каждая цель луча не ниже 64 dmm, каждый кегль не мельче 20 dmm — это держит
// тест раскладки (`ttsMenuMetrics`). Слова меню — по-русски, как на остальном мостике.

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import {
  type VoiceAgent,
  APPLY_TARGET_ID,
  CLOSE_TARGET_ID,
  NEXT_PAGE_TARGET_ID,
  PAGE_SIZE,
  PREV_PAGE_TARGET_ID,
  STOP_TARGET_ID,
  agentTargetId,
  canApply,
  canStopPreview,
  previewTargetId,
  selectTargetId,
  ttsAgentViews,
  ttsEmptyText,
  ttsFooterText,
  ttsHeaderText,
  ttsPageInfo,
  ttsPageRangeText,
  ttsRowViews,
  type TtsPageInfo,
  type TtsPickerState
} from "../state/tts_picker_state";

/** Ширина всего меню в метрах до ужатия (над пультом оно меньше, см. `consoleMenuPlacement`). */
const MENU_W = 1.3;
const ROW_H = 0.16;
const ROW_GAP = 0.02;
/** Доля ширины строки, отданная кнопке «СЛУШАТЬ»: слово должно входить в неё несплющенным. */
const PREVIEW_FRAC = 0.3;
/** Высота заголовка; он же — строка переключателя «ЛИЧНОСТЬ | ТАРС» (цели луча), поэтому как у кнопок. */
const HEADER_H = 0.15;
const FOOTER_H = 0.12;
const BUTTON_H = 0.15;
/** Сколько строк рисуем максимум — страница списка (`PAGE_SIZE`): больше — и меню пришлось бы ужимать мельче нормы. */
export const MAX_VISIBLE_ROWS = PAGE_SIZE;
/** Высота строки листания (◀ / счётчик / ▶): стрелки — цели луча, как кнопки. */
const PAGER_H = 0.15;
/**
 * Полная высота меню, м: заголовок, все строки, листание, кнопки и подвал.
 * По ней меню ужимают, когда открывают над пультом (console_layout.ts).
 */
export const TTS_MENU_HEIGHT_M =
  HEADER_H + ROW_GAP + MAX_VISIBLE_ROWS * (ROW_H + ROW_GAP) + (PAGER_H + ROW_GAP) + (BUTTON_H + ROW_GAP) + FOOTER_H;
/** Доля ширины под каждую стрелку листания. */
const PAGER_ARROW_FRAC = 0.2;

/**
 * Плотность текстур плашек: пикселей на метр меню до ужатия. Пиксели квадратные — раньше у каждой плашки была
 * своя пропорция, и подпись кнопки прослушивания выходила сплющенной до 62 % ширины.
 */
export const TTS_MENU_PX_PER_M = 600;

/**
 * Кегли меню, метры до ужатия. Над пультом (ужатие ≈ 0,58, до верхней кромки ≈ 1,27 м) самый мелкий — 22 dmm.
 * Мельче 0,045 м делать нельзя: выйдет меньше 20 dmm (тест раскладки).
 */
export const TTS_MENU_TEXT_M = {
  /** Заголовок, имя голоса, стрелки листания. */
  title: 0.058,
  /** Подписи кнопок. */
  button: 0.053,
  /** Вторая строка голоса, отметка «СЕЙЧАС», «СЛУШАТЬ», счётчик страниц, подвал, заглушка. */
  body: 0.049
} as const;

function px(metres: number): number {
  return Math.round(metres * TTS_MENU_PX_PER_M);
}

function font(sizeM: number, bold = true): string {
  return `${bold ? "bold " : ""}${px(sizeM)}px monospace`;
}

/** Поля текста на плашке, пиксели текстуры: слева и справа. */
const TEXT_PAD_LEFT_PX = px(0.04);
const TEXT_PAD_RIGHT_PX = px(0.02);
/** Зазор между подписью строки голоса и отметкой «СЕЙЧАС», пиксели текстуры. */
const BADGE_GAP_PX = px(0.02);

/**
 * Цели луча и кегли меню в метрах до ужатия — для теста норм (#5550: цель от 64 dmm, текст от 20 dmm).
 * Числа те же, по которым меню рисуется.
 */
export function ttsMenuMetrics(): {
  targets: Record<"row" | "preview" | "pagerArrow" | "button" | "agent", { widthM: number; heightM: number }>;
  textM: Record<keyof typeof TTS_MENU_TEXT_M, number>;
} {
  return {
    targets: {
      row: { widthM: MENU_W * (1 - PREVIEW_FRAC), heightM: ROW_H },
      preview: { widthM: MENU_W * PREVIEW_FRAC - ROW_GAP, heightM: ROW_H },
      pagerArrow: { widthM: MENU_W * PAGER_ARROW_FRAC, heightM: PAGER_H },
      button: { widthM: (MENU_W - 2 * ROW_GAP) / 3, heightM: BUTTON_H },
      agent: { widthM: (MENU_W - ROW_GAP) / 2, heightM: HEADER_H }
    },
    // Кегль на текстуре — целое число пикселей: в метры переводим то, что нарисовано на самом деле.
    textM: {
      title: px(TTS_MENU_TEXT_M.title) / TTS_MENU_PX_PER_M,
      button: px(TTS_MENU_TEXT_M.button) / TTS_MENU_PX_PER_M,
      body: px(TTS_MENU_TEXT_M.body) / TTS_MENU_PX_PER_M
    }
  };
}

const COLOR_BG = "rgba(10, 13, 17, 0.88)";
const COLOR_BG_ACTIVE = "rgba(46, 194, 126, 0.85)";
const COLOR_BG_SELECTED = "rgba(46, 194, 126, 0.30)";
const COLOR_BG_DISABLED = "rgba(10, 13, 17, 0.55)";
const COLOR_ACCENT = "#2ec27e";
const COLOR_TEXT = "#d6dde5";
const COLOR_TEXT_DIM = "#8b949e";
const COLOR_TEXT_INVERT = "#0a0d11";
const COLOR_WARN = "#e5a50a";
const COLOR_BAD = "#e01b24";

// Слова меню (issue #5827) — по-русски, как на остальном мостике. Тексты заголовка и подвала — в
// `state/tts_picker_state.ts` (`ttsHeaderText`, `ttsFooterText`).
export const PREVIEW_LABEL = "▶ СЛУШАТЬ";
export const PREVIEW_PLAYING_LABEL = "▮ ИГРАЕТ";
export const APPLY_LABEL = "ПРИМЕНИТЬ";
export const STOP_LABEL = "СТОП";
export const CLOSE_LABEL = "ЗАКРЫТЬ";
/** Отметка на строке голоса, которым робот говорит сейчас. */
export const CURRENT_VOICE_BADGE = "СЕЙЧАС";
export const LOADING_VOICES_TEXT = "загружаю голоса…";

export interface TtsPickerMenuHandle {
  readonly object: THREE.Group;
  /** Цели для PointerSystem: только те, что сейчас видимы и активны. */
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Перерисовать под новое состояние (вызывать на каждое изменение стора). */
  render(state: TtsPickerState): void;
  /** Показать меню рядом с точкой (та же поза, что у stream_menu). */
  show(position: THREE.Vector3, facingAngleY: number): void;
  /**
   * Показать меню над пультом: середина его нижней кромки стоит в `bottom`,
   * меню ужато в `scale` раз и растёт вверх (см. `consoleMenuPlacement`).
   * Список стал длиннее или короче — низ остаётся на месте.
   */
  showAbove(bottom: THREE.Vector3, facingAngleY: number, scale: number): void;
  hide(): void;
  isVisible(): boolean;
  dispose(): void;
}

interface Tile {
  mesh: THREE.Mesh;
  canvas: HTMLCanvasElement;
  ctx: CanvasRenderingContext2D;
  texture: THREE.CanvasTexture;
  width: number;
  height: number;
  /** Что на плашке нарисовано сейчас; `null` — ещё ничего. Та же картинка заново не рисуется и не заливается. */
  shown: string | null;
}

function createTile(widthM: number, heightM: number): Tile {
  const texW = px(widthM);
  const texH = px(heightM);
  const canvas = document.createElement("canvas");
  canvas.width = texW;
  canvas.height = texH;
  const ctx = canvas.getContext("2d");
  if (!ctx) throw new Error("tts_picker_menu: failed to acquire 2D context");
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "voice-menu";
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(widthM, heightM),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthTest: false })
  );
  // Тот же renderOrder, что у stream_menu: меню поверх видео-панелей.
  mesh.renderOrder = 20;
  return { mesh, canvas, ctx, texture, width: texW, height: texH, shown: null };
}

/**
 * Нарисовать плашку, если её содержимое изменилось. `content` — всё, от чего зависит картинка.
 *
 * Раньше каждая перерисовка меню красила и заливала на GPU все плашки разом, хотя менялась одна: за прослушивание
 * голоса (подвал обновляется с каждой порцией звука) это десятки лишних заливок по 2–3 МБ (issue #5539).
 */
function paint(tile: Tile, content: string, draw: () => void): void {
  if (tile.shown === content) return;
  tile.shown = content;
  draw();
  markTextureDirty(tile.texture);
}

function fillPlate(tile: Tile, bg: string, accent: string | null): void {
  const { ctx, width, height } = tile;
  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, width, height);
  if (accent) {
    ctx.fillStyle = accent;
    ctx.fillRect(0, 0, 8, height);
  }
}

function drawText(
  tile: Tile,
  text: string,
  opts: { color: string; font: string; x?: number; y?: number; align?: CanvasTextAlign; maxWidth?: number }
): void {
  const { ctx, width, height } = tile;
  ctx.fillStyle = opts.color;
  ctx.font = opts.font;
  ctx.textBaseline = "middle";
  ctx.textAlign = opts.align ?? "left";
  const x = opts.x ?? TEXT_PAD_LEFT_PX;
  const y = opts.y ?? height / 2;
  // Строка длиннее места ужимается по ширине (четвёртый аргумент), а не обрезается.
  ctx.fillText(text, opts.align === "center" ? width / 2 : x, y, opts.maxWidth ?? width - TEXT_PAD_LEFT_PX - TEXT_PAD_RIGHT_PX);
}

/**
 * Отметка «СЕЙЧАС» справа на строке подписи голоса; возвращает её ширину, пиксели текстуры.
 *
 * Подпись строки ужимается до отметки: раньше она шла на всю ширину плашки, и на консоли площадки 16.12
 * «standard/friendly» и «СЕЙЧАС» наезжали друг на друга.
 */
function drawCurrentBadge(tile: Tile, y: number): number {
  drawText(tile, CURRENT_VOICE_BADGE, {
    color: COLOR_TEXT_INVERT,
    font: font(TTS_MENU_TEXT_M.body),
    align: "right",
    x: tile.width - TEXT_PAD_RIGHT_PX,
    y
  });
  return tile.ctx.measureText(CURRENT_VOICE_BADGE).width;
}

export function createTtsPickerMenu(): TtsPickerMenuHandle {
  const group = new THREE.Group();
  group.visible = false;
  group.renderOrder = 20;

  const rowW = MENU_W * (1 - PREVIEW_FRAC);
  const previewW = MENU_W * PREVIEW_FRAC - ROW_GAP;
  const buttonW = (MENU_W - 2 * ROW_GAP) / 3;
  const agentW = (MENU_W - ROW_GAP) / 2;

  const header = createTile(MENU_W, HEADER_H);
  const agentTiles: Record<VoiceAgent, Tile> = {
    personality: createTile(agentW, HEADER_H),
    operator: createTile(agentW, HEADER_H)
  };
  const placeholder = createTile(MENU_W, ROW_H);
  const footer = createTile(MENU_W, FOOTER_H);
  const pagerPrev = createTile(MENU_W * PAGER_ARROW_FRAC, PAGER_H);
  const pagerNext = createTile(MENU_W * PAGER_ARROW_FRAC, PAGER_H);
  const pagerLabel = createTile(MENU_W * (1 - 2 * PAGER_ARROW_FRAC) - 2 * ROW_GAP, PAGER_H);
  const applyBtn = createTile(buttonW, BUTTON_H);
  const stopBtn = createTile(buttonW, BUTTON_H);
  const closeBtn = createTile(buttonW, BUTTON_H);

  const rowTiles: Tile[] = [];
  const previewTiles: Tile[] = [];
  for (let i = 0; i < MAX_VISIBLE_ROWS; i++) {
    rowTiles.push(createTile(rowW, ROW_H));
    previewTiles.push(createTile(previewW, ROW_H));
  }

  const allTiles = [
    header,
    agentTiles.personality,
    agentTiles.operator,
    placeholder,
    footer,
    pagerPrev,
    pagerNext,
    pagerLabel,
    applyBtn,
    stopBtn,
    closeBtn,
    ...rowTiles,
    ...previewTiles
  ];
  for (const t of allTiles) group.add(t.mesh);

  // Текущий снимок состояния — targets() отдаёт только активные цели.
  let visibleRows: ReturnType<typeof ttsRowViews> = [];
  let applyEnabled = false;
  let stopEnabled = false;
  let pagerVisible = false;
  let prevEnabled = false;
  let nextEnabled = false;
  /** Переключатель «ЛИЧНОСТЬ | ТАРС» виден и нажимается (робот различает голоса, голос не применяется). */
  let agentsShown = false;
  let agentsEnabled = false;

  /** Высота меню при текущем числе строк, м (без масштаба группы). */
  let contentHeight = TTS_MENU_HEIGHT_M;
  /** Привязка «над пультом»: где стоит нижняя кромка и во сколько раз меню ужато. */
  let anchor: { bottom: THREE.Vector3; scale: number } | null = null;

  /** Поставить меню так, чтобы его нижняя кромка стояла в точке привязки. */
  function applyAnchor(): void {
    if (!anchor) return;
    // Начало координат меню — центр заголовка, на HEADER_H/2 ниже верхней кромки.
    group.position.set(
      anchor.bottom.x,
      anchor.bottom.y + (contentHeight - HEADER_H / 2) * anchor.scale,
      anchor.bottom.z
    );
    group.scale.setScalar(anchor.scale);
  }

  /** Раскладка: header сверху, строки вниз, листание, кнопки и footer. */
  function layout(rowCount: number, showPager: boolean): void {
    let y = 0;
    header.mesh.position.set(0, y, 0);
    header.mesh.visible = !agentsShown;
    agentTiles.personality.mesh.visible = agentsShown;
    agentTiles.operator.mesh.visible = agentsShown;
    agentTiles.personality.mesh.position.set(-(agentW + ROW_GAP) / 2, y, 0);
    agentTiles.operator.mesh.position.set((agentW + ROW_GAP) / 2, y, 0);
    y -= HEADER_H / 2 + ROW_GAP;

    if (rowCount === 0) {
      // loading / empty — одна плашка-заглушка вместо строк.
      placeholder.mesh.visible = true;
      placeholder.mesh.position.set(0, y - ROW_H / 2, 0);
      y -= ROW_H + ROW_GAP;
    } else {
      placeholder.mesh.visible = false;
    }

    for (let i = 0; i < MAX_VISIBLE_ROWS; i++) {
      const shown = i < rowCount;
      rowTiles[i].mesh.visible = shown;
      previewTiles[i].mesh.visible = shown;
      if (!shown) continue;
      const rowY = y - ROW_H / 2;
      // Строка слева, кнопка «СЛУШАТЬ» справа — обе на одной высоте.
      rowTiles[i].mesh.position.set(-(MENU_W - rowW) / 2, rowY, 0);
      previewTiles[i].mesh.position.set((MENU_W - previewW) / 2, rowY, 0);
      y -= ROW_H + ROW_GAP;
    }

    // Строка листания — сразу под списком: она относится к нему, а не к
    // кнопкам применения.
    pagerPrev.mesh.visible = showPager;
    pagerNext.mesh.visible = showPager;
    pagerLabel.mesh.visible = showPager;
    if (showPager) {
      const pagerY = y - PAGER_H / 2;
      const arrowW = MENU_W * PAGER_ARROW_FRAC;
      pagerPrev.mesh.position.set(-(MENU_W - arrowW) / 2, pagerY, 0);
      pagerNext.mesh.position.set((MENU_W - arrowW) / 2, pagerY, 0);
      pagerLabel.mesh.position.set(0, pagerY, 0);
      y -= PAGER_H + ROW_GAP;
    }

    const btnY = y - BUTTON_H / 2;
    applyBtn.mesh.position.set(-(buttonW + ROW_GAP), btnY, 0);
    stopBtn.mesh.position.set(0, btnY, 0);
    closeBtn.mesh.position.set(buttonW + ROW_GAP, btnY, 0);
    y -= BUTTON_H + ROW_GAP;

    footer.mesh.position.set(0, y - FOOTER_H / 2, 0);
    contentHeight = HEADER_H / 2 - (y - FOOTER_H);
    applyAnchor();
  }

  function drawHeader(state: TtsPickerState): void {
    const text = ttsHeaderText(state);
    const applying = state.applyingVoiceId !== null;
    paint(header, JSON.stringify([text, applying]), () => {
      fillPlate(header, COLOR_BG, COLOR_ACCENT);
      drawText(header, text, { color: applying ? COLOR_WARN : COLOR_TEXT, font: font(TTS_MENU_TEXT_M.title) });
    });
  }

  /** Переключатель «ЛИЧНОСТЬ | ТАРС»: выбранный агент — залит, как голос, которым робот говорит сейчас. */
  function drawAgents(state: TtsPickerState, locked: boolean): void {
    for (const view of ttsAgentViews(state)) {
      const tile = agentTiles[view.agent];
      paint(tile, JSON.stringify([view.text, view.active, locked]), () => {
        fillPlate(tile, view.active ? COLOR_BG_ACTIVE : locked ? COLOR_BG_DISABLED : COLOR_BG, view.active ? null : COLOR_ACCENT);
        drawText(tile, view.text, {
          color: view.active ? COLOR_TEXT_INVERT : locked ? COLOR_TEXT_DIM : COLOR_TEXT,
          font: font(TTS_MENU_TEXT_M.body)
        });
      });
    }
  }

  function drawPlaceholder(state: TtsPickerState): void {
    // Пустой список — честный текст: голоса не выдумываем, и «робот не прислал список» не выдаём за «провайдер
    // не отдаёт» (issue #5831). Загрузка — надпись, не анимация: перерисовка текстуры на каждый кадр стоит
    // дороже, чем польза.
    const empty = state.phase === "empty";
    const text = empty ? ttsEmptyText(state) : LOADING_VOICES_TEXT;
    paint(placeholder, JSON.stringify([text, empty]), () => {
      fillPlate(placeholder, COLOR_BG, COLOR_TEXT_DIM);
      drawText(placeholder, text, { color: empty ? COLOR_WARN : COLOR_TEXT_DIM, font: font(TTS_MENU_TEXT_M.body) });
    });
  }

  function drawRow(tile: Tile, row: ReturnType<typeof ttsRowViews>[number], locked: boolean): void {
    paint(tile, JSON.stringify([row.title, row.subtitle, row.current, row.selected, locked]), () => {
      const bg = row.current ? COLOR_BG_ACTIVE : row.selected ? COLOR_BG_SELECTED : locked ? COLOR_BG_DISABLED : COLOR_BG;
      fillPlate(tile, bg, row.current ? COLOR_TEXT_INVERT : COLOR_ACCENT);
      const titleColor = row.current ? COLOR_TEXT_INVERT : COLOR_TEXT;
      const subColor = row.current ? COLOR_TEXT_INVERT : COLOR_TEXT_DIM;
      drawText(tile, row.title, { color: titleColor, font: font(TTS_MENU_TEXT_M.title), y: tile.height * 0.36 });
      const subtitleY = tile.height * 0.72;
      // Этим голосом робот говорит сейчас: отметка справа, подпись — до неё.
      const badgeWidth = row.current ? drawCurrentBadge(tile, subtitleY) + BADGE_GAP_PX : 0;
      if (row.subtitle) {
        drawText(tile, row.subtitle, {
          color: subColor,
          font: font(TTS_MENU_TEXT_M.body, false),
          y: subtitleY,
          maxWidth: tile.width - TEXT_PAD_LEFT_PX - TEXT_PAD_RIGHT_PX - badgeWidth
        });
      }
    });
  }

  function drawPreviewButton(tile: Tile, previewing: boolean, locked: boolean): void {
    paint(tile, JSON.stringify([previewing, locked]), () => {
      fillPlate(tile, previewing ? COLOR_BG_ACTIVE : locked ? COLOR_BG_DISABLED : COLOR_BG, null);
      drawText(tile, previewing ? PREVIEW_PLAYING_LABEL : PREVIEW_LABEL, {
        color: previewing ? COLOR_TEXT_INVERT : locked ? COLOR_TEXT_DIM : COLOR_ACCENT,
        font: font(TTS_MENU_TEXT_M.body),
        align: "center"
      });
    });
  }

  function drawButton(tile: Tile, label: string, enabled: boolean, hot = false): void {
    paint(tile, JSON.stringify([label, enabled, hot]), () => {
      fillPlate(tile, hot ? COLOR_BG_ACTIVE : enabled ? COLOR_BG : COLOR_BG_DISABLED, null);
      drawText(tile, label, {
        color: hot ? COLOR_TEXT_INVERT : enabled ? COLOR_ACCENT : COLOR_TEXT_DIM,
        font: font(TTS_MENU_TEXT_M.button),
        align: "center"
      });
    });
  }

  /**
   * Строка листания. Рисуется только когда голосов больше страницы —
   * бесполезные стрелки на списке из трёх голосов только ловили бы луч.
   */
  function drawPager(info: TtsPageInfo, locked: boolean): void {
    const arrow = (tile: Tile, label: string, enabled: boolean) => {
      paint(tile, JSON.stringify([label, enabled]), () => {
        fillPlate(tile, enabled ? COLOR_BG : COLOR_BG_DISABLED, null);
        drawText(tile, label, {
          color: enabled ? COLOR_ACCENT : COLOR_TEXT_DIM,
          font: font(TTS_MENU_TEXT_M.title),
          align: "center"
        });
      });
    };
    arrow(pagerPrev, "◀", info.hasPrev && !locked);
    arrow(pagerNext, "▶", info.hasNext && !locked);
    const label = ttsPageRangeText(info);
    paint(pagerLabel, label, () => {
      fillPlate(pagerLabel, COLOR_BG, null);
      drawText(pagerLabel, label, { color: COLOR_TEXT_DIM, font: font(TTS_MENU_TEXT_M.body), align: "center" });
    });
  }

  function drawFooter(state: TtsPickerState): void {
    const { text, level } = ttsFooterText(state);
    paint(footer, JSON.stringify([text, level]), () => {
      fillPlate(footer, COLOR_BG, level === "bad" ? COLOR_BAD : level === "warn" ? COLOR_WARN : COLOR_ACCENT);
      drawText(footer, text, {
        color: level === "bad" ? COLOR_BAD : level === "warn" ? COLOR_WARN : COLOR_TEXT_DIM,
        font: font(TTS_MENU_TEXT_M.body, false)
      });
    });
  }

  function render(state: TtsPickerState): void {
    const rows = ttsRowViews(state).slice(0, MAX_VISIBLE_ROWS);
    visibleRows = rows;
    // Пока голос применяется, меню заперто: строки и «СЛУШАТЬ» гасим, чтобы оператор не отправил вторую
    // команду до ответа сервера.
    const locked = state.applyingVoiceId !== null;
    applyEnabled = canApply(state);
    stopEnabled = canStopPreview(state);

    const pageInfo = ttsPageInfo(state);
    pagerVisible = state.phase === "ready" && pageInfo.pages > 1;
    prevEnabled = pagerVisible && pageInfo.hasPrev && !locked;
    nextEnabled = pagerVisible && pageInfo.hasNext && !locked;
    agentsShown = state.agentsSupported;
    agentsEnabled = agentsShown && state.phase !== "closed" && !locked;

    layout(rows.length, pagerVisible);
    if (pagerVisible) drawPager(pageInfo, locked);
    if (agentsShown) drawAgents(state, locked);
    else drawHeader(state);
    if (rows.length === 0) drawPlaceholder(state);
    for (let i = 0; i < rows.length; i++) {
      drawRow(rowTiles[i], rows[i], locked);
      drawPreviewButton(previewTiles[i], rows[i].previewing, locked);
    }
    drawButton(applyBtn, APPLY_LABEL, applyEnabled);
    drawButton(stopBtn, STOP_LABEL, stopEnabled, stopEnabled);
    drawButton(closeBtn, CLOSE_LABEL, true);
    drawFooter(state);
  }

  function targets(): Array<{ id: string; object: THREE.Object3D }> {
    const out: Array<{ id: string; object: THREE.Object3D }> = [];
    if (!group.visible) return out;
    if (agentsEnabled) {
      out.push({ id: agentTargetId("personality"), object: agentTiles.personality.mesh });
      out.push({ id: agentTargetId("operator"), object: agentTiles.operator.mesh });
    }
    for (let i = 0; i < visibleRows.length; i++) {
      out.push({ id: selectTargetId(visibleRows[i].voiceId), object: rowTiles[i].mesh });
      out.push({ id: previewTargetId(visibleRows[i].voiceId), object: previewTiles[i].mesh });
    }
    // «ПРИМЕНИТЬ» и «СТОП» регистрируем только когда они реально что-то делают:
    // мёртвая кнопка, которая ловит луч, — обман оператора.
    // Стрелки регистрируем только пока они реально листают: мёртвая
    // стрелка, ловящая луч, — тот же обман.
    if (prevEnabled) out.push({ id: PREV_PAGE_TARGET_ID, object: pagerPrev.mesh });
    if (nextEnabled) out.push({ id: NEXT_PAGE_TARGET_ID, object: pagerNext.mesh });
    if (applyEnabled) out.push({ id: APPLY_TARGET_ID, object: applyBtn.mesh });
    if (stopEnabled) out.push({ id: STOP_TARGET_ID, object: stopBtn.mesh });
    out.push({ id: CLOSE_TARGET_ID, object: closeBtn.mesh });
    return out;
  }

  return {
    object: group,
    targets,
    render,
    show(position: THREE.Vector3, facingAngleY: number): void {
      // Меню встаёт над точкой привязки и повёрнуто так же, как панель —
      // ровно как stream_menu.show (тот же слой глубины).
      anchor = null;
      group.position.set(position.x, position.y + 0.5, position.z);
      group.rotation.y = facingAngleY;
      group.scale.setScalar(1);
      group.visible = true;
    },
    showAbove(bottom: THREE.Vector3, facingAngleY: number, scale: number): void {
      anchor = { bottom: bottom.clone(), scale };
      applyAnchor();
      group.rotation.y = facingAngleY;
      group.visible = true;
    },
    hide(): void {
      group.visible = false;
    },
    isVisible(): boolean {
      return group.visible;
    },
    dispose(): void {
      for (const t of allTiles) {
        t.mesh.geometry.dispose();
        (t.mesh.material as THREE.Material).dispose();
        t.texture.dispose();
      }
    }
  };
}
