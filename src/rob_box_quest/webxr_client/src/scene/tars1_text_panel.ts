// TARS 1 text panel — Captain Bridge (issue #2113, quest #2112).
//
// Side panel по бокам от FRONT CAM, лицом к оператору. На нём TARS показывает
// то, что говорит (speech-to-text echo / LLM response) — параллельно TTS,
// идущему в /avatar/tts/audio. Источник — топик `/tars1/text`, на который
// зеркалит tts_node при приходе `/avatar/tts/request` (mirror-only, чтобы
// не было «TARS говорит одно, экран показывает другое»).
//
// Архитектура — слои (issue #5539). Раньше вся панель была одним canvas
// 1280×720, и любая мелочь — мигание курсора, «дыхание» персонажа, один
// напечатанный символ — перерисовывала и заливала на GPU все 3,7 МБ:
// 4 раза в секунду в покое и в каждом кадре, пока шла печать реплики.
// Теперь меняется только то, что изменилось:
//   основа    — canvas 1280×720: рамка, заголовок, «служебное» и «контекст».
//               Перерисовывается, когда сменились строки справа.
//   персонаж  — четыре прямоугольника-меша; поза и яркость — геометрией,
//               без текстур.
//   подпись   — узкая текстура под персонажем (ЖДЁТ / ДУМАЕТ / …).
//   консоль   — по одной узкой текстуре на видимую строку; печать реплики
//               трогает одну строку.
//   курсор    — меш; мигает видимостью.
// Слои — дочерние меши основы: позу и масштаб панели задаёт вызывающий код
// у `mesh`, слои едут вместе с ним.
//
// API (минимальный, под wire):
//   append(text: string)        — дописать текст (стрим: чанки могут быть
//                                  дробными; склеиваем в линии по \n)
//   clear()                      — стереть
//   setStreaming(true|false)    — визуальный индикатор «TARS ещё говорит»
//
// Компонент чист от Three.js-DOM-логики высокого уровня: он не знает про
// WSS, топики, ROS — это ответственность main.ts (та же модель, что у
// остальных UI-панелей, см. captain_bridge.ts). Здесь — только геометрия,
// canvas-рендер и базовые стили.

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { tarsActivityView, type TarsActivity } from "../state/tars_activity";
import { TARS_SEGMENTS, tarsFigurePose } from "../state/tars_figure";
import {
  CONSOLE_STYLES,
  ConsoleBuffer,
  plainReplyText,
  type ConsoleLineKind
} from "../state/tars_console_lines";
import {
  INFO_DASH,
  INFO_LABEL_SAMPLE,
  buildInfoRows,
  fitToWidth,
  computeTars1Layout,
  type InfoRow,
  type Rect,
  type Tars1Info
} from "../state/tars1_layout";

/** Слои лежат на волос перед основой, м: без борьбы за глубину. */
const LAYER_Z = 0.002;
/** Запас над текстом строки консоли, px: свечение букв не режется краем. */
const ROW_TOP_PAD = 3;
/** Строки консоли перерисовываются не чаще, мс (25 раз в секунду). */
const ROWS_MIN_REDRAW_MS = 40;

export interface Tars1TextPanelOptions {
  /** Ширина canvas в пикселях (default 1280 — 16:9 как у основного экрана). */
  canvasWidth?: number;
  /** Высота canvas в пикселях (default 720 — 16:9). */
  canvasHeight?: number;
  /** Сколько последних строк хранить в кольцевом буфере (default 32). */
  maxLines?: number;
  /** Размер шрифта в пикселях (default 22). */
  fontSize?: number;
  /**
   * Скорость «печати» новых реплик, символов/с. 0 (default) — без эффекта,
   * append применяется сразу (так работают юнит-тесты). Мост включает ~90.
   */
  typewriterCps?: number;
}

/**
 * Handle для интеграции со сценой. `mesh` добавляется в THREE.Scene,
 * `dispose()` снимает ресурсы при tear-down.
 */
export interface Tars1TextPanelHandle {
  readonly mesh: THREE.Mesh;
  append(text: string): void;
  /**
   * Целая строка консоли с видом (#3253 Ш4): `operator` (фраза оператора,
   * `you> `, циан), `event` (короткое событие) или `reply` (полный текст
   * ответа ТАРС, многострочный, #3296). Появляется сразу, без
   * typewriter; недопечатанный хвост реплики ТАРС дописывается мгновенно,
   * чтобы порядок строк не перепутался. kind="tars" == append(text).
   */
  appendLine(kind: ConsoleLineKind, text: string): void;
  clear(): void;
  setStreaming(streaming: boolean): void;
  /** Состояние ТАРС для строки статуса на консоли (СЛУШАЕТ/ДУМАЕТ/ГОВОРИТ). */
  setActivity(activity: TarsActivity): void;
  /**
   * Служебная информация для правой колонки рамки (связь, права, режим, микрофон, …).
   * Незаданные/пустые поля рисуются прочерком «—». Перерисовка — по общему
   * бюджету tick(), не на каждый вызов.
   */
  setInfo(info: Tars1Info): void;
  /**
   * Шаг анимации (печать, курсор, персонаж). Зовётся каждый кадр. Персонаж
   * и курсор двигаются без заливок текстур; строка консоли перерисовывается
   * только когда в ней сменился текст, основа — когда сменились строки
   * «служебное» / «контекст» (issue #5539).
   */
  tick(nowMs: number): void;
  getStats(): { lineCount: number; streaming: boolean; pending: number };
  dispose(): void;
}

/**
 * Создаёт панель TARS 1 — текстовое полотно с прокруткой.
 *
 * Корень компонента — `THREE.Mesh` (Plane + MeshBasicMaterial с map=canvas).
 * Mesh лежит на нулевой позиции; перенос в сцену делает вызывающий код
 * (см. captain_bridge.ts: `scene.add(tars1Panel.mesh)`).
 */
export function createTars1TextPanel(
  opts: Tars1TextPanelOptions = {}
): Tars1TextPanelHandle {
  const canvasWidth = opts.canvasWidth ?? 1280;
  const canvasHeight = opts.canvasHeight ?? 720;
  const maxLines = opts.maxLines ?? 32;
  const fontSize = opts.fontSize ?? 22;
  const typewriterCps = opts.typewriterCps ?? 0;

  const canvas = document.createElement("canvas");
  canvas.width = canvasWidth;
  canvas.height = canvasHeight;
  const ctx = canvas.getContext("2d");
  if (!ctx) {
    throw new Error("Tars1TextPanel: failed to acquire 2D context");
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;

  // Соотношение сторон canvas и плоскости — 16:9 (ADR-0074 §4.0, вариант E:
  // все три экрана Captain Bridge должны быть одного aspect ratio, как
  // основной 4.8 × 2.7). Геометрия — ЕДИНИЧНЫЙ план (1×1): фактический
  // размер в метрах задаётся снаружи через mesh.scale.set(width, height, 1)
  // (см. captain_bridge.ts: TARS_PANEL_SIZE). ВАЖНО: если тут поставить
  // не-единичный размер (было 1.6×0.9 до bugfix #2142-B), итоговый мировой
  // размер меша станет geometry-size × scale, а не scale — двойное
  // масштабирование. Ровно это раздувало панель до 4.8×1.52 м вместо
  // заявленных 3.0×1.69 м и гнало её в главный экран (issue #2142-B,
  // раскопано nightly-review-fix: bug существовал с самого fa5854fd, стал
  // заметнее после ресайза W=1.6→3.0 в e17e5bca). Aspect ratio 16:9 теперь
  // держит сам TARS_PANEL_SIZE (width, width*9/16) в captain_bridge.ts —
  // геометрии он не касается.
  const geometry = new THREE.PlaneGeometry(1, 1);
  const material = new THREE.MeshBasicMaterial({
    map: texture,
    side: THREE.DoubleSide,
    toneMapped: false
  });
  const mesh = new THREE.Mesh(geometry, material);

  // Кольцевой буфер строк. Никогда не пустой — минимум одна пустая строка,
  // чтобы setStreaming индикатор рисовался корректно даже до первого
  // append.
  const buffer = new ConsoleBuffer(maxLines);
  let streaming = false;

  // Хакерская палитра: зелёный/циановый фосфор на почти чёрном.
  const BG = "#020a07";
  const FG = "#39ff88";
  const FG_DIM = "#1f9c55";
  const CYAN = "#33e0ff";

  const layout = computeTars1Layout(canvasWidth, canvasHeight);
  let info: Tars1Info = {};
  let infoKey = "{}";
  /** Какие строки справа сейчас нарисованы в основе. */
  let drawnInfoKey = "";
  let activity: TarsActivity = "idle";
  let lastNowMs = 0;
  let lastTickMs = 0;
  // Хвост печати: символы, ещё не «выведенные» на консоль.
  let pending = "";

  // ── Слои ────────────────────────────────────────────────────────────
  //
  // Прямоугольник canvas (px) → дочерний меш основы. Основа — единичный
  // план: x и y от −0.5 до 0.5; z — метры (у основы scale.z = 1).
  function placeLayer(object: THREE.Object3D, rect: Rect, z: number): void {
    object.position.set(
      (rect.x + rect.w / 2) / canvasWidth - 0.5,
      0.5 - (rect.y + rect.h / 2) / canvasHeight,
      z
    );
    object.scale.set(rect.w / canvasWidth, rect.h / canvasHeight, 1);
  }

  /** Сканлайны: тёмная полоса через 4 px, в фазе с основой. */
  function drawScanlines(c: CanvasRenderingContext2D, originY: number, w: number, h: number): void {
    c.fillStyle = "rgba(0,0,0,0.22)";
    const first = (((1 - originY) % 4) + 4) % 4;
    for (let y = first; y < h; y += 4) c.fillRect(0, y, w, 1);
  }

  const small = Math.round(fontSize * 0.7);
  const pad = layout.console.x;
  const lineHeight = Math.round(fontSize * 1.25);
  const consoleFont = `${fontSize}px monospace`;
  const unitPlane = new THREE.PlaneGeometry(1, 1);

  // Персонаж: четыре монолита. Геометрия позы — та же, что рисовалась в canvas.
  const L = layout.left;
  const labelFont = Math.round(small * 1.3);
  const labelH = labelFont + 10;
  const figH = Math.round((L.h - labelH - 6) * 0.8);
  const segW = Math.max(6, Math.round(Math.min(L.w / 9, figH / 4)));
  const segGap = Math.round(segW * 0.55);
  const figTotalW = TARS_SEGMENTS * segW + (TARS_SEGMENTS - 1) * segGap;
  const figX = L.x + Math.round((L.w - figTotalW) / 2);
  const figCy = L.y + Math.round((L.h - labelH - 6) / 2);
  const segmentMeshes: THREE.Mesh[] = [];
  for (let i = 0; i < TARS_SEGMENTS; i += 1) {
    const segment = new THREE.Mesh(unitPlane, new THREE.MeshBasicMaterial({ toneMapped: false }));
    segment.name = `tars1-segment-${i}`;
    segmentMeshes.push(segment);
    mesh.add(segment);
  }

  // Подпись состояния под персонажем.
  const badgeRect: Rect = { x: L.x, y: L.y + L.h - labelFont - 8, w: L.w, h: labelFont + 14 };
  const badgeCanvas = document.createElement("canvas");
  badgeCanvas.width = Math.max(1, badgeRect.w);
  badgeCanvas.height = Math.max(1, badgeRect.h);
  const badgeCtx = badgeCanvas.getContext("2d");
  const badgeTexture = new THREE.CanvasTexture(badgeCanvas);
  badgeTexture.minFilter = THREE.LinearFilter;
  badgeTexture.magFilter = THREE.LinearFilter;
  badgeTexture.colorSpace = THREE.SRGBColorSpace;
  const badgeMaterial = new THREE.MeshBasicMaterial({ map: badgeTexture, toneMapped: false });
  const badgeMesh = new THREE.Mesh(unitPlane, badgeMaterial);
  badgeMesh.name = "tars1-badge";
  placeLayer(badgeMesh, badgeRect, LAYER_Z);
  mesh.add(badgeMesh);
  let badgeKey = "";

  // Консоль: строка = узкая текстура. Полоса на ROW_TOP_PAD px выше текста,
  // чтобы свечение букв не обрезалось верхним краем.
  const cons = layout.console;
  const consoleStartY = cons.y + 4;
  const rowCapacity = Math.max(1, Math.floor((cons.y + cons.h - consoleStartY) / lineHeight));
  interface ConsoleRow {
    canvas: HTMLCanvasElement;
    ctx: CanvasRenderingContext2D | null;
    texture: THREE.CanvasTexture;
    mesh: THREE.Mesh;
    key: string;
    originY: number;
  }
  const consoleRows: ConsoleRow[] = [];
  for (let i = 0; i < rowCapacity; i += 1) {
    const rowCanvas = document.createElement("canvas");
    rowCanvas.width = canvasWidth;
    rowCanvas.height = lineHeight;
    const rowTexture = new THREE.CanvasTexture(rowCanvas);
    rowTexture.minFilter = THREE.LinearFilter;
    rowTexture.magFilter = THREE.LinearFilter;
    rowTexture.colorSpace = THREE.SRGBColorSpace;
    const rowMesh = new THREE.Mesh(unitPlane, new THREE.MeshBasicMaterial({ map: rowTexture, toneMapped: false }));
    const originY = consoleStartY + i * lineHeight - ROW_TOP_PAD;
    placeLayer(rowMesh, { x: 0, y: originY, w: canvasWidth, h: lineHeight }, LAYER_Z);
    rowMesh.name = `tars1-row-${i}`;
    rowMesh.visible = false;
    mesh.add(rowMesh);
    consoleRows.push({ canvas: rowCanvas, ctx: rowCanvas.getContext("2d"), texture: rowTexture, mesh: rowMesh, key: "", originY });
  }

  // Курсор — меш поверх строк; мигает видимостью, без заливок.
  const cursorMesh = new THREE.Mesh(unitPlane, new THREE.MeshBasicMaterial({ color: FG, toneMapped: false }));
  cursorMesh.name = "tars1-cursor";
  mesh.add(cursorMesh);
  const cursorW = Math.round(fontSize * 0.55);

  /** Что видно в консоли: хвост буфера, разбитый на строки экрана. */
  interface VisualRow {
    text: string;
    first: boolean;
    kind: ConsoleLineKind;
    prefixW: number;
  }
  let visibleRows: VisualRow[] = [];
  let lastRowsDrawMs = -Infinity;
  let rowsDirty = true;

  // ── Основа: рамка, заголовок, «служебное» и «контекст» ───────────────
  function renderBase(): void {
    const c = ctx!;
    c.fillStyle = BG;
    c.fillRect(0, 0, canvasWidth, canvasHeight);

    // ── Рамка `╭─ TARS ─╮` ────────────────────────────────────────────
    const f = layout.frame;
    const T = 2; // толщина линии, px
    const R = 16; // радиус скругления
    const titleFont = `bold ${Math.round(small * 1.15)}px monospace`;
    c.font = titleFont;
    c.textBaseline = "top";
    const title = " TARS ";
    const titleW = c.measureText(title).width;
    const titleX = f.x + R + 14;
    c.fillStyle = FG_DIM;
    c.globalAlpha = 0.75;
    // верхняя линия — с разрывом под заголовок
    c.fillRect(f.x + R, f.y, titleX - f.x - R, T);
    c.fillRect(titleX + titleW, f.y, f.x + f.w - R - titleX - titleW, T);
    c.fillRect(f.x + R, f.y + f.h - T, f.w - R * 2, T);
    c.fillRect(f.x, f.y + R, T, f.h - R * 2);
    c.fillRect(f.x + f.w - T, f.y + R, T, f.h - R * 2);
    drawCorner(c, f.x, f.y, R, T, 1, 1);
    drawCorner(c, f.x + f.w, f.y, R, T, -1, 1);
    drawCorner(c, f.x, f.y + f.h, R, T, 1, -1);
    drawCorner(c, f.x + f.w, f.y + f.h, R, T, -1, -1);
    // вертикальная линия между колонками
    c.fillRect(layout.dividerX, f.y + T, 1, f.h - T * 2);
    // горизонтальная линия между «служебное» и «контекст»
    c.fillRect(layout.right.x - 4, layout.rightDividerY, layout.right.w + 8, 1);
    c.globalAlpha = 1;
    c.fillStyle = CYAN;
    c.shadowColor = CYAN;
    c.shadowBlur = 6;
    c.fillText(title, titleX, f.y - Math.round(small * 0.6));
    c.shadowBlur = 0;

    // ── Правая колонка: служебное / контекст ────────────────────────
    const rows = buildInfoRows(info);
    const rowFont = Math.round(small * 1.05);
    const rowH = rowFont + 5;
    const drawBlock = (r: Rect, head: string, items: InfoRow[]): void => {
      c.font = `bold ${rowFont}px monospace`;
      c.fillStyle = CYAN;
      c.fillText(head, r.x, r.y);
      c.font = `${rowFont}px monospace`;
      // Колонка значений начинается за самой длинной подписью — одна на оба блока.
      const labelW = c.measureText(INFO_LABEL_SAMPLE).width + 6;
      for (let i = 0; i < items.length; i += 1) {
        const y = r.y + (i + 1) * rowH + 2;
        if (y + rowFont > r.y + r.h + 2) break;
        c.fillStyle = FG_DIM;
        c.fillText(items[i].label, r.x, y);
        const dash = items[i].value === INFO_DASH;
        c.fillStyle = dash ? FG_DIM : FG;
        c.globalAlpha = dash ? 0.6 : 1;
        // Значение не шире колонки: длинный список слов вызова выходил за рамку экрана (issue #5837).
        const value = fitToWidth(items[i].value, r.w - labelW, (s) => c.measureText(s).width);
        c.fillText(value, r.x + labelW, y);
        c.globalAlpha = 1;
      }
    };
    drawBlock(layout.service, "СЛУЖЕБНОЕ", rows.service);
    drawBlock(layout.context, "КОНТЕКСТ", rows.context);

    drawScanlines(c, 0, canvasWidth, canvasHeight);
    drawnInfoKey = infoKey;
    markTextureDirty(texture);
  }

  // ── Персонаж и подпись: каждый кадр, без заливок (кроме смены подписи) ──
  function updateFigure(nowMs: number): void {
    const view = tarsActivityView(activity, nowMs);
    const pose = tarsFigurePose(activity, nowMs);
    for (let i = 0; i < segmentMeshes.length; i += 1) {
      const s = pose[i];
      const sh = Math.max(4, Math.round(figH * s.h));
      const sx = Math.round(figX + i * (segW + segGap) + s.dx * segW);
      const sy = Math.round(figCy - sh / 2 + s.dy * figH);
      placeLayer(segmentMeshes[i], { x: sx, y: sy, w: segW, h: sh }, LAYER_Z);
      // Яркость — цветом: на почти чёрном фоне это то же, что прозрачность,
      // но без смешивания.
      const material = segmentMeshes[i].material as THREE.MeshBasicMaterial;
      material.color.set(view.color).multiplyScalar(0.2 + 0.8 * s.glow);
    }
    // Пульс подписи — множителем цвета материала; текстура меняется только
    // вместе с текстом (ЖДЁТ → ДУМАЕТ, кадр спиннера).
    badgeMaterial.color.setScalar(view.pulse);
    const text = `${view.label}${view.glyph ? " " + view.glyph : ""}`;
    const key = `${text}|${view.color}`;
    if (key === badgeKey || !badgeCtx) return;
    badgeKey = key;
    const c = badgeCtx;
    c.fillStyle = BG;
    c.fillRect(0, 0, badgeCanvas.width, badgeCanvas.height);
    c.font = `bold ${labelFont}px monospace`;
    c.textBaseline = "top";
    const textW = c.measureText(text).width;
    c.fillStyle = view.color;
    c.shadowColor = view.color;
    c.shadowBlur = 8;
    c.fillText(text, Math.round((badgeCanvas.width - textW) / 2), 6);
    c.shadowBlur = 0;
    drawScanlines(c, badgeRect.y, badgeCanvas.width, badgeCanvas.height);
    markTextureDirty(badgeTexture);
  }

  // ── Консоль ─────────────────────────────────────────────────────────
  /** Буфер → строки экрана (перенос по ширине консоли), хвост по вместимости. */
  function layoutConsole(): void {
    const c = ctx!;
    c.font = consoleFont;
    const rows: VisualRow[] = [];
    for (const row of buffer.lines) {
      const style = CONSOLE_STYLES[row.kind];
      const prefixW = c.measureText(style.prefix).width;
      const wrapped = wrapLine(row.text, c, cons.w - prefixW);
      wrapped.forEach((t, k) => rows.push({ text: t, first: k === 0 && !row.cont, kind: row.kind, prefixW }));
    }
    visibleRows = rows.slice(-rowCapacity);
  }

  /** Перерисовать только те строки экрана, чьё содержимое изменилось. */
  function drawConsoleRows(nowMs: number): void {
    rowsDirty = false;
    lastRowsDrawMs = nowMs;
    layoutConsole();
    for (let i = 0; i < consoleRows.length; i += 1) {
      const slot = consoleRows[i];
      const row = i < visibleRows.length ? visibleRows[i] : null;
      const key = row ? `${row.kind}|${row.first ? 1 : 0}|${row.text}` : "";
      if (key === slot.key) continue;
      slot.key = key;
      slot.mesh.visible = row !== null;
      if (!row || !slot.ctx) continue;
      const c = slot.ctx;
      const style = CONSOLE_STYLES[row.kind];
      c.fillStyle = BG;
      c.fillRect(0, 0, slot.canvas.width, slot.canvas.height);
      c.font = consoleFont;
      c.textBaseline = "top";
      c.shadowBlur = 4;
      c.shadowColor = style.textColor;
      if (row.first) {
        c.fillStyle = style.prefixColor;
        c.fillText(style.prefix, pad, ROW_TOP_PAD);
      }
      c.fillStyle = style.textColor;
      c.fillText(row.text, pad + row.prefixW, ROW_TOP_PAD);
      c.shadowBlur = 0;
      drawScanlines(c, slot.originY, slot.canvas.width, slot.canvas.height);
      markTextureDirty(slot.texture);
    }
    placeCursor();
  }

  /** Курсор — за последней строкой экрана. */
  function placeCursor(): void {
    const c = ctx!;
    c.font = consoleFont;
    const lastRow = visibleRows.length > 0 ? visibleRows[visibleRows.length - 1] : null;
    const cy = consoleStartY + Math.max(0, visibleRows.length - 1) * lineHeight;
    const cx =
      pad +
      (lastRow ? lastRow.prefixW : c.measureText(CONSOLE_STYLES.tars.prefix).width) +
      c.measureText(lastRow ? lastRow.text : "").width +
      2;
    placeLayer(cursorMesh, { x: cx, y: cy + 2, w: cursorW, h: lineHeight - 6 }, LAYER_Z * 2);
  }

  /** При печати курсор горит постоянно, иначе мигает. */
  function updateCursor(nowMs: number): void {
    cursorMesh.visible = pending.length > 0 || Math.floor(nowMs / 530) % 2 === 0;
  }

  /** Пометить консоль изменившейся; `now` — перерисовать сразу. */
  function invalidateConsole(now: boolean): void {
    rowsDirty = true;
    if (now) drawConsoleRows(lastNowMs);
  }

  function tick(nowMs: number): void {
    lastNowMs = nowMs;
    const dt = lastTickMs > 0 ? Math.max(0, nowMs - lastTickMs) : 0;
    lastTickMs = nowMs;
    if (pending.length > 0) {
      // Догоняем при большом хвосте, чтобы длинная реплика не печаталась минуту.
      const boost = 1 + pending.length / 200;
      const n = Math.max(1, Math.round((typewriterCps * dt * boost) / 1000));
      buffer.appendTars(pending.slice(0, n));
      pending = pending.slice(n);
      rowsDirty = true;
    }
    // Печать идёт посимвольно в каждом кадре, а строку перерисовываем не
    // чаще ROWS_MIN_REDRAW_MS: глазу хватает, заливок втрое меньше.
    if (rowsDirty && nowMs - lastRowsDrawMs >= ROWS_MIN_REDRAW_MS) drawConsoleRows(nowMs);
    if (infoKey !== drawnInfoKey) renderBase();
    updateFigure(nowMs);
    updateCursor(nowMs);
  }

  function setActivity(next: TarsActivity): void {
    if (next === activity) return;
    activity = next;
    updateFigure(lastNowMs);
  }

  function setInfo(next: Tars1Info): void {
    // Без перерисовки: данные подхватит ближайший кадр tick().
    const k = JSON.stringify(next);
    if (k === infoKey) return;
    infoKey = k;
    info = { ...next };
  }

  function append(text: string): void {
    if (!text) return;
    if (typewriterCps > 0) {
      pending += text;
      return;
    }
    commit(text);
  }

  function commit(text: string): void {
    buffer.appendTars(text);
    invalidateConsole(true);
  }

  function appendLine(kind: ConsoleLineKind, text: string): void {
    if (kind === "reply") {
      // Ответ ТАРС многострочный: переводы строк сохраняем (#3296).
      const lines = plainReplyText(text);
      if (lines.length === 0) return;
      if (pending.length > 0) {
        buffer.appendTars(pending);
        pending = "";
      }
      buffer.pushBlock("reply", lines.join("\n"));
      invalidateConsole(true);
      return;
    }
    const clean = text.replace(/\s+/g, " ").trim();
    if (!clean) return;
    if (kind === "tars") {
      append(clean);
      return;
    }
    // Фраза оператора — сразу: недопечатанный хвост ТАРС дописываем мгновенно.
    if (pending.length > 0) {
      buffer.appendTars(pending);
      pending = "";
    }
    buffer.pushLine(kind, clean);
    invalidateConsole(true);
  }

  function clear(): void {
    buffer.clear();
    pending = "";
    streaming = false;
    invalidateConsole(true);
  }

  function setStreaming(value: boolean): void {
    // На картинку не влияет: признак «ТАРС ещё говорит» читает getStats().
    streaming = value;
  }

  function getStats(): { lineCount: number; streaming: boolean; pending: number } {
    return { lineCount: buffer.length, streaming, pending: pending.length };
  }

  function dispose(): void {
    (mesh.geometry as THREE.BufferGeometry).dispose();
    (mesh.material as THREE.Material).dispose();
    texture.dispose();
    unitPlane.dispose();
    for (const segment of segmentMeshes) (segment.material as THREE.Material).dispose();
    badgeMaterial.dispose();
    badgeTexture.dispose();
    for (const row of consoleRows) {
      (row.mesh.material as THREE.Material).dispose();
      row.texture.dispose();
    }
    (cursorMesh.material as THREE.Material).dispose();
  }

  // Первый рендер — пустая панель с заголовком.
  renderBase();
  drawConsoleRows(0);
  updateFigure(0);
  updateCursor(0);

  return {
    mesh,
    append,
    appendLine,
    clear,
    setStreaming,
    setActivity,
    setInfo,
    tick,
    getStats,
    dispose
  };
}

// ───────────────────────── helpers ─────────────────────────

/**
 * Скруглённый угол рамки из прямоугольников (только fillRect — без путей).
 * (cx, cy) — угол рамки, (sx, sy) — направление внутрь: ±1.
 */
function drawCorner(
  c: CanvasRenderingContext2D,
  cx: number,
  cy: number,
  r: number,
  t: number,
  sx: number,
  sy: number
): void {
  for (let i = 0; i < r; i += 1) {
    const a = r - Math.sqrt(r * r - (r - i) * (r - i));
    const b = r - Math.sqrt(r * r - (r - i - 1) * (r - i - 1));
    const h = Math.max(t, Math.ceil(b - a));
    const x = sx > 0 ? cx + i : cx - i - 1;
    const y = sy > 0 ? cy + a : cy - a - h;
    c.fillRect(x, y, 1, h);
  }
}

/**
 * Разбивает одну строку на массив строк, каждая из которых влезает в
 * `maxWidth` пикселей при текущем шрифте. Простая word-wrap: режем по
 * ближайшему пробелу, если слово длиннее maxWidth — режем посимвольно
 * (на случай URL или хеша).
 */
function wrapLine(line: string, ctx: CanvasRenderingContext2D, maxWidth: number): string[] {
  if (!line) return [""];
  const out: string[] = [];
  let current = "";
  // Сначала пробуем word-wrap по словам.
  const words = line.split(" ");
  for (const word of words) {
    const tentative = current ? `${current} ${word}` : word;
    if (ctx.measureText(tentative).width <= maxWidth) {
      current = tentative;
      continue;
    }
    // current не пуст — сбрасываем и пробуем поместить word целиком.
    if (current) {
      out.push(current);
      current = "";
    }
    if (ctx.measureText(word).width <= maxWidth) {
      current = word;
      continue;
    }
    // Слово длиннее maxWidth — режем посимвольно.
    let buf = "";
    for (const ch of word) {
      if (ctx.measureText(buf + ch).width > maxWidth && buf) {
        out.push(buf);
        buf = ch;
      } else {
        buf += ch;
      }
    }
    if (buf) current = buf;
  }
  if (current) out.push(current);
  return out.length > 0 ? out : [""];
}