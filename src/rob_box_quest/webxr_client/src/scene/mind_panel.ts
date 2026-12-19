// Экран «ГОЛОВА» на крыле ТАРС 1 (issue #5895): что в голове у робота — схема хода
// УСЛЫШАЛ → КОМУ → РЕШИЛ → ДЕЛАЕТ → ГОВОРИТ, строка итога хода, «ИСПОЛНЯЕТСЯ» и «ЗАДАЧИ». Данные и тексты —
// state/mind_feed.ts; здесь только раскладка и рисование.
//
// Где. На крыле ТАРС 2 (правое, отогнуто к оператору), той же геометрии — основной вид крыла (слово владельца
// 15.12: «может, голову перенести на ТАРС 2?»; до этого экран делил левое крыло с текстом ТАРС). Графики ТАРС 2
// (`show_metrics`) встают поверх, когда ТАРС их показывает, и сами уходят обратно в ГОЛОВУ через `AUTO_RETURN_MS`, если
// оператор вкладку не трогал. Вкладка — в верхнем углу крыла у шарнира, ближе к главному экрану; в шлеме — лучом, на
// десктопе — клавишей U («Г»). Новую панель не ставим: место вокруг оператора занято пультами (#5550).
//
// Бюджет заливок (#5539; по замеру #5788 заливка 3,7 МБ срывает такт шлема в ≈20 % случаев, 0,9 МБ — в ≈0,4 %).
// Основа — рамки, заголовки, стрелки — рисуется один раз в 960×540 (2,1 МБ, одна заливка при создании). Остальное —
// слои по своим прямоугольникам: блок схемы ≈ 0,26 МБ, строка итога ≈ 0,24 МБ. Слой заливается, только когда
// сменился его текст, и только пока экран открыт: закрытый экран копит изменения и рисует их при открытии.
// Подсветка блока, где ход сейчас, — рамка из мешей, без текстур. Счётчики «ИСПОЛНЯЕТСЯ» — раз в секунду, пока
// там что-то есть.

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { fitToWidth, type Rect } from "../state/tars1_layout";
import {
  MIND_BLOCKS,
  MIND_BLOCK_TITLES,
  MIND_RUNNING_TITLE,
  MIND_TASKS_TITLE,
  MIND_DASH,
  MIND_NO_CHAIN,
  MindFeed,
  bindUnits,
  wrapText,
  type MindBlockId,
  type MindBlockView,
  type MindEvent,
  type MindSnapshot,
  type MindTasks,
  type MindTone,
  type MindView
} from "../state/mind_feed";
import type { NavActivity } from "../state/nav_activity";

/** Цель луча: вкладка «ГОЛОВА» / «ТЕКСТ ТАРС». */
export const MIND_TOGGLE_TARGET_ID = "mind:toggle";

/** Опорная сетка раскладки, px: в ней заданы прямоугольники слоёв (как у экрана ТАРС 1). */
export const MIND_REF_W = 1280;
export const MIND_REF_H = 720;
/** Основа рисуется в 3/4 опорной сетки: 960×540. */
const BASE_SCALE = 0.75;

const PAD = 16;
const ARROW_GAP = 28;
const CHAIN_TOP = 74;
const BLOCK_TITLE_H = 40;
const CHAIN_H = 330;
// Итог хода — сразу под схемой: низ крыла из кресла оператора закрывают столбики карты и пульт «ГОЛОС».
const SUMMARY_TOP = 414;
const SUMMARY_H = 44;
const LOWER_TOP = 470;
const LOWER_TITLE_H = 36;
const LOWER_H = 234;
const TASKS_W = 740;

const BODY_FONT = 26;
const BODY_LINE = 32;
const NOTE_FONT = 23;
const LIST_FONT = 25;
// Шесть строк в нижних списках: «ЗАДАЧИ» — заголовок, строка цели маршрута и четыре шага (окно `mind_feed`). При 32
// влезало пять — последний шаг («холл») срезался (отрисовка шлема 19.12.2026).
const LIST_LINE = 30;
const SUMMARY_FONT = 26;
const INNER = 12;
const HIGHLIGHT_PX = 5;
/** Слои перерисовываются не чаще, мс. */
const MIN_REDRAW_MS = 250;
/** Счётчики «ИСПОЛНЯЕТСЯ»: раз в столько мс. */
const CLOCK_REDRAW_MS = 1000;

const BG = "#020a07";
const BLOCK_BG = "#04140d";
const FG = "#39ff88";
const FG_DIM = "#1f9c55";
const CYAN = "#33e0ff";
const AMBER = "#ffc94d";
const RED = "#ff6b6b";
const WHITE = "#e6f2f2";
const GREY = "#7a8a8a";

const TONE_COLORS: Record<MindTone, string> = { normal: WHITE, ok: FG, bad: RED, dim: GREY };

export interface MindLayout {
  blocks: Record<MindBlockId, Rect>;
  /** Тела блоков — без полосы заголовка: это слои. */
  bodies: Record<MindBlockId, Rect>;
  tasks: Rect;
  tasksBody: Rect;
  running: Rect;
  runningBody: Rect;
  summary: Rect;
}

/** Раскладка экрана в опорной сетке. Чистая функция: тест сверяет, что прямоугольники не пересекаются. */
export function computeMindLayout(): MindLayout {
  const innerW = MIND_REF_W - PAD * 2;
  const blockW = Math.floor((innerW - ARROW_GAP * (MIND_BLOCKS.length - 1)) / MIND_BLOCKS.length);
  const blocks = {} as Record<MindBlockId, Rect>;
  const bodies = {} as Record<MindBlockId, Rect>;
  MIND_BLOCKS.forEach((id, index) => {
    const x = PAD + index * (blockW + ARROW_GAP);
    blocks[id] = { x, y: CHAIN_TOP, w: blockW, h: CHAIN_H };
    bodies[id] = { x, y: CHAIN_TOP + BLOCK_TITLE_H, w: blockW, h: CHAIN_H - BLOCK_TITLE_H };
  });
  const tasks: Rect = { x: PAD, y: LOWER_TOP, w: TASKS_W, h: LOWER_H };
  const runningX = PAD + TASKS_W + 20;
  const running: Rect = { x: runningX, y: LOWER_TOP, w: MIND_REF_W - PAD - runningX, h: LOWER_H };
  const below = (r: Rect): Rect => ({ x: r.x, y: r.y + LOWER_TITLE_H, w: r.w, h: r.h - LOWER_TITLE_H });
  return {
    blocks,
    bodies,
    tasks,
    tasksBody: below(tasks),
    running,
    runningBody: below(running),
    summary: { x: PAD, y: SUMMARY_TOP, w: MIND_REF_W - PAD * 2, h: SUMMARY_H }
  };
}

export interface MindPanelOptions {
  /** Размер крыла, м (как у экранов ТАРС). */
  size: { width: number; height: number };
  /** Открыт экран или то, что под ним, — сообщается сцене, чтобы спрятать/показать экран крыла. */
  onOpenChange?: (open: boolean) => void;
  /**
   * В каком верхнем углу вкладка: у шарнира крыла, ближе к главному экрану. У левого крыла шарнир справа (локальная
   * +X), у правого — слева. По умолчанию — справа.
   */
  tabSide?: "left" | "right";
  /** Подписи вкладки: при открытом экране (вернуться к тому, что под ним) и при закрытом. */
  tabLabels?: { open: string; closed: string };
}

export interface MindPanelHandle {
  /** Группа крыла: экран и вкладка. Позу (место и разворот крыла) задаёт сцена. */
  readonly object: THREE.Group;
  /** Сам экран (единичный план, масштаб — размер крыла). */
  readonly mesh: THREE.Mesh;
  readonly tab: THREE.Mesh;
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  isOpen(): boolean;
  setOpen(open: boolean): void;
  toggle(): void;
  /**
   * Уступить крыло на время: экран закрывается (под ним — графики ТАРС 2) и сам открывается через `holdMs`, если
   * оператор вкладку не трогал. Нажатие на вкладку возврат отменяет.
   */
  yieldFor(holdMs: number, nowMs?: number): void;
  /** Нажата цель луча. `true` — цель этого модуля. */
  select(id: string): boolean;
  push(event: MindEvent): void;
  pushSnapshot(snapshot: MindSnapshot): void;
  /** Доска задач (`mind_tasks`): маршрут и действия в работе по словам робота. */
  pushTasks(tasks: MindTasks): void;
  /** Поездка Nav2 от любого источника (`nav_activity`): первая строка «ИСПОЛНЯЕТСЯ». */
  pushNavActivity(activity: NavActivity): void;
  /** Адресат вереницы (`MindFeed.addressee`): для карточки «кто перед роботом». */
  addressee(): string | null;
  /** Шаг кадра: перерисовать изменившиеся слои (если экран открыт и пора). */
  tick(nowMs: number): void;
  /** Что сейчас на экране (для тестов и отладки со шлема). */
  view(): MindView | null;
  getStats(): { redraws: number; open: boolean; seq: number };
  dispose(): void;
}

interface Layer {
  rect: Rect;
  canvas: HTMLCanvasElement;
  ctx: CanvasRenderingContext2D | null;
  texture: THREE.CanvasTexture;
  mesh: THREE.Mesh;
  key: string;
}

const LAYER_Z = 0.002;
const HIGHLIGHT_Z = 0.0015;
const TAB_Z = 0.02;
const TAB_W_M = 0.9;
const TAB_H_M = 0.16;
const TAB_MARGIN_M = 0.04;
const TAB_CANVAS_W = 512;

function canvasTexture(canvas: HTMLCanvasElement, name: string): THREE.CanvasTexture {
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = name;
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** Прямоугольник опорной сетки → поза дочернего меша единичного плана экрана. */
function placeInPanel(object: THREE.Object3D, rect: Rect, z: number): void {
  object.position.set((rect.x + rect.w / 2) / MIND_REF_W - 0.5, 0.5 - (rect.y + rect.h / 2) / MIND_REF_H, z);
  object.scale.set(rect.w / MIND_REF_W, rect.h / MIND_REF_H, 1);
}

/**
 * Основа экрана: фон, заголовок, рамки и подписи блоков. Заголовок — в верхнем углу без вкладки: вкладка лежит поверх
 * своего угла и закрыла бы его (на ТАРС 2 она слева, у шарнира).
 */
function drawBase(ctx: CanvasRenderingContext2D, layout: MindLayout, titleSide: "left" | "right"): void {
  ctx.save();
  ctx.scale(BASE_SCALE, BASE_SCALE);
  ctx.fillStyle = BG;
  ctx.fillRect(0, 0, MIND_REF_W, MIND_REF_H);
  ctx.textBaseline = "top";
  ctx.fillStyle = CYAN;
  ctx.font = "bold 30px monospace";
  ctx.textAlign = titleSide;
  ctx.fillText("ГОЛОВА РОБОТА", titleSide === "left" ? PAD + 8 : MIND_REF_W - PAD - 8, 22);
  ctx.textAlign = "left";
  const frame = (r: Rect, color: string): void => {
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.strokeRect(r.x + 1, r.y + 1, r.w - 2, r.h - 2);
  };
  const title = (r: Rect, text: string, color: string, height: number): void => {
    ctx.fillStyle = "#06231a";
    ctx.fillRect(r.x + 2, r.y + 2, r.w - 4, height - 2);
    ctx.fillStyle = color;
    ctx.font = "bold 24px monospace";
    ctx.fillText(text, r.x + INNER, r.y + Math.round((height - 24) / 2));
  };
  MIND_BLOCKS.forEach((id, index) => {
    const block = layout.blocks[id];
    frame(block, FG_DIM);
    title(block, MIND_BLOCK_TITLES[id], FG, BLOCK_TITLE_H);
    if (index === MIND_BLOCKS.length - 1) return;
    // Стрелка к следующему блоку.
    const x0 = block.x + block.w + 5;
    const x1 = block.x + block.w + ARROW_GAP - 5;
    const y = block.y + block.h / 2;
    ctx.fillStyle = FG_DIM;
    ctx.fillRect(x0, y - 2, x1 - x0 - 8, 4);
    ctx.beginPath();
    ctx.moveTo(x1, y);
    ctx.lineTo(x1 - 10, y - 9);
    ctx.lineTo(x1 - 10, y + 9);
    ctx.closePath();
    ctx.fill();
  });
  frame(layout.tasks, FG_DIM);
  title(layout.tasks, MIND_TASKS_TITLE, AMBER, LOWER_TITLE_H);
  frame(layout.running, FG_DIM);
  title(layout.running, MIND_RUNNING_TITLE, AMBER, LOWER_TITLE_H);
  ctx.restore();
}

function drawTab(
  canvas: HTMLCanvasElement,
  ctx: CanvasRenderingContext2D,
  open: boolean,
  labels: { open: string; closed: string }
): void {
  const line = 4;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "rgba(11, 20, 28, 0.92)";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = open ? "#7ee8c8" : CYAN;
  ctx.lineWidth = line;
  ctx.strokeRect(line / 2, line / 2, canvas.width - line, canvas.height - line);
  ctx.fillStyle = "#f4fffb";
  ctx.font = `bold ${Math.round(canvas.height * 0.5)}px monospace`;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(open ? labels.open : labels.closed, canvas.width / 2, canvas.height / 2 + 1, canvas.width - 24);
}

export function createMindPanel(opts: MindPanelOptions): MindPanelHandle {
  const layout = computeMindLayout();
  const feed = new MindFeed();
  const group = new THREE.Group();
  group.name = "mind_wing";
  const unitPlane = new THREE.PlaneGeometry(1, 1);

  // ── Основа ────────────────────────────────────────────────────────────
  const baseCanvas = document.createElement("canvas");
  baseCanvas.width = Math.round(MIND_REF_W * BASE_SCALE);
  baseCanvas.height = Math.round(MIND_REF_H * BASE_SCALE);
  const baseCtx = baseCanvas.getContext("2d");
  if (baseCtx) drawBase(baseCtx, layout, (opts.tabSide ?? "right") === "right" ? "left" : "right");
  const baseTexture = canvasTexture(baseCanvas, "mind-base");
  markTextureDirty(baseTexture);
  const mesh = new THREE.Mesh(
    unitPlane,
    new THREE.MeshBasicMaterial({ map: baseTexture, side: THREE.DoubleSide, toneMapped: false })
  );
  mesh.name = "mind_panel";
  mesh.scale.set(opts.size.width, opts.size.height, 1);
  mesh.visible = false;
  group.add(mesh);

  // ── Слои ──────────────────────────────────────────────────────────────
  const layers: Layer[] = [];
  function makeLayer(name: string, rect: Rect): Layer {
    const canvas = document.createElement("canvas");
    canvas.width = Math.max(1, rect.w);
    canvas.height = Math.max(1, rect.h);
    const texture = canvasTexture(canvas, name);
    const layerMesh = new THREE.Mesh(unitPlane, new THREE.MeshBasicMaterial({ map: texture, toneMapped: false }));
    layerMesh.name = name;
    placeInPanel(layerMesh, rect, LAYER_Z);
    mesh.add(layerMesh);
    const layer = { rect, canvas, ctx: canvas.getContext("2d"), texture, mesh: layerMesh, key: "" };
    layers.push(layer);
    return layer;
  }
  const blockLayers = {} as Record<MindBlockId, Layer>;
  for (const id of MIND_BLOCKS) blockLayers[id] = makeLayer(`mind-block-${id}`, layout.bodies[id]);
  const tasksLayer = makeLayer("mind-tasks", layout.tasksBody);
  const runningLayer = makeLayer("mind-running", layout.runningBody);
  const summaryLayer = makeLayer("mind-summary", layout.summary);

  // Подсветка блока, где ход сейчас: рамка из четырёх полос. Двигается целиком, текстур нет.
  const highlight = new THREE.Group();
  highlight.name = "mind-highlight";
  const highlightMaterial = new THREE.MeshBasicMaterial({ color: CYAN, toneMapped: false });
  const firstBlock = layout.blocks[MIND_BLOCKS[0]];
  const hx = firstBlock.x - HIGHLIGHT_PX;
  const hy = firstBlock.y - HIGHLIGHT_PX;
  const hw = firstBlock.w + HIGHLIGHT_PX * 2;
  const hh = firstBlock.h + HIGHLIGHT_PX * 2;
  for (const rect of [
    { x: hx, y: hy, w: hw, h: HIGHLIGHT_PX },
    { x: hx, y: hy + hh - HIGHLIGHT_PX, w: hw, h: HIGHLIGHT_PX },
    { x: hx, y: hy, w: HIGHLIGHT_PX, h: hh },
    { x: hx + hw - HIGHLIGHT_PX, y: hy, w: HIGHLIGHT_PX, h: hh }
  ]) {
    const bar = new THREE.Mesh(unitPlane, highlightMaterial);
    placeInPanel(bar, rect, HIGHLIGHT_Z);
    highlight.add(bar);
  }
  highlight.visible = false;
  mesh.add(highlight);

  // ── Вкладка ───────────────────────────────────────────────────────────
  const tabCanvas = document.createElement("canvas");
  tabCanvas.width = TAB_CANVAS_W;
  tabCanvas.height = 2 * Math.round((TAB_CANVAS_W * TAB_H_M) / TAB_W_M / 2);
  const tabCtx = tabCanvas.getContext("2d");
  const tabTexture = canvasTexture(tabCanvas, "mind-tab");
  const tab = new THREE.Mesh(
    new THREE.PlaneGeometry(TAB_W_M, TAB_H_M),
    new THREE.MeshBasicMaterial({
      map: tabTexture,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      fog: false,
      toneMapped: false
    })
  );
  tab.name = MIND_TOGGLE_TARGET_ID;
  // Верхний угол крыла у шарнира: у левого крыла шарнир — локальная +X, у правого — −X.
  const tabSign = (opts.tabSide ?? "right") === "right" ? 1 : -1;
  tab.position.set(
    tabSign * (opts.size.width / 2 - TAB_W_M / 2 - TAB_MARGIN_M),
    opts.size.height / 2 - TAB_H_M / 2 - TAB_MARGIN_M,
    TAB_Z
  );
  const tabLabels = opts.tabLabels ?? { open: "◂ ТЕКСТ ТАРС", closed: "ГОЛОВА ▸" };
  group.add(tab);

  let open = false;
  let dirty = true;
  /** Часы кадра последней перерисовки (аргумент tick). */
  let lastDrawMs = -Infinity;
  let redraws = 0;
  let shown: MindView | null = null;

  function drawTabNow(): void {
    if (!tabCtx) return;
    drawTab(tabCanvas, tabCtx, open, tabLabels);
    markTextureDirty(tabTexture);
  }
  drawTabNow();

  function measureWith(ctx: CanvasRenderingContext2D): (s: string) => number {
    return (s: string) => ctx.measureText(s).width;
  }

  function paint(layer: Layer, key: string, draw: (ctx: CanvasRenderingContext2D, w: number, h: number) => void): void {
    if (layer.key === key || !layer.ctx) return;
    layer.key = key;
    const ctx = layer.ctx;
    ctx.fillStyle = BLOCK_BG;
    ctx.fillRect(0, 0, layer.canvas.width, layer.canvas.height);
    ctx.textBaseline = "top";
    draw(ctx, layer.canvas.width, layer.canvas.height);
    markTextureDirty(layer.texture);
    redraws += 1;
  }

  function paintBlock(layer: Layer, block: MindBlockView): void {
    paint(layer, JSON.stringify(block), (ctx, w, h) => {
      ctx.font = `${BODY_FONT}px monospace`;
      const maxLines = Math.max(1, Math.floor((h - INNER * 2 - NOTE_FONT - 8) / BODY_LINE));
      const lines = wrapText(block.text, w - INNER * 2, maxLines, measureWith(ctx));
      ctx.fillStyle = TONE_COLORS[block.tone];
      lines.forEach((line, index) => ctx.fillText(line, INNER, INNER + index * BODY_LINE));
      if (!block.note) return;
      ctx.font = `${NOTE_FONT}px monospace`;
      ctx.fillStyle = CYAN;
      ctx.fillText(fitToWidth(block.note, w - INNER * 2, measureWith(ctx)), INNER, h - INNER - NOTE_FONT);
    });
  }

  function paintList(layer: Layer, lines: string[], color: string): void {
    paint(layer, lines.join("\n"), (ctx, w, h) => {
      ctx.font = `${LIST_FONT}px monospace`;
      ctx.fillStyle = color;
      const capacity = Math.max(1, Math.floor((h - INNER) / LIST_LINE));
      const wrapped = lines.flatMap((line) => wrapText(bindUnits(line), w - INNER * 2, 2, measureWith(ctx)));
      wrapped.slice(0, capacity).forEach((line, index) => ctx.fillText(line, INNER, INNER + index * LIST_LINE));
    });
  }

  /** Перерисовать изменившиеся слои. `wallMs` — часы событий (Date.now), не часы кадра. */
  function redraw(wallMs: number): void {
    feed.expire(wallMs);
    const view = feed.view(wallMs);
    shown = view;
    for (const id of MIND_BLOCKS) paintBlock(blockLayers[id], view.blocks[id]);
    paintList(tasksLayer, view.tasks, view.tasks[0] === MIND_NO_CHAIN ? GREY : WHITE);
    paintList(runningLayer, view.running, view.running[0] === MIND_DASH ? GREY : WHITE);
    paint(summaryLayer, view.summary, (ctx, w, h) => {
      ctx.font = `bold ${SUMMARY_FONT}px monospace`;
      ctx.fillStyle = FG;
      ctx.fillText(fitToWidth(view.summary, w - INNER * 2, measureWith(ctx)), INNER, Math.round((h - SUMMARY_FONT) / 2));
    });
    highlight.visible = view.current !== null;
    highlight.userData.block = view.current;
    if (view.current !== null) {
      highlight.position.x = (layout.blocks[view.current].x - layout.blocks[MIND_BLOCKS[0]].x) / MIND_REF_W;
    }
    dirty = false;
  }

  /** Когда экран сам откроется после `yieldFor` (часы Date.now); null — не откроется. */
  let returnAtMs: number | null = null;

  function setOpen(next: boolean): void {
    if (next === open) return;
    open = next;
    mesh.visible = open;
    drawTabNow();
    if (open) dirty = true;
    opts.onOpenChange?.(open);
  }

  return {
    object: group,
    mesh,
    tab,
    targets: () => [{ id: MIND_TOGGLE_TARGET_ID, object: tab }],
    isOpen: () => open,
    setOpen(next: boolean): void {
      returnAtMs = null;
      setOpen(next);
    },
    toggle: () => {
      returnAtMs = null;
      setOpen(!open);
    },
    yieldFor(holdMs: number, nowMs = Date.now()): void {
      setOpen(false);
      returnAtMs = nowMs + holdMs;
    },
    select(id: string): boolean {
      if (id !== MIND_TOGGLE_TARGET_ID) return false;
      returnAtMs = null;
      setOpen(!open);
      return true;
    },
    push(event: MindEvent): void {
      if (feed.apply(event, Date.now())) dirty = true;
    },
    pushSnapshot(snapshot: MindSnapshot): void {
      if (feed.applySnapshot(snapshot, Date.now())) dirty = true;
    },
    pushTasks(tasks: MindTasks): void {
      if (feed.applyTasks(tasks, Date.now())) dirty = true;
    },
    pushNavActivity(activity: NavActivity): void {
      if (feed.applyNavActivity(activity, Date.now())) dirty = true;
    },
    addressee: () => feed.addressee(),
    tick(nowMs: number): void {
      if (!open && returnAtMs !== null && Date.now() >= returnAtMs) {
        returnAtMs = null;
        setOpen(true);
      }
      if (!open) return;
      const clockDue = feed.needsClock() && nowMs - lastDrawMs >= CLOCK_REDRAW_MS;
      if (!dirty && !clockDue) return;
      if (nowMs - lastDrawMs < MIN_REDRAW_MS) return;
      lastDrawMs = nowMs;
      redraw(Date.now());
    },
    view: () => shown,
    getStats: () => ({ redraws, open, seq: feed.seq }),
    dispose(): void {
      for (const layer of layers) {
        layer.texture.dispose();
        (layer.mesh.material as THREE.Material).dispose();
      }
      baseTexture.dispose();
      (mesh.material as THREE.Material).dispose();
      highlightMaterial.dispose();
      tabTexture.dispose();
      (tab.material as THREE.Material).dispose();
      tab.geometry.dispose();
      unitPlane.dispose();
    }
  };
}
