// Задание личности на крыле ТАРС 2 (issue #5917): черновик ТАРС, «отправлено» или отказ — поверх «ГОЛОВЫ» и графиков.
//
// Оператор далеко от робота и говорит только с ТАРС: «найди шутки и выдай личности задание». ТАРС пишет задание и
// спрашивает вслух «Отправляю …?» — вслух звучит только начало (140 знаков), а целиком черновик (до 2000 знаков)
// читается здесь. Правка — новым черновиком целиком, «да, отправляй» — отправка; личность строит план, его видно на
// «ГОЛОВЕ».
//
// Где. Та же поза, что у «ГОЛОВЫ» (правое крыло), на 3 см ближе к оператору: экран закрывает собой и голову, и её
// вкладку, а его вкладка «✕ К ГОЛОВЕ» лежит ровно поверх вкладки головы — луч попадает в неё первой. Закрыт — не виден,
// лучу не мешает. Что под ним (голова или графики ТАРС 2), не трогается: закрылся — видно то же, что было.
//
// Заливки. Холст рисуется заново только когда пришёл черновик или он закрылся (не по кадрам): один холст 960×540 —
// одна заливка на черновик, через планировщик до отрисовки кадра (#5539).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { wrapText } from "../state/mind_feed";
import { TaskDraftState, reasonWords, type TaskDraft, type TaskDraftShown } from "../state/task_draft";

/** Цель луча: вкладка «✕ К ГОЛОВЕ» — закрыть экран задания. */
export const TASK_DRAFT_CLOSE_TARGET_ID = "task_draft:close";

/** Опорная сетка, px (как у «ГОЛОВЫ»); холст — 3/4 от неё. */
export const TASK_DRAFT_REF_W = 1280;
export const TASK_DRAFT_REF_H = 720;
const SCALE = 0.75;
/** Ближе к оператору, чем «ГОЛОВА» (0) и её вкладка (0,02 м). */
const COVER_Z = 0.03;
const TAB_Z = COVER_Z + 0.01;
// Вкладка — того же размера и на том же месте, что вкладка «ГОЛОВЫ» (mind_panel.ts): закрывает её целиком.
const TAB_W_M = 0.9;
const TAB_H_M = 0.16;
const TAB_MARGIN_M = 0.04;
const TAB_CANVAS_W = 512;

const PAD = 16;
const HEAD_Y = 22;
// Строка состояния — ниже заголовка с запасом: справа крыло дальше от оператора, и в перспективе заголовок садился на
// её рамку (эмулятор 15.12 23:28Z).
const STATUS_TOP = 80;
const STATUS_H = 56;
const BODY_TOP = 152;
const FOOTER_H = 48;
/** Размеры шрифта задания по убыванию: берётся самый крупный, в котором задание помещается целиком. */
const BODY_FONTS = [34, 30, 26, 23, 20];

const BG = "#020a07";
const BLOCK_BG = "#04140d";
const FG = "#39ff88";
const CYAN = "#33e0ff";
const AMBER = "#ffc94d";
const RED = "#ff6b6b";
const WHITE = "#e6f2f2";
const GREY = "#7a8a8a";

export type TaskDraftTone = "asked" | "sent" | "rejected";

/** Что на экране: строка состояния, текст задания и подвал. */
export interface TaskDraftView {
  status: string;
  tone: TaskDraftTone;
  body: string;
  footer: string;
}

/** Часы шлема чч:мм:сс. */
function clockOf(ms: number): string {
  const d = new Date(ms);
  const p = (n: number): string => String(n).padStart(2, "0");
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

/** Тексты экрана по черновику (чистая функция — для тестов и отладки). */
export function taskDraftView(shown: TaskDraftShown): TaskDraftView {
  const { draft, revision } = shown;
  const clock = clockOf(shown.atMs);
  const size = `${draft.chars} знаков`;
  if (draft.outcome === "asked") {
    const which = revision > 1 ? `ЧЕРНОВИК · ПРАВКА ${revision}` : "ЧЕРНОВИК";
    return {
      status: `${which} — ТАРС ждёт «да, отправляй»`,
      tone: "asked",
      body: draft.task,
      footer: `${size} · ${clock} · правку скажи ТАРС — придёт новый черновик`
    };
  }
  if (draft.outcome === "sent") {
    return {
      status: "ОТПРАВЛЕНО ЛИЧНОСТИ",
      tone: "sent",
      body: draft.task,
      footer: `${size} · ${clock} · личность строит план — смотри «ГОЛОВУ»`
    };
  }
  return {
    status: `НЕ ОТПРАВЛЕНО: ${reasonWords(draft.reason)}`,
    tone: "rejected",
    body: draft.task || draft.said || "—",
    footer: draft.task ? `${size} · ${clock}` : clock
  };
}

const TONE_COLORS: Record<TaskDraftTone, string> = { asked: AMBER, sent: FG, rejected: RED };

export interface TaskDraftPanelOptions {
  /** Размер крыла, м (как у экранов ТАРС). */
  size: { width: number; height: number };
}

export interface TaskDraftPanelHandle {
  /** Группа экрана: позу (место и разворот крыла) задаёт сцена. */
  readonly object: THREE.Group;
  readonly mesh: THREE.Mesh;
  readonly tab: THREE.Mesh;
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Пришёл черновик (или «отправлено», или отказ) — экран открывается. */
  show(draft: TaskDraft): void;
  /** Закрыть: под экраном снова то, что было. */
  dismiss(): void;
  /** Нажата цель луча. `true` — цель этого модуля. */
  select(id: string): boolean;
  /** Шаг кадра: срок показа вышел — закрыться. */
  tick(nowMs: number): void;
  isVisible(): boolean;
  /** Что сейчас на экране (для тестов и отладки со шлема). */
  view(): TaskDraftView | null;
  dispose(): void;
}

function canvasTexture(canvas: HTMLCanvasElement): THREE.CanvasTexture {
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "task-draft";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

/** Задание в ширину `width`: самый крупный шрифт, в котором оно помещается в `maxHeight`; не поместилось — обрезано. */
function fitBody(
  ctx: CanvasRenderingContext2D,
  body: string,
  width: number,
  maxHeight: number
): { font: number; line: number; lines: string[] } {
  const measure = (s: string): number => ctx.measureText(s).width;
  for (const font of BODY_FONTS) {
    ctx.font = `${font}px monospace`;
    const line = Math.round(font * 1.3);
    const capacity = Math.max(1, Math.floor(maxHeight / line));
    const all = wrapText(body, width, capacity + 1, measure);
    if (all.length <= capacity) return { font, line, lines: all };
  }
  const font = BODY_FONTS[BODY_FONTS.length - 1];
  ctx.font = `${font}px monospace`;
  const line = Math.round(font * 1.3);
  return { font, line, lines: wrapText(body, width, Math.max(1, Math.floor(maxHeight / line)), measure) };
}

function drawContent(ctx: CanvasRenderingContext2D, view: TaskDraftView | null): void {
  ctx.save();
  ctx.scale(SCALE, SCALE);
  ctx.fillStyle = BG;
  ctx.fillRect(0, 0, TASK_DRAFT_REF_W, TASK_DRAFT_REF_H);
  ctx.strokeStyle = CYAN;
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, TASK_DRAFT_REF_W - 2, TASK_DRAFT_REF_H - 2);
  ctx.textBaseline = "top";
  // Заголовок — справа: слева, у шарнира, лежит вкладка.
  ctx.fillStyle = CYAN;
  ctx.font = "bold 30px monospace";
  ctx.textAlign = "right";
  ctx.fillText("ЗАДАНИЕ ЛИЧНОСТИ", TASK_DRAFT_REF_W - PAD - 8, HEAD_Y);
  ctx.textAlign = "left";
  if (view !== null) {
    const color = TONE_COLORS[view.tone];
    ctx.fillStyle = BLOCK_BG;
    ctx.fillRect(PAD, STATUS_TOP, TASK_DRAFT_REF_W - PAD * 2, STATUS_H);
    ctx.strokeStyle = color;
    ctx.strokeRect(PAD + 1, STATUS_TOP + 1, TASK_DRAFT_REF_W - PAD * 2 - 2, STATUS_H - 2);
    ctx.fillStyle = color;
    ctx.font = "bold 30px monospace";
    ctx.fillText(view.status, PAD + 14, STATUS_TOP + 12, TASK_DRAFT_REF_W - PAD * 2 - 28);
    const bodyH = TASK_DRAFT_REF_H - BODY_TOP - FOOTER_H - PAD;
    const fit = fitBody(ctx, view.body, TASK_DRAFT_REF_W - PAD * 2 - 28, bodyH);
    ctx.fillStyle = view.tone === "rejected" && !view.body ? GREY : WHITE;
    ctx.font = `${fit.font}px monospace`;
    fit.lines.forEach((line, index) => ctx.fillText(line, PAD + 14, BODY_TOP + index * fit.line));
    ctx.fillStyle = CYAN;
    ctx.font = "22px monospace";
    ctx.fillText(view.footer, PAD + 14, TASK_DRAFT_REF_H - FOOTER_H, TASK_DRAFT_REF_W - PAD * 2 - 28);
  }
  ctx.restore();
}

function drawTab(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D): void {
  const line = 4;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "rgba(11, 20, 28, 0.92)";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = "#7ee8c8";
  ctx.lineWidth = line;
  ctx.strokeRect(line / 2, line / 2, canvas.width - line, canvas.height - line);
  ctx.fillStyle = "#f4fffb";
  ctx.font = `bold ${Math.round(canvas.height * 0.5)}px monospace`;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText("✕ К ГОЛОВЕ", canvas.width / 2, canvas.height / 2 + 1, canvas.width - 24);
}

export function createTaskDraftPanel(opts: TaskDraftPanelOptions): TaskDraftPanelHandle {
  const state = new TaskDraftState();
  const group = new THREE.Group();
  group.name = "task_draft";
  group.visible = false;

  const canvas = document.createElement("canvas");
  canvas.width = Math.round(TASK_DRAFT_REF_W * SCALE);
  canvas.height = Math.round(TASK_DRAFT_REF_H * SCALE);
  const ctx = canvas.getContext("2d");
  const texture = canvasTexture(canvas);
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide, toneMapped: false })
  );
  mesh.name = "task_draft_panel";
  mesh.scale.set(opts.size.width, opts.size.height, 1);
  mesh.position.z = COVER_Z;
  group.add(mesh);

  const tabCanvas = document.createElement("canvas");
  tabCanvas.width = TAB_CANVAS_W;
  tabCanvas.height = 2 * Math.round((TAB_CANVAS_W * TAB_H_M) / TAB_W_M / 2);
  const tabCtx = tabCanvas.getContext("2d");
  const tabTexture = canvasTexture(tabCanvas);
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
  tab.name = TASK_DRAFT_CLOSE_TARGET_ID;
  // Левый верхний угол правого крыла — у шарнира, там же, где вкладка «ГОЛОВЫ».
  tab.position.set(
    -(opts.size.width / 2 - TAB_W_M / 2 - TAB_MARGIN_M),
    opts.size.height / 2 - TAB_H_M / 2 - TAB_MARGIN_M,
    TAB_Z
  );
  group.add(tab);
  if (tabCtx) {
    drawTab(tabCanvas, tabCtx);
    markTextureDirty(tabTexture);
  }

  let shown: TaskDraftView | null = null;

  function sync(): void {
    const current = state.current;
    shown = current === null ? null : taskDraftView(current);
    group.visible = shown !== null;
    if (shown === null || !ctx) return;
    drawContent(ctx, shown);
    markTextureDirty(texture);
  }

  return {
    object: group,
    mesh,
    tab,
    targets: () => [{ id: TASK_DRAFT_CLOSE_TARGET_ID, object: tab }],
    show(draft: TaskDraft): void {
      if (state.apply(draft, Date.now())) sync();
    },
    dismiss(): void {
      if (state.dismiss()) sync();
    },
    select(id: string): boolean {
      if (id !== TASK_DRAFT_CLOSE_TARGET_ID) return false;
      if (state.dismiss()) sync();
      return true;
    },
    tick(_nowMs: number): void {
      if (state.tick(Date.now())) sync();
    },
    isVisible: () => group.visible,
    view: () => shown,
    dispose(): void {
      texture.dispose();
      tabTexture.dispose();
      (mesh.material as THREE.Material).dispose();
      (tab.material as THREE.Material).dispose();
      mesh.geometry.dispose();
      tab.geometry.dispose();
    }
  };
}
