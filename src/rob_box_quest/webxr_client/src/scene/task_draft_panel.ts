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
// Заливки. Холст рисуется заново только когда пришёл черновик, он закрылся или листнули страницу (не по кадрам): один
// холст 960×540 — одна заливка на событие, через планировщик до отрисовки кадра (#5539).
//
// Страницы (16.12). Владелец ждёт от ТАРС подробный сценарий роли: кто она, фразы, поведение, когда звуки, анимации и
// эффекты. Такое задание не помещалось даже мелким шрифтом и молча обрезалось. Теперь не поместилось на одну страницу —
// листается: «стр. 1/3» в подвале и кнопка «ДАЛЕЕ ▶» в правом нижнем углу (на последней странице — «↺ В НАЧАЛО»).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { wrapText } from "../state/mind_feed";
import { TaskDraftState, reasonWords, type TaskDraft, type TaskDraftShown } from "../state/task_draft";

/** Цель луча: вкладка «✕ К ГОЛОВЕ» — закрыть экран задания. */
export const TASK_DRAFT_CLOSE_TARGET_ID = "task_draft:close";
/** Цель луча: кнопка «ДАЛЕЕ ▶» — следующая страница задания (после последней — первая). */
export const TASK_DRAFT_NEXT_TARGET_ID = "task_draft:next";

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
/** Размеры шрифта задания по убыванию: берётся самый крупный, в котором задание помещается на одну страницу. */
const BODY_FONTS = [34, 30, 26, 23, 20];
/** Не поместилось на одну страницу и мелким — страницы этим шрифтом: с ним крупнее, чем втиснутое в одну. */
const PAGE_FONT = 26;
/** Больше страниц не листаем: тул режет задание до 2000 знаков — это две-три страницы; дальше — «…». */
export const TASK_DRAFT_MAX_PAGES = 6;
// Кнопка «ДАЛЕЕ ▶» — в правом нижнем углу, того же размера, что вкладка.
const NEXT_W_M = TAB_W_M;
const NEXT_H_M = TAB_H_M;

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
  if (draft.outcome === "sent" && draft.amend) {
    return {
      status: "УТОЧНЕНИЕ ОТПРАВЛЕНО ЛИЧНОСТИ",
      tone: "sent",
      body: draft.task,
      footer: `уточнение ${draft.chars} знаков · ${clock} · без нового «да, отправляй» — смотри «ГОЛОВУ»`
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
  /** Страница задания на экране (с нуля) и сколько их. */
  pages(): { index: number; count: number };
  /** Кнопка «ДАЛЕЕ ▶»: видна, когда страниц больше одной. */
  readonly next: THREE.Mesh;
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

/**
 * Заголовок раздела в начале строки: слово (слова) прописными и двоеточие — «РОЛЬ:», «ШАГИ:», «РЕАКЦИИ:», «КОНЕЦ:»
 * (описание тула `personality_task`, #6013). Формат задаёт модель: заголовков нет — строка рисуется как обычно.
 */
const HEADING = /^([A-ZА-ЯЁ][A-ZА-ЯЁ ]{2,}:)(.*)$/;

/** Строка задания → заголовок раздела и остаток; без заголовка — `null`. */
export function taskDraftHeading(line: string): { heading: string; rest: string } | null {
  const match = HEADING.exec(line);
  return match ? { heading: match[1], rest: match[2] } : null;
}

/** Задание для экрана: без разметки жирного (`**РОЛЬ:**` → `РОЛЬ:`) — модель её иногда ставит, на холсте она — мусор. */
export function taskDraftDisplayText(body: string): string {
  return body.replace(/\*\*|__/g, "");
}

/** Раскладка задания: шрифт, шаг строки и страницы строк. */
export interface TaskDraftBodyLayout {
  font: number;
  line: number;
  pages: string[][];
}

/**
 * Задание в ширину `width`: самый крупный шрифт, в котором оно помещается в `maxHeight` одной страницей; не поместилось
 * и мелким — страницы шрифтом `PAGE_FONT`, не больше `TASK_DRAFT_MAX_PAGES` (дальше — «…» в конце последней).
 */
export function layoutTaskDraftBody(
  ctx: CanvasRenderingContext2D,
  body: string,
  width: number,
  maxHeight: number
): TaskDraftBodyLayout {
  const measure = (s: string): number => ctx.measureText(s).width;
  for (const font of BODY_FONTS) {
    ctx.font = `${font}px monospace`;
    const line = Math.round(font * 1.3);
    const capacity = Math.max(1, Math.floor(maxHeight / line));
    const all = wrapText(body, width, capacity + 1, measure);
    if (all.length <= capacity) return { font, line, pages: [all] };
  }
  ctx.font = `${PAGE_FONT}px monospace`;
  const line = Math.round(PAGE_FONT * 1.3);
  const capacity = Math.max(1, Math.floor(maxHeight / line));
  const all = wrapText(body, width, capacity * TASK_DRAFT_MAX_PAGES, measure);
  const pages: string[][] = [];
  for (let start = 0; start < all.length; start += capacity) pages.push(all.slice(start, start + capacity));
  return { font: PAGE_FONT, line, pages };
}

/**
 * Холст экрана; страница `page` задания. `footerRoom` — ref px справа в подвале под кнопку «ДАЛЕЕ ▶» (если страниц
 * больше одной). Возвращает число страниц.
 */
function drawContent(
  ctx: CanvasRenderingContext2D,
  view: TaskDraftView | null,
  page: number,
  footerRoom: number
): number {
  let pageCount = 1;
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
    const layout = layoutTaskDraftBody(ctx, taskDraftDisplayText(view.body), TASK_DRAFT_REF_W - PAD * 2 - 28, bodyH);
    pageCount = layout.pages.length;
    const shownPage = Math.min(Math.max(0, page), pageCount - 1);
    const textColor = view.tone === "rejected" && !view.body ? GREY : WHITE;
    (layout.pages[shownPage] ?? []).forEach((line, index) => {
      const y = BODY_TOP + index * layout.line;
      const heading = taskDraftHeading(line);
      ctx.font = `${layout.font}px monospace`;
      if (heading === null) {
        ctx.fillStyle = textColor;
        ctx.fillText(line, PAD + 14, y);
        return;
      }
      // Заголовок раздела — жирным янтарём, остаток строки — как текст.
      ctx.font = `bold ${layout.font}px monospace`;
      ctx.fillStyle = AMBER;
      ctx.fillText(heading.heading, PAD + 14, y);
      const headingWidth = ctx.measureText(heading.heading).width;
      ctx.font = `${layout.font}px monospace`;
      ctx.fillStyle = textColor;
      ctx.fillText(heading.rest, PAD + 14 + headingWidth, y);
    });
    ctx.fillStyle = CYAN;
    ctx.font = "22px monospace";
    const paged = pageCount > 1;
    const footer = paged ? `стр. ${shownPage + 1}/${pageCount} · ${view.footer}` : view.footer;
    const footerWidth = TASK_DRAFT_REF_W - PAD * 2 - 28 - (paged ? footerRoom : 0);
    ctx.fillText(footer, PAD + 14, TASK_DRAFT_REF_H - FOOTER_H, footerWidth);
  }
  ctx.restore();
  return pageCount;
}

function drawTab(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D, label = "✕ К ГОЛОВЕ"): void {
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
  ctx.fillText(label, canvas.width / 2, canvas.height / 2 + 1, canvas.width - 24);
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

  // «ДАЛЕЕ ▶» — правый нижний угол, над подвалом; видна, только когда страниц больше одной.
  const nextCanvas = document.createElement("canvas");
  nextCanvas.width = TAB_CANVAS_W;
  nextCanvas.height = tabCanvas.height;
  const nextCtx = nextCanvas.getContext("2d");
  const nextTexture = canvasTexture(nextCanvas);
  const next = new THREE.Mesh(
    new THREE.PlaneGeometry(NEXT_W_M, NEXT_H_M),
    new THREE.MeshBasicMaterial({
      map: nextTexture,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      fog: false,
      toneMapped: false
    })
  );
  next.name = TASK_DRAFT_NEXT_TARGET_ID;
  next.position.set(
    opts.size.width / 2 - NEXT_W_M / 2 - TAB_MARGIN_M,
    -(opts.size.height / 2 - NEXT_H_M / 2 - TAB_MARGIN_M),
    TAB_Z
  );
  next.visible = false;
  group.add(next);
  /** Место под кнопку в подвале, ref px. */
  const footerRoom = Math.ceil(((NEXT_W_M + TAB_MARGIN_M * 2) / opts.size.width) * TASK_DRAFT_REF_W);
  let nextLabel = "";

  let shown: TaskDraftView | null = null;
  let shownDraft: unknown = null;
  let page = 0;
  let pageCount = 1;

  function drawNext(label: string): void {
    if (label === nextLabel || !nextCtx) return;
    nextLabel = label;
    drawTab(nextCanvas, nextCtx, label);
    markTextureDirty(nextTexture);
  }

  function sync(): void {
    const current = state.current;
    // Новый черновик (правка, отправка) — с первой страницы.
    if (current !== shownDraft) page = 0;
    shownDraft = current;
    shown = current === null ? null : taskDraftView(current);
    group.visible = shown !== null;
    if (shown === null || !ctx) return;
    pageCount = drawContent(ctx, shown, page, footerRoom);
    page = Math.min(page, pageCount - 1);
    next.visible = pageCount > 1;
    if (pageCount > 1) drawNext(page === pageCount - 1 ? "↺ В НАЧАЛО" : "ДАЛЕЕ ▶");
    markTextureDirty(texture);
  }

  return {
    object: group,
    mesh,
    tab,
    next,
    targets: () => [
      { id: TASK_DRAFT_CLOSE_TARGET_ID, object: tab },
      { id: TASK_DRAFT_NEXT_TARGET_ID, object: next }
    ],
    show(draft: TaskDraft): void {
      if (state.apply(draft, Date.now())) sync();
    },
    dismiss(): void {
      if (state.dismiss()) sync();
    },
    select(id: string): boolean {
      if (id === TASK_DRAFT_NEXT_TARGET_ID) {
        if (pageCount > 1) {
          page = (page + 1) % pageCount;
          sync();
        }
        return true;
      }
      if (id !== TASK_DRAFT_CLOSE_TARGET_ID) return false;
      if (state.dismiss()) sync();
      return true;
    },
    tick(_nowMs: number): void {
      if (state.tick(Date.now())) sync();
    },
    isVisible: () => group.visible,
    view: () => shown,
    pages: () => ({ index: page, count: pageCount }),
    dispose(): void {
      texture.dispose();
      tabTexture.dispose();
      nextTexture.dispose();
      (mesh.material as THREE.Material).dispose();
      (tab.material as THREE.Material).dispose();
      (next.material as THREE.Material).dispose();
      mesh.geometry.dispose();
      tab.geometry.dispose();
      next.geometry.dispose();
    }
  };
}
