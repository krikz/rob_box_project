// Экран «ЛИЦА» на крыле ТАРС 2 (ADR-0135, #6033, #6051, #6103): кого робот встречал — снимок, имя или «незнакомец»,
// сколько встреч и когда; вся база страницами, кандидаты на склейку и склейка дублей «ОБЪЕДИНИТЬ».
//
// Владелец в прогоне 16.12 просил ТАРС «выведи лица — на каком экране»: экрана лиц в шлеме не было. Данные — у
// владельца лиц на роботе (`/perception/people`, те же, что в пульте Telegram); консоль отвечает событиями
// `face_list` / `face_photo` / `face_merge` (`state/faces.ts`).
//
// Где. Поза «ГОЛОВЫ» (правое крыло), ближе к оператору, чем экран задания: открытый экран закрывает крыло. Вкладка
// «ЛИЦА ▸» — в правом верхнем углу крыла (у «ГОЛОВЫ» вкладка слева), видна всегда; открытый экран — «✕ ЛИЦА».
// Открыли — сцена зовёт `onRequest` (команда `face_list`), листнули — `onPage` (снимки этой страницы).
//
// Вся база (слово владельца 16.12 20:17Z: «не могу смотреть всю базу, только 30 из всей»). Владелец лиц отдаёт по 30
// строк; экран листает по шесть и заранее, за страницу до конца загруженного, просит следующие 30 (`onRequest` со
// смещением). Внизу — «◀ НАЗАД» и «ДАЛЕЕ ▶».
//
// Вкладки по кругу одной кнопкой слева вверху: «СЕГОДНЯ» → «ВСЯ БАЗА» → «КАНДИДАТЫ» (#6103, слово владельца 17.12:
// «добавить таб, в котором мне предложат кандидатов»). Кандидаты — группы похожих лиц по всей базе, их собирает владелец
// лиц (`face_list` с фильтром `candidates`); на снимке — номер группы, в подписи — сходство «87 % · 4 встречи». Группа
// не рвётся между страницами (`facePages`): все записи одного человека видны разом, когда их отмечают.
//
// Склейка (слово владельца 17.12: «выбрать какое-то количество лиц по списку и нажать на кнопку объединить»). Луч на
// лицо — отметка (жёлтая рамка, ✓), можно на разных страницах; две и больше — кнопка «ОБЪЕДИНИТЬ (N)», затем вопрос со
// снимками отмеченных: «ДА, ОБЪЕДИНИТЬ» слева, «НЕТ» — на месте «ОБЪЕДИНИТЬ», чтобы двойное нажатие отменило, а не
// объединило. Имена разные — «ИМЯ ▸» выбирает, какое оставить. Решает оператор, объединяет владелец лиц (`OP_MERGE`,
// бэкап записей до склейки). После объединения во вкладке «КАНДИДАТЫ» группы спрашиваются заново.
//
// Заливки. Холст 960×540 перерисовывается по событию (список, снимок, страница, отметка), а не по кадрам; снимки
// страницы приходят пачкой — перерисовка не чаще раза в `REDRAW_MIN_MS` (одна заливка через планировщик до кадра,
// #5539).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import {
  FACES_PER_PAGE,
  MERGE_MAX_SELECTED,
  appendFacePage,
  applyFaceMerge,
  faceCaption,
  facePageCount,
  facePages,
  faceReasonWords,
  facesOnPage,
  facesOnPages,
  mergePlan,
  type FaceList,
  type FaceMergeResult,
  type FacePages,
  type FaceRow,
  type MergePlan
} from "../state/faces";

/** Цель луча: вкладка «ЛИЦА ▸» / «✕ ЛИЦА». */
export const FACES_TOGGLE_TARGET_ID = "faces:toggle";
/** Цель луча: «ДАЛЕЕ ▶» — следующая страница (после последней — первая). */
export const FACES_NEXT_TARGET_ID = "faces:next";
/** Цель луча: «◀ НАЗАД» — предыдущая страница (с первой — последняя загруженная). */
export const FACES_PREV_TARGET_ID = "faces:prev";
/** Цель луча: вкладки по кругу «ВСЯ БАЗА ▸» → «КАНДИДАТЫ ▸» → «◂ СЕГОДНЯ» (слово владельца 16.12 и 17.12). */
export const FACES_FILTER_TARGET_ID = "faces:filter";
/** Цель луча: «СБРОС ✕» — снять все отметки. */
export const FACES_CLEAR_TARGET_ID = "faces:clear";
/** Цель луча: «ОБЪЕДИНИТЬ (N)» — вопрос о склейке отмеченных. */
export const FACES_MERGE_TARGET_ID = "faces:merge";
/** Цель луча: «ДА, ОБЪЕДИНИТЬ» на вопросе. */
export const FACES_YES_TARGET_ID = "faces:yes";
/** Цель луча: «НЕТ» на вопросе — на месте «ОБЪЕДИНИТЬ». */
export const FACES_NO_TARGET_ID = "faces:no";
/** Цель луча: «ИМЯ: … ▸» на вопросе — какое из разных имён оставить. */
export const FACES_NAME_TARGET_ID = "faces:name";
/** Цели луча ячеек сетки: `faces:cell:0` … `faces:cell:5` — отметить лицо для склейки. */
export const FACES_CELL_TARGET_PREFIX = "faces:cell:";

/** Какие лица на экране: встреченные сегодня, вся база, кандидаты на склейку; «без имени» — когда список открыл ТАРС. */
export type FacesFilter = "today" | "all" | "unnamed" | "candidates";

/** Следующая вкладка по кругу: сегодня → вся база → кандидаты → сегодня. */
export function nextFacesFilter(filter: FacesFilter): FacesFilter {
  if (filter === "today") return "all";
  if (filter === "all") return "candidates";
  return "today";
}

/** Надпись кнопки вкладок — куда она переключит. */
export function facesFilterButtonWords(filter: FacesFilter): string {
  if (filter === "today") return "ВСЯ БАЗА ▸";
  if (filter === "all") return "КАНДИДАТЫ ▸";
  return "◂ СЕГОДНЯ";
}
/** Перерисовка холста не чаще, мс: снимки страницы приходят по одному в течение доли секунды. */
export const REDRAW_MIN_MS = 200;
/** Итог склейки и подсказки держатся в строке состояния, мс. */
export const FACES_NOTE_MS = 10000;

const REF_W = 1280;
const REF_H = 720;
const SCALE = 0.75;
/** Ближе к оператору, чем экран задания (0,03 м) и его вкладка (0,04 м). */
const COVER_Z = 0.05;
/** Цели ячеек — перед экраном, за кнопками. */
const CELL_Z = COVER_Z + 0.005;
const TAB_Z = COVER_Z + 0.01;
const TAB_W_M = 0.9;
const TAB_H_M = 0.16;
const TAB_MARGIN_M = 0.04;
const TAB_CANVAS_W = 512;

const PAD = 24;
/** Ref px на метр крыла (4,8 м ↔ 1280 px): где на холсте лежат кнопки-меши. */
const HEAD_PX_PER_M = REF_W / 4.8;
const HINT_Y = 80;
const GRID_TOP = 104;
const GRID_BOTTOM = REF_H - 72;
const COLS = 3;
const ROWS = FACES_PER_PAGE / COLS;
/** Кандидатов подгружаем сразу целиком, но не больше шести страниц владельца (по 30): «стр. N/M» не прыгает. */
const CANDIDATES_PREFETCH_ROWS = 180;
const PHOTO = 184;
const CELL_W = (REF_W - PAD * 2) / COLS;
const CELL_H = (GRID_BOTTOM - GRID_TOP) / ROWS;

const BG = "#020a07";
const FG = "#39ff88";
const CYAN = "#33e0ff";
const AMBER = "#ffc94d";
const WHITE = "#e6f2f2";
const GREY = "#7a8a8a";
const BUTTON_EDGE = "#7ee8c8";

export interface FacesPanelOptions {
  /** Размер крыла, м (как у экранов ТАРС). */
  size: { width: number; height: number };
  /** Экран открыли, сменили «сегодня / вся база» или нужна следующая страница — запросить список с `offset`. */
  onRequest?: (filter: FacesFilter, offset: number) => void;
  /** На экране новая страница — запросить снимки этих лиц (без уже пришедших). */
  onPage?: (ids: string[]) => void;
  /** Оператор подтвердил склейку: `sourceIds` влить в `targetId`. */
  onMerge?: (targetId: string, sourceIds: string[]) => void;
}

/** Что на экране — для тестов и отладки со шлема. */
export interface FacesView {
  status: string;
  hint: string;
  titles: string[];
  /** Вторые строки подписей страницы: «N встреч · когда» или у кандидата «группа 2 · 87 % · …». */
  details: string[];
  /** Открытая вкладка. */
  filter: FacesFilter;
  page: number;
  pageCount: number;
  /** Отмеченные для склейки id, в порядке отметки. */
  selected: string[];
  /** Открыт вопрос «ОБЪЕДИНИТЬ?» (или склейка уже ушла). */
  confirming: boolean;
  /** План склейки на вопросе: цель, источники, имя. */
  plan: MergePlan | null;
}

export interface FacesPanelHandle {
  readonly object: THREE.Group;
  readonly mesh: THREE.Mesh;
  readonly tab: THREE.Mesh;
  readonly next: THREE.Mesh;
  readonly prev: THREE.Mesh;
  readonly filterButton: THREE.Mesh;
  readonly clearButton: THREE.Mesh;
  readonly mergeButton: THREE.Mesh;
  readonly yesButton: THREE.Mesh;
  readonly noButton: THREE.Mesh;
  readonly nameButton: THREE.Mesh;
  readonly cells: readonly THREE.Mesh[];
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Открыть экран (и спросить список через `onRequest`). */
  open(): void;
  close(): void;
  isOpen(): boolean;
  /** Запрос ушёл — «спрашиваю у робота…» до ответа. */
  showLoading(): void;
  /** Пришёл список или страница (`offset` > 0 — дописать к загруженным), либо отказ. */
  setList(list: FaceList): void;
  /** Список пришёл сам (ТАРС позвал `people_list`): открыть экран с ним, не спрашивая консоль заново. */
  present(list: FaceList): void;
  /** Пришёл снимок лица (`null` — снимка нет). */
  setPhoto(id: string, image: CanvasImageSource | null): void;
  /** Новый сеанс консоли (#6119): снимки страницы на экране, на которые ответ не пришёл, — спросить снова. */
  retryPhotos(): void;
  /** Ответ на склейку. */
  setMergeResult(result: FaceMergeResult): void;
  /** Кто спрашивает консоль: сцена создаёт экран раньше соединения (main.ts). */
  bind(handlers: Pick<FacesPanelOptions, "onRequest" | "onPage" | "onMerge">): void;
  select(id: string): boolean;
  tick(nowMs: number): void;
  view(): FacesView;
  resetRoom(): void;
  pagePhotos(): { id: string; title: string; image: CanvasImageSource | null }[];
  dispose(): void;
}

function canvasTexture(canvas: HTMLCanvasElement, name: string): THREE.CanvasTexture {
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = name;
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  return texture;
}

function drawButton(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D, label: string, edge: string): void {
  const line = 4;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "rgba(11, 20, 28, 0.92)";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = edge;
  ctx.lineWidth = edge === BUTTON_EDGE ? line : line * 2;
  ctx.strokeRect(line, line, canvas.width - line * 2, canvas.height - line * 2);
  ctx.fillStyle = edge === BUTTON_EDGE ? "#f4fffb" : edge;
  ctx.font = `bold ${Math.round(canvas.height * 0.5)}px monospace`;
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(label, canvas.width / 2, canvas.height / 2 + 1, canvas.width - 24);
}

interface Button {
  mesh: THREE.Mesh;
  draw: (label: string) => void;
}

function button(width: number, height: number, name: string, edge = BUTTON_EDGE): Button {
  const canvas = document.createElement("canvas");
  canvas.width = TAB_CANVAS_W;
  canvas.height = 2 * Math.round((TAB_CANVAS_W * height) / width / 2);
  const ctx = canvas.getContext("2d");
  const texture = canvasTexture(canvas, name);
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(width, height),
    new THREE.MeshBasicMaterial({
      map: texture,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      fog: false,
      toneMapped: false
    })
  );
  mesh.name = name;
  let drawn = "";
  const draw = (label: string): void => {
    if (label === drawn || !ctx) return;
    drawn = label;
    drawButton(canvas, ctx, label, edge);
    markTextureDirty(texture);
  };
  return { mesh, draw };
}

/** Снимок в квадрат «по центру, с обрезкой» — лицо не сплющено. */
function drawCover(ctx: CanvasRenderingContext2D, image: CanvasImageSource, x: number, y: number, size: number): void {
  const source = image as { width?: number; height?: number };
  const w = Number(source.width) || size;
  const h = Number(source.height) || size;
  const side = Math.min(w, h);
  ctx.drawImage(image, (w - side) / 2, (h - side) / 2, side, side, x, y, size, size);
}

/** Слово при числе: одно / два–четыре / пять и больше (11–14 — как пять). */
function plural(n: number, one: string, few: string, many: string): string {
  const tens = n % 100;
  const ones = n % 10;
  if (tens >= 11 && tens <= 14) return many;
  if (ones === 1) return one;
  if (ones >= 2 && ones <= 4) return few;
  return many;
}

const facesWord = (n: number): string => plural(n, "лицо", "лица", "лиц");

interface Note {
  text: string;
  warn: boolean;
  untilMs: number;
}

interface PanelState {
  list: FaceList | null;
  loading: boolean;
  page: number;
  photos: Map<string, CanvasImageSource | null>;
  /** Смещение страницы владельца, которую ждём; `null` — не ждём. */
  pendingOffset: number | null;
  /**
   * Страница не пришла — причина словами. `retry`: сбой связи или занятость (следующее листание спросит снова);
   * без `retry` — владелец страниц не умеет (служба лиц до #6051) или новых строк не дал. `null` — листается.
   */
  pagingStop: { words: string; retry: boolean } | null;
  /** Отмеченные для склейки, по id в порядке отметки (копии строк: отмечают и на других страницах). */
  selected: Map<string, FaceRow>;
  /** Вопрос «ОБЪЕДИНИТЬ?» открыт; `chosenName` — имя, которое выбрал оператор (`null` — по умолчанию). */
  confirm: { chosenName: string | null } | null;
  /** Склейка ушла — ждём ответ (кнопки вопроса спрятаны: второй раз не отправить). */
  merging: MergePlan | null;
  note: Note | null;
}

/** Список листается запросами со смещением: фильтр известен консоли (не поиск по имени), владелец страницы умеет. */
function pageable(list: FaceList | null, state: PanelState): boolean {
  return (
    list !== null &&
    list.ok &&
    (state.pagingStop === null || state.pagingStop.retry) &&
    (list.filter === "today" || list.filter === "all" || list.filter === "unnamed" || list.filter === "candidates")
  );
}

/** Сколько строк у списка: известное владельцу `total`, если листать можно, иначе — загруженные. */
function knownRows(state: PanelState): number {
  const list = state.list;
  if (!list || !list.ok) return 0;
  return pageable(list, state) ? Math.max(list.total, list.people.length) : list.people.length;
}

/** Раскладка «КАНДИДАТОВ» (#6103): группа не рвётся между страницами; у остальных списков — `null`, по шесть подряд. */
function candidatePages(state: PanelState): FacePages | null {
  const list = state.list;
  if (!list || !list.ok || list.filter !== "candidates") return null;
  return facePages(list.people, knownRows(state), true);
}

/** Страниц у списка на экране. */
function panelPageCount(state: PanelState): number {
  return candidatePages(state)?.count ?? facePageCount(knownRows(state));
}

/** Лица страницы на экране. */
function panelPageRows(state: PanelState): FaceRow[] {
  const list = state.list;
  if (!list || !list.ok) return [];
  const pages = candidatePages(state);
  return pages ? facesOnPages(list.people, pages, state.page) : facesOnPage(list.people, state.page);
}

function currentPlan(state: PanelState): MergePlan | null {
  return mergePlan([...state.selected.values()], state.confirm?.chosenName ?? null);
}

function filterWords(filter: string): string {
  if (filter === "all") return "ВСЯ БАЗА";
  if (filter === "unnamed") return "БЕЗ ИМЕНИ";
  if (filter === "candidates") return "КАНДИДАТЫ";
  return "СЕГОДНЯ";
}

function statusLine(state: PanelState, nowMs: number): string {
  if (state.merging) return "ОБЪЕДИНЯЮ…";
  if (state.confirm) return "ОБЪЕДИНИТЬ?";
  if (state.note && nowMs < state.note.untilMs) return state.note.text;
  if (state.loading && state.list === null) return "спрашиваю у робота…";
  if (state.list === null) return "списка ещё нет";
  if (!state.list.ok) return `НЕТ СПИСКА: ${faceReasonWords(state.list.reason)}`;
  const marked = state.selected.size > 0 ? ` · ОТМЕЧЕНО ${state.selected.size}` : "";
  if (state.list.filter === "name") {
    const found = state.list.people.length;
    return `ПОИСК «${state.list.query ?? "?"}»: ${found === 0 ? "никого" : `${found} ${facesWord(found)}`}${marked}`;
  }
  const which = filterWords(state.list.filter);
  const rows = knownRows(state);
  const candidates = state.list.filter === "candidates";
  if (rows === 0) return candidates ? `${which}: похожих лиц не нашёл` : `${which}: никого не встречал`;
  const pages = panelPageCount(state);
  const page = pages > 1 ? ` · стр. ${state.page + 1}/${pages}` : "";
  const count = state.list.groups;
  const groups = candidates && count !== null ? `${count} ${plural(count, "группа", "группы", "групп")}, ` : "";
  return `${which}: ${groups}${rows} ${facesWord(rows)}${page}${marked}`;
}

function hintLine(state: PanelState): string {
  if (state.confirm || !state.list || !state.list.ok) return "";
  if (state.pagingStop !== null) {
    return `дальше не листается: ${state.pagingStop.words}${state.pagingStop.retry ? " — листни ещё раз" : ""}`;
  }
  const n = state.selected.size;
  if (n === 0) {
    return state.list.filter === "candidates"
      ? "номер на снимке — группа похожих, % — сходство; отметь записи одного человека и «ОБЪЕДИНИТЬ»"
      : "луч на лицо — отметить дубли одного человека, потом «ОБЪЕДИНИТЬ»";
  }
  if (n === 1) return "отмечено 1 — отметь ещё запись того же человека (можно на другой странице)";
  return `отмечено ${n} — «ОБЪЕДИНИТЬ» сольёт их в одну запись`;
}

function drawCell(
  ctx: CanvasRenderingContext2D,
  row: FaceRow,
  photo: CanvasImageSource | null | undefined,
  x: number,
  y: number,
  marked: boolean,
  nowMs: number
): void {
  const photoX = x + (CELL_W - PHOTO) / 2;
  ctx.strokeStyle = marked ? AMBER : CYAN;
  ctx.lineWidth = marked ? 8 : 2;
  const edge = marked ? 5 : 1;
  ctx.strokeRect(photoX - edge, y - edge, PHOTO + edge * 2, PHOTO + edge * 2);
  if (photo) {
    drawCover(ctx, photo, photoX, y, PHOTO);
  } else {
    ctx.fillStyle = "#04140d";
    ctx.fillRect(photoX, y, PHOTO, PHOTO);
    ctx.fillStyle = GREY;
    ctx.font = "22px monospace";
    ctx.textAlign = "center";
    ctx.fillText(photo === null || !row.hasSnapshot ? "нет снимка" : "снимок…", x + CELL_W / 2, y + PHOTO / 2);
  }
  if (row.group !== null) {
    // Номер группы кандидатов (#6103) — в левом углу снимка, отметка — в правом.
    ctx.fillStyle = CYAN;
    ctx.fillRect(photoX, y, 44, 44);
    ctx.fillStyle = BG;
    ctx.font = "bold 30px monospace";
    ctx.textAlign = "center";
    ctx.fillText(String(row.group), photoX + 22, y + 23, 40);
  }
  if (marked) {
    // Отметка — жёлтый квадрат с галочкой в углу снимка: видна и на тёмном снимке.
    ctx.fillStyle = AMBER;
    ctx.fillRect(photoX + PHOTO - 44, y, 44, 44);
    ctx.fillStyle = BG;
    ctx.font = "bold 36px monospace";
    ctx.textAlign = "center";
    ctx.fillText("✓", photoX + PHOTO - 22, y + 23);
  }
  const caption = faceCaption(row, nowMs);
  ctx.textAlign = "center";
  ctx.fillStyle = row.name ? FG : AMBER;
  ctx.font = "bold 30px monospace";
  ctx.fillText(caption.title, x + CELL_W / 2, y + PHOTO + 36, CELL_W - 12);
  ctx.fillStyle = WHITE;
  ctx.font = "22px monospace";
  ctx.fillText(caption.detail, x + CELL_W / 2, y + PHOTO + 66, CELL_W - 12);
}

/** Вопрос «ОБЪЕДИНИТЬ?»: снимки отмеченных, кто остаётся и что перейдёт к нему. */
function drawConfirm(ctx: CanvasRenderingContext2D, state: PanelState, nowMs: number): void {
  const plan = currentPlan(state);
  const rows = [...state.selected.values()];
  ctx.fillStyle = BG;
  ctx.fillRect(PAD, GRID_TOP - 8, REF_W - PAD * 2, GRID_BOTTOM - GRID_TOP + 8);
  ctx.strokeStyle = AMBER;
  ctx.lineWidth = 3;
  ctx.strokeRect(PAD, GRID_TOP - 8, REF_W - PAD * 2, GRID_BOTTOM - GRID_TOP + 8);
  ctx.textAlign = "center";
  ctx.fillStyle = AMBER;
  ctx.font = "bold 38px monospace";
  const records = plural(rows.length, "ЗАПИСЬ", "ЗАПИСИ", "ЗАПИСЕЙ");
  ctx.fillText(`ОБЪЕДИНИТЬ ${rows.length} ${records} В ОДНУ?`, REF_W / 2, GRID_TOP + 36);
  const gap = 12;
  const size = Math.min(PHOTO, Math.floor((REF_W - PAD * 4 - gap * (rows.length - 1)) / Math.max(1, rows.length)));
  const rowWidth = rows.length * size + (rows.length - 1) * gap;
  const top = GRID_TOP + 76;
  rows.forEach((row, index) => {
    const x = (REF_W - rowWidth) / 2 + index * (size + gap);
    const photo = state.photos.get(row.id);
    const target = plan !== null && row.id === plan.targetId;
    ctx.strokeStyle = target ? AMBER : CYAN;
    ctx.lineWidth = target ? 6 : 2;
    ctx.strokeRect(x - 3, top - 3, size + 6, size + 6);
    if (photo) {
      drawCover(ctx, photo, x, top, size);
    } else {
      ctx.fillStyle = "#04140d";
      ctx.fillRect(x, top, size, size);
    }
    ctx.fillStyle = row.name ? FG : WHITE;
    ctx.font = `${size >= 120 ? 20 : 16}px monospace`;
    ctx.fillText(faceCaption(row, nowMs).title, x + size / 2, top + size + 22, size + gap);
    if (target) {
      ctx.fillStyle = AMBER;
      ctx.font = "bold 18px monospace";
      ctx.fillText("ОСТАНЕТСЯ", x + size / 2, top + size + 46, size + gap);
    }
  });
  const target = plan ? rows.find((row) => row.id === plan.targetId) : undefined;
  const textTop = top + size + 92;
  ctx.fillStyle = FG;
  ctx.font = "bold 30px monospace";
  const keeps = target ? faceCaption(target, nowMs).title : "?";
  ctx.fillText(`останется: ${keeps}`, REF_W / 2, textTop, REF_W - PAD * 4);
  ctx.fillStyle = WHITE;
  ctx.font = "22px monospace";
  ctx.fillText("встречи, снимки и голос перейдут к ней; бэкап записей — на роботе", REF_W / 2, textTop + 38);
  if (state.merging) {
    ctx.fillStyle = AMBER;
    ctx.fillText("объединяю — служба лиц на роботе…", REF_W / 2, textTop + 74);
  } else if (plan && plan.names.length > 1) {
    ctx.fillStyle = AMBER;
    ctx.fillText(`имена разные (${plan.names.join(", ")}) — «ИМЯ ▸» выбирает, какое оставить`, REF_W / 2, textTop + 74,
      REF_W - PAD * 4);
  }
}

function drawScreen(ctx: CanvasRenderingContext2D, state: PanelState, nowMs: number): void {
  ctx.save();
  ctx.scale(SCALE, SCALE);
  ctx.fillStyle = BG;
  ctx.fillRect(0, 0, REF_W, REF_H);
  ctx.strokeStyle = CYAN;
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, REF_W - 2, REF_H - 2);
  ctx.textBaseline = "middle";
  ctx.textAlign = "left";
  // Слева вверху лежит кнопка вкладок («ВСЯ БАЗА ▸» …), справа — вкладка «✕ ЛИЦА»: заголовок — между ними.
  const headLeft = Math.round((TAB_W_M + TAB_MARGIN_M * 2) * HEAD_PX_PER_M);
  ctx.fillStyle = CYAN;
  ctx.font = "bold 34px monospace";
  ctx.fillText("ЛИЦА", headLeft, 44);
  const noteWarns = state.note !== null && state.note.warn && nowMs < state.note.untilMs;
  const warn = state.confirm !== null || (state.list !== null && !state.list.ok) || noteWarns;
  ctx.fillStyle = warn ? AMBER : WHITE;
  ctx.font = "26px monospace";
  ctx.fillText(statusLine(state, nowMs), headLeft + 120, 44, REF_W - headLeft * 2 - 120);
  const hint = hintLine(state);
  if (hint) {
    ctx.textAlign = "center";
    ctx.fillStyle = state.pagingStop !== null ? AMBER : GREY;
    ctx.font = "22px monospace";
    ctx.fillText(hint, REF_W / 2, HINT_Y, REF_W - PAD * 2);
  }
  if (state.confirm) {
    drawConfirm(ctx, state, nowMs);
  } else {
    const people = panelPageRows(state);
    people.forEach((row, index) => {
      const x = PAD + (index % COLS) * CELL_W;
      const y = GRID_TOP + Math.floor(index / COLS) * CELL_H;
      drawCell(ctx, row, state.photos.get(row.id), x, y, state.selected.has(row.id), nowMs);
    });
    if (people.length === 0 && state.pendingOffset !== null) {
      ctx.textAlign = "center";
      ctx.fillStyle = WHITE;
      ctx.font = "26px monospace";
      ctx.fillText("спрашиваю у робота следующие…", REF_W / 2, (GRID_TOP + GRID_BOTTOM) / 2);
    }
  }
  ctx.restore();
}

export function createFacesPanel(opts: FacesPanelOptions): FacesPanelHandle {
  const group = new THREE.Group();
  group.name = "faces";
  const { width: W, height: H } = opts.size;

  const canvas = document.createElement("canvas");
  canvas.width = Math.round(REF_W * SCALE);
  canvas.height = Math.round(REF_H * SCALE);
  const ctx = canvas.getContext("2d");
  const texture = canvasTexture(canvas, "faces");
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide, toneMapped: false })
  );
  mesh.name = "faces_panel";
  mesh.scale.set(W, H, 1);
  mesh.position.z = COVER_Z;
  mesh.visible = false;
  group.add(mesh);

  const outerX = W / 2 - TAB_W_M / 2 - TAB_MARGIN_M;
  // Четыре кнопки низа — с равными промежутками: внутренние на трети от края до края внешних.
  const innerX = outerX / 3;
  const topY = H / 2 - TAB_H_M / 2 - TAB_MARGIN_M;
  const bottomY = -topY;
  const place = (item: Button, x: number, y: number): THREE.Mesh => {
    item.mesh.position.set(x, y, TAB_Z);
    item.mesh.visible = false;
    group.add(item.mesh);
    return item.mesh;
  };

  // Вкладка — правый верхний угол крыла: у «ГОЛОВЫ» вкладка в левом, они не спорят за луч.
  const tab = button(TAB_W_M, TAB_H_M, FACES_TOGGLE_TARGET_ID);
  place(tab, outerX, topY).visible = true;
  tab.draw("ЛИЦА ▸");
  // Кнопка вкладок — левый верхний угол, ровно поверх вкладки «ГОЛОВЫ»: открытый экран её закрывает, и луч не должен
  // попасть в неё сквозь экран.
  const filterButton = button(TAB_W_M, TAB_H_M, FACES_FILTER_TARGET_ID);
  place(filterButton, -outerX, topY);
  const prev = button(TAB_W_M, TAB_H_M, FACES_PREV_TARGET_ID);
  place(prev, -outerX, bottomY);
  const clearButton = button(TAB_W_M, TAB_H_M, FACES_CLEAR_TARGET_ID);
  place(clearButton, -innerX, bottomY);
  const mergeButton = button(TAB_W_M, TAB_H_M, FACES_MERGE_TARGET_ID, AMBER);
  place(mergeButton, innerX, bottomY);
  const next = button(TAB_W_M, TAB_H_M, FACES_NEXT_TARGET_ID);
  place(next, outerX, bottomY);
  // Вопрос: «ДА» — слева (где «◀ НАЗАД»), «НЕТ» — где «ОБЪЕДИНИТЬ»: двойное нажатие отменяет, а не объединяет.
  const yesButton = button(TAB_W_M, TAB_H_M, FACES_YES_TARGET_ID, AMBER);
  place(yesButton, -outerX, bottomY);
  const nameButton = button(TAB_W_M, TAB_H_M, FACES_NAME_TARGET_ID);
  place(nameButton, -innerX, bottomY);
  const noButton = button(TAB_W_M, TAB_H_M, FACES_NO_TARGET_ID);
  place(noButton, innerX, bottomY);
  yesButton.draw("ДА, ОБЪЕДИНИТЬ");
  noButton.draw("НЕТ");
  clearButton.draw("СБРОС ✕");
  prev.draw("◀ НАЗАД");

  // Ячейки сетки — цели луча без рисования (`visible: false` у материала: луч three.js его не проверяет); рамку
  // наведения мостик рисует по их размеру.
  const hitMaterial = new THREE.MeshBasicMaterial({ visible: false });
  const cellGeometry = new THREE.PlaneGeometry((CELL_W / REF_W) * W, (CELL_H / REF_H) * H);
  const cells = Array.from({ length: FACES_PER_PAGE }, (_, index) => {
    const cell = new THREE.Mesh(cellGeometry, hitMaterial);
    cell.name = `${FACES_CELL_TARGET_PREFIX}${index}`;
    const cx = PAD + (index % COLS) * CELL_W + CELL_W / 2;
    const cy = GRID_TOP - 8 + Math.floor(index / COLS) * CELL_H + CELL_H / 2;
    cell.position.set((cx / REF_W - 0.5) * W, (0.5 - cy / REF_H) * H, CELL_Z);
    cell.visible = false;
    group.add(cell);
    return cell;
  });

  const state: PanelState = {
    list: null,
    loading: false,
    page: 0,
    photos: new Map(),
    pendingOffset: null,
    pagingStop: null,
    selected: new Map(),
    confirm: null,
    merging: null,
    note: null
  };
  let onRequest = opts.onRequest;
  let onPage = opts.onPage;
  let onMerge = opts.onMerge;
  let filter: FacesFilter = "today";
  let opened = false;
  let dirty = false;
  let lastDrawMs = -Infinity;

  const pageCount = (): number => panelPageCount(state);
  const pageRows = (): FaceRow[] => panelPageRows(state);

  function redraw(nowMs: number): void {
    dirty = false;
    lastDrawMs = nowMs;
    if (!ctx) return;
    drawScreen(ctx, state, Date.now());
    markTextureDirty(texture);
  }

  function sync(): void {
    const asking = opened && state.confirm !== null;
    const browsing = opened && !asking;
    mesh.visible = opened;
    tab.draw(opened ? "✕ ЛИЦА" : "ЛИЦА ▸");
    filterButton.mesh.visible = browsing;
    filterButton.draw(facesFilterButtonWords(filter));
    const pages = pageCount();
    prev.mesh.visible = browsing && pages > 1;
    next.mesh.visible = browsing && pages > 1;
    if (pages > 1) next.draw(state.page >= pages - 1 ? "↺ В НАЧАЛО" : "ДАЛЕЕ ▶");
    clearButton.mesh.visible = browsing && state.selected.size > 0;
    mergeButton.mesh.visible = browsing && state.selected.size >= 2;
    mergeButton.draw(`ОБЪЕДИНИТЬ (${state.selected.size})`);
    const rows = pageRows();
    cells.forEach((cell, index) => {
      cell.visible = browsing && index < rows.length;
    });
    const plan = asking ? currentPlan(state) : null;
    yesButton.mesh.visible = asking && state.merging === null && plan !== null;
    noButton.mesh.visible = asking && state.merging === null;
    nameButton.mesh.visible = asking && state.merging === null && plan !== null && plan.names.length > 1;
    if (plan && plan.name) nameButton.draw(`ИМЯ: ${plan.name} ▸`);
    if (opened) redraw(performance.now());
  }

  function askPhotos(): void {
    if (!state.list || !state.list.ok) return;
    const ids = pageRows()
      .filter((row) => row.hasSnapshot && !state.photos.has(row.id))
      .map((row) => row.id);
    if (ids.length > 0) onPage?.(ids);
  }

  /**
   * Строк загружено меньше, чем нужно этой и следующей странице, — попросить следующие 30 у владельца. Кандидатов —
   * сразу до `CANDIDATES_PREFETCH_ROWS`: их страницы — группами, и без всего списка число страниц только оценка.
   */
  function ensureRows(): void {
    const list = state.list;
    if (!opened || !list || state.pendingOffset !== null || state.pagingStop !== null || !pageable(list, state)) return;
    const ahead = (state.page + 2) * FACES_PER_PAGE;
    const wanted = list.filter === "candidates" ? Math.max(ahead, CANDIDATES_PREFETCH_ROWS) : ahead;
    const needed = Math.min(list.total, wanted);
    if (list.people.length >= needed) return;
    state.pendingOffset = list.people.length;
    onRequest?.(list.filter as FacesFilter, list.people.length);
  }

  function note(textLine: string, warn: boolean): void {
    state.note = { text: textLine, warn, untilMs: Date.now() + FACES_NOTE_MS };
  }

  function requestFirstPage(): void {
    state.list = null;
    state.loading = true;
    state.page = 0;
    state.pendingOffset = null;
    state.pagingStop = null;
    sync();
    onRequest?.(filter, 0);
  }

  function open(): void {
    if (opened) return;
    opened = true;
    sync();
    onRequest?.(filter, 0);
  }

  function close(): void {
    if (!opened) return;
    opened = false;
    state.selected.clear();
    state.confirm = null;
    sync();
  }

  function turnPage(step: number): void {
    const pages = pageCount();
    if (!opened || pages <= 1) return;
    if (state.pagingStop?.retry) {
      // Страница не пришла из-за связи: листание спрашивает снова; пустую страницу не пропускаем.
      state.pagingStop = null;
      if (pageRows().length === 0) {
        sync();
        ensureRows();
        return;
      }
    }
    state.page = (state.page + step + pages) % pages;
    sync();
    askPhotos();
    ensureRows();
  }

  function toggleCell(index: number): void {
    const row = pageRows()[index];
    if (!row) return;
    if (state.selected.has(row.id)) {
      state.selected.delete(row.id);
    } else if (state.selected.size >= MERGE_MAX_SELECTED) {
      note(`за раз — не больше ${MERGE_MAX_SELECTED}`, true);
    } else {
      state.selected.set(row.id, row);
    }
    sync();
  }

  function confirmMerge(): void {
    const plan = currentPlan(state);
    if (!state.confirm || state.merging || plan === null) return;
    state.merging = plan;
    sync();
    onMerge?.(plan.targetId, plan.sourceIds);
  }

  function cycleName(): void {
    const plan = currentPlan(state);
    if (!state.confirm || state.merging || plan === null || plan.names.length < 2) return;
    const at = plan.names.findIndex((name) => name === plan.name);
    state.confirm = { chosenName: plan.names[(at + 1) % plan.names.length] };
    sync();
  }

  function setList(list: FaceList): void {
    const loaded = state.list;
    if (list.offset > 0) {
      // Страница владельца: дописать к загруженным. Чужая (устаревшая: сменили фильтр) — мимо.
      if (state.pendingOffset !== list.offset || !loaded || !loaded.ok || loaded.filter !== list.filter) return;
      state.pendingOffset = null;
      if (list.ok) {
        const before = loaded.people.length;
        state.list = appendFacePage(loaded, list);
        if (state.list.people.length === before) state.pagingStop = { words: "робот не дал новых строк", retry: false };
      } else if (list.reason === "bad_filter") {
        state.pagingStop = { words: "служба лиц на роботе ещё без страниц", retry: false };
      } else {
        state.pagingStop = { words: faceReasonWords(list.reason), retry: true };
      }
      sync();
      askPhotos();
      ensureRows();
      return;
    }
    state.list = list;
    state.loading = false;
    state.page = 0;
    state.pendingOffset = null;
    state.pagingStop = null;
    sync();
    if (opened) {
      askPhotos();
      ensureRows();
    }
  }

  function setMergeResult(result: FaceMergeResult): void {
    const plan = state.merging;
    if (!plan || plan.targetId !== result.targetId) return;
    state.merging = null;
    state.confirm = null;
    if (result.ok) {
      const target = state.selected.get(plan.targetId);
      if (state.list) state.list = applyFaceMerge(state.list, result, plan);
      for (const id of [plan.targetId, ...plan.sourceIds]) state.photos.delete(id);
      state.selected.clear();
      state.page = Math.min(state.page, pageCount() - 1);
      const keeps = result.name ?? (target ? faceCaption(target, Date.now()).title : plan.targetId);
      note(`ОБЪЕДИНЕНО: ${result.merged + 1} → ${keeps}`, false);
      if (state.list?.filter === "candidates") {
        // Группы после объединения другие (в группе осталось одно лицо — группы нет): спросить заново.
        requestFirstPage();
        return;
      }
      sync();
      askPhotos();
      ensureRows();
      return;
    }
    if (result.reason === "timeout") {
      // Служба могла склеить и не успеть ответить: список — заново, отметки сняты (их записи могли исчезнуть).
      state.selected.clear();
      note("служба лиц не ответила вовремя — список обновлён, проверь", true);
      requestFirstPage();
      return;
    }
    note(`НЕ ОБЪЕДИНИЛ: ${faceReasonWords(result.reason)}`, true);
    sync();
  }

  function selectBrowsing(id: string): boolean {
    if (id === FACES_FILTER_TARGET_ID) {
      filter = nextFacesFilter(filter);
      requestFirstPage();
      return true;
    }
    if (id === FACES_NEXT_TARGET_ID || id === FACES_PREV_TARGET_ID) {
      turnPage(id === FACES_NEXT_TARGET_ID ? 1 : -1);
      return true;
    }
    if (id === FACES_CLEAR_TARGET_ID) {
      state.selected.clear();
      sync();
      return true;
    }
    if (id === FACES_MERGE_TARGET_ID) {
      if (state.selected.size >= 2) {
        state.confirm = { chosenName: null };
        sync();
      }
      return true;
    }
    if (id.startsWith(FACES_CELL_TARGET_PREFIX)) {
      toggleCell(Number(id.slice(FACES_CELL_TARGET_PREFIX.length)));
      return true;
    }
    return false;
  }

  function selectAsking(id: string): boolean {
    if (id === FACES_YES_TARGET_ID) confirmMerge();
    else if (id === FACES_NAME_TARGET_ID) cycleName();
    else if (id === FACES_NO_TARGET_ID) {
      if (!state.merging) {
        state.confirm = null;
        sync();
      }
    } else return false;
    return true;
  }

  const allTargets: Array<{ id: string; object: THREE.Object3D }> = [
    { id: FACES_TOGGLE_TARGET_ID, object: tab.mesh },
    { id: FACES_NEXT_TARGET_ID, object: next.mesh },
    { id: FACES_PREV_TARGET_ID, object: prev.mesh },
    { id: FACES_FILTER_TARGET_ID, object: filterButton.mesh },
    { id: FACES_CLEAR_TARGET_ID, object: clearButton.mesh },
    { id: FACES_MERGE_TARGET_ID, object: mergeButton.mesh },
    { id: FACES_YES_TARGET_ID, object: yesButton.mesh },
    { id: FACES_NO_TARGET_ID, object: noButton.mesh },
    { id: FACES_NAME_TARGET_ID, object: nameButton.mesh },
    ...cells.map((cell) => ({ id: cell.name, object: cell as THREE.Object3D }))
  ];

  return {
    object: group,
    mesh,
    tab: tab.mesh,
    next: next.mesh,
    prev: prev.mesh,
    filterButton: filterButton.mesh,
    clearButton: clearButton.mesh,
    mergeButton: mergeButton.mesh,
    yesButton: yesButton.mesh,
    noButton: noButton.mesh,
    nameButton: nameButton.mesh,
    cells,
    targets: () => allTargets,
    open,
    close,
    isOpen: () => opened,
    showLoading(): void {
      state.loading = true;
      if (opened) sync();
    },
    setList,
    present(list: FaceList): void {
      filter = list.filter === "today" || list.filter === "candidates" ? list.filter : "all";
      opened = true;
      state.confirm = null;
      setList({ ...list, offset: 0 });
    },
    setPhoto(id: string, image: CanvasImageSource | null): void {
      state.photos.set(id, image);
      dirty = opened;
    },
    retryPhotos(): void {
      if (opened) askPhotos();
    },
    setMergeResult,
    bind(handlers): void {
      onRequest = handlers.onRequest;
      onPage = handlers.onPage;
      onMerge = handlers.onMerge;
    },
    select(id: string): boolean {
      if (id === FACES_TOGGLE_TARGET_ID) {
        if (opened) close();
        else open();
        return true;
      }
      if (!id.startsWith("faces:")) return false;
      if (!opened) return true;
      return state.confirm ? selectAsking(id) || true : selectBrowsing(id) || true;
    },
    tick(nowMs: number): void {
      if (state.note && Date.now() >= state.note.untilMs) {
        state.note = null;
        dirty = opened;
      }
      if (dirty && opened && nowMs - lastDrawMs >= REDRAW_MIN_MS) redraw(nowMs);
    },
    resetRoom() {
      close();
      filter = "today";
      state.photos.clear();
      state.selected.clear();
      state.list = state.pendingOffset = state.pagingStop = state.merging = state.note = state.confirm = null;
      state.page = 0;
      state.loading = false;
    },
    pagePhotos: () => (state.confirm ? [...state.selected.values()] : pageRows()).map(row => ({
      id: row.id,
      title: faceCaption(row, Date.now()).title,
      image: state.photos.get(row.id) ?? null
    })),
    view: () => ({
      status: statusLine(state, Date.now()),
      hint: hintLine(state),
      titles: pageRows().map((row) => faceCaption(row, Date.now()).title),
      details: pageRows().map((row) => faceCaption(row, Date.now()).detail),
      filter,
      page: state.page,
      pageCount: pageCount(),
      selected: [...state.selected.keys()],
      confirming: state.confirm !== null,
      plan: state.confirm ? currentPlan(state) : null
    }),
    dispose(): void {
      const cellObjects = new Set<THREE.Object3D>(cells);
      for (const item of [mesh, ...allTargets.map((target) => target.object as THREE.Mesh)]) {
        if (cellObjects.has(item)) continue;
        (item.material as THREE.MeshBasicMaterial).map?.dispose();
        (item.material as THREE.Material).dispose();
        item.geometry.dispose();
      }
      hitMaterial.dispose();
      cellGeometry.dispose();
    }
  };
}
