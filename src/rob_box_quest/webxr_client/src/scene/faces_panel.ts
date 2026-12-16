// Экран «ЛИЦА» на крыле ТАРС 2 (ADR-0135, #6033): кого робот встречал сегодня — снимок, имя или «незнакомец»,
// сколько встреч и когда.
//
// Владелец в прогоне 16.12 просил ТАРС «выведи лица — на каком экране»: экрана лиц в шлеме не было. Данные — у
// владельца лиц на роботе (`/perception/people`, те же, что в пульте Telegram); консоль отвечает событиями
// `face_list` / `face_photo` (`state/faces.ts`).
//
// Где. Поза «ГОЛОВЫ» (правое крыло), ближе к оператору, чем экран задания: открытый экран закрывает крыло. Вкладка
// «ЛИЦА ▸» — в правом верхнем углу крыла (у «ГОЛОВЫ» вкладка слева), видна всегда; открытый экран — «✕ ЛИЦА».
// Открыли — сцена зовёт `onOpen` (команда `face_list`), листнули — `onPage` (снимки этой страницы).
//
// Заливки. Холст 960×540 перерисовывается по событию (список, снимок, страница), а не по кадрам; снимки страницы
// приходят пачкой — перерисовка не чаще раза в `REDRAW_MIN_MS` (одна заливка через планировщик до кадра, #5539).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import {
  FACES_PER_PAGE,
  faceCaption,
  facePageCount,
  faceReasonWords,
  facesOnPage,
  type FaceList,
  type FaceRow
} from "../state/faces";

/** Цель луча: вкладка «ЛИЦА ▸» / «✕ ЛИЦА». */
export const FACES_TOGGLE_TARGET_ID = "faces:toggle";
/** Цель луча: «ДАЛЕЕ ▶» — следующая страница (после последней — первая). */
export const FACES_NEXT_TARGET_ID = "faces:next";
/** Цель луча: «ВСЯ БАЗА ▸» / «◂ СЕГОДНЯ» — какие лица показывать (слово владельца 16.12: «посмотреть базу»). */
export const FACES_FILTER_TARGET_ID = "faces:filter";

/** Какие лица на экране: встреченные сегодня или вся база (владелец отдаёт до 30 последних за раз). */
export type FacesFilter = "today" | "all";
/** Перерисовка холста не чаще, мс: снимки страницы приходят по одному в течение доли секунды. */
export const REDRAW_MIN_MS = 200;

const REF_W = 1280;
const REF_H = 720;
const SCALE = 0.75;
/** Ближе к оператору, чем экран задания (0,03 м) и его вкладка (0,04 м). */
const COVER_Z = 0.05;
const TAB_Z = COVER_Z + 0.01;
const TAB_W_M = 0.9;
const TAB_H_M = 0.16;
const TAB_MARGIN_M = 0.04;
const TAB_CANVAS_W = 512;

const PAD = 24;
/** Ref px на метр крыла (4,8 м ↔ 1280 px): где на холсте лежат кнопки-меши. */
const HEAD_PX_PER_M = REF_W / 4.8;
const GRID_TOP = 104;
const GRID_BOTTOM = REF_H - 72;
const COLS = 3;
const ROWS = FACES_PER_PAGE / COLS;
const PHOTO = 184;

const BG = "#020a07";
const FG = "#39ff88";
const CYAN = "#33e0ff";
const AMBER = "#ffc94d";
const WHITE = "#e6f2f2";
const GREY = "#7a8a8a";

export interface FacesPanelOptions {
  /** Размер крыла, м (как у экранов ТАРС). */
  size: { width: number; height: number };
  /** Экран открыли или сменили «сегодня / вся база» — запросить список. */
  onRequest?: (filter: FacesFilter) => void;
  /** На экране новая страница — запросить снимки этих лиц (без уже пришедших). */
  onPage?: (ids: string[]) => void;
}

/** Что на экране — для тестов и отладки со шлема. */
export interface FacesView {
  status: string;
  titles: string[];
  page: number;
  pageCount: number;
}

export interface FacesPanelHandle {
  readonly object: THREE.Group;
  readonly mesh: THREE.Mesh;
  readonly tab: THREE.Mesh;
  readonly next: THREE.Mesh;
  readonly filterButton: THREE.Mesh;
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Открыть экран (и спросить список через `onRequest`). */
  open(): void;
  close(): void;
  isOpen(): boolean;
  /** Запрос ушёл — «спрашиваю у робота…» до ответа. */
  showLoading(): void;
  /** Пришёл список (или отказ). */
  setList(list: FaceList): void;
  /** Список пришёл сам (ТАРС позвал `people_list`): открыть экран с ним, не спрашивая консоль заново. */
  present(list: FaceList): void;
  /** Пришёл снимок лица (`null` — снимка нет). */
  setPhoto(id: string, image: CanvasImageSource | null): void;
  /** Кто спрашивает консоль: сцена создаёт экран раньше соединения (main.ts). */
  bind(handlers: Pick<FacesPanelOptions, "onRequest" | "onPage">): void;
  select(id: string): boolean;
  tick(nowMs: number): void;
  view(): FacesView;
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

function drawButton(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D, label: string): void {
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

function button(width: number, height: number, name: string): {
  mesh: THREE.Mesh;
  draw: (label: string) => void;
  texture: THREE.CanvasTexture;
} {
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
    drawButton(canvas, ctx, label);
    markTextureDirty(texture);
  };
  return { mesh, draw, texture };
}

/** Снимок в квадрат «по центру, с обрезкой» — лицо не сплющено. */
function drawCover(ctx: CanvasRenderingContext2D, image: CanvasImageSource, x: number, y: number, size: number): void {
  const source = image as { width?: number; height?: number };
  const w = Number(source.width) || size;
  const h = Number(source.height) || size;
  const side = Math.min(w, h);
  ctx.drawImage(image, (w - side) / 2, (h - side) / 2, side, side, x, y, size, size);
}

interface PanelState {
  list: FaceList | null;
  loading: boolean;
  page: number;
  photos: Map<string, CanvasImageSource | null>;
}

function statusLine(state: PanelState): string {
  if (state.loading && state.list === null) return "спрашиваю у робота…";
  if (state.list === null) return "списка ещё нет";
  if (!state.list.ok) return `НЕТ СПИСКА: ${faceReasonWords(state.list.reason)}`;
  if (state.list.filter === "name") {
    const found = state.list.people.length;
    return `ПОИСК «${state.list.query ?? "?"}»: ${found === 0 ? "никого" : `${found} лиц`}`;
  }
  const which = state.list.filter === "all" ? "ВСЯ БАЗА" : "СЕГОДНЯ";
  if (state.list.people.length === 0) return `${which}: никого не встречал`;
  const more = state.list.total > state.list.people.length ? ` (всего ${state.list.total})` : "";
  return `${which}: ${state.list.people.length} лиц${more}`;
}

function drawCell(
  ctx: CanvasRenderingContext2D,
  row: FaceRow,
  photo: CanvasImageSource | null | undefined,
  x: number,
  y: number,
  width: number,
  nowMs: number
): void {
  const photoX = x + (width - PHOTO) / 2;
  ctx.strokeStyle = CYAN;
  ctx.lineWidth = 2;
  ctx.strokeRect(photoX - 1, y - 1, PHOTO + 2, PHOTO + 2);
  if (photo) {
    drawCover(ctx, photo, photoX, y, PHOTO);
  } else {
    ctx.fillStyle = "#04140d";
    ctx.fillRect(photoX, y, PHOTO, PHOTO);
    ctx.fillStyle = GREY;
    ctx.font = "22px monospace";
    ctx.textAlign = "center";
    ctx.fillText(photo === null || !row.hasSnapshot ? "нет снимка" : "снимок…", x + width / 2, y + PHOTO / 2);
  }
  const caption = faceCaption(row, nowMs);
  ctx.textAlign = "center";
  ctx.fillStyle = row.name ? FG : AMBER;
  ctx.font = "bold 30px monospace";
  ctx.fillText(caption.title, x + width / 2, y + PHOTO + 36, width - 12);
  ctx.fillStyle = WHITE;
  ctx.font = "22px monospace";
  ctx.fillText(caption.detail, x + width / 2, y + PHOTO + 66, width - 12);
}

function drawScreen(ctx: CanvasRenderingContext2D, state: PanelState, pageCount: number, nowMs: number): void {
  ctx.save();
  ctx.scale(SCALE, SCALE);
  ctx.fillStyle = BG;
  ctx.fillRect(0, 0, REF_W, REF_H);
  ctx.strokeStyle = CYAN;
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, REF_W - 2, REF_H - 2);
  ctx.textBaseline = "middle";
  ctx.textAlign = "left";
  // Слева вверху лежит кнопка «ВСЯ БАЗА ▸», справа — вкладка «✕ ЛИЦА»: заголовок — между ними.
  const headLeft = Math.round((TAB_W_M + TAB_MARGIN_M * 2) * HEAD_PX_PER_M);
  ctx.fillStyle = CYAN;
  ctx.font = "bold 34px monospace";
  ctx.fillText("ЛИЦА", headLeft, 44);
  ctx.fillStyle = state.list && !state.list.ok ? AMBER : WHITE;
  ctx.font = "26px monospace";
  ctx.fillText(statusLine(state), headLeft + 120, 44, REF_W - headLeft * 2 - 120);
  const people = state.list && state.list.ok ? facesOnPage(state.list.people, state.page) : [];
  const cellW = (REF_W - PAD * 2) / COLS;
  const cellH = (GRID_BOTTOM - GRID_TOP) / ROWS;
  people.forEach((row, index) => {
    const x = PAD + (index % COLS) * cellW;
    const y = GRID_TOP + Math.floor(index / COLS) * cellH;
    drawCell(ctx, row, state.photos.get(row.id), x, y, cellW, nowMs);
  });
  ctx.textAlign = "left";
  ctx.fillStyle = GREY;
  ctx.font = "22px monospace";
  const pages = pageCount > 1 ? `стр. ${state.page + 1}/${pageCount} · ` : "";
  ctx.fillText(`${pages}данные — у робота (служба лиц), как в Telegram`, PAD, REF_H - 34);
  ctx.restore();
}

export function createFacesPanel(opts: FacesPanelOptions): FacesPanelHandle {
  const group = new THREE.Group();
  group.name = "faces";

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
  mesh.scale.set(opts.size.width, opts.size.height, 1);
  mesh.position.z = COVER_Z;
  mesh.visible = false;
  group.add(mesh);

  // Вкладка — правый верхний угол крыла: у «ГОЛОВЫ» вкладка в левом, они не спорят за луч.
  const tab = button(TAB_W_M, TAB_H_M, FACES_TOGGLE_TARGET_ID);
  tab.mesh.position.set(
    opts.size.width / 2 - TAB_W_M / 2 - TAB_MARGIN_M,
    opts.size.height / 2 - TAB_H_M / 2 - TAB_MARGIN_M,
    TAB_Z
  );
  group.add(tab.mesh);
  tab.draw("ЛИЦА ▸");

  const next = button(TAB_W_M, TAB_H_M, FACES_NEXT_TARGET_ID);
  next.mesh.position.set(
    opts.size.width / 2 - TAB_W_M / 2 - TAB_MARGIN_M,
    -(opts.size.height / 2 - TAB_H_M / 2 - TAB_MARGIN_M),
    TAB_Z
  );
  next.mesh.visible = false;
  group.add(next.mesh);

  // «ВСЯ БАЗА ▸» — левый верхний угол, ровно поверх вкладки «ГОЛОВЫ»: открытый экран её закрывает, и луч не должен
  // попасть в неё сквозь экран.
  const filterButton = button(TAB_W_M, TAB_H_M, FACES_FILTER_TARGET_ID);
  filterButton.mesh.position.set(
    -(opts.size.width / 2 - TAB_W_M / 2 - TAB_MARGIN_M),
    opts.size.height / 2 - TAB_H_M / 2 - TAB_MARGIN_M,
    TAB_Z
  );
  filterButton.mesh.visible = false;
  group.add(filterButton.mesh);

  const state: PanelState = { list: null, loading: false, page: 0, photos: new Map() };
  let onRequest = opts.onRequest;
  let onPage = opts.onPage;
  let filter: FacesFilter = "today";
  let opened = false;
  let dirty = false;
  let lastDrawMs = -Infinity;

  const pageCount = (): number => (state.list && state.list.ok ? facePageCount(state.list.people.length) : 1);

  function redraw(nowMs: number): void {
    dirty = false;
    lastDrawMs = nowMs;
    if (!ctx) return;
    drawScreen(ctx, state, pageCount(), Date.now());
    markTextureDirty(texture);
  }

  function sync(): void {
    mesh.visible = opened;
    tab.draw(opened ? "✕ ЛИЦА" : "ЛИЦА ▸");
    filterButton.mesh.visible = opened;
    filterButton.draw(filter === "today" ? "ВСЯ БАЗА ▸" : "◂ СЕГОДНЯ");
    const pages = pageCount();
    next.mesh.visible = opened && pages > 1;
    if (pages > 1) next.draw(state.page === pages - 1 ? "↺ В НАЧАЛО" : "ДАЛЕЕ ▶");
    if (opened) redraw(performance.now());
  }

  function askPhotos(): void {
    if (!state.list || !state.list.ok) return;
    const ids = facesOnPage(state.list.people, state.page)
      .filter((row) => row.hasSnapshot && !state.photos.has(row.id))
      .map((row) => row.id);
    if (ids.length > 0) onPage?.(ids);
  }

  function open(): void {
    if (opened) return;
    opened = true;
    sync();
    onRequest?.(filter);
  }

  function close(): void {
    if (!opened) return;
    opened = false;
    sync();
  }

  return {
    object: group,
    mesh,
    tab: tab.mesh,
    next: next.mesh,
    filterButton: filterButton.mesh,
    targets: () => [
      { id: FACES_TOGGLE_TARGET_ID, object: tab.mesh },
      { id: FACES_NEXT_TARGET_ID, object: next.mesh },
      { id: FACES_FILTER_TARGET_ID, object: filterButton.mesh }
    ],
    open,
    close,
    isOpen: () => opened,
    showLoading(): void {
      state.loading = true;
      if (opened) sync();
    },
    setList(list: FaceList): void {
      state.list = list;
      state.loading = false;
      state.page = 0;
      sync();
      if (opened) askPhotos();
    },
    present(list: FaceList): void {
      filter = list.filter === "today" ? "today" : "all";
      opened = true;
      state.list = list;
      state.loading = false;
      state.page = 0;
      sync();
      askPhotos();
    },
    setPhoto(id: string, image: CanvasImageSource | null): void {
      state.photos.set(id, image);
      dirty = opened;
    },
    bind(handlers): void {
      onRequest = handlers.onRequest;
      onPage = handlers.onPage;
    },
    select(id: string): boolean {
      if (id === FACES_TOGGLE_TARGET_ID) {
        if (opened) close();
        else open();
        return true;
      }
      if (id === FACES_FILTER_TARGET_ID) {
        if (opened) {
          filter = filter === "today" ? "all" : "today";
          state.list = null;
          state.loading = true;
          state.page = 0;
          sync();
          onRequest?.(filter);
        }
        return true;
      }
      if (id !== FACES_NEXT_TARGET_ID) return false;
      const pages = pageCount();
      if (opened && pages > 1) {
        state.page = (state.page + 1) % pages;
        sync();
        askPhotos();
      }
      return true;
    },
    tick(nowMs: number): void {
      if (dirty && opened && nowMs - lastDrawMs >= REDRAW_MIN_MS) redraw(nowMs);
    },
    view: () => ({
      status: statusLine(state),
      titles:
        state.list && state.list.ok
          ? facesOnPage(state.list.people, state.page).map((row) => faceCaption(row, Date.now()).title)
          : [],
      page: state.page,
      pageCount: pageCount()
    }),
    dispose(): void {
      for (const item of [mesh, tab.mesh, next.mesh, filterButton.mesh]) {
        (item.material as THREE.MeshBasicMaterial).map?.dispose();
        (item.material as THREE.Material).dispose();
        item.geometry.dispose();
      }
    }
  };
}
