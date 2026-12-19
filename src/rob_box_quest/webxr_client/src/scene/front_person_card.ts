// Карточка «кто перед роботом» (#5767) у левого края видео главного экрана: снимок из базы лиц, имя, кличка и
// сколько раз робот его встречал; шапка — кто это для робота сейчас (перед роботом / адресат / в кадре, а адресат
// другой). Кого показать и когда — решает `state/front_person.ts` (main.ts), здесь — рисунок.
//
// Место: низ карточки — на трети высоты видео, а не в углу. В углу её резал край поля зрения, когда оператор смотрел
// на лицо у верхнего края кадра (запись шлема 18.12.2026, разбор bridgeqa), и на ней лежала строка кадра снизу. Над
// слоями пола её (и всё видео) поднимает сцена — `liftWallScreenOverFloor` (`wing_render_order.ts`).
//
// Один меш с холстом, дочерний к мешу главного экрана (как рамки детекций): карточка ложится на видео и уезжает вместе
// с ним в угол плана этажа. Холст перерисовывается, только когда меняется содержимое карточки (человек, сводка,
// снимок), — не на каждый кадр рамок. Карта у материала — с самого начала (#5805), параметры материала — как у
// галочки «РАМКИ»: программа шейдера та же, новой посреди сеанса нет. На миниатюре камеры в углу плана (#5766)
// карточки нет: там она меньше ладони и легла бы на галочку «ГЛУБИНА», которая на миниатюре внизу слева.

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { wrapText } from "../state/mind_feed";
import type { FrontPersonView, FrontRole } from "../state/front_person";

/** Ширина карточки — доля ширины видео. */
export const FRONT_CARD_WIDTH_FRACTION = 0.3;
/** Ширина : высота. */
export const FRONT_CARD_ASPECT = 3;
/** Видео уже этого, м (миниатюра в углу плана этажа), — карточки нет. */
export const FRONT_CARD_MIN_SCREEN_W_M = 2.4;
/**
 * Низ карточки — на этой доле высоты видео от нижнего края. Экран-стена 4,8 × 2,7 м в 3,9 м, глаза на 1,6 м: середина
 * карточки ~5° ниже взгляда прямо (в углу было ~15°) — видна, и когда оператор поднял голову к лицу у верха кадра.
 */
export const FRONT_CARD_BOTTOM_FRACTION = 0.3;
/** Над видео, м: выше рамок (0,01), подписей (0,012) и галочек (0,014). */
const CARD_Z = 0.016;
const MARGIN_M = 0.05;
const CANVAS_W = 768;
const CANVAS_H = CANVAS_W / FRONT_CARD_ASPECT;
const PAD = 12;
const PHOTO = CANVAS_H - 2 * PAD;
const TEXT_X = PAD + PHOTO + 22;
const TEXT_W = CANVAS_W - TEXT_X - PAD;
const EDGE = "#ffc94d"; // цвет рамки лица на видео (detection_overlay.ts): карточка — про то же лицо
/** Цвет шапки: адресат в кадре — зелёный, в кадре не адресат — янтарный, как рамка лица; адресата нет — как раньше. */
const HEADING_COLORS: Record<FrontRole, string> = { front: "#7ee8c8", addressee: "#39ff88", other: EDGE };

export interface FrontPersonCardOptions {
  /** Размер видео, м. */
  size: { width: number; height: number };
}

export interface FrontPersonCardView {
  visible: boolean;
  personId: string | null;
  /** Шапка: «ПЕРЕД РОБОТОМ», «АДРЕСАТ · ПЕРЕД РОБОТОМ» или «В КАДРЕ · НЕ АДРЕСАТ». */
  heading: string | null;
  title: string | null;
  epithet: string | null;
  details: string | null;
  /** Приметы (`FaceRow.look`); нет — `null`. */
  look: string | null;
  /** Снимок на карточке: есть / ждём / нет. */
  photo: "есть" | "ждём" | "нет" | null;
}

export interface FrontPersonCardHandle {
  /** Меш карточки — дочерний к мешу главного экрана (сцена добавляет). */
  readonly object: THREE.Mesh;
  /** Показать карточку (`null` — убрать). */
  show(view: FrontPersonView | null): void;
  /** Видео сменило размер (камера вставкой в углу плана, #5766). */
  setSize(width: number, height: number): void;
  view(): FrontPersonCardView;
  dispose(): void;
}

/** Снимок в квадрат «по центру, с обрезкой» — лицо не сплющено. */
function drawCover(ctx: CanvasRenderingContext2D, image: CanvasImageSource, x: number, y: number, size: number): void {
  const source = image as { width?: number; height?: number };
  const w = Number(source.width) || size;
  const h = Number(source.height) || size;
  const side = Math.min(w, h);
  ctx.drawImage(image, (w - side) / 2, (h - side) / 2, side, side, x, y, size, size);
}

/** Строка текста карточки: что, каким шрифтом и цветом, на какой высоте (базовая линия, px холста). */
export interface FrontCardRow {
  text: string;
  font: string;
  color: string;
  y: number;
}

/** Высота холста карточки, px (для тестов раскладки). */
export const FRONT_CARD_CANVAS_H = CANVAS_H;
/** Ширина колонки текста, px. */
export const FRONT_CARD_TEXT_W = TEXT_W;
const LOOK_FONT = "24px monospace";
const LOOK_LINE = 30;

/**
 * Строки текста карточки. Без примет — как было: шапка, имя, кличка, нижняя строка. С приметами (#6256, слово
 * владельца 18.12.2026: «приметы, во что одет, усы, причёска») имя и кличка чуть мельче, а под ними — «приметы: …»:
 * строка, если есть кличка, и две, если её нет; не поместилось — «…». `measure(text, font)` — ширина строки.
 */
export function frontCardRows(view: FrontPersonView, measure: (text: string, font: string) => number): FrontCardRow[] {
  const rows: FrontCardRow[] = [{ text: view.heading, font: "bold 26px monospace", color: HEADING_COLORS[view.role], y: PAD + 30 }];
  const look = view.look;
  if (look === null) {
    rows.push({ text: view.title, font: "bold 50px monospace", color: "#f4fffb", y: PAD + 96 });
    if (view.epithet !== null) rows.push({ text: view.epithet, font: "34px monospace", color: EDGE, y: PAD + 150 });
  } else {
    rows.push({ text: view.title, font: "bold 46px monospace", color: "#f4fffb", y: PAD + 86 });
    let y = PAD + 128;
    if (view.epithet !== null) {
      rows.push({ text: view.epithet, font: "30px monospace", color: EDGE, y });
      y += 38;
    }
    const lines = wrapText(`приметы: ${look}`, TEXT_W, view.epithet !== null ? 1 : 2, (s) => measure(s, LOOK_FONT));
    for (const line of lines) {
      rows.push({ text: line, font: LOOK_FONT, color: "#cfe3dc", y });
      y += LOOK_LINE;
    }
  }
  // В кадре не адресат — в нижней строке имя адресата, янтарным, как шапка.
  rows.push({ text: view.details, font: "30px monospace", color: view.role === "other" ? EDGE : "#b8d4cc", y: PAD + PHOTO - 14 });
  return rows;
}

function drawCard(ctx: CanvasRenderingContext2D, view: FrontPersonView): void {
  ctx.clearRect(0, 0, CANVAS_W, CANVAS_H);
  // Фон непрозрачный: сквозь полупрозрачный в симуляторе читалась строка видео под карточкой.
  ctx.fillStyle = "rgb(6, 14, 20)";
  ctx.fillRect(0, 0, CANVAS_W, CANVAS_H);
  ctx.strokeStyle = EDGE;
  ctx.lineWidth = 4;
  ctx.strokeRect(2, 2, CANVAS_W - 4, CANVAS_H - 4);

  ctx.fillStyle = "#101c24";
  ctx.fillRect(PAD, PAD, PHOTO, PHOTO);
  if (view.photo !== null) {
    drawCover(ctx, view.photo, PAD, PAD, PHOTO);
  } else {
    ctx.fillStyle = "#7f97a0";
    ctx.font = "26px monospace";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(view.photoPending ? "снимок…" : "нет снимка", PAD + PHOTO / 2, PAD + PHOTO / 2, PHOTO - 16);
  }

  ctx.textAlign = "left";
  ctx.textBaseline = "alphabetic";
  const measure = (text: string, font: string): number => {
    ctx.font = font;
    return ctx.measureText(text).width;
  };
  for (const row of frontCardRows(view, measure)) {
    ctx.fillStyle = row.color;
    ctx.font = row.font;
    ctx.fillText(row.text, TEXT_X, row.y, TEXT_W);
  }
}

export function createFrontPersonCard(opts: FrontPersonCardOptions): FrontPersonCardHandle {
  let { width, height } = opts.size;
  const canvas = document.createElement("canvas");
  canvas.width = CANVAS_W;
  canvas.height = CANVAS_H;
  const ctx = canvas.getContext("2d");
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "front-person-card";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1 / FRONT_CARD_ASPECT),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthWrite: false, toneMapped: false })
  );
  mesh.name = "front_person_card";
  mesh.visible = false;

  let shown: FrontPersonView | null = null;
  // Что нарисовано на холсте сейчас. Детектор теряет лицо на секунды (стенд 18.12: карточка уходила и возвращалась раз
  // в минуту-две) — вернулся тот же человек с тем же снимком: холст не перерисовываем и заново не заливаем (#5539).
  let drawn: { key: string; photo: CanvasImageSource | null } | null = null;

  function fits(): boolean {
    return width >= FRONT_CARD_MIN_SCREEN_W_M;
  }

  function layout(): void {
    const cardW = width * FRONT_CARD_WIDTH_FRACTION;
    mesh.scale.set(cardW, cardW, 1);
    const cardH = cardW / FRONT_CARD_ASPECT;
    mesh.position.set(-width / 2 + cardW / 2 + MARGIN_M, -height / 2 + height * FRONT_CARD_BOTTOM_FRACTION + cardH / 2, CARD_Z);
    mesh.visible = shown !== null && fits();
  }

  layout();

  return {
    object: mesh,
    show(view: FrontPersonView | null): void {
      shown = view;
      if (view !== null && ctx) {
        const key = [view.personId, view.heading, view.title, view.epithet ?? "", view.details, view.look ?? "", view.photoPending].join("|");
        if (drawn === null || drawn.key !== key || drawn.photo !== view.photo) {
          drawCard(ctx, view);
          markTextureDirty(texture);
          drawn = { key, photo: view.photo };
        }
      }
      mesh.visible = view !== null && fits();
    },
    setSize(newWidth: number, newHeight: number): void {
      if (newWidth === width && newHeight === height) return;
      width = newWidth;
      height = newHeight;
      layout();
    },
    view: () => ({
      visible: mesh.visible,
      personId: shown?.personId ?? null,
      heading: shown?.heading ?? null,
      title: shown?.title ?? null,
      epithet: shown?.epithet ?? null,
      details: shown?.details ?? null,
      look: shown?.look ?? null,
      photo: shown === null ? null : shown.photo !== null ? "есть" : shown.photoPending ? "ждём" : "нет"
    }),
    dispose(): void {
      texture.dispose();
      mesh.geometry.dispose();
      (mesh.material as THREE.Material).dispose();
    }
  };
}
