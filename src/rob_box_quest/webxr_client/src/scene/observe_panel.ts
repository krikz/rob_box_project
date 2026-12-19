// Панель «НАБЛЮДЕНИЕ» на правом крыле (#6158): итог «понаблюдай» — вопрос, ответ крупно, чем модель объяснила,
// решающая мозаика кадров и короткая история.
//
// Робот наблюдает по просьбе голосом или в чате («понаблюдай, курит ли он») и отвечает вслух; здесь оператор видит то
// же, на чём решила модель: мозаику вырезок по секундам. Итоги и мозаику держит main.ts (`state/observe.ts`), панель
// только рисует. Вкладка «НАБЛЮДЕНИЕ» в ряду над крылом (`wing_tabs.ts`) доступна с первого итога; новый итог открывает
// её сам (main.ts).
//
// Заливки. Холст 960×540 рисуется заново только при новом итоге или мозаике — не по кадрам (#5539). Материал — как у
// экрана «ЛИЦА»: программа шейдера та же, карта с самого начала (#5805).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { wrapText } from "../state/mind_feed";
import {
  observeAnswerWords,
  observeClock,
  observeDetails,
  type ObserveResult,
  type ObserveTone
} from "../state/observe";

const REF_W = 1280;
const REF_H = 720;
const SCALE = 0.75;
/** Ближе «ГОЛОВЫ» (0) и экрана задания (0,03 м), дальше «ЛИЦ» (0,05 м): видна всегда одна панель крыла. */
const COVER_Z = 0.04;
const PAD = 28;
const SPLIT_X = 600;
const MOSAIC_X = SPLIT_X + 20;
const MOSAIC_TOP = 92;
const MOSAIC_W = REF_W - MOSAIC_X - PAD;
const MOSAIC_H = REF_H - MOSAIC_TOP - 56;

const BG = "#020a07";
const BLOCK_BG = "#04140d";
const CYAN = "#33e0ff";
const WHITE = "#e6f2f2";
const GREY = "#7a8a8a";
const TONE_COLORS: Record<ObserveTone, string> = { yes: "#39ff88", no: CYAN, unclear: "#ffc94d", refused: "#ff6b6b" };

/** Что показать: итоги (новый первым) и картинка мозаики с её id. */
export interface ObserveView {
  results: readonly ObserveResult[];
  mosaic: { id: string; image: CanvasImageSource } | null;
}

export interface ObservePanelOptions {
  /** Размер крыла, м (как у экранов ТАРС). */
  size: { width: number; height: number };
}

export interface ObservePanelHandle {
  /** Группа экрана: позу (место и разворот крыла) задаёт сцена; видимость — ряд вкладок крыла. */
  readonly object: THREE.Group;
  readonly mesh: THREE.Mesh;
  /** Итоги и мозаика изменились — перерисовать. */
  show(view: ObserveView): void;
  /** Есть итог — вкладка доступна. */
  available(): boolean;
  /** Что на экране (для тестов и отладки со шлема). */
  view(): {
    answer: string | null;
    question: string | null;
    details: string | null;
    mosaic: "есть" | "ждём" | "нет" | null;
    history: string[];
  };
  dispose(): void;
}

/** Мозаика последнего итога: есть / ждём (итог с id есть, картинки ещё нет) / нет. */
function mosaicState(view: ObserveView): "есть" | "ждём" | "нет" | null {
  const latest = view.results[0];
  if (latest === undefined) return null;
  if (latest.id !== null && view.mosaic?.id === latest.id) return "есть";
  return latest.ok && latest.id !== null ? "ждём" : "нет";
}

/** Строка истории: «21:05 · НЕТ · Курит ли человек?». */
export function observeHistoryLine(item: ObserveResult): string {
  return `${observeClock(item.atMs)} · ${observeAnswerWords(item).word} · ${item.question || "—"}`;
}

/** Картинка целиком в рамку (без обрезки): мозаика — плитки по секундам, обрезать нельзя. */
function drawContain(ctx: CanvasRenderingContext2D, image: CanvasImageSource, x: number, y: number, w: number, h: number): void {
  const source = image as { width?: number; height?: number };
  const iw = Number(source.width) || w;
  const ih = Number(source.height) || h;
  const k = Math.min(w / iw, h / ih);
  const dw = iw * k;
  const dh = ih * k;
  ctx.drawImage(image, x + (w - dw) / 2, y + (h - dh) / 2, dw, dh);
}

function drawScreen(ctx: CanvasRenderingContext2D, view: ObserveView): void {
  ctx.save();
  ctx.setTransform(SCALE, 0, 0, SCALE, 0, 0);
  ctx.fillStyle = BG;
  ctx.fillRect(0, 0, REF_W, REF_H);
  ctx.textBaseline = "alphabetic";
  ctx.textAlign = "left";
  ctx.fillStyle = CYAN;
  ctx.font = "bold 34px monospace";
  ctx.fillText("НАБЛЮДЕНИЕ", PAD, 54);
  const latest = view.results[0];
  const measure = (s: string): number => ctx.measureText(s).width;
  if (latest === undefined) {
    ctx.fillStyle = GREY;
    ctx.font = "28px monospace";
    ctx.fillText("наблюдений ещё не было — скажи роботу «понаблюдай…»", PAD, 140, REF_W - 2 * PAD);
    ctx.restore();
    return;
  }
  ctx.fillStyle = GREY;
  ctx.font = "24px monospace";
  ctx.textAlign = "right";
  ctx.fillText(`${observeClock(latest.atMs)}${latest.id ? ` · ${latest.id}` : ""}`, REF_W - PAD, 54, 700);
  ctx.textAlign = "left";

  // Левая колонка: вопрос, ответ крупно, объяснение, подробности, история.
  ctx.fillStyle = BLOCK_BG;
  ctx.fillRect(PAD - 8, 76, SPLIT_X - PAD, REF_H - 76 - 24);
  ctx.fillStyle = WHITE;
  ctx.font = "30px monospace";
  let y = 118;
  for (const line of wrapText(latest.question || "—", SPLIT_X - 2 * PAD, 2, measure)) {
    ctx.fillText(line, PAD + 8, y);
    y += 38;
  }
  const answer = observeAnswerWords(latest);
  ctx.fillStyle = TONE_COLORS[answer.tone];
  ctx.font = "bold 84px monospace";
  ctx.fillText(answer.word, PAD + 8, y + 72, SPLIT_X - 2 * PAD);
  y += 120;
  ctx.fillStyle = WHITE;
  ctx.font = "28px monospace";
  for (const line of wrapText(latest.ok ? latest.evidence || "модель не объяснила" : "", SPLIT_X - 2 * PAD, 5, measure)) {
    ctx.fillText(line, PAD + 8, y);
    y += 36;
  }
  ctx.fillStyle = GREY;
  ctx.font = "24px monospace";
  ctx.fillText(observeDetails(latest), PAD + 8, y + 8, SPLIT_X - 2 * PAD);
  const history = view.results.slice(1, 4);
  let hy = REF_H - 48 - (history.length - 1) * 32;
  if (history.length > 0) {
    ctx.fillStyle = CYAN;
    ctx.font = "20px monospace";
    ctx.fillText("РАНЬШЕ", PAD + 8, hy - 36);
  }
  ctx.font = "22px monospace";
  for (const item of history) {
    ctx.fillStyle = TONE_COLORS[observeAnswerWords(item).tone];
    ctx.fillText(observeHistoryLine(item), PAD + 8, hy, SPLIT_X - 2 * PAD);
    hy += 32;
  }

  // Правая колонка: решающая мозаика.
  ctx.fillStyle = "#000000";
  ctx.fillRect(MOSAIC_X, MOSAIC_TOP, MOSAIC_W, MOSAIC_H);
  const state = mosaicState(view);
  if (state === "есть" && view.mosaic !== null) {
    drawContain(ctx, view.mosaic.image, MOSAIC_X, MOSAIC_TOP, MOSAIC_W, MOSAIC_H);
  } else {
    ctx.fillStyle = GREY;
    ctx.font = "28px monospace";
    ctx.textAlign = "center";
    ctx.fillText(state === "ждём" ? "мозаика…" : "без мозаики", MOSAIC_X + MOSAIC_W / 2, MOSAIC_TOP + MOSAIC_H / 2);
    ctx.textAlign = "left";
  }
  ctx.fillStyle = GREY;
  ctx.font = "20px monospace";
  ctx.fillText("кадры, на которых решила модель: в углу плитки — секунда наблюдения", MOSAIC_X, REF_H - 26, MOSAIC_W);
  ctx.restore();
}

export function createObservePanel(opts: ObservePanelOptions): ObservePanelHandle {
  const group = new THREE.Group();
  group.name = "observe";
  group.visible = false;
  const canvas = document.createElement("canvas");
  canvas.width = Math.round(REF_W * SCALE);
  canvas.height = Math.round(REF_H * SCALE);
  const ctx = canvas.getContext("2d");
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "observe";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide, toneMapped: false })
  );
  mesh.name = "observe_panel";
  mesh.scale.set(opts.size.width, opts.size.height, 1);
  mesh.position.z = COVER_Z;
  group.add(mesh);

  let current: ObserveView = { results: [], mosaic: null };
  function redraw(): void {
    if (!ctx) return;
    drawScreen(ctx, current);
    markTextureDirty(texture);
  }
  redraw();

  return {
    object: group,
    mesh,
    show(view: ObserveView): void {
      current = { results: [...view.results], mosaic: view.mosaic };
      redraw();
    },
    available: () => current.results.length > 0,
    view: () => {
      const latest = current.results[0];
      return {
        answer: latest ? observeAnswerWords(latest).word : null,
        question: latest ? latest.question : null,
        details: latest ? observeDetails(latest) : null,
        mosaic: mosaicState(current),
        history: current.results.slice(1, 4).map(observeHistoryLine)
      };
    },
    dispose(): void {
      texture.dispose();
      mesh.geometry.dispose();
      (mesh.material as THREE.Material).dispose();
    }
  };
}
