// Панель «КОД» на правом крыле (#6949, Ж4): живой код трека, который играет робот, — как у лайвкодера на экране за
// спиной.
//
// Строка на плеер деки (ударные, бас, пэд, лид, петли); раз в шестнадцать тактов робот переписывает несколько строк, и
// они подсвечены до следующей смены: видно, что именно поменялось в музыке. Справа вверху — часть формы («ДРОП 2»),
// строкой ниже — сет с номером трека или заказ словами. Карточку держит main.ts (`state/music_code.ts`), панель только
// рисует. Вкладка «КОД» в ряду над крылом (`wing_tabs.ts`) доступна, пока код звучит.
//
// Заливки. Холст 960×540 рисуется заново только с новой карточкой — раз в 20–30 с, не по кадрам (#5539). Материал — как
// у экрана «ЛИЦА»: программа шейдера та же, карта с самого начала (#5805).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { codeTokens, sectionWords, type CodeTone, type MusicCode } from "../state/music_code";

const REF_W = 1280;
const REF_H = 720;
const SCALE = 0.75;
/** Как у «НАБЛЮДЕНИЯ»: видна всегда одна панель крыла, спор глубины между ними невозможен. */
const COVER_Z = 0.04;
const PAD = 28;
const CODE_TOP = 116;
const CODE_BOTTOM = REF_H - 60;
/** Поле под номера строк. */
const GUTTER = 68;
const FONT_MAX = 44;
/** Мельче на крыле не читается: лишние строки — числом внизу. */
const FONT_MIN = 22;
const LINE_K = 1.34;

const BG = "#020a07";
const BLOCK_BG = "#04140d";
const CHANGED_BG = "#33290a";
const CYAN = "#33e0ff";
const YELLOW = "#ffc94d";
const WHITE = "#e6f2f2";
const GREY = "#7a8a8a";
const TONE_COLORS: Record<CodeTone, string> = {
  player: CYAN,
  sign: "#ff9ad5",
  call: "#39ff88",
  text: "#ffd98a",
  number: "#b9a6ff",
  note: GREY,
  plain: WHITE
};

export interface CodePanelOptions {
  /** Размер крыла, м (как у экранов ТАРС). */
  size: { width: number; height: number };
}

export interface CodePanelHandle {
  /** Группа экрана: позу (место и разворот крыла) задаёт сцена; видимость — ряд вкладок крыла. */
  readonly object: THREE.Group;
  readonly mesh: THREE.Mesh;
  /** Карточка играющего трека; `null` — код больше не звучит. */
  show(card: MusicCode | null): void;
  /** Код звучит — вкладка доступна. */
  available(): boolean;
  /** Что на экране (для тестов и отладки со шлема). */
  view(): { title: string; section: string; lines: string[]; changed: number[] } | null;
  dispose(): void;
}

/** Шрифт и число строк, которые помещаются: крупно, пока влезает; мельче `FONT_MIN` — не все строки. */
export function codeLayout(
  lines: readonly string[],
  width: number,
  height: number,
  widthAt: (line: string, px: number) => number
): { px: number; row: number; shown: number } {
  let widest = 1;
  for (const line of lines) widest = Math.max(widest, widthAt(line, FONT_MAX));
  const byWidth = (FONT_MAX * width) / widest;
  const byHeight = height / (Math.max(1, lines.length) * LINE_K);
  const px = Math.max(FONT_MIN, Math.floor(Math.min(FONT_MAX, byWidth, byHeight)));
  const row = px * LINE_K;
  const room = Math.floor(height / row);
  return { px, row, shown: lines.length <= room ? lines.length : room - 1 };
}

function drawCode(ctx: CanvasRenderingContext2D, card: MusicCode): void {
  const left = PAD + GUTTER;
  const width = REF_W - PAD - 12 - left;
  const { px, row, shown } = codeLayout(card.lines, width, CODE_BOTTOM - CODE_TOP, (line, size) => {
    ctx.font = `${size}px monospace`;
    return ctx.measureText(line).width;
  });
  const changed = new Set(card.changed);
  for (let n = 0; n < shown; n += 1) {
    const top = CODE_TOP + n * row;
    const base = top + row * 0.72;
    if (changed.has(n)) {
      ctx.fillStyle = CHANGED_BG;
      ctx.fillRect(PAD - 8, top, REF_W - 2 * PAD + 16, row);
      ctx.fillStyle = YELLOW;
      ctx.fillRect(PAD - 8, top, 8, row);
    }
    ctx.font = `${Math.round(px * 0.7)}px monospace`;
    ctx.fillStyle = changed.has(n) ? YELLOW : GREY;
    ctx.textAlign = "right";
    ctx.fillText(String(n + 1), left - 18, base);
    ctx.textAlign = "left";
    ctx.font = `${changed.has(n) ? "bold " : ""}${px}px monospace`;
    let x = left;
    for (const token of codeTokens(card.lines[n])) {
      ctx.fillStyle = TONE_COLORS[token.tone];
      ctx.fillText(token.text, x, base);
      x += ctx.measureText(token.text).width;
    }
  }
  if (shown < card.lines.length) {
    ctx.font = `${px}px monospace`;
    ctx.fillStyle = GREY;
    ctx.fillText(`… ещё ${card.lines.length - shown} строк`, left, CODE_TOP + shown * row + row * 0.72);
  }
}

function drawScreen(ctx: CanvasRenderingContext2D, card: MusicCode | null): void {
  ctx.save();
  ctx.setTransform(SCALE, 0, 0, SCALE, 0, 0);
  ctx.fillStyle = BG;
  ctx.fillRect(0, 0, REF_W, REF_H);
  ctx.textBaseline = "alphabetic";
  ctx.textAlign = "left";
  ctx.fillStyle = CYAN;
  ctx.font = "bold 34px monospace";
  ctx.fillText("КОД", PAD, 54);
  if (card === null) {
    ctx.fillStyle = GREY;
    ctx.font = "28px monospace";
    ctx.fillText("живой код не играет — скажи роботу «включи диджей-сет»", PAD, 140, REF_W - 2 * PAD);
    ctx.restore();
    return;
  }
  ctx.fillStyle = YELLOW;
  ctx.textAlign = "right";
  ctx.fillText(sectionWords(card.section), REF_W - PAD, 54, 700);
  ctx.textAlign = "left";
  ctx.fillStyle = WHITE;
  ctx.font = "26px monospace";
  ctx.fillText(card.title, PAD, 94, REF_W - 2 * PAD);
  ctx.fillStyle = BLOCK_BG;
  ctx.fillRect(PAD - 8, CODE_TOP, REF_W - 2 * PAD + 16, CODE_BOTTOM - CODE_TOP);
  drawCode(ctx, card);
  ctx.fillStyle = GREY;
  ctx.font = "22px monospace";
  const legend =
    card.changed.length > 0
      ? "жёлтым — строки, которые робот только что переписал"
      : "код играющего трека; на смене переписанные строки станут жёлтыми";
  ctx.fillText(legend, PAD, REF_H - 24, REF_W - 2 * PAD);
  ctx.restore();
}

export function createCodePanel(opts: CodePanelOptions): CodePanelHandle {
  const group = new THREE.Group();
  group.name = "code";
  group.visible = false;
  const canvas = document.createElement("canvas");
  canvas.width = Math.round(REF_W * SCALE);
  canvas.height = Math.round(REF_H * SCALE);
  const ctx = canvas.getContext("2d");
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "code";
  texture.generateMipmaps = false;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({ map: texture, side: THREE.DoubleSide, toneMapped: false })
  );
  mesh.name = "code_panel";
  mesh.scale.set(opts.size.width, opts.size.height, 1);
  mesh.position.z = COVER_Z;
  group.add(mesh);

  let current: MusicCode | null = null;
  function redraw(): void {
    if (!ctx) return;
    drawScreen(ctx, current);
    markTextureDirty(texture);
  }
  redraw();

  return {
    object: group,
    mesh,
    show(card: MusicCode | null): void {
      if (card === null && current === null) return;
      current = card;
      redraw();
    },
    available: () => current !== null,
    view: () =>
      current === null
        ? null
        : {
            title: current.title,
            section: sectionWords(current.section),
            lines: [...current.lines],
            changed: [...current.changed]
          },
    dispose(): void {
      texture.dispose();
      mesh.geometry.dispose();
      (mesh.material as THREE.Material).dispose();
    }
  };
}
