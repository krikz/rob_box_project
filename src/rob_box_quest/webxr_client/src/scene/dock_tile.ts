// Плитка «СТАНЦИЯ» (#6302): мини-пульт докстанции — состояние стыковки и кнопки «НА СТАНЦИЮ» / «СО СТАНЦИИ» /
// «ОТМЕНА».
//
// Где стоит. Справа от центра, в полосе пультов (console_layout.ts: 1,2 м от глаз, наклон к ним), между полом перед
// роботом и пультом «ПОТОКИ»: центр (|азимут| ≤ 8°) остаётся полу, карте и цели навигации, правая кромка не заходит
// за наклонную левую кромку «ПОТОКОВ». Плитка висит от верхней кромки полосы пультов вниз — ниже рамки экрана-стены.
// Ездит по высоте вместе с группой пультов (якорь глаз). Проверка чисел — tests/bridge_layout.test.ts.
//
// Техника — как у пульта «ПОТОКИ» (streams_panel.ts): канвас → CanvasTexture на Plane-меше, каждая кнопка —
// прозрачный меш для PointerSystem (prefix `dock:`). Сцена транспорта не знает: нажатие уходит в
// `CaptainBridgeOptions.onDockCommand`, руль и команду решает main.ts. Пока стыковка идёт — вместо двух кнопок одна
// «ОТМЕНА» (её консоль принимает и без руля).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { CONSOLE_HEIGHT_M, consolePoint, consolePose, type ConsolePose } from "./console_layout";
import { DOCK_BUTTON_WORDS, DOCK_TITLE, type DockLevel, type DockView } from "../state/dock";

/** Команда плитки: встать на станцию, съехать, отменить. */
export type DockTileCommand = "dock" | "undock" | "cancel";

/** Префикс id кнопок плитки в PointerSystem. */
export const DOCK_TARGET_PREFIX = "dock:";

/** Азимут центра плитки, градусы (плюс — вправо). */
export const DOCK_TILE_AZIMUTH_DEG = 17;
/** Ширина плитки, м. */
export const DOCK_TILE_W_M = 0.26;

/** Канвас, px: 1200 px на метр плитки. */
export const DOCK_TILE_CANVAS_W = 312;
const PAD = 12;
/**
 * Кегли, px канваса: с 1,23 м (центр плитки) заголовок и надписи кнопок — 24 dmm, строка состояния — 23 dmm: как
 * текст пультов «ГОЛОС» и «ПОТОКИ» (норма — от 20 dmm, console_layout.dmm).
 */
export const DOCK_TILE_TITLE_PX = 36;
export const DOCK_TILE_STATE_PX = 34;
export const DOCK_TILE_BUTTON_PX = 36;
const TITLE_H = 44;
const STATE_LINE_H = 40;
/** Строк состояния: «НЕ ВСТАЛ: не вижу станцию» идёт в две. */
export const DOCK_TILE_STATE_LINES = 2;
/** Знаков в строке состояния кеглем ``DOCK_TILE_STATE_PX`` (моноширинный, 0,6 em). */
export const DOCK_TILE_STATE_LINE_CHARS = Math.floor((DOCK_TILE_CANVAS_W - 2 * PAD) / (0.6 * DOCK_TILE_STATE_PX));
/** Высота кнопки, px: цель луча — от 64 dmm (80 мм с 1,2 м). */
export const DOCK_TILE_BUTTON_H = 96;
const GAP = 10;

export interface PxRect {
  x: number;
  y: number;
  w: number;
  h: number;
}

/** Раскладка канваса: строки текста и кнопки сверху вниз. */
export const DOCK_TILE_LAYOUT = (() => {
  const titleY = PAD + TITLE_H / 2;
  const stateTop = PAD + TITLE_H + 6;
  const stateYs = Array.from({ length: DOCK_TILE_STATE_LINES }, (_, index) => stateTop + STATE_LINE_H * (index + 0.5));
  const firstButtonY = stateTop + STATE_LINE_H * DOCK_TILE_STATE_LINES + 12;
  const width = DOCK_TILE_CANVAS_W - 2 * PAD;
  const first: PxRect = { x: PAD, y: firstButtonY, w: width, h: DOCK_TILE_BUTTON_H };
  const second: PxRect = { x: PAD, y: firstButtonY + DOCK_TILE_BUTTON_H + GAP, w: width, h: DOCK_TILE_BUTTON_H };
  return { titleY, stateYs, first, second, height: second.y + second.h + PAD };
})();

export const DOCK_TILE_CANVAS_H = DOCK_TILE_LAYOUT.height;
export const DOCK_TILE_H_M = (DOCK_TILE_W_M * DOCK_TILE_CANVAS_H) / DOCK_TILE_CANVAS_W;

/** Поза плитки: на азимуте полосы пультов, верхней кромкой на верхней кромке полосы. */
export function dockTilePose(): ConsolePose {
  const band = consolePose(DOCK_TILE_AZIMUTH_DEG);
  const centre = consolePoint(band, 0, (CONSOLE_HEIGHT_M - DOCK_TILE_H_M) / 2);
  return { ...band, position: centre };
}

const COLORS: Record<DockLevel | "panel" | "edge" | "title" | "button" | "buttonText" | "off" | "mute", string> = {
  panel: "rgba(10, 13, 17, 0.92)",
  edge: "rgba(68, 221, 255, 0.55)",
  title: "#8b98a5",
  idle: "#8b98a5",
  ok: "#2ec27e",
  warn: "#f5c211",
  bad: "#ff6b6b",
  unknown: "#d6dde5",
  button: "rgba(28, 33, 39, 0.95)",
  buttonText: "#d6dde5",
  off: "#1c2127",
  mute: "#5d6875"
};

/** Строки состояния по словам: не длиннее ``DOCK_TILE_STATE_LINE_CHARS``, лишнее — в последнюю (канвас ужмёт). */
export function dockStateLines(line: string): string[] {
  const lines: string[] = [];
  for (const word of line.trim().split(/\s+/).filter(Boolean)) {
    const last = lines.length - 1;
    if (last >= 0 && lines[last].length + 1 + word.length <= DOCK_TILE_STATE_LINE_CHARS) lines[last] += ` ${word}`;
    else if (lines.length < DOCK_TILE_STATE_LINES) lines.push(word);
    else lines[last] += ` ${word}`;
  }
  return lines;
}

export interface DockTileTarget {
  id: string;
  object: THREE.Object3D;
}

export interface DockTileHandle {
  object: THREE.Group;
  targets(): DockTileTarget[];
  setView(view: DockView): void;
  /** Нажатие лучом: команда, если кнопка видна и доступна; иначе `null` (нажатие ничего не делает). */
  select(id: string): DockTileCommand | null;
  dispose(): void;
}

const IDLE_VIEW: DockView = { line: "", level: "idle", live: false, canSend: false };

export function createDockTile(): DockTileHandle {
  const canvas = document.createElement("canvas");
  canvas.width = DOCK_TILE_CANVAS_W;
  canvas.height = DOCK_TILE_CANVAS_H;
  const ctx2d = canvas.getContext("2d");
  if (!ctx2d) throw new Error("dock_tile: failed to acquire 2D context");
  const ctx: CanvasRenderingContext2D = ctx2d;
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "dock-tile";
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;

  const group = new THREE.Group();
  group.name = "dock-tile";
  group.renderOrder = 15;
  const pose = dockTilePose();
  group.position.set(pose.position.x, pose.position.y, pose.position.z);
  group.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");

  const plate = new THREE.Mesh(
    new THREE.PlaneGeometry(DOCK_TILE_W_M, DOCK_TILE_H_M),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthTest: false })
  );
  plate.renderOrder = 15;
  group.add(plate);

  const hitMaterial = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0, depthTest: false });
  const scale = DOCK_TILE_W_M / DOCK_TILE_CANVAS_W;
  function hit(id: string, rect: PxRect): THREE.Mesh {
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(rect.w * scale, rect.h * scale), hitMaterial);
    mesh.name = id;
    mesh.position.set(
      -DOCK_TILE_W_M / 2 + (rect.x + rect.w / 2) * scale,
      DOCK_TILE_H_M / 2 - (rect.y + rect.h / 2) * scale,
      0.005
    );
    mesh.renderOrder = 16;
    group.add(mesh);
    return mesh;
  }
  const buttons: Record<DockTileCommand, THREE.Mesh> = {
    dock: hit(`${DOCK_TARGET_PREFIX}dock`, DOCK_TILE_LAYOUT.first),
    undock: hit(`${DOCK_TARGET_PREFIX}undock`, DOCK_TILE_LAYOUT.second),
    cancel: hit(`${DOCK_TARGET_PREFIX}cancel`, DOCK_TILE_LAYOUT.first)
  };

  let view: DockView = IDLE_VIEW;
  let shownKey = "";

  function drawButton(rect: PxRect, label: string, enabled: boolean, hot = false): void {
    ctx.fillStyle = !enabled ? COLORS.off : hot ? "#7a1d1d" : COLORS.button;
    ctx.fillRect(rect.x, rect.y, rect.w, rect.h);
    ctx.strokeStyle = enabled ? (hot ? COLORS.bad : COLORS.edge) : COLORS.mute;
    ctx.lineWidth = 3;
    ctx.strokeRect(rect.x + 1.5, rect.y + 1.5, rect.w - 3, rect.h - 3);
    ctx.fillStyle = enabled ? COLORS.buttonText : COLORS.mute;
    ctx.font = `bold ${DOCK_TILE_BUTTON_PX}px monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(label, rect.x + rect.w / 2, rect.y + rect.h / 2, rect.w - 16);
    ctx.textAlign = "left";
  }

  function draw(): void {
    ctx.clearRect(0, 0, DOCK_TILE_CANVAS_W, DOCK_TILE_CANVAS_H);
    ctx.fillStyle = COLORS.panel;
    ctx.fillRect(0, 0, DOCK_TILE_CANVAS_W, DOCK_TILE_CANVAS_H);
    ctx.strokeStyle = COLORS.edge;
    ctx.lineWidth = 4;
    ctx.strokeRect(2, 2, DOCK_TILE_CANVAS_W - 4, DOCK_TILE_CANVAS_H - 4);
    // Цветная метка слева — тон состояния, как у плитки «УПРАВЛЕНИЕ».
    ctx.fillStyle = COLORS[view.level];
    ctx.fillRect(0, 0, 8, DOCK_TILE_CANVAS_H);
    ctx.textBaseline = "middle";
    ctx.fillStyle = COLORS.title;
    ctx.font = `bold ${DOCK_TILE_TITLE_PX}px monospace`;
    ctx.fillText(DOCK_TITLE, PAD + 4, DOCK_TILE_LAYOUT.titleY, DOCK_TILE_CANVAS_W - 2 * PAD);
    ctx.fillStyle = COLORS[view.level];
    ctx.font = `bold ${DOCK_TILE_STATE_PX}px monospace`;
    dockStateLines(view.line).forEach((text, index) =>
      ctx.fillText(text, PAD + 4, DOCK_TILE_LAYOUT.stateYs[index], DOCK_TILE_CANVAS_W - 2 * PAD - 4)
    );
    if (view.live) {
      drawButton(DOCK_TILE_LAYOUT.first, DOCK_BUTTON_WORDS.cancel, true, true);
    } else {
      drawButton(DOCK_TILE_LAYOUT.first, DOCK_BUTTON_WORDS.dock, view.canSend);
      drawButton(DOCK_TILE_LAYOUT.second, DOCK_BUTTON_WORDS.undock, view.canSend);
    }
    markTextureDirty(texture);
  }

  function setView(next: DockView): void {
    const key = JSON.stringify(next);
    if (key === shownKey) return;
    shownKey = key;
    view = next;
    buttons.cancel.visible = next.live;
    buttons.dock.visible = !next.live;
    buttons.undock.visible = !next.live;
    draw();
  }
  setView(IDLE_VIEW);

  return {
    object: group,
    targets: () => (Object.values(buttons) as THREE.Mesh[]).map((mesh) => ({ id: mesh.name, object: mesh })),
    setView,
    select(id: string): DockTileCommand | null {
      if (!id.startsWith(DOCK_TARGET_PREFIX)) return null;
      const command = id.slice(DOCK_TARGET_PREFIX.length) as DockTileCommand;
      if (command === "cancel") return view.live ? "cancel" : null;
      if (command === "dock" || command === "undock") return !view.live && view.canSend ? command : null;
      return null;
    },
    dispose(): void {
      texture.dispose();
      plate.geometry.dispose();
      (plate.material as THREE.Material).dispose();
      for (const mesh of Object.values(buttons)) mesh.geometry.dispose();
      hitMaterial.dispose();
    }
  };
}
