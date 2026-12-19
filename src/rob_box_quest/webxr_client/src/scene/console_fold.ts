// Сворачивание пультов мостика (issue #5550).
//
// Пульт закрывает пол за собой: цель навигации туда не поставить, карту и
// лидар за ним не видно. Раньше в шлеме убирались только «ПОТОКИ» (вкладка
// над пультом), а «ГОЛОС» и тогдашние «РЕЖИМЫ» — никак. Пульта «РЕЖИМЫ» больше
// нет (#5844): ни одна его кнопка ничего не делала.
//
// У каждого пульта теперь одно и то же управление:
//   • кнопка «СКРЫТЬ» — в правом верхнем углу пульта, в строке заголовка,
//     там же, где у окна кнопка закрытия. Это дочерний меш пульта: он едет
//     вместе с пультом и прячется вместе с ним;
//   • вкладка «ПОКАЗАТЬ <ИМЯ>» — в том же углу, видна, пока пульт скрыт. Луч
//     после нажатия «СКРЫТЬ» остаётся на вкладке: вернуть пульт — второе
//     нажатие, руку двигать не нужно.
//
// Над верхней кромкой пульта места для вкладки нет: у «ГОЛОСА» там рамка
// экрана-стены и крыло ТАРС (bridge_layout.test.ts). Поэтому
// кнопка и вкладка стоят внутри прямоугольника пульта, а заголовки пультов
// оставляют под кнопку место (`consoleHideRectPx`).
//
// Какие пульты скрыты, запоминается в localStorage: оператор, который убрал
// «ПОТОКИ», не убирает их заново в каждом сеансе. Ключ `modes`, записанный до
// #5844, разбор пропускает: такого пульта нет.
//
// Геометрия, подписи и разбор id — чистые функции (tests/console_fold.test.ts).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import type { LayoutStorage } from "./panel_layout_store";

export type ConsoleKey = "voice" | "streams";

/** Пульты слева направо. */
export const CONSOLE_KEYS: ReadonlyArray<ConsoleKey> = ["voice", "streams"];

/** Имя пульта — то же, что написано в его заголовке. */
export const CONSOLE_NAMES: Readonly<Record<ConsoleKey, string>> = {
  voice: "ГОЛОС",
  streams: "ПОТОКИ"
};

export type ConsoleFoldAction = "hide" | "show";

/** Префикс id целей указателя: `fold:<пульт>:<hide|show>`. */
export const CONSOLE_FOLD_TARGET_PREFIX = "fold:";

export function consoleFoldTargetId(key: ConsoleKey, action: ConsoleFoldAction): string {
  return `${CONSOLE_FOLD_TARGET_PREFIX}${key}:${action}`;
}

/** Разбор id цели; `null` — это не кнопка «СКРЫТЬ» и не вкладка «ПОКАЗАТЬ». */
export function parseConsoleFoldTargetId(id: string): { key: ConsoleKey; action: ConsoleFoldAction } | null {
  if (!id.startsWith(CONSOLE_FOLD_TARGET_PREFIX)) return null;
  const parts = id.slice(CONSOLE_FOLD_TARGET_PREFIX.length).split(":");
  if (parts.length !== 2) return null;
  const key = CONSOLE_KEYS.find((candidate) => candidate === parts[0]);
  const action = parts[1];
  if (!key || (action !== "hide" && action !== "show")) return null;
  return { key, action };
}

/** Подпись говорит, что сделает нажатие. */
export function consoleFoldLabel(key: ConsoleKey, action: ConsoleFoldAction): string {
  return action === "hide" ? "СКРЫТЬ" : `ПОКАЗАТЬ ${CONSOLE_NAMES[key]}`;
}

/**
 * Высота кнопки «СКРЫТЬ» и вкладки «ПОКАЗАТЬ …», м. На пульте (1,2 м от
 * глаз) это цель для луча в 67 dmm при норме от 64.
 */
export const CONSOLE_FOLD_H_M = 0.08;
/** Ширина кнопки «СКРЫТЬ», м. */
export const CONSOLE_HIDE_W_M = 0.16;
/** Ширина вкладки «ПОКАЗАТЬ …», м: в неё входит имя пульта. */
export const CONSOLE_SHOW_W_M = 0.36;
/** Отступ кнопки и вкладки от верхней и правой кромок пульта, м. */
export const CONSOLE_FOLD_INSET_M = 0.006;

export function consoleFoldWidthM(action: ConsoleFoldAction): number {
  return action === "hide" ? CONSOLE_HIDE_W_M : CONSOLE_SHOW_W_M;
}

/**
 * Центр кнопки или вкладки на плоскости пульта: смещение (вправо, вверх) от
 * центра пульта, м. Обе прижаты к правому верхнему углу — вкладка появляется
 * там, где была кнопка.
 */
export function consoleFoldOffset(
  action: ConsoleFoldAction,
  panelWidthM: number,
  panelHeightM: number
): { right: number; up: number } {
  return {
    right: panelWidthM / 2 - CONSOLE_FOLD_INSET_M - consoleFoldWidthM(action) / 2,
    up: panelHeightM / 2 - CONSOLE_FOLD_INSET_M - CONSOLE_FOLD_H_M / 2
  };
}

export interface FoldRect {
  x: number;
  y: number;
  w: number;
  h: number;
}

/**
 * Сколько места в правом верхнем углу канваса пульта занято кнопкой «СКРЫТЬ»
 * вместе с её отступами, px. Заголовок пульта кончается левее `w`, первый
 * ряд кнопок пульта начинается ниже `h`. Пиксели канваса пульта квадратные:
 * его ширина в метрах берётся из отношения сторон канваса (`consoleWidthM`).
 */
export function consoleHideReservePx(canvasH: number, panelHeightM: number): { w: number; h: number } {
  const pxPerMetre = canvasH / panelHeightM;
  return {
    w: (CONSOLE_HIDE_W_M + CONSOLE_FOLD_INSET_M) * pxPerMetre,
    h: (CONSOLE_FOLD_H_M + CONSOLE_FOLD_INSET_M) * pxPerMetre
  };
}

/** Место кнопки «СКРЫТЬ» на канвасе пульта, px. */
export function consoleHideRectPx(
  canvasW: number,
  canvasH: number,
  panelWidthM: number,
  panelHeightM: number
): FoldRect {
  const pxPerMetreX = canvasW / panelWidthM;
  const pxPerMetreY = canvasH / panelHeightM;
  const w = CONSOLE_HIDE_W_M * pxPerMetreX;
  return {
    x: canvasW - CONSOLE_FOLD_INSET_M * pxPerMetreX - w,
    y: CONSOLE_FOLD_INSET_M * pxPerMetreY,
    w,
    h: CONSOLE_FOLD_H_M * pxPerMetreY
  };
}

// ───────────────────────── что скрыто: хранение ─────────────────────────

export const CONSOLE_FOLD_STORAGE_KEY = "rob_box_quest.console_folds.v1";

/** Разбор сохранённого списка скрытых пультов. Пусто или мусор — все пульты показаны. */
export function parseHiddenConsoles(raw: string | null): ConsoleKey[] {
  if (!raw) return [];
  try {
    const data = JSON.parse(raw) as { hidden?: unknown } | null;
    const hidden = data?.hidden;
    if (!Array.isArray(hidden)) return [];
    return CONSOLE_KEYS.filter((key) => hidden.includes(key));
  } catch {
    return [];
  }
}

export function serializeHiddenConsoles(hidden: readonly ConsoleKey[]): string {
  return JSON.stringify({ hidden: CONSOLE_KEYS.filter((key) => hidden.includes(key)) });
}

// ───────────────────────── three.js ─────────────────────────

/** Пульт, который можно свернуть. */
export interface FoldableConsole {
  /** Группа пульта: кнопка «СКРЫТЬ» становится её дочерним мешем. */
  object: THREE.Object3D;
  widthM: number;
  heightM: number;
  setVisible(visible: boolean): void;
  isVisible(): boolean;
}

export interface ConsoleFoldsHandle {
  /** Цели указателя: кнопки «СКРЫТЬ» и вкладки «ПОКАЗАТЬ …». */
  targets(): Array<{ id: string; object: THREE.Object3D }>;
  /** Вкладки «ПОКАЗАТЬ …» — их добавляют в ту же группу, где стоят пульты. */
  tabs(): THREE.Object3D[];
  setVisible(key: ConsoleKey, visible: boolean): void;
  /** Показать скрытый пульт или скрыть показанный. Возвращает, виден ли он теперь. */
  toggle(key: ConsoleKey): boolean;
  isVisible(key: ConsoleKey): boolean;
  /** Нажатие цели указателя. `false` — цель не наша, её разбирает кто-то другой. */
  handleSelect(id: string): boolean;
  /** Пульт переставили: поставить его вкладку туда же. */
  syncTab(key: ConsoleKey): void;
  /** Показать все пульты и забыть сохранённое (сброс раскладки). */
  showAll(): void;
  dispose(): void;
}

const COLORS = {
  button: "rgba(28, 33, 39, 0.92)",
  folded: "rgba(10, 40, 30, 0.92)",
  accent: "#2ec27e",
  mute: "#8b98a5",
  text: "#d6dde5"
};

/** Кнопка и вкладка лежат чуть выше кнопок пульта (те — на 0,005 м). */
const FOLD_Z_M = 0.006;
/** Кегль подписи — доля высоты: 0,034 м, то есть 28 dmm на пульте. */
const LABEL_HEIGHT_SHARE = 0.42;
const LABEL_PAD_PX = 16;

function drawLabel(canvas: HTMLCanvasElement, label: string, action: ConsoleFoldAction): void {
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  const w = canvas.width;
  const h = canvas.height;
  const folded = action === "show";
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = folded ? COLORS.folded : COLORS.button;
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = folded ? COLORS.accent : COLORS.mute;
  ctx.lineWidth = 4;
  ctx.strokeRect(2, 2, w - 4, h - 4);
  ctx.fillStyle = folded ? COLORS.accent : COLORS.text;
  let px = Math.floor(h * LABEL_HEIGHT_SHARE);
  ctx.font = `bold ${px}px monospace`;
  const textW = ctx.measureText(label).width;
  const room = w - 2 * LABEL_PAD_PX;
  if (textW > room && textW > 0) {
    px = Math.max(14, Math.floor((px * room) / textW));
    ctx.font = `bold ${px}px monospace`;
  }
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(label, w / 2, h / 2 + 2);
}

function labelMesh(key: ConsoleKey, action: ConsoleFoldAction): THREE.Mesh {
  const widthM = consoleFoldWidthM(action);
  const canvas = document.createElement("canvas");
  canvas.width = action === "hide" ? 256 : 512;
  canvas.height = Math.round((canvas.width * CONSOLE_FOLD_H_M) / widthM);
  drawLabel(canvas, consoleFoldLabel(key, action), action);
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "console-fold";
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  // Подпись не меняется: текстура заливается один раз, при прогреве сцены.
  markTextureDirty(texture);
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(widthM, CONSOLE_FOLD_H_M),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthTest: false })
  );
  mesh.name = consoleFoldTargetId(key, action);
  mesh.renderOrder = 17;
  return mesh;
}

/**
 * Кнопки «СКРЫТЬ» и вкладки «ПОКАЗАТЬ …» для пультов. Скрытые в прошлом
 * сеансе пульты (`storage`) скрываются сразу.
 */
export function createConsoleFolds(
  consoles: Readonly<Record<ConsoleKey, FoldableConsole>>,
  storage: LayoutStorage | null = null
): ConsoleFoldsHandle {
  const hideButtons = new Map<ConsoleKey, THREE.Mesh>();
  const showTabs = new Map<ConsoleKey, THREE.Mesh>();

  for (const key of CONSOLE_KEYS) {
    const target = consoles[key];
    const hideButton = labelMesh(key, "hide");
    const offset = consoleFoldOffset("hide", target.widthM, target.heightM);
    hideButton.position.set(offset.right, offset.up, FOLD_Z_M);
    target.object.add(hideButton);
    hideButtons.set(key, hideButton);
    showTabs.set(key, labelMesh(key, "show"));
  }

  function syncTab(key: ConsoleKey): void {
    const target = consoles[key];
    const tab = showTabs.get(key);
    if (!tab) return;
    // Вкладка живёт рядом с пультом, а не внутри него (иначе скрылась бы с
    // ним): ставим её в систему координат пульта вручную.
    const offset = consoleFoldOffset("show", target.widthM, target.heightM);
    tab.position
      .set(offset.right, offset.up, FOLD_Z_M)
      .applyQuaternion(target.object.quaternion)
      .add(target.object.position);
    tab.quaternion.copy(target.object.quaternion);
    tab.visible = !target.isVisible();
  }

  function save(): void {
    if (!storage) return;
    const hidden = CONSOLE_KEYS.filter((key) => !consoles[key].isVisible());
    if (hidden.length === 0) storage.removeItem(CONSOLE_FOLD_STORAGE_KEY);
    else storage.setItem(CONSOLE_FOLD_STORAGE_KEY, serializeHiddenConsoles(hidden));
  }

  function setVisible(key: ConsoleKey, visible: boolean): void {
    consoles[key].setVisible(visible);
    syncTab(key);
    save();
  }

  for (const key of parseHiddenConsoles(storage?.getItem(CONSOLE_FOLD_STORAGE_KEY) ?? null)) {
    consoles[key].setVisible(false);
  }
  for (const key of CONSOLE_KEYS) syncTab(key);

  return {
    targets() {
      const list: Array<{ id: string; object: THREE.Object3D }> = [];
      for (const key of CONSOLE_KEYS) {
        const hideButton = hideButtons.get(key);
        const showTab = showTabs.get(key);
        if (hideButton) list.push({ id: consoleFoldTargetId(key, "hide"), object: hideButton });
        if (showTab) list.push({ id: consoleFoldTargetId(key, "show"), object: showTab });
      }
      return list;
    },
    tabs: () => [...showTabs.values()],
    setVisible,
    toggle(key: ConsoleKey): boolean {
      setVisible(key, !consoles[key].isVisible());
      return consoles[key].isVisible();
    },
    isVisible: (key: ConsoleKey) => consoles[key].isVisible(),
    handleSelect(id: string): boolean {
      const parsed = parseConsoleFoldTargetId(id);
      if (!parsed) return false;
      setVisible(parsed.key, parsed.action === "show");
      return true;
    },
    syncTab,
    showAll(): void {
      for (const key of CONSOLE_KEYS) {
        consoles[key].setVisible(true);
        syncTab(key);
      }
      save();
    },
    dispose(): void {
      for (const mesh of [...hideButtons.values(), ...showTabs.values()]) {
        mesh.removeFromParent();
        mesh.geometry.dispose();
        const material = mesh.material as THREE.MeshBasicMaterial;
        material.map?.dispose();
        material.dispose();
      }
    }
  };
}
