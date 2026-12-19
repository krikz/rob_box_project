// 3D-панель «ПОТОКИ» (issue #3150): что приходит с робота и сколько это стоит.
//
// Оператор по интернету выбирает профиль подписок (LAN / Интернет / Минимум /
// Свой), включает/выключает поток и крутит его частоту (max_hz), а рядом
// видит живые кбит/с и кадры в секунду по каждому потоку и сумму. Потоки названы
// словами оператора (state/bridge_words.ts, issue #5837), а не именами каталога.
//
// Техника как у пульта «ГОЛОС» (voice_pipeline_panel.ts): canvas → CanvasTexture на Plane-меше,
// каждая кнопка — отдельный прозрачный меш для PointerSystem (prefix `str:`).
// Состояние и транспорт живут в `SubscriptionManager` (state/), сцена только
// рисует `SubscriptionsView` и сообщает клики через `onStreamsAction`.
//
// Геометрия (issue #5550): пульт справа-внизу на +98°, под видеопанелью
// глубины (+108°); в 1,2 м от глаз и наклонён к ним. Потоки настраивают раз
// за сеанс, поэтому спереди стоит «ГОЛОС», а этот пульт — сбоку.
// Правила и числа — в console_layout.ts.
//
// Скрыть/показать: клавиша P на десктопе, в шлеме — кнопка «СКРЫТЬ» в углу
// пульта и вкладка «ПОКАЗАТЬ ПОТОКИ» на её месте (console_fold.ts, общие для
// всех пультов).

import * as THREE from "three";
import { markTextureDirty } from "./texture_uploads";
import { CONSOLE_AZIMUTH_DEG, CONSOLE_HEIGHT_M, consolePose, consoleWidthM } from "./console_layout";
import { consoleHideRectPx } from "./console_fold";
import { streamTitle } from "../state/bridge_words";
import {
  PROFILE_IDS,
  PROFILE_LABELS,
  type ProfileId,
  type SubscriptionsView
} from "../state/subscription_manager";

/**
 * Панель «ПОТОКИ» — пульт справа-внизу (issue #5550), под видеопанелью
 * глубины, наклонён к глазам (console_layout.ts). Раньше стояла за спиной
 * на +145° в 2,4 м.
 */
export const STREAMS_PANEL_ANGLE_DEG = CONSOLE_AZIMUTH_DEG.streams;
const CANVAS_W = 512;
const CANVAS_H = 640;
export const STREAMS_PANEL_H_M = CONSOLE_HEIGHT_M;
export const STREAMS_PANEL_W_M = consoleWidthM(CANVAS_W / CANVAS_H);

/** Префикс id кнопок панели в PointerSystem. */
export const STREAMS_TARGET_PREFIX = "str:";

export type StreamsAction =
  | { kind: "profile"; profile: ProfileId }
  | { kind: "toggle"; topic: string }
  | { kind: "rate"; topic: string };

export function streamsTargetId(action: StreamsAction): string {
  if (action.kind === "profile") return `${STREAMS_TARGET_PREFIX}profile:${action.profile}`;
  return `${STREAMS_TARGET_PREFIX}${action.kind}:${action.topic}`;
}

/** Разбор id цели; `null` — это не кнопка панели потоков. */
export function parseStreamsTargetId(id: string): StreamsAction | null {
  if (!id.startsWith(STREAMS_TARGET_PREFIX)) return null;
  const rest = id.slice(STREAMS_TARGET_PREFIX.length);
  const sep = rest.indexOf(":");
  if (sep <= 0) return null;
  const kind = rest.slice(0, sep);
  const arg = rest.slice(sep + 1);
  if (!arg) return null;
  if (kind === "profile") {
    const profile = PROFILE_IDS.find((p) => p === arg);
    return profile ? { kind: "profile", profile } : null;
  }
  if (kind === "toggle" || kind === "rate") return { kind, topic: arg };
  return null;
}

export interface Rect {
  x: number;
  y: number;
  w: number;
  h: number;
}

/**
 * Раскладка пульта. `rect` / `toggle` / `rate` — нарисованные кнопки; `hit`,
 * `toggleHit`, `rateHit` — цели для луча. Цель больше кнопки: она забирает
 * зазор до соседа, чтобы при восьми потоках строка 57 px (61 dmm) давала
 * цель 61 px (66 dmm) — норма от 64 dmm (issue #5550).
 */
export interface StreamsLayout {
  header: Rect;
  profiles: Array<{ profile: ProfileId; rect: Rect; hit: Rect }>;
  rows: Array<{ topic: string; toggle: Rect; rate: Rect; stats: Rect; toggleHit: Rect; rateHit: Rect }>;
}

/**
 * Шрифты пульта, px канваса. Один пиксель канваса 512×640 — 1,08 dmm; норма
 * текста — от 20 dmm, это 19 px.
 */
export const STREAMS_FONT_PX = {
  title: 28,
  total: 24,
  button: 21,
  stats: 20
} as const;

/** Раскладка в пикселях канваса. Чистая функция — тестируется без Three.js. */
export function computeStreamsLayout(topics: readonly string[], w = CANVAS_W, h = CANVAS_H): StreamsLayout {
  const pad = 8;
  // Правый конец строки заголовка занят кнопкой «СКРЫТЬ» (console_fold.ts).
  const hideRect = consoleHideRectPx(w, h, STREAMS_PANEL_W_M, STREAMS_PANEL_H_M);
  const header = { x: pad, y: pad, w: hideRect.x - 2 * pad, h: 56 };
  const profY = header.y + header.h + pad;
  const profH = 56;
  const profW = (w - pad * (PROFILE_IDS.length + 1)) / PROFILE_IDS.length;
  // Зазор между профилями и строками потоков: половину забирает цель профиля.
  const rowsGap = pad * 2;
  const profiles = PROFILE_IDS.map((profile, i) => {
    const rect = { x: pad + i * (profW + pad), y: profY, w: profW, h: profH };
    // Вверх цель не растёт: над профилями стоит кнопка «СКРЫТЬ».
    return { profile, rect, hit: { ...rect, h: profH + rowsGap / 2 } };
  });
  const rowsTop = profY + profH + rowsGap;
  // Шаг строки. До семи потоков — 64 px; при восьми — 61 px, и нарисованная
  // кнопка (шаг минус зазор) уже ниже нормы цели, поэтому цель — весь шаг.
  const rowH = topics.length > 0 ? Math.min(64, (h - rowsTop - pad) / topics.length) : 0;
  const rowGap = pad / 2;
  // Ширины: имя потока с меткой (самое длинное — «● цветная камера OAK», 20 знаков жирным 21 px), частота
  // («15 Гц»), остальное — цифрам трафика: «12.3 Мбит/с» шрифтом 20 px.
  const toggleW = Math.round(w * (268 / CANVAS_W));
  const rateW = Math.round(w * (79 / CANVAS_W));
  const rows = topics.map((topic, i) => {
    const y = rowsTop + i * rowH;
    const inner = rowH - rowGap;
    const toggle = { x: pad, y, w: toggleW, h: inner };
    const rate = { x: pad * 2 + toggleW, y, w: rateW, h: inner };
    return {
      topic,
      toggle,
      rate,
      stats: { x: pad * 3 + toggleW + rateW, y, w: w - (pad * 4 + toggleW + rateW), h: inner },
      // Цели соседних строк стыкуются без зазора и не пересекаются.
      toggleHit: { ...toggle, y: y - rowGap / 2, h: rowH },
      rateHit: { ...rate, y: y - rowGap / 2, h: rowH }
    };
  });
  return { header, profiles, rows };
}

export function formatKbps(kbps: number): string {
  if (!Number.isFinite(kbps) || kbps < 0.05) return "0 кбит/с";
  if (kbps < 10) return `${kbps.toFixed(1)} кбит/с`;
  if (kbps < 1000) return `${Math.round(kbps)} кбит/с`;
  return `${(kbps / 1000).toFixed(1)} Мбит/с`;
}

export function formatRate(maxHz: number | null): string {
  return maxHz === null ? "макс" : `${maxHz} Гц`;
}

/** Частота кадров потока: «8.9 к/с». */
export function formatFrameRate(fps: number): string {
  return `${fps.toFixed(1)} к/с`;
}

export interface StreamsPanelTarget {
  id: string;
  object: THREE.Object3D;
}

export interface StreamsPanelHandle {
  object: THREE.Group;
  setVisible(visible: boolean): void;
  isVisible(): boolean;
  targets(): StreamsPanelTarget[];
  /**
   * Перерисовать. Если набор потоков изменился, хит-меши пересобираются и
   * возвращается `true` — владелец сцены должен перерегистрировать цели.
   */
  render(view: SubscriptionsView): boolean;
  dispose(): void;
}

/** Сумма трафика в заголовке: смещение от левого края заголовка, px. */
const SUM_X = 180;

const COLORS = {
  panel: "rgba(10, 13, 17, 0.92)",
  accent: "#2ec27e",
  mute: "#8b98a5",
  text: "#d6dde5",
  idle: "rgba(28, 33, 39, 0.92)",
  off: "#1c2127"
};

export function createStreamsPanel(): StreamsPanelHandle {
  const canvas = document.createElement("canvas");
  canvas.width = CANVAS_W;
  canvas.height = CANVAS_H;
  const ctx2d = canvas.getContext("2d");
  if (!ctx2d) throw new Error("streams_panel: failed to acquire 2D context");
  const ctx: CanvasRenderingContext2D = ctx2d;
  const texture = new THREE.CanvasTexture(canvas);
  texture.name = "streams";
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;

  const group = new THREE.Group();
  group.renderOrder = 15; // ниже stream_menu (20)
  const pose = consolePose(STREAMS_PANEL_ANGLE_DEG);
  group.position.set(pose.position.x, pose.position.y, pose.position.z);
  group.rotation.set(pose.pitchRad, pose.yawRad, 0, "YXZ");

  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(STREAMS_PANEL_W_M, STREAMS_PANEL_H_M),
    new THREE.MeshBasicMaterial({ map: texture, transparent: true, depthTest: false })
  );
  mesh.renderOrder = 15;
  group.add(mesh);

  const hitMat = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0, depthTest: false });
  const hitMeshes = new Map<string, THREE.Mesh>();
  let topicsKey = "";

  function addHit(id: string, r: Rect): void {
    const sx = STREAMS_PANEL_W_M / CANVAS_W;
    const sy = STREAMS_PANEL_H_M / CANVAS_H;
    const m = new THREE.Mesh(new THREE.PlaneGeometry(r.w * sx, r.h * sy), hitMat);
    m.position.set(-STREAMS_PANEL_W_M / 2 + (r.x + r.w / 2) * sx, STREAMS_PANEL_H_M / 2 - (r.y + r.h / 2) * sy, 0.005);
    m.renderOrder = 16;
    group.add(m);
    hitMeshes.set(id, m);
  }

  function rebuildHits(layout: StreamsLayout): void {
    for (const m of hitMeshes.values()) {
      group.remove(m);
      m.geometry.dispose();
    }
    hitMeshes.clear();
    for (const p of layout.profiles) addHit(streamsTargetId({ kind: "profile", profile: p.profile }), p.hit);
    for (const row of layout.rows) {
      addHit(streamsTargetId({ kind: "toggle", topic: row.topic }), row.toggleHit);
      addHit(streamsTargetId({ kind: "rate", topic: row.topic }), row.rateHit);
    }
  }

  function drawButton(r: Rect, label: string, active: boolean, dim = false): void {
    ctx.fillStyle = active ? COLORS.accent : dim ? COLORS.off : COLORS.idle;
    ctx.fillRect(r.x, r.y, r.w, r.h);
    ctx.fillStyle = active ? "#0a0d11" : dim ? COLORS.mute : COLORS.text;
    ctx.font = `bold ${STREAMS_FONT_PX.button}px monospace`;
    ctx.textBaseline = "middle";
    // Длинная подпись ужимается по ширине кнопки, а не уходит под соседнюю.
    ctx.fillText(label, r.x + 8, r.y + r.h / 2, r.w - 16);
  }

  function draw(view: SubscriptionsView, layout: StreamsLayout): void {
    ctx.clearRect(0, 0, CANVAS_W, CANVAS_H);
    ctx.fillStyle = COLORS.panel;
    ctx.fillRect(0, 0, CANVAS_W, CANVAS_H);
    ctx.textBaseline = "middle";
    ctx.fillStyle = COLORS.accent;
    ctx.font = `bold ${STREAMS_FONT_PX.title}px monospace`;
    ctx.fillText("ПОТОКИ", layout.header.x + 4, layout.header.y + layout.header.h / 2);
    ctx.fillStyle = COLORS.text;
    ctx.font = `bold ${STREAMS_FONT_PX.total}px monospace`;
    // Сумма кончается у кнопки «СКРЫТЬ»: длинная строка ужимается, а не уходит под неё.
    ctx.fillText(
      `Σ ${formatKbps(view.totalKbps)}`,
      layout.header.x + SUM_X,
      layout.header.y + layout.header.h / 2,
      layout.header.w - SUM_X
    );
    for (const p of layout.profiles) drawButton(p.rect, PROFILE_LABELS[p.profile], view.profile === p.profile);
    for (const row of layout.rows) {
      const s = view.streams.find((x) => x.topic === row.topic);
      if (!s) continue;
      // Слой (глубина на экране-стене, #5785) подписан, пока стоит его галочка, хоть на пульте и выключен.
      const on = s.enabled || s.required === true;
      drawButton(row.toggle, `${on ? "●" : "○"} ${streamTitle(s.topic)}`, false, !on);
      drawButton(row.rate, formatRate(s.maxHz), false, !on);
      ctx.fillStyle = on ? COLORS.text : COLORS.mute;
      // Две строки по 20 px в кнопке 57 px: трафик и частота кадров потока.
      ctx.font = `${STREAMS_FONT_PX.stats}px monospace`;
      ctx.fillText(formatKbps(s.kbps), row.stats.x, row.stats.y + row.stats.h * 0.28, row.stats.w);
      ctx.fillText(formatFrameRate(s.fps), row.stats.x, row.stats.y + row.stats.h * 0.74, row.stats.w);
    }
    markTextureDirty(texture);
  }

  // Счётчики трафика приходят раз в секунду. Скрытую панель не
  // перерисовываем вовсе, видимую — только когда картинка изменилась:
  // каждая перерисовка — заливка 1,3 МБ на GPU (issue #5539).
  let lastView: SubscriptionsView | null = null;
  let drawnKey: string | null = null;

  function drawIfChanged(view: SubscriptionsView, layout: StreamsLayout): void {
    const key = JSON.stringify([
      view.profile,
      formatKbps(view.totalKbps),
      view.streams.map((s) => [s.topic, s.enabled, formatRate(s.maxHz), formatKbps(s.kbps), s.fps.toFixed(1)])
    ]);
    if (key === drawnKey) return;
    drawnKey = key;
    draw(view, layout);
  }

  function render(view: SubscriptionsView): boolean {
    const topics = view.streams.map((s) => s.topic);
    const layout = computeStreamsLayout(topics);
    const key = topics.join("|");
    const changed = key !== topicsKey;
    if (changed) {
      topicsKey = key;
      rebuildHits(layout);
    }
    lastView = view;
    if (group.visible) drawIfChanged(view, layout);
    return changed;
  }

  return {
    object: group,
    setVisible(visible: boolean): void {
      group.visible = visible;
      // Панель открыли — показываем свежие цифры, а не те, что были при закрытии.
      if (visible && lastView) {
        drawIfChanged(lastView, computeStreamsLayout(lastView.streams.map((s) => s.topic)));
      }
    },
    isVisible: () => group.visible,
    targets() {
      return [...hitMeshes.entries()].map(([id, object]) => ({ id, object }));
    },
    render,
    dispose() {
      for (const m of hitMeshes.values()) m.geometry.dispose();
      hitMat.dispose();
      texture.dispose();
      (mesh.material as THREE.Material).dispose();
      mesh.geometry.dispose();
    }
  };
}
