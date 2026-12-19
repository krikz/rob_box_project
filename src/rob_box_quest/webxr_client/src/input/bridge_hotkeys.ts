// Глобальные хоткеи мостика (AV-25 / AV-27 / #3151 / #3150 / #5766) — чистое
// сопоставление «клавиша → действие», чтобы раскладку можно было проверить
// тестом и держать в синхроне с help_overlay.ts (DEFAULT_HOTKEYS).
//
//   R          — сброс раскладки панелей;
//   V          — TTS picker;
//   G          — взвести/разрядить прицел nav-цели, Shift+G — отменить цель;
//   P          — показать/скрыть панель «ПОТОКИ»;
//   K          — план этажа на экране-стене / камера («Карта»);
//   U          — экран «ГОЛОВА» / графики на крыле ТАРС 2 (#5895): в русской раскладке это «Г».
//
// Заняты в других модулях (сюда не попадают): WASD/Shift — ходьба
// (desktop_walk.ts), стрелки+Space и E — телеоп (desktop_teleop.ts),
// H/Esc — справка (help_overlay.ts). M свободна: пульт «РЕЖИМЫ» убран (#5844).
//
// Используем физические клавиши во всех раскладках.

export type BridgeHotkey =
  | "reset_layout"
  | "tts_picker"
  | "nav_aim"
  | "nav_cancel"
  | "streams_panel"
  | "floor_plan"
  | "mind_panel";

export interface HotkeyEventLike {
  key: string;
  code: string;
  shiftKey?: boolean;
  ctrlKey?: boolean;
  metaKey?: boolean;
  altKey?: boolean;
  repeat?: boolean;
}

export function bridgeHotkey(ev: HotkeyEventLike): BridgeHotkey | null {
  if (ev.repeat || ev.ctrlKey || ev.metaKey || ev.altKey) return null;
  if (ev.code === "KeyR") return "reset_layout";
  if (ev.code === "KeyV") return "tts_picker";
  if (ev.code === "KeyG") return ev.shiftKey ? "nav_cancel" : "nav_aim";
  if (ev.code === "KeyP") return "streams_panel";
  if (ev.code === "KeyK") return "floor_plan";
  if (ev.code === "KeyU") return "mind_panel";
  return null;
}
