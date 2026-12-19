// Слова мостика для оператора (issue #5837).
//
// Рядом с русскими подписями на мостике стояли имена из кода: `camera_rear`, `floor teleop my`, `ptt none`,
// `CONNECTED`. Оператору они ничего не говорят. Здесь — один словарь на всех, кто эти имена показывает: пульт
// «ПОТОКИ», подпись видеопанели, заглушка выключенного потока, экран ТАРС.
//
// Правило одно (ADR-0018): слова, которого в словаре нет, не выдумываем — показываем как пришло.

import type { FloorLabel } from "./supervisor_state";

/**
 * Поток каталога → имя для оператора. Камеры названы так же, как в docs/architecture/captain-bridge.md §3:
 * цветная — на экране-стене, потолочная — над головой, глубина — на боковой панели.
 */
export const STREAM_TITLES: Readonly<Record<string, string>> = Object.freeze({
  camera_rear: "цветная камера",
  camera_front: "передняя камера",
  camera_oak_color: "цветная камера OAK",
  camera_oak_depth: "камера глубины",
  camera_ceiling: "потолочная камера",
  lidar_2d: "лидар",
  lidar_3d: "облако точек",
  map_2d: "карта",
  nav_path: "путь к цели",
  nav_local_path: "ближний путь",
  costmap_local: "препятствия рядом",
  robot_status: "состояние робота",
  voice_state: "речь робота",
  person_detections: "люди в кадре"
});

/** Имя потока для оператора; потока в словаре нет — имя из каталога как есть. */
export function streamTitle(topic: string): string {
  return Object.prototype.hasOwnProperty.call(STREAM_TITLES, topic) ? STREAM_TITLES[topic] : topic;
}

/** Чей руль или голос — тем же словом, что в таблице статуса. Неизвестно — `null`. */
export function floorWord(label: FloorLabel): string | null {
  switch (label) {
    case "my":
      return "мой";
    case "free":
      return "свободен";
    case "other":
      return "занят";
    default:
      return null;
  }
}

/** Строка «права» экрана ТАРС: «руль мой · голос свободен». Чего не знаем — «?», а не «свободен». */
export function floorsLine(teleop: FloorLabel, voice: FloorLabel): string {
  return `руль ${floorWord(teleop) ?? "?"} · голос ${floorWord(voice) ?? "?"}`;
}

/** Режим аватара — слова строки «режим» экрана ТАРС (до #5844 — и заголовка пульта «РЕЖИМЫ»). */
export const MODE_TITLES: Readonly<Record<string, string>> = Object.freeze({
  off: "аватар выкл",
  telegram_active: "telegram",
  avatar_present: "вы — оператор",
  mixed: "смешанный",
  teleop_only: "только руль",
  voice_only: "только голос"
});

export function modeTitle(mode: string): string {
  return Object.prototype.hasOwnProperty.call(MODE_TITLES, mode) ? MODE_TITLES[mode] : mode;
}

/** Что делает микрофон оператора: режим PTT → слова. */
export const PTT_TITLES: Readonly<Record<string, string>> = Object.freeze({
  none: "выключен",
  radio: "рация",
  robot_voice: "голосом робота"
});

export function pttTitle(mode: string): string {
  return Object.prototype.hasOwnProperty.call(PTT_TITLES, mode) ? PTT_TITLES[mode] : mode;
}

/**
 * Строка связи страницы → слово для экрана ТАРС. Сама строка (`CONNECTED`, `RECONNECTING…`) остаётся на
 * плоской странице: её читают пробы и журнал; в шлеме её не видно.
 */
export const LINK_WORDS: Readonly<Record<string, string>> = Object.freeze({
  CONNECTED: "есть",
  "CONNECTING…": "подключаюсь…",
  "RECONNECTING…": "подключаюсь заново…",
  "СМЕНА SIM…": "меняю комнату…",
  "WRONG PIN": "неверный PIN",
  CLOSED: "закрыта",
  // #6221: шлем в ожидании отпустил связь сам; вернулся оператор — вход сразу.
  STANDBY: "отпущена, пока не смотрите"
});

export function linkWord(status: string | null): string | null {
  if (status === null) return null;
  return Object.prototype.hasOwnProperty.call(LINK_WORDS, status) ? LINK_WORDS[status] : status;
}
