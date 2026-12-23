// Крыло ТАРС и раздел пульта: вкладка, открытая событием (итог «понаблюдай» открывает «НАБЛЮДЕНИЕ», #6158, живой код
// трека — «КОД», #6949), уступает «ГОЛОВЕ», как только робот снова поехал. Стенд HIL 18.12.2026: после осмотра санузла
// «НАБЛЮДЕНИЕ» закрыло «ГОЛОВУ», и следующие три минуты — поиск Петра Сергеевича для доклада — оператор не видел, что
// робот делает.
//
// «Поехал» — новое действие ядра класса «поездка» (`action.motion`: navigate_to_waypoint, find_person, …) или новая
// вереница. Не цель Nav2 сама по себе (`nav_activity` приходит раз в секунду, пока цель жива): итог наблюдения,
// пришедший на ходу, иначе исчез бы через секунду.

import type { MindEvent } from "./mind_feed";

/** Класс действия «поездка» у ядра (`knowledge.TOOL_CLASSES`), как в `mind_feed.ts`. */
const MOTION_CLASS = "action.motion";

/** Событие хода начинает поездку робота: тул-поездка стартовал или составлена новая вереница. */
export function startsRobotMove(event: MindEvent): boolean {
  if (event.kind === "chain") return event.data.phase === "plan";
  return event.kind === "action" && event.data.status === "start" && event.data.cls === MOTION_CLASS;
}
