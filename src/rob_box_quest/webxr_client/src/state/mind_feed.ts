// Экран «ГОЛОВА» (issue #5895): что в голове у робота — схема хода УСЛЫШАЛ → КОМУ → РЕШИЛ → ДЕЛАЕТ → ГОВОРИТ.
//
// Чистая логика без canvas/DOM. Источник — события узла консоли `mind_event` и `mind_snapshot`
// (quest_node: /dialog/mind, core/mind_feed.py). Узел уже оставил только безопасное: имена тулов и коды причин,
// текст — только у сказанного вслух. Здесь события собираются в ход и превращаются в тексты блоков экрана.
//
// «ЗАДАЧИ» — вереница ядра (0.7.77, событие `chain`): план и шаги (имена точек), какой шаг идёт, итог. Вереница
// живёт дольше своего хода (робот едет, а люди говорят), поэтому она хранится отдельно от схемы хода.
//
// Цель маршрута (ядро 0.7.163–0.7.165, #6270: «продай пять газет») — строка «ЦЕЛЬ · продано 2 из 5 (газета)» под
// заголовком вереницы: план несёт цель, событие `goal` — новый счёт, итог — счёт в конце. Остановка, куда робот не
// поехал, потому что цель уже выполнена (`goal_met`), и дорога обратно, отданная новой веренице (`goal_more`), — не
// провалы. Места плана кончились, а цель нет — ход «куда ещё» (`user` с `source: goal`): его реплика — пометка ядра
// себе, на экране — «куда ещё: …» без скобок; новая вереница продолжает ту же цель со счётом прежней.
//
// Доска задач (`mind_tasks`, ядро 0.7.82: /dialog/tasks, core/mind_tasks.py) — «сейчас» по словам самого робота:
// маршрут личности и её действия в работе. Она поправляет собранное из событий: шлем, вошедший посреди маршрута
// (план уже выпал из последних событий), видит маршрут; вереница или тул, чей итог потерялся, не висят «идущими».
//
// Поездка Nav2 от любого источника (`nav_activity`, core/nav_activity.py) — первой строкой «ИСПОЛНЯЕТСЯ»: что робот
// делает на самом деле, даже когда цель дал не диалог или диалог свою уже закрыл (замечание владельца 18.12). Чья цель —
// там же: «с пульта» (сказала консоль), «от диалога» (у диалога идёт поездка или вереница), иначе «не от диалога».
//
// Адресат (`addressee`) — имя из шага встречи с человеком (`PERSON_TOOLS`): по нему карточка «кто перед роботом»
// отличает адресата от прохожего в кадре (запись шлема 18.12.2026, разбор bridgeqa). Шаг вереницы подписан ядром; тул
// встречи без вереницы («доложи Петру Сергеевичу…» → один `find_person`) — подписью `label` события тула и доски
// (стенд 18.12.2026: такой поиск шёл три минуты, а адресата у карточки не было).
//
// Правило ADR-0018: нет источника — нет данных. Пустой блок рисуется прочерком.

import { navActivityLine, type NavActivity } from "./nav_activity";

/** Поездка без вестей от консоли дольше этого не показывается: консоль шлёт её раз в секунду, пока цель в работе. */
export const NAV_ACTIVITY_STALE_MS = 5000;
/**
 * Тулы, чей шаг вереницы — встреча с человеком. Подпись шага у ядра — первый строковый аргумент вызова
 * (`action_chain.step_label`), у этих тулов — имя человека.
 */
export const PERSON_TOOLS: ReadonlySet<string> = new Set(["find_person", "approach_person", "follow_person"]);
/** Класс действия «поездка» у ядра (`knowledge.TOOL_CLASSES`): `navigate_to_waypoint`, `find_person` и другие. */
const MOTION_CLASS = "action.motion";
/**
 * Первые столько мс новой цели «не от диалога» не пишем: событие хода о поездке приходит позже статуса Nav2 (стенд
 * 18.12.2026: голосовая цель 2 с значилась «не от диалога», потом «от диалога»). Консоль и диалог узнаются раньше.
 */
export const NAV_SOURCE_GRACE_MS = 4000;

export type MindKind = "heard" | "user" | "command" | "action" | "speech" | "turn" | "chain";

const MIND_KINDS: readonly MindKind[] = ["heard", "user", "command", "action", "speech", "turn", "chain"];

export interface MindEvent {
  /** Номер события у узла консоли: растёт, пока узел жив. */
  seq: number;
  agent: string;
  /** Ход; у `heard` — пустой. */
  turn: string;
  kind: MindKind;
  text: string;
  /** Время робота, с (только для порядка и задержек внутри хода). */
  t: number;
  data: Record<string, unknown>;
}

export interface MindSnapshot {
  seq: number;
  events: MindEvent[];
}

/** Маршрут на доске задач: подписи шагов, итоги законченных по порядку, сколько секунд идёт (на момент прихода). */
export interface MindTasksRoute {
  task: string;
  steps: string[];
  statuses: string[];
  ageS: number;
  /** Цель маршрута со счётом (#6270); нет цели или доска её не несёт — нет поля. */
  goal?: MindGoal;
}

/** Доска задач (`mind_tasks`): что агент делает сейчас — маршрут (или null) и действия, обещанные и ещё без итога. */
export interface MindTasks {
  agent: string;
  route: MindTasksRoute | null;
  /** `label` — только у тула встречи с человеком (`PERSON_TOOLS`): имя, к кому он. */
  acting: { tool: string; cls: string; ageS: number; label?: string }[];
}

/** Цель маршрута у вереницы (ядро 0.7.163, #6270): что (`sell` | `give` | `ask`), сколько и сколько уже сделано. */
export interface MindGoal {
  /** Вид цели кодом ядра; незнакомый показывается кодом. */
  kind: string;
  target: number;
  /** Предмет («газета»); нет — пусто. */
  item: string;
  /** Счёт по словам ядра; null — счёта событие не несло (план, в том числе план хода «куда ещё»). */
  done: number | null;
}

export const MIND_BLOCKS = ["heard", "addressee", "decided", "doing", "says"] as const;
export type MindBlockId = (typeof MIND_BLOCKS)[number];

export const MIND_BLOCK_TITLES: Record<MindBlockId, string> = {
  heard: "УСЛЫШАЛ",
  addressee: "КОМУ",
  decided: "РЕШИЛ",
  doing: "ДЕЛАЕТ",
  says: "ГОВОРИТ"
};
/** Нижние списки экрана — одни слова в шлеме (`mind_panel`) и на пульте (`desk/panels`). */
export const MIND_RUNNING_TITLE = "ИСПОЛНЯЕТСЯ";
export const MIND_TASKS_TITLE = "ЗАДАЧИ";

export type MindTone = "normal" | "ok" | "bad" | "dim";

export interface MindBlockView {
  /** Текст блока; `\n` — новая строка. Прочерк — данных в этом ходе нет. */
  text: string;
  /** Нижняя строка блока: время или задержка от предыдущего шага. */
  note: string;
  tone: MindTone;
}

export interface MindView {
  blocks: Record<MindBlockId, MindBlockView>;
  /** Блок, где ход сейчас; null — хода нет или он закончен. */
  current: MindBlockId | null;
  /** Строка итога хода. */
  summary: string;
  /** «ИСПОЛНЯЕТСЯ»: тулы, которые идут, и только что закончившиеся. */
  running: string[];
  /** «ЗАДАЧИ»: вереница — заголовок и шаги. */
  tasks: string[];
}

export const MIND_DASH = "—";
/** Ход без событий дольше этого считается брошенным: фоновую фразу можно показать вместо него. */
export const TURN_ACTIVE_MS = 30_000;
/** Закончившийся тул виден в «ИСПОЛНЯЕТСЯ» ещё столько. */
export const FINISHED_SHOW_MS = 10_000;
/** Тул без итога дольше этого — снимается (итог потерялся). */
export const RUNNING_FORGET_MS = 600_000;
/** Законченная вереница видна в «ЗАДАЧАХ» ещё столько. */
export const CHAIN_SHOW_MS = 60_000;
/** Вереница без событий дольше этого — снимается (итог потерялся). */
export const CHAIN_FORGET_MS = 1_800_000;
const OLD_TURNS_KEPT = 20;
const ACTIONS_KEPT = 8;
const RUNNING_LINES = 4;
/**
 * Тул шага вереницы стартует тем же мгновением, что и шаг: ядро 0.7.156 начинает шаг событием тула (`pending` →
 * `start` в ленте, #6245). Запас — на порядок событий: тул мог прийти чуть раньше плана или итога прошлого шага.
 */
export const STEP_RUN_SLACK_MS = 1500;
/** Сколько шагов вереницы помещается в «ЗАДАЧИ» под заголовком. */
const TASK_STEP_LINES = 5;
/** Тул, запущенный раньше прихода доски меньше чем на столько, доской не судится: она могла ещё не догнать. */
export const BOARD_GRACE_MS = 3_000;
/** Больше действий ядро на доску не кладёт: на полной доске отсутствие тула ничего не значит. */
const BOARD_ACTING_MAX = 8;
/** Итог шага есть, но какой — доска не сказала (негодный код). */
const UNKNOWN_RESULT = "?";

const AGENT_WORDS: Record<string, string> = { personality: "ЛИЧНОСТЬ", tars: "ТАРС" };
const SOURCE_WORDS: Record<string, string> = {
  voice: "голосом",
  // Ход по приезде (ядро: `STOP_SOURCE`, робот доехал до точки и исполняет поручение), а не аварийный стоп: «стоп» на
  // «ГОЛОВЕ» путали с кнопкой СТОП (запись шлема 18.12.2026, разбор bridgeqa).
  stop: "по приезде",
  stop_reply: "ответ на остановке",
  greeting_reply: "ответ на приветствие",
  // Ход «куда ещё» (ядро 0.7.165: `GOAL_SOURCE`): места плана кончились, а цель маршрута не выполнена.
  goal: "по цели маршрута",
  // Ход продолжения просьбы (ядро 0.7.178: `REQUEST_SOURCE`): маршрут по просьбе кончился, остаток — одной командой.
  request: "продолжение просьбы",
  // Задание оператора (ядро: `TASK_SOURCES`) и ход его продолжения (`TASK_SOURCE`).
  operator: "задание оператора",
  task: "продолжение задания",
  ask_reply: "ответ на вопрос",
  perform_answer: "ответ на предложение",
  greeting_wake: "приветствие",
  alone_phrase: "наедине",
  backlog_pickup: "из очереди",
  wake_mid_story: "вызов посреди рассказа",
  text: "текстом",
  telegram: "из Telegram"
};
/**
 * Причины словом: фразы, что услышана, но не роботу (`heard.reason`), и нарушения команды модели (`command.reason`,
 * ядро: `VIOLATION_*`) — «✗ НАРУШЕНИЕ / speech_asked» на «ГОЛОВЕ» стенда 19.12.2026 ничего не говорило. Редкие — кодом.
 */
const REASON_WORDS: Record<string, string> = {
  no_wake: "нет слова вызова",
  speech_asked: "просили рассказать — слов нет",
  speech_required: "нужен ответ словами",
  silent_answer: "ответ без слов",
  empty_command: "пустая команда",
  done_claim: "сказал «сделал», а действия нет",
  remote_owed: "просили робота — он ничего не сделал",
  music_promise: "обещал музыку — тула нет",
  voice_promise: "обещал сменить голос — тула нет",
  search_promise: "обещал поискать — поиска нет",
  state_claim: "о состоянии без данных",
  foreign_name: "назвал чужим именем",
  passed_addressed: "промолчал, хотя звали",
  query_repeat: "повтор запроса",
  speech_too_long: "речь длиннее, чем звучит",
  speech_with_actions: "речь рядом с действиями не звучит",
  chain_too_long: "вереница длиннее лимита",
  stop_brief_drives: "поручение по приезде везёт дальше",
  unknown_waypoint: "нет такой точки на карте",
  unknown_person: "незнакомый человек"
};
/**
 * Итог хода словом (`turn.status` ядра: `finished`/`done` — сделано, `unkept` — принятый тул не отчитался, `failed`,
 * `cancelled`): строка «Сейчас» писала код — «итог: done» (стенд HIL 18.12.2026). Незнакомый — кодом.
 */
const TURN_STATUS_WORDS: Record<string, string> = {
  ok: "ок",
  finished: "готово",
  done: "готово",
  unkept: "обещано, не исполнено",
  failed: "не вышло",
  cancelled: "отменён"
};
/** Почему ход не вышел или отменён (`turn.reason` ядра); незнакомая причина — кодом. */
const TURN_REASON_WORDS: Record<string, string> = {
  deadline: "не уложился в срок",
  provider: "модель не ответила",
  nothing_to_do: "делать нечего",
  interrupt: "перебили",
  stale_epoch: "устарел"
};
/** Источник хода по приезде (ядро: `STOP_SOURCE`): его реплика — пометка ядра себе, а не слова человека. */
const STOP_SOURCE = "stop";
/**
 * Пометка хода по приезде (ядро: `STOP_NOTE`) — «[приехал: {место}. Поручение себе по приезде: {что}]». Лента режет
 * текст до 300 знаков: длинное поручение приходит без закрывающей скобки.
 */
const STOP_NOTE_RE = /^\[приехал: (.+?)(?:\. Поручение себе по приезде: ([\s\S]*?))?(\]?)$/;
/** Источник хода «куда ещё» (ядро: `GOAL_SOURCE`): его реплика — пометка ядра себе, а не слова человека. */
const GOAL_SOURCE = "goal";
/**
 * Пометка хода «куда ещё» (ядро: `GOAL_MORE_NOTE`) — «[цель маршрута не выполнена: {глагол} {сколько} ({что}), сделано
 * {N}. Уже был: {места}. Ещё не был: {места}. Поезжай …]». Дальше — наставления модели: на экран не идут.
 */
const GOAL_MORE_RE = /^\[цель маршрута не выполнена: (\S+) (\d+)(?: \((.+?)\))?, сделано (\d+)\.(?: Уже был: (.+?)\.(?= Ещё не был:| Поезжай|$))?/;
/** Глагол цели в пометке ядра (`GOAL_VERBS`) → слово счёта на экране. */
const GOAL_VERB_DONE: Record<string, string> = { продать: "продано", раздать: "раздано", опросить: "опрошено" };
/** Источники ходов, чья реплика — пометка ядра себе (продолжение просьбы и задания оператора), а не слова человека. */
const REQUEST_SOURCE = "request";
const TASK_SOURCE = "task";
/** Пометка хода продолжения просьбы (ядро: `REQUEST_NOTE`): «[маршрут по просьбе кончился: {итог} Просьба была: «…». …]». */
const REQUEST_NOTE_RE = /^\[маршрут по просьбе кончился: ([\s\S]*?)\s*Просьба была: «([\s\S]*?)(»|$)/;
/** Пометка хода продолжения задания оператора (ядро: `TASK_NOTE`). */
const TASK_NOTE_RE = /^\[задание оператора идёт: продолжение (\d+) из (\d+)\. Итог прошлой части: ([\s\S]*?)\s*(?:Сделай следующую|$)/;
/** Вид цели (`goal.kind`) → слово счёта: «продано 2 из 5». */
const GOAL_DONE_WORDS: Record<string, string> = { sell: "продано", give: "раздано", ask: "опрошено" };
/** Шаг, что не ехал из-за цели (ядро: `GOAL_MET_STEP`, `GOAL_MORE_STEP`): не провал — в итогах ядра его нет. */
const GOAL_STEP_STATUSES: ReadonlySet<string> = new Set(["goal_met", "goal_more"]);
/** Сколько последних ходов «куда ещё» помнить: их вереницы продолжают счёт цели прежней. */
const GOAL_TURNS_KEPT = 8;
const ACTION_WORDS: Record<string, string> = {
  start: "идёт…",
  ok: "готово",
  rejected: "отказ",
  error: "ошибка",
  replaced: "вытеснен"
};
/**
 * Частые тулы словами: «поездка ×4», «поворот к людям — готово» вместо `navigate_to_waypoint`, `face_group` (на
 * «ГОЛОВЕ» — слова, а не коды, как «итог: готово» и «по приезде»). Блоки «РЕШИЛ» и «ДЕЛАЕТ», строки «ИСПОЛНЯЕТСЯ»,
 * шаги вереницы без точки (подпись шага у ядра — имя тула). Редкий тул — кодом, как был.
 */
export const TOOL_WORDS: Readonly<Record<string, string>> = {
  navigate_to_waypoint: "поездка",
  navigate_to_coordinates: "поездка в точку",
  move_direction: "движение",
  face_group: "поворот к людям",
  find_person: "поиск человека",
  approach_person: "подъезд к человеку",
  follow_person: "следом за человеком",
  follow_object: "следом за предметом",
  observe: "наблюдение",
  stop_navigation: "стоп поездки",
  list_waypoints: "список точек",
  save_waypoint: "сохранить точку",
  get_current_pose: "где я",
  memory_search: "поиск в памяти",
  memory_save: "запись в память",
  memory_context: "память",
  get_perception_context: "что видит",
  speak_text: "речь",
  say_aloud: "речь",
  listen_for_response: "слушает ответ",
  play_sound: "звук",
  play_animation: "анимация",
  request_music: "музыка",
  stop_music: "стоп музыки",
  dj_set: "диджей-сет",
  set_volume: "громкость",
  set_music_volume: "громкость музыки",
  get_battery_level: "заряд",
  get_current_time: "время",
  get_robot_status: "состояние робота",
  search_web: "поиск в сети",
  chimera_perform: "выступление"
};
/** Тул встречи с человеком и его именем — короче: «поиск: Пётр Сергеевич». */
const PERSON_TOOL_WORDS: Readonly<Record<string, string>> = {
  find_person: "поиск",
  approach_person: "подъезд",
  follow_person: "следом"
};

/** Тул словом (`TOOL_WORDS`); незнакомый — кодом. */
export function toolWord(tool: string): string {
  return TOOL_WORDS[tool] ?? tool;
}
/**
 * Вид выступления команды (ядро 0.7.187: `command.data.perform`) словом; незнакомый — кодом. Выступление — не тул:
 * событий «начал» и «кончил» у него нет, поэтому мостик называет его без статуса. До этого поля блок «ДЕЛАЕТ» писал
 * «без действий», пока робот пел (осмотр мостика 19.12.2026).
 */
export const PERFORM_WORDS: Readonly<Record<string, string>> = {
  song: "песня",
  rap: "рэп",
  tale: "сказка",
  poem: "стихи"
};

/** Строка выступления команды: «выступление: песня»; вида нет — пусто. */
export function performText(perform: unknown): string {
  if (typeof perform !== "string" || perform === "") return "";
  return `выступление: ${PERFORM_WORDS[perform] ?? perform}`;
}
const TASK_WORDS: Record<string, string> = { route: "МАРШРУТ", errand: "ПОРУЧЕНИЕ" };
// Статусы шагов вереницы — как у ядра (`done`, `pending`, `failed`, `cancelled` …); незнакомый показывается кодом.
const STEP_WORDS: Record<string, string> = {
  failed: "не вышло",
  rejected: "отказ",
  timeout: "не успел",
  cancelled: "отменён",
  skipped: "не начинался",
  // Цель маршрута (#6270): остановку робот не поехал — цель уже выполнена (ядро 0.7.163); дорогу обратно отдал новой
  // веренице хода «куда ещё» — та продолжает цель и вернётся сама (ядро 0.7.165).
  goal_met: "цель уже выполнена",
  goal_more: "перенесён в новый маршрут"
};

export const MIND_NO_CHAIN = "вереницы нет — команды по одной";

const isRecord = (value: unknown): value is Record<string, unknown> => typeof value === "object" && value !== null;
/** Строка шага вереницы в «ИСПОЛНЯЕТСЯ»: место шага (у встречи с человеком — нет) и «шаг N из M». */
interface RunningStep {
  line: string;
  place: string | null;
  position: string;
  /** Шаг начат поездкой к точке (его тул — `navigate_to_waypoint`, ещё идёт). */
  drive: boolean;
}
/** Тул поездки к точке реестра по имени: подпись его шага у ядра — имя этой точки. */
const WAYPOINT_TOOL = "navigate_to_waypoint";
/** Одна ли это точка: подпись шага у ядра и имя точки реестра у консоли — без учёта регистра и краевых пробелов. */
const samePlace = (a: string, b: string): boolean => a.trim().toLowerCase() === b.trim().toLowerCase();
/**
 * Поездка Nav2 — это шаг вереницы: везёт в точку шага, а пока имени точки у конца пути нет (путь ещё не пришёл) — шаг
 * начат поездкой к точке (стенд HIL 18.12.2026: первые ~2 с каждой поездки — две строки, «едет к точке на карте» и
 * «шаг 1 из 3: столовая», потом одна).
 */
const stepDrives = (step: RunningStep, target: string | null): boolean =>
  step.place !== null && (target !== null ? samePlace(step.place, target) : step.drive);
const isText = (value: unknown): value is string => typeof value === "string" && value.length > 0;

/** Событие `mind_event` (или элемент снимка) → MindEvent; чужое/битое → null. */
export function parseMindEvent(raw: unknown): MindEvent | null {
  if (!isRecord(raw) || raw.type !== "mind_event") return null;
  const { seq, agent, turn, kind, text, t, data } = raw;
  if (typeof seq !== "number" || !Number.isInteger(seq) || seq < 1) return null;
  if (typeof agent !== "string" || typeof turn !== "string") return null;
  if (typeof kind !== "string" || !(MIND_KINDS as readonly string[]).includes(kind)) return null;
  if (typeof t !== "number" || !Number.isFinite(t)) return null;
  return {
    seq,
    agent,
    turn,
    kind: kind as MindKind,
    text: typeof text === "string" ? text : "",
    t,
    data: isRecord(data) ? data : {}
  };
}

/** Событие `mind_snapshot` → последние события по порядку; чужое/битое → null. */
export function parseMindSnapshot(raw: unknown): MindSnapshot | null {
  if (!isRecord(raw) || raw.type !== "mind_snapshot") return null;
  if (typeof raw.seq !== "number" || !Array.isArray(raw.events)) return null;
  const events = raw.events.map(parseMindEvent).filter((event): event is MindEvent => event !== null);
  events.sort((a, b) => a.seq - b.seq);
  return { seq: raw.seq, events };
}

const isAge = (value: unknown): value is number => typeof value === "number" && Number.isFinite(value) && value >= 0;
const textsKept = (value: unknown): string[] =>
  Array.isArray(value) ? value.map((item) => (typeof item === "string" ? item : "")) : [];

/** Событие `mind_tasks` → доска; чужое/битое → null. Негодный шаг или итог — пустая строка на своём месте. */
export function parseMindTasks(raw: unknown): MindTasks | null {
  if (!isRecord(raw) || raw.type !== "mind_tasks" || !isText(raw.agent) || !Array.isArray(raw.acting)) return null;
  let route: MindTasksRoute | null = null;
  if (raw.route !== null && raw.route !== undefined) {
    const r = raw.route;
    if (!isRecord(r) || !isAge(r.age_s)) return null;
    const goal = parseGoal(r.goal);
    route = {
      task: typeof r.task === "string" ? r.task : "",
      steps: textsKept(r.steps),
      statuses: textsKept(r.statuses),
      ageS: r.age_s,
      ...(goal !== null ? { goal } : {})
    };
  }
  const acting = raw.acting
    .filter((item): item is Record<string, unknown> => isRecord(item) && isText(item.tool) && isAge(item.age_s))
    .map((item) => {
      const tool = item.tool as string;
      const label = personLabel(tool, item.label);
      return { tool, cls: typeof item.cls === "string" ? item.cls : "", ageS: item.age_s as number, ...(label ? { label } : {}) };
    });
  return { agent: raw.agent, route, acting };
}

/** Подпись тула встречи с человеком (имя); у прочих тулов подписи нет — это их параметр. */
function personLabel(tool: string, label: unknown): string {
  return PERSON_TOOLS.has(tool) && isText(label) ? label : "";
}

const isCount = (value: unknown): value is number => typeof value === "number" && Number.isInteger(value) && value >= 0;

/** Поле `goal` события вереницы → цель; без вида или числа цели (больше нуля) — null. Негодный счёт — «не сказан». */
export function parseGoal(raw: unknown): MindGoal | null {
  if (!isRecord(raw) || !isText(raw.kind) || !isCount(raw.target) || raw.target < 1) return null;
  return {
    kind: raw.kind,
    target: raw.target,
    item: isText(raw.item) ? raw.item : "",
    done: isCount(raw.done) ? raw.done : null
  };
}

/** Одна ли это цель: вид, число и предмет (счёт не в счёт). */
const sameGoal = (a: MindGoal, b: MindGoal): boolean => a.kind === b.kind && a.target === b.target && a.item === b.item;

/** Счёт гостей у разворота к людям (`face_group`, ядро 0.7.183): сколько в группе и сколько ждали (null — не ждали). */
export interface MindGroup {
  seen: number;
  expected: number | null;
}

/** Поле `group` итога тула → счёт; без `seen` или с негодным `expected` — null. */
export function parseGroup(raw: unknown): MindGroup | null {
  if (!isRecord(raw) || !isCount(raw.seen)) return null;
  if (raw.expected === null || raw.expected === undefined) return { seen: raw.seen, expected: null };
  return isCount(raw.expected) && raw.expected >= 1 ? { seen: raw.seen, expected: raw.expected } : null;
}

/** Счёт гостей коротко: «1 из 2»; числа не ждали — «вижу 2». */
export function groupCountText(group: MindGroup): string {
  return group.expected !== null ? `${group.seen} из ${group.expected}` : `вижу ${group.seen}`;
}

/** Счёт цели словами: «продано 2 из 5 (газета)»; незнакомый вид — «collect: 2 из 5». */
export function goalCountText(goal: MindGoal, done: number): string {
  const what = GOAL_DONE_WORDS[goal.kind];
  const count = what ? `${what} ${done} из ${goal.target}` : `${goal.kind}: ${done} из ${goal.target}`;
  return goal.item ? `${count} (${goal.item})` : count;
}

const word = (table: Record<string, string>, code: unknown): string =>
  typeof code === "string" && code ? table[code] ?? code : "";

/** Задержка между шагами хода по времени робота: «+0,4 с». Нелепая — пусто. */
export function formatDelay(fromT: number | null, toT: number): string {
  if (fromT === null) return "";
  const delay = toT - fromT;
  if (!(delay >= 0) || delay > 600) return "";
  const shown = delay < 10 ? delay.toFixed(1) : String(Math.round(delay));
  return `+${shown.replace(".", ",")} с`;
}

/** Время робота (с) → чч:мм:сс по часам шлема. */
export function formatRobotClock(t: number): string {
  const d = new Date(t * 1000);
  const p = (n: number): string => String(n).padStart(2, "0");
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

/** Длительность в секундах словами экрана: «12 с», «2 мин 05 с». */
export function formatSeconds(ms: number): string {
  const total = Math.max(0, Math.floor(ms / 1000));
  if (total < 60) return `${total} с`;
  return `${Math.floor(total / 60)} мин ${String(total % 60).padStart(2, "0")} с`;
}

/** Сколько длилось законченное: до 10 с — с десятыми («0,6 с»), дальше — как formatSeconds. */
export function formatDuration(ms: number): string {
  if (ms >= 10_000) return formatSeconds(ms);
  return `${(Math.max(0, ms) / 1000).toFixed(1).replace(".", ",")} с`;
}

const NBSP = "\u00a0";

/**
 * Неразрывные пробелы в числах с единицей и в «·» перед числом: «Сергеевич · 4 с», «2 мин 05 с», «4,2 м».
 * Перенос строки (wrapText) не отрывает «с» от числа и счётчик — от слова перед ним; счётчик тикает, а строка
 * не перескакивает обрывком единицы на новую.
 */
export function bindUnits(line: string): string {
  return line
    .replace(/ · (?=\d)/g, `${NBSP}·${NBSP}`)
    .replace(/(\d) (?=(?:мин|мс|с|м)(?![\p{L}\d]))/gu, `$1${NBSP}`)
    .replace(/мин (?=\d)/g, `мин${NBSP}`);
}

interface TurnState {
  id: string;
  agent: string;
  heard: MindEvent | null;
  command: MindEvent | null;
  actions: MindEvent[];
  speech: MindEvent | null;
  summary: MindEvent | null;
  last: MindEvent;
  lastAtMs: number;
}

interface ChainState {
  turn: string;
  agent: string;
  task: string;
  /** С какого момента идёт текущий шаг: план или конец прошлого шага (часы шлема). */
  stepSinceMs: number;
  /** Подписи шагов: имя точки, у шага без точки — имя тула. */
  steps: string[];
  /** Тул шага, когда он известен (событие шага, доска для идущего); иначе null. */
  tools: (string | null)[];
  /** Итог шага (`done`, `pending`, `timeout` …) или null — ещё не кончился. */
  results: (string | null)[];
  /** Счёт гостей шага разворота к людям (итог его тула, ядро 0.7.183); нет — null. */
  groups: (MindGroup | null)[];
  ended: boolean;
  stopped: boolean;
  timedOut: boolean;
  /** Цель маршрута (план, событие `goal`, итог); нет цели — null. */
  goal: MindGoal | null;
  /** Вереница отдала цель новой — веренице хода «куда ещё» (`end` с `handed`): итог скажет та. */
  handed: boolean;
  /** Идёт ход «куда ещё» этой цели: его ход и когда начался (часы шлема); нет — null. */
  asking: { turn: string; atMs: number } | null;
  startedAtMs: number;
  lastAtMs: number;
}

interface ToolRun {
  tool: string;
  turn: string;
  agent: string;
  /** Класс действия у ядра (`action.motion` — поездка); нет — пусто. */
  cls: string;
  /** Имя человека у тула встречи (`PERSON_TOOLS`, поле `label`); у прочих — пусто. */
  label: string;
  /** Был ли «start»: у шага вереницы ядро шлёт только итог — длительности тогда нет. */
  started: boolean;
  startedAtMs: number;
  /** null — ещё идёт. */
  status: string | null;
  endedAtMs: number;
  /** Счёт гостей из итога разворота к людям (ядро 0.7.183); нет — null. */
  group?: MindGroup | null;
}

const DASH_BLOCK: MindBlockView = { text: MIND_DASH, note: "", tone: "dim" };

/**
 * Состояние экрана: текущий ход и тулы. `apply` и `applySnapshot` возвращают, поменялось ли что-то, —
 * панель перерисовывается только тогда (бюджет заливок, #5539).
 */
export class MindFeed {
  private lastSeq = 0;
  private turn: TurnState | null = null;
  private background: MindEvent | null = null;
  private readonly oldTurns: string[] = [];
  private readonly runs = new Map<string, ToolRun>();
  private readonly chains = new Map<string, ChainState>();
  /** Последняя доска задач и когда пришла (часы шлема); событий она не сбрасывает и сбросом не стирается. */
  private board: { tasks: MindTasks; atMs: number } | null = null;
  /** Поездка Nav2 в работе (`nav_activity`) и когда пришла весть о ней; null — цели нет. */
  private nav: { activity: NavActivity; atMs: number } | null = null;
  /**
   * Последний законченный тул встречи вне вереницы: адресат держится, пока робот докладывает (`CHAIN_SHOW_MS`, как у
   * законченной вереницы); новая поездка или вереница его снимает.
   */
  private personDone: { label: string; atMs: number } | null = null;
  /** Последние ходы «куда ещё» (`user` с `source: goal`): их вереницы продолжают цель прежней вместе со счётом. */
  private readonly goalTurns: string[] = [];

  /** Сколько событий принято (для отладки и тестов). */
  get seq(): number {
    return this.lastSeq;
  }

  reset(): void {
    // Доска — отдельный поток «целиком»: перезапуск узла консоли её не старит, новый сеанс получит свежую.
    this.lastSeq = 0;
    this.turn = null;
    this.background = null;
    this.oldTurns.length = 0;
    this.runs.clear();
    this.chains.clear();
    this.personDone = null;
    this.goalTurns.length = 0;
  }

  apply(event: MindEvent, nowMs: number): boolean {
    // Номера растут, пока жив узел консоли: меньший или тот же номер — узел перезапущен, прежнее устарело.
    if (event.seq <= this.lastSeq) this.reset();
    this.lastSeq = event.seq;
    this.trackTool(event, nowMs);
    this.trackAsking(event, nowMs);
    if (event.kind === "chain") return this.trackChain(event, nowMs);
    if (event.kind === "heard") return this.applyHeard(event, nowMs);
    return this.applyTurnEvent(event, nowMs);
  }

  applySnapshot(snapshot: MindSnapshot, nowMs: number): boolean {
    // Снимок меньше нашего номера — узел перезапущен: собрать экран заново. Иначе — только то, чего нет.
    if (snapshot.seq < this.lastSeq) this.reset();
    // События снимка случились раньше, чем пришли: время каждого — по часам робота относительно последнего
    // (иначе «▶ тул · N с» считало бы от входа клиента, а законченное — не уходило бы по сроку).
    const newestT = snapshot.events.reduce((latest, event) => Math.max(latest, event.t), -Infinity);
    let changed = false;
    for (const event of snapshot.events) {
      if (event.seq <= this.lastSeq) continue;
      const ageMs = Number.isFinite(newestT) ? Math.max(0, (newestT - event.t) * 1000) : 0;
      changed = this.apply(event, nowMs - ageMs) || changed;
    }
    return changed;
  }

  /** Доска задач пришла: «сейчас» по словам робота заменяет прежнюю доску целиком. */
  applyTasks(tasks: MindTasks, nowMs: number): boolean {
    this.board = { tasks, atMs: nowMs };
    return true;
  }

  /** Поездка Nav2 от любого источника (`nav_activity`): строка «ИСПОЛНЯЕТСЯ», пока цель в работе. `true` — перерисовать. */
  applyNavActivity(activity: NavActivity, nowMs: number): boolean {
    const shown = this.nav !== null;
    this.nav = activity.active ? { activity, atMs: nowMs } : null;
    return activity.active || shown;
  }

  hasRunning(): boolean {
    for (const run of this.runs.values()) if (run.status === null) return true;
    return false;
  }

  /**
   * Адресат — к кому робот едет или с кем говорит по заданию: идущий тул встречи с человеком (`PERSON_TOOLS`) со своей
   * подписью; иначе шаг встречи вереницы (`chainAddressee`); иначе только что законченный тул встречи вне вереницы.
   * Нет ничего — null.
   */
  addressee(): string | null {
    return this.runningPersonLabel() ?? this.chainAddressee() ?? this.personDone?.label ?? null;
  }

  /** Подпись идущего тула встречи: из событий (последний начатый), иначе с доски (шлем вошёл посреди поиска). */
  private runningPersonLabel(): string | null {
    let latest: ToolRun | null = null;
    for (const run of this.runs.values()) {
      if (run.status !== null || !run.label || this.lostByBoard(run)) continue;
      if (latest === null || run.startedAtMs > latest.startedAtMs) latest = run;
    }
    if (latest !== null) return latest.label;
    return this.board?.tasks.acting.find((item) => item.label)?.label ?? null;
  }

  /**
   * Адресат вереницы: подпись идущего шага, если доска говорит, что в работе встреча с человеком (`PERSON_TOOLS`),
   * иначе последнего сделанного такого шага. Законченная вереница держит адресата, пока видна в «ЗАДАЧАХ».
   */
  private chainAddressee(): string | null {
    const ended = [...this.chains.values()].filter((chain) => chain.ended).sort((a, b) => b.startedAtMs - a.startedAtMs);
    const chain = this.liveChains()[0] ?? ended[0];
    if (chain === undefined) return null;
    const current = chain.ended ? -1 : chain.results.findIndex((result) => result === null);
    const board = this.board?.tasks;
    const meeting = board !== undefined && board.agent === chain.agent && board.acting.some((item) => PERSON_TOOLS.has(item.tool));
    if (current >= 0 && meeting && chain.steps[current]) return chain.steps[current];
    for (let index = (current >= 0 ? current : chain.steps.length) - 1; index >= 0; index -= 1) {
      const tool = chain.tools[index];
      if (tool != null && PERSON_TOOLS.has(tool) && chain.steps[index]) return chain.steps[index];
    }
    return null;
  }

  /**
   * Чья поездка Nav2: консоли — «с пульта»; у диалога идёт поездка или вереница — «от диалога»; иначе — «не от диалога»,
   * но не раньше `NAV_SOURCE_GRACE_MS` от начала цели (до того — пусто: источник ещё не известен).
   */
  private navSource(activity: NavActivity, ageMs: number): string {
    if (activity.fromConsole) return "с пульта";
    const board = this.board?.tasks;
    if (board !== undefined && board.acting.some((item) => item.cls === MOTION_CLASS)) return "от диалога";
    for (const run of this.runs.values()) if (run.status === null && run.cls === MOTION_CLASS) return "от диалога";
    if (this.liveChains().length > 0) return "от диалога";
    return ageMs < NAV_SOURCE_GRACE_MS ? "" : "не от диалога";
  }

  /** Есть ли что-то, что меняется само со временем (счётчики «ИСПОЛНЯЕТСЯ», шаг вереницы, её уход). */
  needsClock(): boolean {
    const board = this.board?.tasks;
    const boardBusy = board !== undefined && (board.route !== null || board.acting.length > 0);
    return this.runs.size > 0 || this.chains.size > 0 || boardBusy || this.nav !== null;
  }

  private turnActive(nowMs: number): boolean {
    const turn = this.turn;
    return turn !== null && turn.id !== "" && turn.summary === null && nowMs - turn.lastAtMs < TURN_ACTIVE_MS;
  }

  private applyHeard(event: MindEvent, nowMs: number): boolean {
    if (this.turnActive(nowMs)) {
      // Идёт ход — схему не сбиваем; фоновую фразу покажем строкой в «УСЛЫШАЛ».
      this.background = event;
      return true;
    }
    this.archiveTurn();
    this.background = null;
    this.turn = this.newTurn("", event, nowMs);
    this.turn.heard = event;
    return true;
  }

  private applyTurnEvent(event: MindEvent, nowMs: number): boolean {
    if (event.turn === "") return event.kind === "action";
    if (this.oldTurns.includes(event.turn)) return this.applyLateEvent(event);
    if (this.turn === null || this.turn.id !== event.turn) {
      this.archiveTurn();
      this.background = null;
      this.turn = this.newTurn(event.turn, event, nowMs);
    }
    const turn = this.turn;
    turn.last = event;
    turn.lastAtMs = nowMs;
    if (event.kind === "user") turn.heard = event;
    else if (event.kind === "command") turn.command = event;
    else if (event.kind === "action") turn.actions = [...turn.actions, event].slice(-ACTIONS_KEPT);
    else if (event.kind === "speech") turn.speech = event;
    else if (event.kind === "turn") turn.summary = event;
    return true;
  }

  /**
   * Событие хода, который уже сменился новым. Его вереница может ещё идти (ответ «А почём?» на остановке — новый ход,
   * а маршрут едет дальше): что робот при этом говорит и делает, — это и есть «сейчас», оно идёт в ГОВОРИТ и ДЕЛАЕТ
   * текущей схемы с пометкой, откуда оно. Остальное от прежнего хода схему не трогает.
   */
  private applyLateEvent(event: MindEvent): boolean {
    const turn = this.turn;
    if (turn === null || (event.kind !== "speech" && event.kind !== "action")) return event.kind === "action";
    if (event.kind === "speech") turn.speech = event;
    else turn.actions = [...turn.actions, event].slice(-ACTIONS_KEPT);
    return true;
  }

  /** Пометка к шагу из чужого хода: «по маршруту» (его вереница) или «прежний ход». */
  lateNote(event: MindEvent): string {
    const chain = this.chains.get(event.turn);
    const where = chain ? (TASK_WORDS[chain.task] ?? "ВЕРЕНИЦА").toLowerCase() : "прежний ход";
    return `${formatRobotClock(event.t)} · ${where}`;
  }

  private newTurn(id: string, event: MindEvent, nowMs: number): TurnState {
    return {
      id,
      agent: event.agent,
      heard: null,
      command: null,
      actions: [],
      speech: null,
      summary: null,
      last: event,
      lastAtMs: nowMs
    };
  }

  private archiveTurn(): void {
    const id = this.turn?.id;
    if (!id) return;
    this.oldTurns.push(id);
    if (this.oldTurns.length > OLD_TURNS_KEPT) this.oldTurns.shift();
  }

  private trackTool(event: MindEvent, nowMs: number): void {
    if (event.kind !== "action") return;
    const tool = typeof event.data.tool === "string" ? event.data.tool : "";
    const status = typeof event.data.status === "string" ? event.data.status : "";
    const cls = typeof event.data.cls === "string" ? event.data.cls : "";
    if (!tool || !status) return;
    const key = `${event.turn}|${tool}`;
    const label = personLabel(tool, event.data.label);
    if (status === "start") {
      // Новый запуск того же тула вытесняет прежний (новая цель Nav2 отменяет старую): итога у прежнего не будет.
      for (const [other, run] of this.runs) {
        if (other !== key && run.tool === tool && run.status === null) {
          this.runs.set(other, { ...run, status: "replaced", endedAtMs: nowMs });
        }
      }
      // Новая поездка — прежний адресат одиночного поиска больше не тот, к кому робот едет.
      if (cls === MOTION_CLASS) this.personDone = null;
      const run = { tool, turn: event.turn, agent: event.agent, cls, label, started: true, startedAtMs: nowMs, status: null, endedAtMs: 0 };
      this.runs.set(key, run);
      return;
    }
    this.finishRun(key, { tool, turn: event.turn, agent: event.agent }, status, nowMs, label, parseGroup(event.data.group));
    this.noteChainGroup(event);
  }

  private finishRun(
    key: string,
    who: { tool: string; turn: string; agent: string },
    status: string,
    nowMs: number,
    label = "",
    group: MindGroup | null = null
  ): void {
    const run = this.runs.get(key);
    const started = run !== undefined && run.status === null && run.started;
    const cls = run?.cls ?? "";
    const named = run?.label || label;
    const counted = group ?? run?.group ?? null;
    this.runs.set(key, { ...who, cls, label: named, started, startedAtMs: started ? run.startedAtMs : nowMs, status, endedAtMs: nowMs, group: counted });
    if (named && status === "ok") this.personDone = { label: named, atMs: nowMs };
  }

  /**
   * Итог тула со счётом гостей в ходе вереницы — это итог её идущего шага (разворот к людям — шаг экскурсии): счёт
   * встаёт к шагу в «ЗАДАЧАХ» («✓ поворот к людям — 1 из 2»). Итог тула приходит раньше итога шага.
   */
  private noteChainGroup(event: MindEvent): void {
    const group = parseGroup(event.data.group);
    const chain = this.chains.get(event.turn);
    if (group === null || chain === undefined || chain.ended) return;
    const index = chain.results.findIndex((result) => result === null);
    if (index < 0) return;
    padChain(chain, index + 1);
    chain.groups[index] = group;
  }

  private trackChain(event: MindEvent, nowMs: number): boolean {
    const data = event.data;
    const phase = data.phase;
    let chain = this.chains.get(event.turn);
    // Новая вереница — адресат теперь её (или его нет), а не одиночного поиска до неё.
    if (phase === "plan") this.personDone = null;
    if (phase === "plan" || chain === undefined) {
      const steps = phase === "plan" && Array.isArray(data.steps) ? data.steps.filter(isText) : [];
      chain = {
        turn: event.turn,
        agent: event.agent,
        task: typeof data.task === "string" ? data.task : "",
        stepSinceMs: nowMs,
        steps,
        tools: steps.map(() => null),
        results: steps.map(() => null),
        groups: steps.map(() => null),
        ended: false,
        stopped: false,
        timedOut: false,
        goal: null,
        handed: false,
        asking: null,
        startedAtMs: nowMs,
        lastAtMs: nowMs
      };
      this.chains.set(event.turn, chain);
      this.trimChains();
    }
    chain.lastAtMs = nowMs;
    // Цель — в плане, новый счёт — событием `goal`, счёт в конце — в итоге. Событие без счёта прежний счёт не стирает.
    const goal = parseGoal(data.goal);
    if (goal !== null) chain.goal = { ...goal, done: goal.done ?? chain.goal?.done ?? null };
    if (phase === "step" && typeof data.n === "number" && data.n >= 1 && data.n <= 64) {
      const index = data.n - 1;
      padChain(chain, index + 1);
      const label = isText(data.place) ? data.place : isText(data.tool) ? data.tool : "";
      if (!chain.steps[index]) chain.steps[index] = label;
      if (isText(data.tool)) chain.tools[index] = data.tool;
      const status = isText(data.status) ? data.status : "done";
      chain.results[index] = status;
      chain.stepSinceMs = nowMs;
      chain.asking = null;
      // Итог шага закрывает его тул в «ИСПОЛНЯЕТСЯ»: у поездки другого закрывающего события нет.
      const key = `${event.turn}|${data.tool}`;
      if (isText(data.tool) && status !== "pending" && this.runs.get(key)?.status === null) {
        this.finishRun(key, { tool: data.tool, turn: event.turn, agent: event.agent }, status === "done" ? "ok" : "error", nowMs);
      }
    } else if (phase === "end") {
      chain.ended = true;
      chain.stopped = data.stopped === true;
      chain.timedOut = data.timed_out === true;
      chain.handed = data.handed === true;
      chain.asking = null;
      // Ядро 0.7.163–0.7.176 клало в итоги только шаги, что ехали: остановки, куда робот не поехал из-за цели
      // (`goal_met`, дорога обратно `goal_more`), в них не стоят — итог ложится на следующий шаг после такой остановки.
      // С 0.7.177 (rob_box_dialog_core#215) итоги — по порядку плана, `goal_met` на своих местах: такие — по номерам.
      const statuses = Array.isArray(data.statuses) ? data.statuses : [];
      const inPlace = statuses.length >= chain.steps.length || statuses.some((s) => isText(s) && GOAL_STEP_STATUSES.has(s));
      let index = 0;
      for (const status of statuses) {
        while (!inPlace && GOAL_STEP_STATUSES.has(chain.results[index] ?? "")) index += 1;
        if (isText(status)) {
          padChain(chain, index + 1);
          chain.results[index] = status;
        }
        index += 1;
      }
    }
    return true;
  }

  /**
   * Ход «куда ещё» цели маршрута (ядро 0.7.165): места плана кончились, а цель не выполнена — робот решает, куда ещё
   * ехать. Его реплика (`user` с `source: goal`) отмечает идущую вереницу с целью; итог этого хода, начало поездки самой
   * вереницы (дорога обратно — «больше некуда»), её шаг или итог отметку снимают.
   */
  private trackAsking(event: MindEvent, nowMs: number): void {
    if (event.kind === "user" && event.data.source === GOAL_SOURCE && event.turn !== "") {
      if (!this.goalTurns.includes(event.turn)) this.goalTurns.push(event.turn);
      if (this.goalTurns.length > GOAL_TURNS_KEPT) this.goalTurns.shift();
      const asked = [...this.chains.values()]
        .filter((chain) => !chain.ended && chain.goal !== null && chain.turn !== event.turn)
        .sort((a, b) => b.startedAtMs - a.startedAtMs)[0];
      if (asked !== undefined) asked.asking = { turn: event.turn, atMs: nowMs };
      return;
    }
    for (const chain of this.chains.values()) {
      const asking = chain.asking;
      if (asking === null) continue;
      const answered = event.kind === "turn" && event.turn === asking.turn;
      const drives = event.kind === "action" && event.turn === chain.turn && event.data.status === "start";
      if (answered || drives) chain.asking = null;
    }
  }

  /** Идёт ли у вереницы ход «куда ещё»: отметка есть и не старше срока хода (итог хода мог потеряться). */
  private askingNow(chain: ChainState, nowMs: number): boolean {
    return chain.asking !== null && nowMs - chain.asking.atMs < TURN_ACTIVE_MS;
  }

  /**
   * Счёт цели вереницы: её собственный. План хода «куда ещё» приходит без счёта, а цель он продолжает со счётом
   * прежней вереницы (ядро: `goal_run`): тогда — счёт той, что ещё идёт или отдала цель (`handed`), с той же целью и
   * начатой раньше. Иначе — 0: новая цель.
   */
  private goalDone(chain: ChainState): number {
    const goal = chain.goal;
    if (goal === null) return 0;
    if (goal.done !== null) return goal.done;
    const continues = this.goalTurns.includes(chain.turn);
    let before: ChainState | null = null;
    for (const other of this.chains.values()) {
      if (other.turn === chain.turn || other.goal === null || other.goal.done === null) continue;
      if (other.agent !== chain.agent || other.startedAtMs > chain.startedAtMs || !sameGoal(other.goal, goal)) continue;
      if (!other.handed && !(continues && !other.ended)) continue;
      if (before === null || other.startedAtMs > before.startedAtMs) before = other;
    }
    return before?.goal?.done ?? 0;
  }

  /** Строка цели вереницы: «ЦЕЛЬ · продано 2 из 5 (газета)»; цели нет — null. */
  private goalLine(chain: ChainState): string | null {
    return chain.goal !== null ? `ЦЕЛЬ · ${goalCountText(chain.goal, this.goalDone(chain))}` : null;
  }

  private trimChains(): void {
    while (this.chains.size > 3) {
      const oldest = [...this.chains.values()].reduce((a, b) => (a.startedAtMs <= b.startedAtMs ? a : b));
      this.chains.delete(oldest.turn);
    }
  }

  /** Убрать давно закончившиеся и потерявшие итог тулы и вереницы. Возвращает, изменилось ли что-то. */
  expire(nowMs: number): boolean {
    let changed = false;
    for (const [turn, chain] of this.chains) {
      const age = nowMs - chain.lastAtMs;
      if ((chain.ended && age > CHAIN_SHOW_MS) || age > CHAIN_FORGET_MS) {
        this.chains.delete(turn);
        changed = true;
      }
    }
    for (const [key, run] of this.runs) {
      const finishedLongAgo = run.status !== null && nowMs - run.endedAtMs > FINISHED_SHOW_MS;
      const lost = run.status === null && nowMs - run.startedAtMs > RUNNING_FORGET_MS;
      if (finishedLongAgo || lost) {
        this.runs.delete(key);
        changed = true;
      }
    }
    if (this.personDone !== null && nowMs - this.personDone.atMs > CHAIN_SHOW_MS) {
      this.personDone = null;
      changed = true;
    }
    return changed;
  }

  view(nowMs: number): MindView {
    const turn = this.turn;
    const lastAction = turn !== null && turn.actions.length > 0 ? turn.actions[turn.actions.length - 1] : undefined;
    const turnChain = turn !== null ? this.chains.get(turn.id) : undefined;
    return {
      blocks: {
        heard: this.heardBlock(turn),
        addressee: addresseeBlock(turn),
        decided: decidedBlock(turn),
        doing: this.late(turn, doingBlock(turn, turnChain, turnChain ? this.goalDone(turnChain) : 0), lastAction),
        says: this.late(turn, saysBlock(turn), turn?.speech ?? undefined)
      },
      current: this.currentBlock(nowMs),
      summary: summaryLine(turn, this.turnActive(nowMs)),
      running: this.runningLines(nowMs),
      tasks: this.taskLines(nowMs)
    };
  }

  /** Блок, который показывает шаг чужого хода, вместо задержки подписывает, откуда он. */
  private late(turn: TurnState | null, block: MindBlockView, event: MindEvent | undefined): MindBlockView {
    if (turn === null || event === undefined || event.turn === turn.id) return block;
    return { ...block, note: this.lateNote(event) };
  }

  private heardBlock(turn: TurnState | null): MindBlockView {
    const heard = turn?.heard ?? null;
    const background = this.background ? `\n(фоном: ${this.background.text})` : "";
    if (heard === null) return background ? { text: MIND_DASH + background, note: "", tone: "dim" } : DASH_BLOCK;
    // Время — внизу блока; как пришла фраза (голосом, ответ на остановке) — в «КОМУ».
    const note = formatRobotClock(heard.t);
    const source = heard.data.source;
    const said = codeNoteText(source, heard.text);
    return { text: (said || MIND_DASH) + background, note, tone: heard.kind === "heard" ? "dim" : "normal" };
  }

  private currentBlock(nowMs: number): MindBlockId | null {
    const turn = this.turn;
    if (turn === null || !this.turnActive(nowMs)) return null;
    for (const run of this.runs.values()) {
      if (run.status === null && run.turn === turn.id) return "doing";
    }
    return blockOfKind(turn.last.kind);
  }

  /**
   * Идущие вереницы, новые первыми. Доска задач — «сейчас» для своего агента: у него идёт только её маршрут
   * (вереница, чей итог потерялся, не висит; маршрут, чей план выпал из последних событий, виден).
   */
  private liveChains(): ChainState[] {
    const live = [...this.chains.values()].filter((chain) => !chain.ended).sort((a, b) => b.startedAtMs - a.startedAtMs);
    if (this.board === null) return live;
    const { tasks, atMs } = this.board;
    const others = live.filter((chain) => chain.agent !== tasks.agent);
    const route = tasks.route;
    if (route === null) return others;
    const mine = live.filter((chain) => chain.agent === tasks.agent);
    const same = mine.find((chain) => sameRoute(chain, route)) ?? mine.find((chain) => partOfRoute(chain, route));
    return [chainOfBoard(tasks.agent, route, atMs, same), ...others];
  }

  private taskLines(nowMs: number): string[] {
    const ended = [...this.chains.values()].filter((c) => c.ended).sort((a, b) => b.startedAtMs - a.startedAtMs);
    const chain = this.liveChains()[0] ?? ended[0];
    if (chain === undefined) return [MIND_NO_CHAIN];
    const total = chain.steps.length;
    const finished = chain.results.filter((result) => result !== null).length;
    const what = TASK_WORDS[chain.task] ?? "ВЕРЕНИЦА";
    const who = (AGENT_WORDS[chain.agent] ?? chain.agent).toLowerCase();
    const asking = !chain.ended && this.askingNow(chain, nowMs);
    let head: string;
    if (asking) {
      // Места плана кончились, а цель нет: робот решает, куда ещё, — дорога обратно ещё не начиналась.
      head = `${what} · ${who} · куда ещё?`;
    } else if (!chain.ended) {
      head = `${what} · ${who} · шаг ${Math.min(finished + 1, Math.max(total, 1))} из ${total || "?"}`;
    } else if (chain.goal !== null) {
      // Итог маршрута с целью — по цели: шаги, куда он не поехал, потому что цель выполнена, — не недоделка.
      const met = this.goalDone(chain) >= chain.goal.target;
      const why = chain.stopped ? " · погашен «стоп»" : chain.timedOut ? " · вышел срок" : "";
      head = chain.handed ? `${what} · передан новому маршруту` : `${what} · итог: цель ${met ? "выполнена" : "не выполнена"}${why}`;
    } else {
      const done = chain.results.filter((result) => result === "done" || result === "pending").length;
      const why = chain.stopped ? " · погашен «стоп»" : chain.timedOut ? " · вышел срок" : "";
      head = `${what} · итог: сделано ${done} из ${total}${why}`;
    }
    const goal = this.goalLine(chain);
    const heads = goal !== null ? [head, goal] : [head];
    const current = chain.ended || asking ? -1 : chain.results.findIndex((result) => result === null);
    const lines = chain.steps.map((label, index) => {
      // Подпись шага без точки у ядра — имя тула: словом.
      const name = label ? toolWord(label) : `шаг ${index + 1}`;
      const result = chain.results[index];
      const group = chain.groups[index];
      if (result === "done") return group ? `✓ ${name} — ${groupCountText(group)}` : `✓ ${name}`;
      if (result === "pending") return `… ${name}`;
      if (result === UNKNOWN_RESULT) return `? ${name}`;
      if (result !== null && GOAL_STEP_STATUSES.has(result)) return `– ${name} — ${STEP_WORDS[result]}`;
      if (result !== null) return `✗ ${name} — ${STEP_WORDS[result] ?? result}`;
      if (index === current) return `▶ ${name}`;
      return chain.ended ? `– ${name}` : `· ${name}`;
    });
    // Строка цели занимает место одного шага: список не длиннее, чем без неё.
    const window = TASK_STEP_LINES - (heads.length - 1);
    if (lines.length <= window) return [...heads, ...lines];
    // Длинная вереница: окно шагов вокруг текущего (у законченной — первые), остальное — счётчиком.
    const around = current >= 0 ? current : asking ? chain.results.findIndex((result) => result === null) : 0;
    const start = Math.max(0, Math.min(around - 1, lines.length - window));
    const shown = lines.slice(start, start + window);
    const rest = lines.length - start - shown.length;
    return [...heads, ...shown.slice(0, rest > 0 ? -1 : undefined), ...(rest > 0 ? [`… ещё шагов: ${rest + 1}`] : [])];
  }

  private runningLines(nowMs: number): string[] {
    const lines: string[] = [];
    // Шаг идущей вереницы — «идёт» от плана или прошлого шага. С ядра 0.7.156 шаг начинается событием своего тула
    // (#6245): этот тул и есть шаг — отдельной строкой его не повторяем (стенд 18.12.2026: одна поездка занимала три
    // строки из четырёх — «едет → санузел», «шаг 1 из 2: санузел», «navigate_to_waypoint»), а тул встречи с именем
    // идёт в строку шага: «▶ шаг 2 из 2: find_person: Пётр Сергеевич». Начало шага, известное только по доске (вошли
    // посреди маршрута), не выдумываем.
    const stepRuns = new Set<ToolRun>();
    const steps: RunningStep[] = [];
    for (const chain of this.liveChains()) {
      const index = chain.results.findIndex((result) => result === null);
      if (index < 0) continue;
      if (this.askingNow(chain, nowMs) && chain.asking !== null) {
        // Ход «куда ещё»: робот стоит и решает — шагом это ещё не стало.
        const line = `▶ решает, куда ещё · ${formatSeconds(nowMs - chain.asking.atMs)}`;
        steps.push({ line, place: null, position: "", drive: false });
        continue;
      }
      const run = this.stepRun(chain);
      if (run?.status === null) stepRuns.add(run);
      const place = run?.label ? null : chain.steps[index] || null;
      // `place` — подпись как у ядра (по ней шаг сверяется с целью Nav2), на экране — словом, если это имя тула.
      const label = run?.label ? named(run) : place !== null ? toolWord(place) : `шаг ${index + 1}`;
      const since = Number.isFinite(chain.stepSinceMs) ? ` · ${formatSeconds(nowMs - chain.stepSinceMs)}` : "";
      const position = `шаг ${index + 1} из ${chain.steps.length}`;
      const drive = run !== null && run.status === null && run.tool === WAYPOINT_TOOL;
      steps.push({ line: `▶ ${position}: ${label}${since}`, place, position, drive });
    }
    // Куда робот едет на самом деле — первой строкой, кто бы ни дал цель (замечание владельца 18.12). Едет в точку
    // идущего шага — одна строка «▶ шаг 1 из 2: едет → санузел · 1,8 м · 3 мин 13 с» вместо двух (стенд HIL 18.12.2026:
    // «едет → санузел · … · от диалога» и «шаг 1 из 2: санузел»). Шаг — впереди: на узком «ИСПОЛНЯЕТСЯ» шлема хвост
    // строки обрезается.
    const nav = this.nav;
    if (nav !== null && nowMs - nav.atMs <= NAV_ACTIVITY_STALE_MS) {
      const ageMs = nav.activity.ageS * 1000 + (nowMs - nav.atMs);
      const activity = nav.activity;
      const same = activity.fromConsole ? -1 : steps.findIndex((step) => stepDrives(step, activity.target));
      // Имени точки у конца пути ещё нет — пишем точку шага: туда и едет (через пару секунд Nav2 назовёт её сам).
      const shown = same >= 0 && activity.target === null ? { ...activity, target: steps[same].place } : activity;
      const who = same >= 0 ? "" : this.navSource(activity, ageMs);
      const line = navActivityLine(shown, formatSeconds(ageMs), who);
      if (line !== null && same >= 0) {
        lines.push(line.replace(/^▶ /, `▶ ${steps[same].position}: `));
        steps.splice(same, 1);
      } else if (line !== null) {
        lines.push(line);
      }
    }
    lines.push(...steps.map((step) => step.line));
    const runs = [...this.runs.values()].sort((a, b) => b.startedAtMs - a.startedAtMs);
    for (const run of runs) {
      if (run.status !== null || stepRuns.has(run) || this.lostByBoard(run)) continue;
      lines.push(`▶ ${named(run)} · ${formatSeconds(nowMs - run.startedAtMs)}`);
    }
    for (const item of this.boardOnlyActing()) {
      lines.push(`▶ ${named(item)} · ${formatSeconds(nowMs - item.startedAtMs)}`);
    }
    for (const run of runs) {
      if (run.status === null) continue;
      // Удача — галочкой, без слова; отказ, ошибка и вытесненный — словом.
      const outcome = run.status === "ok" ? "✓" : `✗ ${word(ACTION_WORDS, run.status)}:`;
      // Без «start» начало неизвестно — длительность не выдумываем.
      lines.push(run.started ? `${outcome} ${named(run)} · ${formatDuration(run.endedAtMs - run.startedAtMs)}` : `${outcome} ${named(run)}`);
    }
    return lines.length > 0 ? lines.slice(0, RUNNING_LINES) : [MIND_DASH];
  }

  /**
   * Тул, которым начался идущий шаг вереницы: самый ранний тул её хода, начатый не раньше шага (с запасом
   * `STEP_RUN_SLACK_MS`). Тулы, позванные внутри шага позже (осмотр на месте: `memory_search`, `observe`), — не он.
   * Без события начала (ядро до 0.7.156) такого тула нет — `null`.
   */
  private stepRun(chain: ChainState): ToolRun | null {
    let first: ToolRun | null = null;
    for (const run of this.runs.values()) {
      if (run.turn !== chain.turn || !run.started || run.startedAtMs < chain.stepSinceMs - STEP_RUN_SLACK_MS) continue;
      if (first === null || run.startedAtMs < first.startedAtMs) first = run;
    }
    return first;
  }

  /** Тул агента доски, которого нет среди её действий, хотя доска пришла позже его запуска: итог не дошёл. */
  private lostByBoard(run: ToolRun): boolean {
    const board = this.board;
    if (board === null || run.agent !== board.tasks.agent || board.tasks.acting.length >= BOARD_ACTING_MAX) return false;
    if (board.atMs < run.startedAtMs + BOARD_GRACE_MS) return false;
    return !board.tasks.acting.some((item) => item.tool === run.tool);
  }

  /** Действия доски, которых нет среди идущих тулов из событий (шлем вошёл позже их запуска). */
  private boardOnlyActing(): { tool: string; label: string; startedAtMs: number }[] {
    const board = this.board;
    if (board === null) return [];
    const runs = [...this.runs.values()];
    const running = runs.filter((run) => run.status === null).map((run) => run.tool);
    const out: { tool: string; label: string; startedAtMs: number }[] = [];
    for (const item of board.tasks.acting) {
      const at = running.indexOf(item.tool);
      if (at >= 0) {
        running.splice(at, 1);
        continue;
      }
      // Итог пришёл событием позже доски — доска о нём ещё не знает.
      if (runs.some((run) => run.tool === item.tool && run.status !== null && run.endedAtMs >= board.atMs)) continue;
      out.push({ tool: item.tool, label: item.label ?? "", startedAtMs: board.atMs - item.ageS * 1000 });
    }
    return out;
  }
}

/** Тул строкой «ИСПОЛНЯЕТСЯ», идущий и законченный: словом, у тула встречи — с именем («поиск: Пётр Сергеевич»). */
function named(item: { tool: string; label: string; group?: MindGroup | null }): string {
  if (item.group) return `${toolWord(item.tool)}: ${groupCountText(item.group)}`;
  if (!item.label) return toolWord(item.tool);
  return `${PERSON_TOOL_WORDS[item.tool] ?? toolWord(item.tool)}: ${item.label}`;
}

/** Дотянуть подписи, тулы и итоги вереницы до `length` шагов (шаг или итог пришёл раньше плана). */
function padChain(chain: ChainState, length: number): void {
  while (chain.steps.length < length) chain.steps.push("");
  while (chain.tools.length < chain.steps.length) chain.tools.push(null);
  while (chain.results.length < chain.steps.length) chain.results.push(null);
  while (chain.groups.length < chain.steps.length) chain.groups.push(null);
}

function sameRoute(chain: ChainState, route: MindTasksRoute): boolean {
  return (
    chain.task === route.task &&
    chain.steps.length === route.steps.length &&
    chain.steps.every((label, index) => label === route.steps[index])
  );
}

/**
 * Вереница из событий у вошедшего посреди маршрута: плана в последних событиях уже нет, её собрали итоги шагов — без
 * задачи и не до конца. Это тот же маршрут доски, если известные шаги совпадают с ним по местам: её ход и начало шага
 * нужны, чтобы тул шага шёл в строку шага (стенд HIL 18.12.2026: пульт, открытый посреди коммивояжёра, писал его
 * отдельно — «▶ navigate_to_waypoint · 9 с» под «▶ шаг 5 из 5: …»).
 */
function partOfRoute(chain: ChainState, route: MindTasksRoute): boolean {
  return (
    (chain.task === "" || chain.task === route.task) &&
    chain.steps.length <= route.steps.length &&
    chain.steps.some((label) => label !== "") &&
    chain.steps.every((label, index) => label === "" || label === route.steps[index])
  );
}

/**
 * Маршрут доски как вереница экрана. Есть та же вереница из событий — берутся её итоги и начало шага, а чего события
 * не донесли, — с доски; тогда начало шага неизвестно (NaN). Нет — всё с доски, начало шага неизвестно.
 */
function chainOfBoard(agent: string, route: MindTasksRoute, atMs: number, same: ChainState | undefined): ChainState {
  const total = Math.max(route.steps.length, route.statuses.length);
  const steps = Array.from({ length: total }, (_, index) => route.steps[index] || same?.steps[index] || "");
  const tools = steps.map((_, index) => same?.tools[index] ?? null);
  const fromBoard = (index: number): string | null =>
    index < route.statuses.length ? route.statuses[index] || UNKNOWN_RESULT : null;
  const results = steps.map((_, index) => same?.results[index] ?? fromBoard(index));
  const filledByBoard = same !== undefined && steps.some((_, index) => same.results[index] == null && fromBoard(index) !== null);
  return {
    turn: same?.turn ?? "",
    agent,
    task: route.task,
    stepSinceMs: same !== undefined && !filledByBoard ? same.stepSinceMs : Number.NaN,
    steps,
    tools,
    results,
    groups: steps.map((_, index) => same?.groups[index] ?? null),
    ended: false,
    stopped: false,
    timedOut: false,
    goal: boardGoal(same?.goal ?? null, route.goal ?? null),
    handed: false,
    asking: same?.asking ?? null,
    startedAtMs: same?.startedAtMs ?? atMs - route.ageS * 1000,
    lastAtMs: same?.lastAtMs ?? atMs
  };
}

/**
 * Цель маршрута доски: из событий той же вереницы, если их счёт сказан, иначе — доски (шлем вошёл посреди маршрута:
 * план и счёт выпали из последних событий; у плана хода «куда ещё» счёта нет, а доска его уже продолжила).
 */
function boardGoal(fromEvents: MindGoal | null, fromBoard: MindGoal | null): MindGoal | null {
  if (fromEvents !== null && (fromEvents.done !== null || fromBoard === null)) return fromEvents;
  return fromBoard ?? fromEvents;
}

function blockOfKind(kind: MindKind): MindBlockId {
  switch (kind) {
    case "heard":
    case "user":
      return "heard";
    case "command":
      return "decided";
    case "action":
      return "doing";
    case "speech":
    case "turn":
    case "chain":
      return "says";
  }
}

/** Время предыдущего шага хода до `t`: от него считается задержка блока. */
function previousT(turn: TurnState, before: MindEvent): number | null {
  const steps = [turn.heard, turn.command, ...turn.actions, turn.speech].filter(
    (event): event is MindEvent => event !== null && event.seq < before.seq
  );
  if (steps.length === 0) return null;
  return steps.reduce((latest, event) => (event.seq > latest.seq ? event : latest)).t;
}

function addresseeBlock(turn: TurnState | null): MindBlockView {
  const heard = turn?.heard ?? null;
  if (turn === null || heard === null) return DASH_BLOCK;
  if (heard.kind === "heard") {
    return { text: "НИКОМУ", note: word(REASON_WORDS, heard.data.reason) || "не адресовано", tone: "dim" };
  }
  const agent = AGENT_WORDS[turn.agent] ?? turn.agent.toUpperCase();
  const how = word(SOURCE_WORDS, heard.data.source);
  return { text: how ? `${agent}\n${how}` : agent, note: "", tone: "normal" };
}

function decidedBlock(turn: TurnState | null): MindBlockView {
  const command = turn?.command ?? null;
  if (turn === null || command === null) return DASH_BLOCK;
  const note = formatDelay(previousT(turn, command), command.t);
  const provider = typeof command.data.provider === "string" ? `модель: ${command.data.provider}` : "";
  if (command.data.valid === false) {
    const reason = word(REASON_WORDS, command.data.reason);
    return { text: ["✗ НАРУШЕНИЕ", reason, provider].filter(Boolean).join("\n"), note, tone: "bad" };
  }
  const tools = Array.isArray(command.data.tools) ? command.data.tools.filter((t) => typeof t === "string") : [];
  const lines = ["✓ ПРИНЯТО", toolsSummary(tools), performText(command.data.perform), provider];
  return { text: lines.filter(Boolean).join("\n"), note, tone: "ok" };
}

/**
 * Тулы решения строкой: повтор одного тула — счётчиком, по порядку первых появлений: «navigate_to_waypoint ×4, say».
 * Маршрут из четырёх поездок занимал весь блок «РЕШИЛ» одним и тем же именем и обрывался «…» (отрисовка шлема
 * 19.12.2026), а «модель: …» под ним не помещалась. Счётчик — через неразрывный пробел: перенос его не отрывает.
 */
export function toolsSummary(tools: readonly string[]): string {
  const counts = new Map<string, number>();
  for (const tool of tools) counts.set(toolWord(tool), (counts.get(toolWord(tool)) ?? 0) + 1);
  return [...counts].map(([tool, count]) => (count > 1 ? `${tool}${NBSP}×${count}` : tool)).join(", ");
}

function doingBlock(turn: TurnState | null, chain: ChainState | undefined, goalDone: number): MindBlockView {
  if (turn === null || turn.actions.length === 0) {
    if (turn !== null && chain !== undefined) return chainDoingBlock(chain, goalDone);
    // Выступление — не тул, действий в ходе нет: называем его, а не «без действий».
    const perform = performText(turn?.command?.data.perform);
    if (perform) return { text: perform, note: "", tone: "normal" };
    const idle = turn !== null && turn.summary !== null && turn.id !== "";
    return idle ? { text: "без действий", note: "", tone: "dim" } : DASH_BLOCK;
  }
  const last = turn.actions[turn.actions.length - 1];
  const tool = typeof last.data.tool === "string" ? last.data.tool : "тул";
  const status = typeof last.data.status === "string" ? last.data.status : "";
  const reason = typeof last.data.reason === "string" ? last.data.reason : "";
  // Тул шлёт «start» и итог — это одно действие; считаем запуски (нет запусков — события).
  const started = turn.actions.filter((action) => action.data.status === "start").length;
  const runs = started || turn.actions.length;
  const count = runs > 1 ? `действий в ходе: ${runs}` : "";
  // Разворот к людям (ядро 0.7.183) — сколько гостей в группе: «дошли ли все» на экскурсии.
  const group = parseGroup(last.data.group);
  const guests = group === null ? "" : group.expected !== null ? `гостей: ${group.seen} из ${group.expected}` : `людей рядом: ${group.seen}`;
  const text = [toolWord(tool), [word(ACTION_WORDS, status), reason].filter(Boolean).join(": "), guests, count].filter(Boolean);
  const tone: MindTone = status === "ok" ? "ok" : status === "error" || status === "rejected" ? "bad" : "normal";
  return { text: text.join("\n"), note: formatDelay(previousT(turn, last), last.t), tone };
}

/**
 * «ДЕЛАЕТ» хода, который запустил вереницу. Тулы шагов идут после хода (ядро шлёт их итоги позже), и в самом ходе
 * действий нет — раньше блок писал «без действий», хотя робот уже ехал (запись шлема 18.12.2026: «съезди в санузел…
 * и доложи Петру Сергеевичу»). Теперь — вереница: сколько шагов и какой идёт; законченная — сколько сделано.
 * У маршрута с целью — ещё и счёт цели («продано 1 из 3»), итог — по цели.
 */
function chainDoingBlock(chain: ChainState, goalDone: number): MindBlockView {
  const total = chain.steps.length;
  const head = `${(TASK_WORDS[chain.task] ?? "ВЕРЕНИЦА").toLowerCase()}: ${total} ${plural(total, "шаг", "шага", "шагов")}`;
  const goal = chain.goal;
  if (goal !== null) {
    const count = goalCountText({ ...goal, item: "" }, goalDone);
    if (chain.handed) return { text: `${head}\n${count}\nпередан новому маршруту`, note: "", tone: "normal" };
    if (chain.ended) return { text: `${head}\n${count}`, note: "", tone: goalDone >= goal.target ? "ok" : "bad" };
    const current = chain.results.findIndex((result) => result === null);
    const label = current >= 0 ? toolWord(chain.steps[current] || `шаг ${current + 1}`) : "";
    return { text: label ? `${head}\n${count}\n▶ ${label}` : `${head}\n${count}`, note: "", tone: "normal" };
  }
  if (chain.ended) {
    const done = chain.results.filter((result) => result === "done" || result === "pending").length;
    return { text: `${head}\nсделано ${done} из ${total}`, note: "", tone: done === total ? "ok" : "bad" };
  }
  const current = chain.results.findIndex((result) => result === null);
  const label = current >= 0 ? toolWord(chain.steps[current] || `шаг ${current + 1}`) : "";
  return { text: label ? `${head}\n▶ ${label}` : head, note: "", tone: "normal" };
}

function plural(n: number, one: string, few: string, many: string): string {
  const tens = n % 100;
  const units = n % 10;
  if (tens >= 11 && tens <= 14) return many;
  if (units === 1) return one;
  if (units >= 2 && units <= 4) return few;
  return many;
}

function saysBlock(turn: TurnState | null): MindBlockView {
  const speech = turn?.speech ?? null;
  if (turn === null || speech === null) return DASH_BLOCK;
  return { text: speech.text || MIND_DASH, note: formatDelay(previousT(turn, speech), speech.t), tone: "normal" };
}

function summaryLine(turn: TurnState | null, active: boolean): string {
  if (turn === null) return "ходов ещё не было — экран оживёт с первой фразой роботу";
  if (turn.id === "") return "фраза не роботу — хода нет";
  const agent = AGENT_WORDS[turn.agent] ?? turn.agent;
  const head = `ход ${turn.id.slice(0, 8)} · ${agent.toLowerCase()}`;
  const summary = turn.summary;
  if (summary === null) return active ? `${head} · идёт` : `${head} · итога не было`;
  const data = summary.data;
  const parts = [head];
  if (typeof data.latency_ms === "number") parts.push(`${(data.latency_ms / 1000).toFixed(1).replace(".", ",")} с`);
  if (typeof data.llm_calls === "number") parts.push(`вызовов модели: ${data.llm_calls}`);
  if (typeof data.tokens === "number") parts.push(`токенов: ${data.tokens}`);
  if (typeof data.status === "string") parts.push(`итог: ${turnOutcome(data.status, data.reason)}`);
  return parts.join(" · ");
}

/** Итог хода словами: «готово», «не вышло — модель не ответила»; причина — только у провала и отмены. */
function turnOutcome(status: string, reason: unknown): string {
  const what = word(TURN_STATUS_WORDS, status);
  const why = status === "failed" || status === "cancelled" ? word(TURN_REASON_WORDS, reason) : "";
  return why ? `${what} — ${why}` : what;
}

/**
 * Пометка хода по приезде для «УСЛЫШАЛ»: без скобок — куда приехал и что поручил себе, строками (стенд HIL 18.12.2026:
 * «[приехал: санузел. Поручение себе по приезде: посмотри камерой…» читалась фразой человека). Обрезанное лентой
 * поручение кончается «…»; незнакомый вид пометки — как есть.
 */
export function stopNoteText(text: string): string {
  const match = STOP_NOTE_RE.exec(text);
  if (match === null) return text;
  const [, place, brief, closed] = match;
  if (brief === undefined) return `приехал: ${place}`;
  return `приехал: ${place}\nпоручение себе: ${brief.trim()}${closed ? "" : "…"}`;
}

/**
 * Пометка хода «куда ещё» для «УСЛЫШАЛ» (ядро 0.7.165): без скобок и наставлений модели — счёт цели и где уже был:
 * «куда ещё: продано 1 из 3 (газета)\nуже был: столовая, аудитория 101». Незнакомый вид пометки — как есть.
 */
export function goalMoreText(text: string): string {
  const match = GOAL_MORE_RE.exec(text);
  if (match === null) return text;
  const [, verb, target, item, done, places] = match;
  const what = GOAL_VERB_DONE[verb];
  const count = what ? `${what} ${done} из ${target}` : `${verb} ${target}, сделано ${done}`;
  const head = `куда ещё: ${count}${item ? ` (${item})` : ""}`;
  return places ? `${head}\nуже был: ${places}` : head;
}

/**
 * Реплика хода для «УСЛЫШАЛ»: у ходов, чья реплика — пометка ядра себе (по приезде, «куда ещё», продолжение просьбы
 * и задания оператора), — без скобок и наставлений модели; у остальных — как есть.
 */
export function codeNoteText(source: unknown, text: string): string {
  if (source === STOP_SOURCE) return stopNoteText(text);
  if (source === GOAL_SOURCE) return goalMoreText(text);
  if (source === REQUEST_SOURCE) {
    const match = REQUEST_NOTE_RE.exec(text);
    if (match === null) return text;
    const [, summary, request, closed] = match;
    return `маршрут кончился: ${summary.trim()}\nпросьба: «${request.trim().replace(/…$/, "")}${closed ? "»" : "…»"}`;
  }
  if (source === TASK_SOURCE) {
    const match = TASK_NOTE_RE.exec(text);
    if (match === null) return text;
    const [, round, limit, summary] = match;
    return `задание: продолжение ${round} из ${limit}\nитог прошлой части: ${summary.trim()}`;
  }
  return text;
}

/**
 * Перенос текста по словам в ширину `maxWidth`, не больше `maxLines` строк; не поместилось — последняя строка
 * кончается «…». `measure` — ширина строки (в панели — `ctx.measureText`). `\n` в тексте — принудительный перенос.
 */
export function wrapText(text: string, maxWidth: number, maxLines: number, measure: (s: string) => number): string[] {
  if (maxLines <= 0) return [];
  const all: string[] = [];
  for (const paragraph of text.split("\n")) {
    let line = "";
    // Неразрывный пробел (bindUnits) переносом не рвётся.
    for (const piece of paragraph.split(/[^\S\u00a0]+/).filter(Boolean)) {
      const candidate = line ? `${line} ${piece}` : piece;
      if (measure(candidate) <= maxWidth) {
        line = candidate;
        continue;
      }
      if (line) all.push(line);
      line = piece;
      // Слово длиннее строки — режем: по «_», «-», «/», если они есть в том, что помещается, иначе по буквам.
      while (line.length > 1 && measure(line) > maxWidth) {
        let cut = line.length - 1;
        while (cut > 1 && measure(line.slice(0, cut)) > maxWidth) cut -= 1;
        const joint = Math.max(line.lastIndexOf("_", cut - 1), line.lastIndexOf("-", cut - 1), line.lastIndexOf("/", cut - 1));
        if (joint >= 2) cut = joint + 1;
        all.push(line.slice(0, cut));
        line = line.slice(cut);
      }
    }
    all.push(line);
    if (all.length > maxLines) break;
  }
  if (all.length <= maxLines) return all;
  const lines = all.slice(0, maxLines);
  lines[maxLines - 1] = ellipsize(lines[maxLines - 1], maxWidth, measure);
  return lines;
}

function ellipsize(line: string, maxWidth: number, measure: (s: string) => number): string {
  let text = line;
  while (text.length > 0 && measure(`${text}…`) > maxWidth) text = text.slice(0, -1);
  return `${text.replace(/[\s,;·]+$/, "")}…`;
}
