// Экран «ГОЛОВА» (issue #5895): что в голове у робота — схема хода УСЛЫШАЛ → КОМУ → РЕШИЛ → ДЕЛАЕТ → ГОВОРИТ.
//
// Чистая логика без canvas/DOM. Источник — события узла консоли `mind_event` и `mind_snapshot`
// (quest_node: /dialog/mind, core/mind_feed.py). Узел уже оставил только безопасное: имена тулов и коды причин,
// текст — только у сказанного вслух. Здесь события собираются в ход и превращаются в тексты блоков экрана.
//
// Правило ADR-0018: нет источника — нет данных. Пустой блок рисуется прочерком; «ЗАДАЧИ» честно говорят, что
// робот их пока не сообщает (вереница — следующий шаг #5895).

export type MindKind = "heard" | "user" | "command" | "action" | "speech" | "turn";

const MIND_KINDS: readonly MindKind[] = ["heard", "user", "command", "action", "speech", "turn"];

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

export const MIND_BLOCKS = ["heard", "addressee", "decided", "doing", "says"] as const;
export type MindBlockId = (typeof MIND_BLOCKS)[number];

export const MIND_BLOCK_TITLES: Record<MindBlockId, string> = {
  heard: "УСЛЫШАЛ",
  addressee: "КОМУ",
  decided: "РЕШИЛ",
  doing: "ДЕЛАЕТ",
  says: "ГОВОРИТ"
};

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
  /** «ЗАДАЧИ». */
  tasks: string[];
}

export const MIND_DASH = "—";
/** Ход без событий дольше этого считается брошенным: фоновую фразу можно показать вместо него. */
export const TURN_ACTIVE_MS = 30_000;
/** Закончившийся тул виден в «ИСПОЛНЯЕТСЯ» ещё столько. */
export const FINISHED_SHOW_MS = 10_000;
/** Тул без итога дольше этого — снимается (итог потерялся). */
export const RUNNING_FORGET_MS = 600_000;
const OLD_TURNS_KEPT = 20;
const ACTIONS_KEPT = 8;
const RUNNING_LINES = 4;

const AGENT_WORDS: Record<string, string> = { personality: "ЛИЧНОСТЬ", tars: "ТАРС" };
const SOURCE_WORDS: Record<string, string> = {
  voice: "голосом",
  stop: "«стоп»",
  stop_reply: "ответ на остановке",
  greeting_reply: "ответ на приветствие",
  text: "текстом",
  telegram: "из Telegram"
};
const REASON_WORDS: Record<string, string> = { no_wake: "нет слова вызова" };
const ACTION_WORDS: Record<string, string> = { start: "выполняет…", ok: "готово", rejected: "отказ", error: "ошибка" };

export const MIND_TASKS_NO_SOURCE = "робот пока не сообщает задачи — вереница будет следующим шагом";

const isRecord = (value: unknown): value is Record<string, unknown> => typeof value === "object" && value !== null;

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

interface ToolRun {
  tool: string;
  turn: string;
  startedAtMs: number;
  /** null — ещё идёт. */
  status: string | null;
  endedAtMs: number;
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

  /** Сколько событий принято (для отладки и тестов). */
  get seq(): number {
    return this.lastSeq;
  }

  reset(): void {
    this.lastSeq = 0;
    this.turn = null;
    this.background = null;
    this.oldTurns.length = 0;
    this.runs.clear();
  }

  apply(event: MindEvent, nowMs: number): boolean {
    // Номера растут, пока жив узел консоли: меньший или тот же номер — узел перезапущен, прежнее устарело.
    if (event.seq <= this.lastSeq) this.reset();
    this.lastSeq = event.seq;
    this.trackTool(event, nowMs);
    if (event.kind === "heard") return this.applyHeard(event, nowMs);
    return this.applyTurnEvent(event, nowMs);
  }

  applySnapshot(snapshot: MindSnapshot, nowMs: number): boolean {
    // Снимок меньше нашего номера — узел перезапущен: собрать экран заново. Иначе — только то, чего нет.
    if (snapshot.seq < this.lastSeq) this.reset();
    let changed = false;
    for (const event of snapshot.events) {
      if (event.seq <= this.lastSeq) continue;
      changed = this.apply(event, nowMs) || changed;
    }
    return changed;
  }

  hasRunning(): boolean {
    for (const run of this.runs.values()) if (run.status === null) return true;
    return false;
  }

  /** Есть ли что-то, что меняется само со временем (счётчики «ИСПОЛНЯЕТСЯ»). */
  needsClock(): boolean {
    return this.runs.size > 0;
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
    if (event.turn === "" || this.oldTurns.includes(event.turn)) return event.kind === "action";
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
    if (!tool || !status) return;
    const key = `${event.turn}|${tool}`;
    if (status === "start") {
      this.runs.set(key, { tool, turn: event.turn, startedAtMs: nowMs, status: null, endedAtMs: 0 });
      return;
    }
    const run = this.runs.get(key);
    this.runs.set(key, { tool, turn: event.turn, startedAtMs: run?.startedAtMs ?? nowMs, status, endedAtMs: nowMs });
  }

  /** Убрать давно закончившиеся и потерявшие итог тулы. Возвращает, изменился ли список. */
  expire(nowMs: number): boolean {
    let changed = false;
    for (const [key, run] of this.runs) {
      const finishedLongAgo = run.status !== null && nowMs - run.endedAtMs > FINISHED_SHOW_MS;
      const lost = run.status === null && nowMs - run.startedAtMs > RUNNING_FORGET_MS;
      if (finishedLongAgo || lost) {
        this.runs.delete(key);
        changed = true;
      }
    }
    return changed;
  }

  view(nowMs: number): MindView {
    const turn = this.turn;
    return {
      blocks: {
        heard: this.heardBlock(turn),
        addressee: addresseeBlock(turn),
        decided: decidedBlock(turn),
        doing: doingBlock(turn),
        says: saysBlock(turn)
      },
      current: this.currentBlock(nowMs),
      summary: summaryLine(turn, this.turnActive(nowMs)),
      running: this.runningLines(nowMs),
      tasks: [MIND_TASKS_NO_SOURCE]
    };
  }

  private heardBlock(turn: TurnState | null): MindBlockView {
    const heard = turn?.heard ?? null;
    const background = this.background ? `\n(фоном: ${this.background.text})` : "";
    if (heard === null) return background ? { text: MIND_DASH + background, note: "", tone: "dim" } : DASH_BLOCK;
    const how = heard.kind === "heard" ? "не мне" : word(SOURCE_WORDS, heard.data.source);
    const note = [formatRobotClock(heard.t), how].filter(Boolean).join(" · ");
    return { text: (heard.text || MIND_DASH) + background, note, tone: heard.kind === "heard" ? "dim" : "normal" };
  }

  private currentBlock(nowMs: number): MindBlockId | null {
    const turn = this.turn;
    if (turn === null || !this.turnActive(nowMs)) return null;
    for (const run of this.runs.values()) {
      if (run.status === null && run.turn === turn.id) return "doing";
    }
    return blockOfKind(turn.last.kind);
  }

  private runningLines(nowMs: number): string[] {
    const lines: string[] = [];
    const runs = [...this.runs.values()].sort((a, b) => b.startedAtMs - a.startedAtMs);
    for (const run of runs) {
      if (run.status === null) lines.push(`▶ ${run.tool} · ${formatSeconds(nowMs - run.startedAtMs)}`);
    }
    for (const run of runs) {
      if (run.status === null) continue;
      // Удача — галочкой, без слова; отказ и ошибка — словом.
      const outcome = run.status === "ok" ? "✓" : `✗ ${word(ACTION_WORDS, run.status)}:`;
      lines.push(`${outcome} ${run.tool} · ${formatDuration(run.endedAtMs - run.startedAtMs)}`);
    }
    return lines.length > 0 ? lines.slice(0, RUNNING_LINES) : [MIND_DASH];
  }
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
  return { text: AGENT_WORDS[turn.agent] ?? turn.agent.toUpperCase(), note: "ход начат", tone: "normal" };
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
  const lines = ["✓ РЕШЕНИЕ ПРИНЯТО", tools.length > 0 ? tools.join(", ") : "", provider];
  return { text: lines.filter(Boolean).join("\n"), note, tone: "ok" };
}

function doingBlock(turn: TurnState | null): MindBlockView {
  if (turn === null || turn.actions.length === 0) {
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
  const text = [tool, [word(ACTION_WORDS, status), reason].filter(Boolean).join(": "), count].filter(Boolean);
  const tone: MindTone = status === "ok" ? "ok" : status === "error" || status === "rejected" ? "bad" : "normal";
  return { text: text.join("\n"), note: formatDelay(previousT(turn, last), last.t), tone };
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
  const head = `ход ${turn.id.slice(0, 6)} · ${agent.toLowerCase()}`;
  const summary = turn.summary;
  if (summary === null) return active ? `${head} · идёт` : `${head} · итога не было`;
  const data = summary.data;
  const parts = [head];
  if (typeof data.latency_ms === "number") parts.push(`${(data.latency_ms / 1000).toFixed(1).replace(".", ",")} с`);
  if (typeof data.llm_calls === "number") parts.push(`вызовов модели: ${data.llm_calls}`);
  if (typeof data.tokens === "number") parts.push(`токенов: ${data.tokens}`);
  if (typeof data.status === "string") parts.push(data.status === "ok" ? "итог: ок" : `итог: ${data.status}`);
  return parts.join(" · ");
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
    for (const piece of paragraph.split(/\s+/).filter(Boolean)) {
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
