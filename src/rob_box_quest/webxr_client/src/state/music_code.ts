// Панель «КОД» (#6949, Ж4): живой код трека, который играет робот, — разбор события консоли и слова экрана.
//
// Плеер робота на старте трека и на каждой смене вариации публикует карточку кода: строка на плеер деки, как у
// лайвкодера (`p1 >> jbass(offbeat, amp=0.20)`), и номера строк, переписанных этим шагом. Консоль
// (`core/music_code_feed.py`) сводит её со снимком плеера и шлёт событие `music_code`: `playing: true` — карточка,
// `playing: false` — код больше не звучит. Здесь — только разбор, части формы словами и подсветка строки; рисуют
// `scene/code_panel.ts` и пульт (`desk/panels.ts`).

export interface MusicCode {
  /** Диджей-сет, в котором играет трек; одиночный трек — `null`. */
  set: string | null;
  track: string;
  /** Часть формы, как её зовёт робот (`drop~2`); слова — `sectionWords`. */
  section: string | null;
  lines: string[];
  /** Номера строк (с нуля), переписанных последней сменой. */
  changed: number[];
  /** Имя сета с номером трека или заказ словами; нет — пусто. */
  title: string;
}

function str(value: unknown): string {
  return typeof value === "string" ? value.trim() : "";
}

/** Событие `music_code`: `card` — что играет, `null` — код не звучит. Чужое или битое событие — `null`. */
export function parseMusicCode(event: unknown): { card: MusicCode | null } | null {
  if (event === null || typeof event !== "object") return null;
  const e = event as Record<string, unknown>;
  if (e.type !== "music_code") return null;
  if (e.playing !== true) return { card: null };
  const track = str(e.track);
  if (!track || !Array.isArray(e.lines)) return null;
  const lines = e.lines.filter((line): line is string => typeof line === "string");
  if (lines.length === 0 || lines.length !== e.lines.length) return null;
  const changed = Array.isArray(e.changed) ? e.changed : [];
  return {
    card: {
      set: str(e.set) || null,
      track,
      section: str(e.section) || null,
      lines,
      changed: changed.filter((n): n is number => Number.isInteger(n) && n >= 0 && n < lines.length),
      title: str(e.title)
    }
  };
}

const SECTION_WORDS: Record<string, string> = {
  intro: "ВСТУПЛЕНИЕ",
  build: "РАЗГОН",
  drop: "ДРОП",
  break: "БРЕЙК",
  outro: "КОНЦОВКА",
  verse: "КУПЛЕТ",
  chorus: "ПРИПЕВ",
  bridge: "БРИДЖ",
  head: "ТЕМА",
  solo: "СОЛО",
  groove: "ГРУВ"
};

/** Часть формы словами: `drop2~3` — «ДРОП 2 · круг 3» (третий проход формы); незнакомая — как есть. */
export function sectionWords(name: string | null): string {
  if (name === null) return "";
  const match = /^([a-z]+)(?:_[a-z]+)?(\d*)(?:~(\d+))?$/.exec(name);
  const word = match ? SECTION_WORDS[match[1]] : undefined;
  if (!match || word === undefined) return name;
  return `${word}${match[2] ? ` ${match[2]}` : ""}${match[3] ? ` · круг ${match[3]}` : ""}`;
}

/** Чем покрасить кусок строки: плеер слева, знак, вызов, строка в кавычках, число, примечание, прочее. */
export type CodeTone = "player" | "sign" | "call" | "text" | "number" | "note" | "plain";

export interface CodeToken {
  text: string;
  tone: CodeTone;
}

// Кавычки — раньше «#»: решётка внутри строки в кавычках примечанием не бывает.
const TOKEN = /("[^"]*"?|'[^']*'?)|(#.*$)|(>>|=)|(\d+(?:\.\d+)?)|([\p{L}_][\p{L}\d_.]*)|(\s+|.)/gu;

/** Строка кода кусками для подсветки; склеенные куски дают ту же строку. */
export function codeTokens(line: string): CodeToken[] {
  const tokens: CodeToken[] = [];
  const push = (text: string, tone: CodeTone): void => {
    const last = tokens[tokens.length - 1];
    if (last !== undefined && last.tone === tone) last.text += text;
    else tokens.push({ text, tone });
  };
  for (const match of line.matchAll(TOKEN)) {
    const [text, quoted, note, sign, number, word] = match;
    if (quoted !== undefined) push(text, "text");
    else if (note !== undefined) push(text, "note");
    else if (sign !== undefined) push(text, "sign");
    else if (number !== undefined) push(text, "number");
    else if (word !== undefined) {
      const after = line.slice(match.index + text.length);
      push(text, match.index === 0 ? "player" : after.startsWith("(") ? "call" : "plain");
    } else push(text, "plain");
  }
  return tokens;
}
