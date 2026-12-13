// «Чёрный ящик» страницы: что делал клиент, пока сервер его не слышал (issue #5672).
//
// 13.12.2026 сеанс в шлеме закрыл сторож сервера, лучи замерли, шлем не вошёл заново. По журналу сервера видно
// только, что HELLO больше не пришёл. Что делала страница — открывала ли сокет и сколько это заняло, падала ли с
// ошибкой, видел ли шлем сцену — не узнать: консоль браузера в шлеме без кабеля не прочитать.
//
// Журнал хранит последние события страницы в localStorage и отдаёт неотправленные пачками: main.ts шлёт их серверу
// командой `client_journal` при входе и раз в десять секунд. Записи о времени без связи и о прошлой загрузке
// страницы (оператор перезагрузил её, потому что «всё замерло») приходят со следующим сеансом, и сервер пишет их в
// свой журнал рядом со строками сеанса.
//
// Запись: время (часы клиента), номер загрузки страницы, текст. Одинаковые записи подряд сворачиваются в одну со
// счётчиком — ошибка на каждом кадре не вытесняет остальное. Хранилища нет (приватный режим, квота) — журнал живёт
// в памяти до закрытия страницы.

export const JOURNAL_STORAGE_KEY = "rob_box.quest.journal.v1";
/** Столько записей хранится; старые вытесняются, отправлены они или нет. */
export const JOURNAL_MAX_ENTRIES = 120;
/** Знаков в тексте записи. Сервер принимает запись до 240 знаков вместе с временем и номером загрузки. */
export const JOURNAL_MAX_TEXT = 200;
/** Записей в одной команде `client_journal`; сервер принимает до 40. */
export const JOURNAL_BATCH = 30;
/** Счётчик повторов пишется на диск не чаще: ошибка на каждом кадре — это 90 записей в секунду. */
export const JOURNAL_REPEAT_SAVE_MS = 1000;

/** Хранилище в той части, которая нужна журналу (`localStorage` ей удовлетворяет). */
export interface JournalStorage {
  getItem(key: string): string | null;
  setItem(key: string, value: string): void;
}

interface StoredEntry {
  /** Порядковый номер записи, растёт через перезагрузки. */
  i: number;
  /** Время записи, мс эпохи, часы клиента. */
  t: number;
  /** Номер загрузки страницы. */
  b: number;
  /** Текст. */
  s: string;
  /** Сколько раз подряд; нет поля — один. */
  n?: number;
}

interface StoredJournal {
  boot: number;
  next: number;
  sent: number;
  dropped: number;
  entries: StoredEntry[];
}

export interface JournalBatch {
  lines: string[];
  /** Номер последней записи пачки — для `confirm`. */
  through: number;
}

export interface ClientJournal {
  /** Номер этой загрузки страницы. */
  readonly boot: number;
  /** Записать событие. */
  note(text: string): void;
  /** Неотправленные записи, не больше `JOURNAL_BATCH`; `null` — всё отправлено. */
  takeBatch(): JournalBatch | null;
  /** Пачка ушла в сокет: больше её не шлём. */
  confirm(through: number): void;
  /** Записать на диск отложенное (счётчики повторов) — перед закрытием страницы. */
  flush(): void;
}

export interface ClientJournalOptions {
  storage: JournalStorage | null;
  /** Часы, мс эпохи. По умолчанию `Date.now`. */
  now?: () => number;
}

function emptyJournal(): StoredJournal {
  return { boot: 0, next: 1, sent: 0, dropped: 0, entries: [] };
}

function isStoredEntry(value: unknown): value is StoredEntry {
  const entry = value as Partial<StoredEntry> | null;
  return (
    typeof entry === "object" &&
    entry !== null &&
    typeof entry.i === "number" &&
    typeof entry.t === "number" &&
    typeof entry.b === "number" &&
    typeof entry.s === "string" &&
    (entry.n === undefined || typeof entry.n === "number")
  );
}

/** Прочитать журнал из хранилища; чего нет или что испорчено — пустой журнал. */
export function loadJournal(storage: JournalStorage | null): StoredJournal {
  if (storage === null) return emptyJournal();
  try {
    const raw = storage.getItem(JOURNAL_STORAGE_KEY);
    if (raw === null) return emptyJournal();
    const parsed = JSON.parse(raw) as Partial<StoredJournal> | null;
    if (typeof parsed !== "object" || parsed === null || !Array.isArray(parsed.entries)) return emptyJournal();
    const entries = parsed.entries.filter(isStoredEntry);
    const lastIndex = entries.reduce((max, entry) => Math.max(max, entry.i), 0);
    return {
      boot: typeof parsed.boot === "number" ? parsed.boot : 0,
      next: Math.max(typeof parsed.next === "number" ? parsed.next : 1, lastIndex + 1),
      sent: typeof parsed.sent === "number" ? parsed.sent : 0,
      dropped: typeof parsed.dropped === "number" ? parsed.dropped : 0,
      entries
    };
  } catch {
    return emptyJournal();
  }
}

/** Запись строкой для сервера: «2026-12-13T11:04:37.912Z b3 текст ×90». */
export function journalLine(entry: { t: number; b: number; s: string; n?: number }): string {
  const repeats = entry.n !== undefined && entry.n > 1 ? ` ×${entry.n}` : "";
  return `${new Date(entry.t).toISOString()} b${entry.b} ${entry.s}${repeats}`;
}

/** Текст записи одной строкой: без переводов строк и прочих управляющих знаков, не длиннее `JOURNAL_MAX_TEXT`. */
export function journalText(text: string): string {
  // eslint-disable-next-line no-control-regex
  const flat = text
    .replace(/[\u0000-\u001f\u007f]+/g, " ")
    .replace(/\s+/g, " ")
    .trim();
  return flat.length > JOURNAL_MAX_TEXT ? `${flat.slice(0, JOURNAL_MAX_TEXT - 1)}…` : flat;
}

export function createClientJournal(opts: ClientJournalOptions): ClientJournal {
  const now = opts.now ?? ((): number => Date.now());
  const storage = opts.storage;
  const state = loadJournal(storage);
  state.boot += 1;
  let storageBroken = false;
  let lastSaveMs = 0;
  let unsaved = false;

  function save(): void {
    unsaved = false;
    lastSaveMs = now();
    if (storage === null || storageBroken) return;
    try {
      storage.setItem(JOURNAL_STORAGE_KEY, JSON.stringify(state));
    } catch {
      // Квота или запрет хранилища: дальше живём в памяти, не пытаясь писать на каждое событие.
      storageBroken = true;
    }
  }

  function trim(): void {
    while (state.entries.length > JOURNAL_MAX_ENTRIES) {
      const removed = state.entries.shift();
      // Вытеснена запись, которую сервер так и не получил, — скажем ему, сколько таких.
      if (removed !== undefined && removed.i > state.sent) state.dropped += 1;
    }
  }

  save();

  return {
    boot: state.boot,
    note(text: string): void {
      const flat = journalText(text);
      if (flat.length === 0) return;
      const last = state.entries[state.entries.length - 1];
      if (last !== undefined && last.s === flat && last.b === state.boot && last.i > state.sent) {
        last.n = (last.n ?? 1) + 1;
        unsaved = true;
        if (now() - lastSaveMs >= JOURNAL_REPEAT_SAVE_MS) save();
        return;
      }
      state.entries.push({ i: state.next, t: now(), b: state.boot, s: flat });
      state.next += 1;
      trim();
      save();
    },
    takeBatch(): JournalBatch | null {
      const pending = state.entries.filter((entry) => entry.i > state.sent).slice(0, JOURNAL_BATCH);
      if (pending.length === 0) return null;
      const lines = pending.map(journalLine);
      if (state.dropped > 0) {
        lines.unshift(`${new Date(now()).toISOString()} b${state.boot} журнал: вытеснено неотправленных записей: ${state.dropped}`);
      }
      return { lines, through: pending[pending.length - 1].i };
    },
    confirm(through: number): void {
      if (through <= state.sent) return;
      state.sent = through;
      state.dropped = 0;
      save();
    },
    flush(): void {
      if (unsaved) save();
    }
  };
}
