// Что оператор видит в шлеме, когда связи с консолью нет (issue #5672).
//
// Строка RECONNECTING… и оверлей ошибки живут в DOM, в сеансе immersive-vr их не видно: 13.12.2026 оператор в шлеме
// увидел только замершие лучи и не знал, пробует ли консоль войти заново. Теперь разрыв — красная строка на полосе
// статуса мостика с секундами и номером попытки, а после входа — жёлтая строка на несколько секунд о том, сколько
// длился разрыв: короткий разрыв (секунда) иначе остался бы незамеченным, а взвод стика он снимает.
//
// Модуль ничего не знает о сокете: о потере, попытках и входе ему говорит main.ts. Часы — аргументом.

/** Сколько держится строка «связь вернулась». */
export const LINK_RESTORED_NOTE_MS = 6000;

export interface LinkAlert {
  text: string;
  level: "warn" | "error";
}

export interface LinkStatus {
  /** Связь потеряна. Повторный вызов за тот же разрыв начало отсчёта не сдвигает. */
  noteLost(nowMs: number): void;
  /** Назначена очередная попытка входа. Если разрыв ещё не отмечен — отмечает его. */
  noteAttempt(nowMs: number): void;
  /** Вход состоялся (WELCOME). */
  noteRestored(nowMs: number): void;
  /** Соединение закрыто окончательно или PIN отвергнут: строк о переподключении нет. */
  reset(): void;
  /** Строка для полосы статуса или `null`. Меняется со временем: полосу перерисовывают по таймеру. */
  alert(nowMs: number): LinkAlert | null;
}

/** «1,3» — секунды с десятыми через запятую; от десяти секунд — целые. */
export function outageSeconds(ms: number): string {
  const seconds = Math.max(0, ms) / 1000;
  if (seconds >= 10) return String(Math.round(seconds));
  return seconds.toFixed(1).replace(".", ",");
}

export function linkLostText(elapsedMs: number, attempt: number): string {
  const seconds = Math.floor(Math.max(0, elapsedMs) / 1000);
  return `Нет связи с консолью — вхожу заново: ${seconds} с, попытка ${Math.max(1, attempt)}`;
}

export function linkRestoredText(outageMs: number): string {
  return `Связь вернулась — разрыв длился ${outageSeconds(outageMs)} с`;
}

/** При явной смене виртуальной комнаты сокет меняется штатно. */
export function createLinkStatus(switchingRoom: () => boolean = () => false): LinkStatus {
  let lostSinceMs: number | null = null;
  let attempt = 0;
  let restoredAtMs: number | null = null;
  let lastOutageMs = 0;

  function restoredNoteLive(nowMs: number): boolean {
    return restoredAtMs !== null && nowMs - restoredAtMs < LINK_RESTORED_NOTE_MS;
  }

  return {
    noteLost(nowMs: number): void {
      if (switchingRoom()) return;
      if (lostSinceMs === null) lostSinceMs = nowMs;
      restoredAtMs = null;
    },
    noteAttempt(nowMs: number): void {
      if (switchingRoom()) return;
      if (lostSinceMs === null) lostSinceMs = nowMs;
      restoredAtMs = null;
      attempt += 1;
    },
    noteRestored(nowMs: number): void {
      if (lostSinceMs === null) return; // первого входа это не касается: разрыва не было
      lastOutageMs = nowMs - lostSinceMs;
      restoredAtMs = nowMs;
      lostSinceMs = null;
      attempt = 0;
    },
    reset(): void {
      lostSinceMs = null;
      restoredAtMs = null;
      attempt = 0;
    },
    alert(nowMs: number): LinkAlert | null {
      if (lostSinceMs !== null) {
        return { text: linkLostText(nowMs - lostSinceMs, attempt), level: "error" };
      }
      if (restoredNoteLive(nowMs)) return { text: linkRestoredText(lastOutageMs), level: "warn" };
      return null;
    }
  };
}
