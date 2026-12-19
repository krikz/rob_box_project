// Устаревшая страница перезагружается сама, пока оператор не смотрит (issue #5735).
//
// Страница мостика в шлеме живёт сутками, консоль за это время меняют. С #5721 страница знает, что устарела:
// консоль в WELCOME называет другую сборку клиента. Владелец решил (14.12.2026): пусть перезагружается сама.
// Цена известна: после перезагрузки в шлеме открыта форма PIN, а не мостик, — поэтому перезагрузка идёт, только
// когда оператор не смотрит (режим ожидания, #5718), и никогда — при надетом шлеме.
//
// Перезагрузка необратима: если консоль в этот момент не отдаёт страницу, в шлеме останется страница ошибки
// браузера, и вернуть мостик будет некому. Поэтому перед перезагрузкой страница сама запрашивает свой адрес мимо
// кэша и перезагружается, только увидев в ответе ту сборку, которую назвала консоль.
//
// Модуль без DOM: запрос, перезагрузка, хранилище и журнал приходят снаружи (main.ts, тесты, симулятор).

import { readBuildFromHtml } from "../diag/page_build";

/** Ключ в хранилище вкладки: сборка консоли, на которую страница уже перезагружалась. */
export const RELOAD_MARK_KEY = "rob_box.quest.reloaded_for.v1";
/** После отказа (консоль не ответила или отдаёт не ту сборку) следующая проверка — не раньше чем через столько. */
export const RELOAD_RETRY_MS = 30_000;
/** Пока связь отпущена в ожидании (#6221), страница спрашивает консоль о сборке так часто. */
export const PARKED_CHECK_MS = 60_000;

export interface ReloadSignals {
  /** Страница устарела: её сборка и сборка консоли известны и разные (#5721). */
  stale: boolean;
  /** Оператор не смотрит дольше порога ожидания: шлем снят или вкладка в фоне (#5718). */
  standby: boolean;
  /** Сеанс с консолью открыт: после WELCOME и до разрыва. */
  connected: boolean;
  /** Стик взведён. */
  armed: boolean;
  pageBuild: string | null;
  consoleBuild: string | null;
}

/**
 * Пора ли перезагружаться. `reloadedFor` — сборка консоли, на которую эта вкладка уже перезагружалась: вторая
 * перезагрузка на ту же сборку ничего не изменит, а без отметки страница могла бы перезагружаться по кругу.
 */
export function shouldReload(signals: ReloadSignals, reloadedFor: string | null): boolean {
  if (!signals.stale || !signals.standby || !signals.connected || signals.armed) return false;
  if (signals.pageBuild === null || signals.consoleBuild === null) return false;
  return reloadedFor !== signals.consoleBuild;
}

/** Признаки для сверки, пока связь отпущена в ожидании (#6221): WELCOME со сборкой консоли не приходит. */
export interface ParkedSignals {
  standby: boolean;
  armed: boolean;
  pageBuild: string | null;
}

/** Чем кончилась сверка: перезагрузились; консоль страницу не отдала; отдала не ту сборку; оператор вернулся. */
export type ReloadOutcome = "reloaded" | "unreachable" | "not_served_yet" | "operator_returned";

export interface ReloadDeps {
  /** Текст страницы по её адресу мимо кэша. `null` или исключение — консоль её не отдала. */
  fetchPage(): Promise<string | null>;
  /** Перезагрузить страницу. */
  reload(): void;
  /** Хранилище вкладки (`sessionStorage`); `null` — его нет. */
  storage: { getItem(key: string): string | null; setItem(key: string, value: string): void } | null;
  /** Запись в журнал страницы. */
  note(text: string): void;
  /** Записать журнал на диск: после перезагрузки его отправит новая страница. */
  flushJournal(): void;
}

export class StaleReloader {
  private checking = false;
  private retryAtMs = Number.NEGATIVE_INFINITY;
  private parkedCheckAtMs = Number.NEGATIVE_INFINITY;
  private lastRefusal: string | null = null;

  constructor(private readonly deps: ReloadDeps) {}

  /** Сборка консоли, на которую эта вкладка уже перезагружалась. */
  reloadedFor(): string | null {
    try {
      return this.deps.storage?.getItem(RELOAD_MARK_KEY) ?? null;
    } catch {
      return null;
    }
  }

  /**
   * Сверить признаки и, если пора, перезагрузиться. Зовётся по тику: дёшево, пока перезагружаться не надо.
   *
   * `signals` — функция, а не снимок: пока идёт запрос страницы, оператор может вернуться, и тогда перезагрузки
   * не будет. Возвращает итог сверки или `null`, если сверять было нечего.
   */
  async consider(signals: () => ReloadSignals, nowMs: number): Promise<ReloadOutcome | null> {
    if (this.checking || nowMs < this.retryAtMs) return null;
    const before = signals();
    const reloadedFor = this.reloadedFor();
    if (!shouldReload(before, reloadedFor)) {
      if (before.stale && before.consoleBuild !== null && reloadedFor === before.consoleBuild) {
        // Перезагрузка на эту сборку уже была, а страница осталась прежней (кэш?): по кругу не ходим.
        this.noteOnce(
          `перезагрузка на сборку ${before.consoleBuild} уже была, страница осталась ${before.pageBuild}: ` +
            "больше не перезагружаюсь"
        );
      }
      return null;
    }
    this.checking = true;
    try {
      let html: string | null;
      try {
        html = await this.deps.fetchPage();
      } catch {
        html = null;
      }
      if (html === null) {
        return this.refuse(nowMs, "unreachable", "перезагрузка отложена: консоль не отдала страницу");
      }
      const served = readBuildFromHtml(html);
      if (served !== before.consoleBuild) {
        return this.refuse(
          nowMs,
          "not_served_yet",
          `перезагрузка отложена: консоль называет сборку ${before.consoleBuild}, а отдаёт ${served ?? "без имени"}`
        );
      }
      const now = signals();
      if (now.consoleBuild !== before.consoleBuild || !shouldReload(now, this.reloadedFor())) {
        // Пока шёл запрос, оператор вернулся, взвёл стик или сменилась консоль: решение прежним признакам не верит.
        return "operator_returned";
      }
      this.mark(before.consoleBuild as string);
      this.deps.note(
        `страница перезагружается: оператор не смотрит, консоль отдаёт сборку ${before.consoleBuild} ` +
          `(открыта ${before.pageBuild})`
      );
      this.deps.flushJournal();
      this.deps.reload();
      return "reloaded";
    } finally {
      this.checking = false;
    }
  }

  /**
   * Связь отпущена, пока оператор не смотрит (#6221): консоль не называет свою сборку, поэтому раз в PARKED_CHECK_MS
   * страница сама спрашивает свой адрес мимо кэша и перезагружается, если консоль отдаёт другую сборку. Так шлем,
   * проспавший замену консоли, просыпается уже на новой странице — как и до #6221, когда он не отпускал связь.
   */
  async considerParked(signals: () => ParkedSignals, nowMs: number): Promise<ReloadOutcome | null> {
    if (this.checking || nowMs < this.parkedCheckAtMs) return null;
    const before = signals();
    if (!before.standby || before.armed || before.pageBuild === null) return null;
    this.parkedCheckAtMs = nowMs + PARKED_CHECK_MS;
    this.checking = true;
    try {
      let html: string | null;
      try {
        html = await this.deps.fetchPage();
      } catch {
        html = null;
      }
      // Консоль не ответила (её как раз меняют, сеть шлема спит) — спросим в следующий раз, без записи в журнал.
      if (html === null) return "unreachable";
      const served = readBuildFromHtml(html);
      if (served === null || served === before.pageBuild) return null;
      if (this.reloadedFor() === served) {
        this.noteOnce(`перезагрузка на сборку ${served} уже была, страница осталась ${before.pageBuild}: больше не перезагружаюсь`);
        return null;
      }
      const now = signals();
      if (!now.standby || now.armed) return "operator_returned";
      this.mark(served);
      this.deps.note(
        `страница перезагружается: связь отпущена в ожидании, консоль отдаёт сборку ${served} (открыта ${before.pageBuild})`
      );
      this.deps.flushJournal();
      this.deps.reload();
      return "reloaded";
    } finally {
      this.checking = false;
    }
  }

  private refuse(nowMs: number, outcome: ReloadOutcome, text: string): ReloadOutcome {
    this.retryAtMs = nowMs + RELOAD_RETRY_MS;
    this.noteOnce(text);
    return outcome;
  }

  /** Одна и та же причина подряд — одна запись: сверка идёт по тику, проверка консоли — раз в полминуты. */
  private noteOnce(text: string): void {
    if (text === this.lastRefusal) return;
    this.lastRefusal = text;
    this.deps.note(text);
  }

  private mark(consoleBuild: string): void {
    try {
      this.deps.storage?.setItem(RELOAD_MARK_KEY, consoleBuild);
    } catch {
      // Хранилища нет (приватный режим): отметки не будет, перезагрузка всё равно одна — новая страница
      // без PIN к консоли не подключится и сверять ей будет нечего.
    }
  }
}
