// Смотрит ли оператор на мостик (issue #5718).
//
// Страница в шлеме остаётся открытой, когда шлем снят. Потоки, которые нужны
// только глазам, в это время незачем тянуть с робота: камеры на роботе
// кодируют кадры, пока у них есть подписчик, а линк робот → площадка занят
// на две трети (#5711).
//
// Что известно странице:
//   * в сеансе XR — `XRSession.visibilityState`: `hidden` значит, что шлем снят
//     или сцену закрыло системное окно целиком; `visible-blurred` — оператор
//     видит сцену под системным меню, это «смотрит»;
//   * без сеанса XR — `document.visibilityState`: вкладка в фоне;
//   * без сеанса XR — давно ли плоскую страницу трогали (#6221). Браузер Quest
//     не прячет плоскую страницу, когда шлем засыпает: 18.12.2026 шлем владельца
//     спал на зарядке, а его страница с 16:13Z считала себя видимой и держала
//     сеанс консоли. Поэтому плоская страница, которую не трогали указкой или
//     клавишами `FLAT_IDLE_MS`, — тоже «не смотрит». Пульт `?desk=1` этого
//     правила не знает: на пульт смотрят и не трогая.
// В сеансе XR состояние документа не спрашиваем: браузеры по-разному называют
// видимость плоской страницы, пока идёт погружение.
//
// Короткий уход не считается: шлем приподняли, поправили — потоки не дёргаем.
// Ожидание наступает через `STANDBY_AFTER_MS` без взгляда и кончается сразу,
// как только оператор вернулся.

/** Столько оператор должен не смотреть, чтобы страница сняла потоки. */
export const STANDBY_AFTER_MS = 15_000;

/** Столько плоскую страницу не трогали — у неё никого нет (#6221). */
export const FLAT_IDLE_MS = 5 * 60_000;

/** События, по которым видно, что у плоской страницы кто-то есть: указка шлема приходит как `pointer*`. */
export const OPERATOR_INPUT_EVENTS = ["pointerdown", "pointermove", "keydown", "wheel", "touchstart"] as const;

/** Видимость сеанса XR; `null` — сеанса нет. */
export type XrVisibility = "visible" | "visible-blurred" | "hidden" | null;

export interface PresenceSignals {
  /** `document.visibilityState === "hidden"`. */
  documentHidden: boolean;
  xr: XrVisibility;
  /** Плоскую страницу не трогали `FLAT_IDLE_MS` (`FlatActivity.update`); у пульта всегда `false`. */
  flatIdle: boolean;
}

export function isWatching(signals: PresenceSignals): boolean {
  if (signals.xr !== null) return signals.xr !== "hidden";
  return !signals.documentHidden && !signals.flatIdle;
}

/** Строка журнала о входе в ожидание: по ней в журнале консоли видно, почему страница решила, что на неё не смотрят. */
export function standbyNote(signals: PresenceSignals): string {
  if (signals.xr === null && !signals.documentHidden && signals.flatIdle) {
    return `ожидание: плоскую страницу не трогали ${FLAT_IDLE_MS / 60_000} мин — потоки сняты`;
  }
  return "ожидание: оператор не смотрит 15 с — потоки сняты";
}

export interface FlatContext {
  /** Видимость сеанса XR; `null` — сеанса нет. */
  xr: XrVisibility;
  /** Стик взведён. */
  armed: boolean;
}

/**
 * Когда у плоской страницы последний раз кто-то был (#6221): трогали её указкой или клавишами, смотрели сцену XR,
 * держали взведённый стик. Скрытая страница отсчёт не сбрасывает: стала видимой сама (шлем проснулся на зарядке) —
 * это ещё не оператор; оператор сразу наведёт на неё указку.
 */
export class FlatActivity {
  private lastMs: number;

  constructor(nowMs: number) {
    this.lastMs = nowMs;
  }

  /** Указка или клавиша. */
  touch(nowMs: number): void {
    this.lastMs = Math.max(this.lastMs, nowMs);
  }

  /** Сверка по тику и событиям: давно ли плоскую страницу не трогали. */
  update(context: FlatContext, nowMs: number): boolean {
    const watchingXr = context.xr !== null && context.xr !== "hidden";
    if (watchingXr || context.armed) this.touch(nowMs);
    return nowMs - this.lastMs >= FLAT_IDLE_MS;
  }
}

export class ViewerPresence {
  private awaySinceMs: number | null = null;
  private standby = false;

  /**
   * Свежие признаки и время. Зовётся и по событиям видимости, и по таймеру:
   * ожидание наступает по времени, без нового события. Возвращает, в ожидании ли страница.
   */
  update(signals: PresenceSignals, nowMs: number): boolean {
    if (isWatching(signals)) {
      this.awaySinceMs = null;
      this.standby = false;
      return false;
    }
    if (this.awaySinceMs === null) this.awaySinceMs = nowMs;
    this.standby = nowMs - this.awaySinceMs >= STANDBY_AFTER_MS;
    return this.standby;
  }

  isStandby(): boolean {
    return this.standby;
  }
}
