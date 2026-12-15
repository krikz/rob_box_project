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
//   * без сеанса XR — `document.visibilityState`: вкладка в фоне.
// В сеансе XR состояние документа не спрашиваем: браузеры по-разному называют
// видимость плоской страницы, пока идёт погружение.
//
// Короткий уход не считается: шлем приподняли, поправили — потоки не дёргаем.
// Ожидание наступает через `STANDBY_AFTER_MS` без взгляда и кончается сразу,
// как только оператор вернулся.

/** Столько оператор должен не смотреть, чтобы страница сняла потоки. */
export const STANDBY_AFTER_MS = 15_000;

/** Видимость сеанса XR; `null` — сеанса нет. */
export type XrVisibility = "visible" | "visible-blurred" | "hidden" | null;

export interface PresenceSignals {
  /** `document.visibilityState === "hidden"`. */
  documentHidden: boolean;
  xr: XrVisibility;
}

export function isWatching(signals: PresenceSignals): boolean {
  if (signals.xr !== null) return signals.xr !== "hidden";
  return !signals.documentHidden;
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
