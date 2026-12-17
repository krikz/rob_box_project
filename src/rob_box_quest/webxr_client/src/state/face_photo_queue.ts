// Очередь снимков экрана «ЛИЦА» (ADR-0135, #6051, #6119): какие `face_photo` спросить у консоли и когда.
//
// Владелец лиц отвечает на снимок за доли секунды–секунды (служба на Vision Pi, линк робот → площадка), консоль держит
// не больше четырёх вызовов службы лиц, мостик — не больше трёх снимков в полёте. Раньше просьбы страниц вставали в
// одну очередь по порядку: оператор листал базу (утром 17.12 — двадцать страниц за минуту), и страница на экране ждала
// снимки всех пролистанных — в ячейках висело «снимок…». Теперь страница, на которую смотрит оператор, — первой:
// просьба новой страницы заменяет ещё не отправленные просьбы прежних (листнёт назад — экран попросит снова).
//
// Ответ на снимок приходит событием по сокету; при разрыве ответы на снимки в полёте теряются. Новый сеанс
// сбрасывает и очередь, и счёт «в полёте» — иначе после разрыва с тремя снимками в полёте новые не уходили бы до
// перезагрузки страницы.

/** Снимков в полёте не больше (консоль держит до четырёх вызовов службы лиц; один — списку). */
export const FACE_PHOTOS_IN_FLIGHT = 3;

/** Отказы консоли из-за связи или занятости: снимок у лица есть, ответ не дошёл (`faces_relay`, `main.ts`). */
const TRANSIENT_PHOTO_REASONS: ReadonlySet<string> = new Set(["timeout", "busy", "unavailable", "offline", "call_failed"]);

/**
 * Отказ — сбой связи, а не «снимка нет»: ячейку не помечать «нет снимка», снимок спросят снова при следующем показе
 * страницы или на новом сеансе.
 */
export function transientPhotoFailure(reason: string | null): boolean {
  return reason !== null && TRANSIENT_PHOTO_REASONS.has(reason);
}

/** Id лица, как его вернёт консоль в `face_photo.person_id` (`faces_relay`: без пробелов, строчными). */
function key(id: string): string {
  return id.trim().toLowerCase();
}

export class FacePhotoQueue {
  private pending: string[] = [];
  /** Ключи `key(id)` снимков в полёте. */
  private readonly inFlight = new Set<string>();

  constructor(private readonly maxInFlight: number = FACE_PHOTOS_IN_FLIGHT) {}

  /** Снимки страницы на экране — вместо ещё не отправленных просьб прежних страниц. */
  request(ids: readonly string[]): void {
    const fresh: string[] = [];
    for (const id of ids) {
      if (!this.inFlight.has(key(id)) && !fresh.some((other) => key(other) === key(id))) fresh.push(id);
    }
    this.pending = fresh;
  }

  /** Отправить, сколько позволяют места в полёте. `send` вернул `false` — снимка не будет (`failed`). */
  pump(send: (id: string) => boolean, failed: (id: string) => void): void {
    while (this.inFlight.size < this.maxInFlight && this.pending.length > 0) {
      const id = this.pending.shift() as string;
      if (send(id)) this.inFlight.add(key(id));
      else failed(id);
    }
  }

  /** Пришёл ответ на снимок (сам снимок или отказ). */
  done(id: string): void {
    this.inFlight.delete(key(id));
  }

  /** Новый список: ждущие просьбы — прочь; снимки в полёте ещё ответят. */
  clearPending(): void {
    this.pending = [];
  }

  /** Новый сеанс: ответы на снимки в полёте потеряны вместе с сокетом. */
  reset(): void {
    this.pending = [];
    this.inFlight.clear();
  }

  /** Для тестов и журнала: ждут и в полёте. */
  view(): { pending: string[]; inFlight: string[] } {
    return { pending: [...this.pending], inFlight: [...this.inFlight] };
  }
}
