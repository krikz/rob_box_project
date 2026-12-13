// Страж шага цикла: исключение в шаге не останавливает цикл (issue #5672).
//
// 13.12.2026 в шлеме после разрыва связи «лучи зависли»: цикл ввода XR назначал следующий кадр последней строкой,
// одно исключение в его теле — и он молчал до перезагрузки страницы, а сцену дальше рисовал другой цикл. Теперь
// циклы назначают следующий кадр первой строкой, а шаги выполняют через стража: сбой считается, пишется в консоль
// не чаще раза в LOOP_FAULT_LOG_EVERY_MS (цикл идёт 90 раз в секунду) и наружу не выходит.

export const LOOP_FAULT_LOG_EVERY_MS = 5000;

export interface LoopGuard {
  /** Выполнить шаг. `false` — шаг бросил исключение. */
  run(step: () => void): boolean;
  /** Сколько шагов упало с начала работы. */
  readonly faults: number;
  /** Текст последнего сбоя; `null` — сбоев не было. */
  readonly lastFault: string | null;
}

export interface LoopGuardOptions {
  /** Часы, мс. По умолчанию `Date.now`. */
  now?: () => number;
  /** Куда писать сбой. По умолчанию `console.error`. */
  log?: (line: string, err: unknown) => void;
  /** Зовётся на каждый сбой, а не только на записанный: счётчик ошибок страницы. */
  onFault?: () => void;
  logEveryMs?: number;
}

/** Страж шага с именем `name` — оно попадает в строку о сбое. */
export function createLoopGuard(name: string, opts: LoopGuardOptions = {}): LoopGuard {
  const now = opts.now ?? ((): number => Date.now());
  const log =
    opts.log ??
    ((line: string, err: unknown): void => {
      // eslint-disable-next-line no-console
      console.error(line, err);
    });
  const logEveryMs = opts.logEveryMs ?? LOOP_FAULT_LOG_EVERY_MS;
  let faults = 0;
  let lastFault: string | null = null;
  let lastLogMs: number | null = null;
  let unlogged = 0;

  return {
    run(step: () => void): boolean {
      try {
        step();
        return true;
      } catch (err) {
        faults += 1;
        lastFault = err instanceof Error ? err.message : String(err);
        try {
          opts.onFault?.();
          const at = now();
          if (lastLogMs === null || at - lastLogMs >= logEveryMs) {
            const silent = unlogged > 0 ? `, без записи ещё ${unlogged}` : "";
            lastLogMs = at;
            unlogged = 0;
            log(`[quest] сбой в шаге «${name}»: ${lastFault} (всего ${faults}${silent})`, err);
          } else {
            unlogged += 1;
          }
        } catch {
          // Сбой в самом учёте наружу тоже не выходит: страж обязан вернуть управление циклу.
        }
        return false;
      }
    },
    get faults(): number {
      return faults;
    },
    get lastFault(): string | null {
      return lastFault;
    }
  };
}
