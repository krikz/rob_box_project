// Длинные задачи главного потока (#5977): PerformanceObserver «longtask» — задачи дольше 50 мс со сборкой мусора внутри.
//
// Сеанс владельца 16.12 14:49–14:55Z (Quest 2): долгих кадров 1–21 за окно, а заливки в кадре — до 3,3 мс и вся работа
// кадра до отрисовки — до 9,3 мс. Время уходит вне цикла кадра. Длинные задачи показывают, стоит ли в это время главный
// поток (скрипт, разбор, сборка мусора); их нет при долгих кадрах — дело в видеоядре или системе шлема.
// Браузер без «longtask» (или без PerformanceObserver) — счётчик молчит, строка журнала идёт без этого поля.

export interface LongTaskWindow {
  /** Задач дольше 50 мс за окно. */
  count: number;
  /** Самая долгая, мс. */
  maxMs: number;
}

export interface LongTaskWatch {
  /** Поддерживает ли браузер счёт. */
  readonly supported: boolean;
  /** Задачи с прошлого вызова; отсчёт начинается заново. */
  take(): LongTaskWindow;
}

interface ObserverLike {
  observe(options: { type: string; buffered?: boolean }): void;
}

type ObserverFactory = (callback: (entries: Array<{ duration: number }>) => void) => ObserverLike;

function browserObserver(callback: (entries: Array<{ duration: number }>) => void): ObserverLike {
  return new PerformanceObserver((list) => callback(list.getEntries()));
}

export function watchLongTasks(factory: ObserverFactory = browserObserver): LongTaskWatch {
  let count = 0;
  let maxMs = 0;
  let supported = false;
  try {
    const observer = factory((entries) => {
      for (const entry of entries) {
        count += 1;
        maxMs = Math.max(maxMs, entry.duration);
      }
    });
    observer.observe({ type: "longtask", buffered: false });
    supported = true;
  } catch {
    supported = false;
  }
  return {
    get supported() {
      return supported;
    },
    take(): LongTaskWindow {
      const window = { count, maxMs };
      count = 0;
      maxMs = 0;
      return window;
    }
  };
}
