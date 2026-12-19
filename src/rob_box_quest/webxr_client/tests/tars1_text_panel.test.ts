// Тесты для TARS 1 text panel — pure-логика: append / clear / streaming,
// кольцевой буфер, рендер canvas (smoke: canvas создан, текст записан).
//
// Three.js Mesh мы не проверяем — он уже покрыт в других тестах
// (status_hud.test.ts, voice_state_indicator.test.ts), и jsdom не даёт
// WebGL. Здесь — только контракт handle'а.
//
// ``HTMLCanvasElement.prototype.getContext`` в jsdom не реализован
// (см. jsdom/lib/jsdom/browser/not-implemented.js) — ставим минимальный
// mock, чтобы ``canvas.getContext('2d')`` возвращал объект-заглушку. Без
// этого createTars1TextPanel падает на первом же canvas-вызове (issue
// #2113, vitest-job fail был именно на этом).

import { describe, it, expect, beforeAll, beforeEach } from "vitest";
import * as THREE from "three";
import {
  createTars1TextPanel,
  type Tars1TextPanelHandle
} from "../src/scene/tars1_text_panel";

beforeAll(() => {
  // jsdom: getContext не реализован по умолчанию. Заменяем на stub с
  // минимумом методов, которые дёргает наш canvas-рендер. TS-сигнатура
  // ``getContext`` — overload по contextId ("2d"/"bitmaprenderer"/"webgl");
  // наш stub обслуживает только "2d", остальные возвращают null (как и
  // делает браузер, если соответствующий контекст недоступен).
  type AnyCtx2D = CanvasRenderingContext2D;
  const stubCtx: AnyCtx2D = {
    fillStyle: "",
    font: "",
    textBaseline: "",
    fillRect: () => {},
    fillText: () => {},
    measureText: (text: string) => ({
      width: text.length * 7, // грубая оценка, для тестов достаточно
    }),
    clearRect: () => {},
  } as unknown as AnyCtx2D;
  // Переписываем на узкий overload — только 2D-context, остальные null.
  // Этого достаточно: наш код вызывает getContext только с "2d".
  HTMLCanvasElement.prototype.getContext = function (
    _contextId: "2d",
    _options?: CanvasRenderingContext2DSettings
  ): AnyCtx2D | null {
    return stubCtx;
  } as typeof HTMLCanvasElement.prototype.getContext;
});

describe("tars1_text_panel", () => {
  let panel: Tars1TextPanelHandle;

  beforeEach(() => {
    panel = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96 });
  });

  it("создаёт canvas и mesh", () => {
    expect(panel.mesh).toBeTruthy();
    expect(panel.getStats().streaming).toBe(false);
  });

  it("append дописывает текст (без \n — реплика одна строка)", () => {
    panel.append("Привет");
    panel.append(", как дела?");
    // Без \n — всё в одной строке; stats считает только зафиксированные
    // строки плюс «активную» (одна).
    const stats = panel.getStats();
    expect(stats.streaming).toBe(false);
    expect(stats.lineCount).toBe(1);
  });

  it("\\n закрывает строку, partial переходит в буфер", () => {
    panel.append("Первая строка\n");
    panel.append("Вторая строка\n");
    panel.append("Третья");
    const stats = panel.getStats();
    // 2 закрытых + 1 активная (хвост без \n)
    expect(stats.lineCount).toBe(3);
  });

  it("setStreaming включает/выключает индикатор", () => {
    panel.setStreaming(true);
    expect(panel.getStats().streaming).toBe(true);
    panel.setStreaming(false);
    expect(panel.getStats().streaming).toBe(false);
  });

  it("clear стирает буфер и сбрасывает streaming", () => {
    panel.append("foo\nbar\n");
    panel.setStreaming(true);
    panel.clear();
    const stats = panel.getStats();
    expect(stats.lineCount).toBe(1);
    expect(stats.streaming).toBe(false);
  });

  it("кольцевой буфер: больше maxLines — старые строки уходят", () => {
    const small = createTars1TextPanel({ maxLines: 3 });
    for (let i = 0; i < 10; i += 1) {
      small.append(`строка-${i}\n`);
    }
    // maxLines = 3 → активная строка (последняя без \n) + 2 предыдущих.
    // В нашей реализации 10 append'ов с \n → 10 строк → после shift'ов 3.
    expect(small.getStats().lineCount).toBeLessThanOrEqual(3);
  });

  it("dispose() освобождает canvas texture", () => {
    // Просто не должно бросать — Three.js-ресурсы сложно проверить в jsdom,
    // мы фиксируем только контракт «не падает».
    expect(() => panel.dispose()).not.toThrow();
  });

  it("пустой append — no-op", () => {
    const before = panel.getStats().lineCount;
    panel.append("");
    const after = panel.getStats().lineCount;
    expect(after).toBe(before);
  });
});
describe("tars1_text_panel — typewriter и статус", () => {
  it("при typewriterCps append только копит хвост, tick печатает по темпу", () => {
    const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96, typewriterCps: 100 });
    p.append("abcdefghij\nxyz");
    expect(p.getStats().pending).toBe(14);
    expect(p.getStats().lineCount).toBe(1);
    p.tick(1000); // первый тик — dt=0, печатается минимум 1 символ
    expect(p.getStats().pending).toBe(13);
    p.tick(1100); // 100 мс * 100 cps * boost ≈ 10 символов
    expect(p.getStats().pending).toBeLessThan(5);
    for (let t = 1200; t < 3000; t += 100) p.tick(t);
    expect(p.getStats().pending).toBe(0);
    expect(p.getStats().lineCount).toBe(2);
  });

  it("clear сбрасывает недопечатанный хвост", () => {
    const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96, typewriterCps: 10 });
    p.append("длинная реплика");
    p.clear();
    expect(p.getStats().pending).toBe(0);
  });

  it("setActivity/tick для всех состояний не бросают", () => {
    const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96 });
    for (const a of ["idle", "listening", "thinking", "speaking"] as const) {
      expect(() => {
        p.setActivity(a);
        p.tick(5000);
      }).not.toThrow();
    }
  });

  it("в покое canvas не перерисовывается вовсе; курсор мигает видимостью меша (#5539)", () => {
    const fills = countFills();
    try {
      const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96 });
      const cursor = p.mesh.getObjectByName("tars1-cursor");
      if (!cursor) throw new Error("нет меша курсора");
      p.tick(10_000);
      const after = fills.count();
      const seen = new Set<boolean>();
      // 5 секунд покоя, кадр каждые 8 мс. Раньше панель 1280×720
      // перерисовывалась и заливалась целиком 4 раза в секунду.
      for (let t = 10_008; t < 15_000; t += 8) {
        p.tick(t);
        seen.add(cursor.visible);
      }
      expect(fills.count()).toBe(after);
      expect(seen).toEqual(new Set([true, false]));
    } finally {
      fills.restore();
    }
  });
});

/** Подменяет 2D-контекст счётчиком fillRect: «была ли перерисовка canvas». */
function countFills(): { count(): number; restore(): void } {
  let fills = 0;
  const orig = HTMLCanvasElement.prototype.getContext;
  HTMLCanvasElement.prototype.getContext = function () {
    return {
      fillRect: () => {
        fills += 1;
      },
      fillText: () => {},
      measureText: (t: string) => ({ width: t.length * 7 })
    } as unknown as CanvasRenderingContext2D;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
  return {
    count: () => fills,
    restore: () => {
      HTMLCanvasElement.prototype.getContext = orig;
    }
  };
}

/** Сколько кадров из секунды (кадр каждые 8 мс) перерисовывали canvas. */
function redrawFrames(panel: Tars1TextPanelHandle, fills: { count(): number }): number {
  let frames = 0;
  let prev = fills.count();
  for (let t = 10_000; t < 11_000; t += 8) {
    panel.tick(t);
    if (fills.count() !== prev) frames += 1;
    prev = fills.count();
  }
  return frames;
}

describe("tars1_text_panel — рамка, персонаж, setInfo (#3253 Ш1)", () => {
  it("setInfo не бросает, в т.ч. с прочерками и повтором; tick рисует", () => {
    const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96 });
    expect(() => {
      p.setInfo({});
      p.setInfo({ link: "CONNECTED", ptt: "none", lastReplyAt: null });
      p.setInfo({ link: "CONNECTED", ptt: "none", lastReplyAt: null });
      p.tick(1000);
    }).not.toThrow();
  });

  it("персонаж двигается геометрией: в покое и в речи canvas не трогается (#5539)", () => {
    for (const activity of ["idle", "speaking", "listening"] as const) {
      const fills = countFills();
      try {
        const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96 });
        p.setActivity(activity); // подпись состояния рисуется здесь, один раз
        p.tick(9_990);
        expect(redrawFrames(p, fills), activity).toBe(0);
      } finally {
        fills.restore();
      }
    }
  });

  it("сегменты персонажа меняют позу между кадрами без перерисовки", () => {
    const p = createTars1TextPanel({ canvasWidth: 1280, canvasHeight: 720 });
    p.setActivity("speaking");
    const segment = p.mesh.getObjectByName("tars1-segment-0");
    if (!segment) throw new Error("нет сегмента персонажа");
    p.tick(10_000);
    const heightBefore = segment.scale.y;
    p.tick(10_200);
    expect(segment.scale.y).not.toBeCloseTo(heightBefore, 6);
  });

  it("THINKING: точки бегут мешами — подпись не перерисовывается, после ответа скрыты (#5977)", () => {
    const fills = countFills();
    try {
      const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96 });
      p.setActivity("thinking");
      p.tick(9_990);
      const dots = [0, 1, 2].map((i) => p.mesh.getObjectByName(`tars1-spinner-${i}`) as THREE.Mesh | undefined);
      if (dots.some((dot) => !dot)) throw new Error("нет точек спиннера");
      const brightest = (): number => {
        const levels = dots.map((dot) => ((dot as THREE.Mesh).material as THREE.MeshBasicMaterial).color.g);
        return levels.indexOf(Math.max(...levels));
      };
      const seen = new Set<number>();
      seen.add(brightest());
      const frames = redrawFrames(p, fills);
      // Раньше подпись перерисовывалась с каждым кадром спиннера — 8 раз в секунду.
      expect(frames).toBe(0);
      expect(dots.every((dot) => dot?.visible)).toBe(true);
      for (let t = 11_000; t < 11_500; t += 50) {
        p.tick(t);
        seen.add(brightest());
      }
      expect(seen.size).toBe(3);
      p.setActivity("speaking");
      p.tick(11_600);
      expect(dots.some((dot) => dot?.visible)).toBe(false);
    } finally {
      fills.restore();
    }
  });

  it("печать реплики перерисовывает строки консоли не чаще 25 раз в секунду", () => {
    const fills = countFills();
    try {
      const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 96, typewriterCps: 90 });
      p.tick(9_990);
      p.append("а".repeat(400));
      const frames = redrawFrames(p, fills);
      // Раньше весь canvas перерисовывался в каждом кадре печати (125 из 125).
      expect(frames).toBeGreaterThan(0);
      expect(frames).toBeLessThanOrEqual(25);
      expect(p.getStats().pending).toBeLessThan(400);
    } finally {
      fills.restore();
    }
  });

  it("печать одной строки заливает одну узкую текстуру, а не панель", () => {
    const p = createTars1TextPanel({ canvasWidth: 1280, canvasHeight: 720 });
    const base = (p.mesh.material as THREE.MeshBasicMaterial).map;
    if (!base) throw new Error("у основы нет текстуры");
    const rows = p.mesh.children.filter((child) => child.name.startsWith("tars1-row-")) as THREE.Mesh[];
    expect(rows.length).toBeGreaterThan(4);
    const rowVersions = (): number[] => rows.map((row) => (row.material as THREE.MeshBasicMaterial).map?.version ?? -1);
    const baseVersion = base.version;
    const before = rowVersions();

    p.append("привет");

    const after = rowVersions();
    const changed = after.filter((version, i) => version !== before[i]).length;
    expect(changed).toBe(1);
    expect(base.version).toBe(baseVersion);
    // Строка консоли — узкая полоса во всю ширину панели.
    const rowImage = (rows[0].material as THREE.MeshBasicMaterial).map?.image as HTMLCanvasElement;
    expect(rowImage.width).toBe(1280);
    expect(rowImage.height).toBeLessThanOrEqual(32);
  });

  it("setInfo перерисовывает основу в ближайшем кадре и только при изменении", () => {
    const p = createTars1TextPanel({ canvasWidth: 1280, canvasHeight: 720 });
    const base = (p.mesh.material as THREE.MeshBasicMaterial).map;
    if (!base) throw new Error("у основы нет текстуры");
    p.tick(1_000);
    const version = base.version;

    p.setInfo({ link: "CONNECTED" });
    p.tick(1_016);
    expect(base.version).toBe(version + 1);

    p.setInfo({ link: "CONNECTED" });
    p.tick(1_032);
    p.tick(2_000);
    expect(base.version).toBe(version + 1);
  });
});

/** Строки консоли панели и счётчик их заливок (версии текстур). */
function consoleRowsOf(panel: Tars1TextPanelHandle): { rows: THREE.Mesh[]; uploads(): number } {
  const rows = panel.mesh.children.filter((child) => child.name.startsWith("tars1-row-")) as THREE.Mesh[];
  const versionOf = (row: THREE.Mesh): number => (row.material as THREE.MeshBasicMaterial).map?.version ?? 0;
  const start = rows.reduce((sum, row) => sum + versionOf(row), 0);
  return { rows, uploads: () => rows.reduce((sum, row) => sum + versionOf(row), 0) - start };
}

describe("tars1_text_panel — печать без заливок (#5977)", () => {
  // Сеанс владельца 16.12: пока ТАРС говорил, строка консоли заливалась до 25 раз в секунду, пропусков такта
  // становилось в 3–7 раз больше. Теперь строка рисуется один раз, а печать открывает её шириной меша.
  const REPLY =
    "Слушаю. Робот стоит на зарядке, заряд восемьдесят процентов, карта загружена, " +
    "до точки «кухня» двенадцать метров. Могу поехать сейчас или подождать, пока закончится обновление.";

  it("реплика печатается, а строк заливается не больше, чем строк в ней", () => {
    const p = createTars1TextPanel({ typewriterCps: 90 });
    p.tick(9_990);
    const rows = consoleRowsOf(p);
    p.append(REPLY);
    for (let t = 10_000; t < 14_000; t += 8) p.tick(t);
    expect(p.getStats().pending).toBe(0);
    const linesOnScreen = rows.rows.filter((row) => row.visible).length;
    expect(linesOnScreen).toBeGreaterThan(0);
    // Раньше — десятки заливок: строка перерисовывалась каждые 40 мс, пока в неё печаталось.
    expect(rows.uploads()).toBeLessThanOrEqual(linesOnScreen);
  });

  it("строка открывается слева направо: ширина растёт, текстура не перезаливается, курсор за последней буквой", () => {
    const p = createTars1TextPanel({ typewriterCps: 90 });
    p.tick(9_990);
    p.append("Робот на связи, руль свободен");
    p.tick(10_000);
    p.tick(10_100);
    const rows = consoleRowsOf(p);
    const shown = rows.rows.filter((row) => row.visible);
    expect(shown).toHaveLength(1);
    const row = shown[0];
    const texture = (row.material as THREE.MeshBasicMaterial).map;
    if (!texture) throw new Error("у строки нет текстуры");
    const cursor = p.mesh.getObjectByName("tars1-cursor");
    if (!cursor) throw new Error("нет курсора");
    const widthEarly = row.scale.x;
    const cursorEarly = cursor.position.x;
    expect(widthEarly).toBeLessThan(1);
    expect(texture.repeat.x).toBeCloseTo(widthEarly, 6);
    const versionEarly = texture.version;
    p.tick(10_200);
    expect(row.scale.x).toBeGreaterThan(widthEarly);
    expect(cursor.position.x).toBeGreaterThan(cursorEarly);
    expect(texture.version).toBe(versionEarly);
    for (let t = 10_300; t < 12_000; t += 50) p.tick(t);
    expect(p.getStats().pending).toBe(0);
    expect(row.scale.x).toBe(1);
    expect(texture.repeat.x).toBe(1);
    expect(texture.version).toBe(versionEarly);
  });

  it("сдвиг консоли не перерисовывает прежние строки: новая строка — одна заливка", () => {
    const p = createTars1TextPanel();
    const rows = consoleRowsOf(p);
    const capacity = rows.rows.length;
    for (let i = 0; i < capacity + 4; i += 1) {
      const before = rows.uploads();
      p.appendLine("operator", `фраза ${i}`);
      expect(rows.uploads() - before).toBe(1);
    }
    expect(rows.rows.filter((row) => row.visible)).toHaveLength(capacity);
  });

  it("перенос по словам считается по всей реплике: во время печати слово не прыгает на следующую строку", () => {
    const p = createTars1TextPanel({ canvasWidth: 256, canvasHeight: 160, typewriterCps: 90 });
    p.tick(9_990);
    const rows = consoleRowsOf(p);
    p.append("один два три четыре пять шесть семь восемь девять десять");
    const seen = new Map<THREE.Mesh, number>();
    for (let t = 10_000; t < 12_000; t += 8) {
      p.tick(t);
      for (const row of rows.rows) {
        if (!row.visible) continue;
        const version = (row.material as THREE.MeshBasicMaterial).map?.version ?? 0;
        const earlier = seen.get(row);
        // Строка, уже нарисованная в слоте, во время печати больше не перерисовывается.
        if (earlier !== undefined) expect(version).toBe(earlier);
        seen.set(row, version);
      }
    }
    expect(p.getStats().pending).toBe(0);
    expect(seen.size).toBeGreaterThan(1);
  });
});
