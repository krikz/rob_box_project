// Тесты тракта заливки видеокадров (issue #2144 — мигание левого глаза).
//
// Что здесь проверяется и почему именно это:
//   * кадр доезжает до текстуры как ImageBitmap, а не через 2D-canvas —
//     это и есть фикс (старый путь делал `new Image()` + `drawImage` +
//     `texImage2D` из HTMLCanvasElement на каждый кадр внутри
//     `renderer.render()`);
//   * предыдущий битмап закрывается после замены — иначе течёт GPU-память;
//   * drop-oldest переехал с `img.complete` на флаг декодирования;
//   * без `createImageBitmap` код не падает, а уходит на <img>-фолбэк.
//
// jsdom не даёт ни WebGL, ни настоящего декодера картинок, поэтому
// `createImageBitmap` подменяем управляемым deferred'ом: так виден и
// момент «декод ещё идёт» (drop-oldest), и момент «кадр готов».

import { describe, it, expect, beforeAll, beforeEach, afterEach, vi } from "vitest";
import * as THREE from "three";
import { drawPlaceholder, VideoPanel } from "../src/scene/video_panel";
import { TextureUploadScheduler, activateTextureUploads } from "../src/scene/texture_uploads";
import type { PanelState } from "../src/scene/panel_manager";

const STATE: PanelState = {
  id: "main_screen",
  topic: "/oak/rgb/image_raw/compressed",
  position: { x: 0, y: 1.5, z: -3.9 },
  facing: { x: 0, z: 1 },
  size: { width: 4.8, height: 2.7 },
  selected: false
};

/** Заглушка ImageBitmap: важны width/height и close() (утечка/не утечка). */
interface FakeBitmap {
  width: number;
  height: number;
  closed: boolean;
  close(): void;
}

function makeBitmap(width = 64, height = 36): FakeBitmap {
  const bmp: FakeBitmap = {
    width,
    height,
    closed: false,
    close() {
      bmp.closed = true;
    }
  };
  return bmp;
}

type Deferred = {
  resolve: (bmp: FakeBitmap) => void;
  reject: (err: unknown) => void;
};

/** Очередь незавершённых декодов — по одному на вызов createImageBitmap. */
let pending: Deferred[] = [];
let createBitmapSpy: ReturnType<typeof vi.fn>;
let lastOptions: ImageBitmapOptions | undefined;

const g = globalThis as unknown as {
  createImageBitmap?: unknown;
  URL: typeof URL;
};

const JPEG = new Uint8Array([0xff, 0xd8, 0xff, 0xdb, 0x00, 0x01]);

/** Прокрутить микрозадачи: decode → .then → presentFrame. */
async function flush(): Promise<void> {
  for (let i = 0; i < 4; i += 1) await Promise.resolve();
}

function textureOf(panel: VideoPanel): THREE.Texture {
  const mat = panel.mesh.material as THREE.MeshBasicMaterial;
  const map = mat.map;
  if (!map) throw new Error("panel material has no map");
  return map;
}

let savedCreateImageBitmap: unknown;

/**
 * jsdom не реализует 2D-контекст — ставим заглушку глобально (как в
 * tars1_text_panel.test.ts / tars2_metrics_panel.test.ts). Заглушка нужна
 * панелям с подписью; быстрый путь `getContext` вообще не зовёт, и
 * наличие заглушки ему не мешает — зато на старой реализации тесты
 * падают на содержательной проверке, а не на брошенном конструкторе.
 */
const drawImage = vi.fn();
const fillText = vi.fn();

beforeAll(() => {
  const stubCtx = {
    fillStyle: "",
    font: "",
    textBaseline: "",
    fillRect: () => {},
    fillText,
    strokeRect: () => {},
    setLineDash: () => {},
    clearRect: () => {},
    measureText: (text: string) => ({ width: text.length * 7 }),
    drawImage
  } as unknown as CanvasRenderingContext2D;
  HTMLCanvasElement.prototype.getContext = function () {
    return stubCtx;
  } as unknown as typeof HTMLCanvasElement.prototype.getContext;
});

beforeEach(() => {
  pending = [];
  lastOptions = undefined;
  drawImage.mockClear();
  fillText.mockClear();
  savedCreateImageBitmap = g.createImageBitmap;
  createBitmapSpy = vi.fn((_blob: Blob, options?: ImageBitmapOptions) => {
    lastOptions = options;
    return new Promise<FakeBitmap>((resolve, reject) => {
      pending.push({ resolve, reject });
    });
  });
  g.createImageBitmap = createBitmapSpy;
});

afterEach(() => {
  g.createImageBitmap = savedCreateImageBitmap;
  vi.restoreAllMocks();
});

it("плашка потери связи оставляет нижнюю часть экрана меткам мест", () => {
  const baselines: number[] = [];
  const noop = () => {};
  const ctx = {
    fillRect: noop, strokeRect: noop, setLineDash: noop,
    fillText: (_line: string, _x: number, y: number) => baselines.push(y)
  } as unknown as CanvasRenderingContext2D;
  drawPlaceholder(ctx, 1280, 720, ["СВЯЗЬ ПОТЕРЯНА", "камера", "ждём новый кадр"]);
  expect(baselines).toHaveLength(3);
  expect(baselines[0]).toBeGreaterThan(720 * 0.18);
  expect(baselines[2] + 20).toBeLessThan(720 * 0.5);
});

describe("VideoPanel.ingestJpeg — быстрый путь (showLabel: false)", () => {
  let panel: VideoPanel;

  beforeEach(() => {
    panel = new VideoPanel(STATE, { showLabel: false, canvasWidth: 1280, canvasHeight: 720 });
  });

  afterEach(() => {
    panel.dispose();
  });

  it("до первого кадра в текстуре лежит заглушка, а не большой canvas", () => {
    const image = textureOf(panel).image as HTMLCanvasElement;
    expect(image).toBeInstanceOf(HTMLCanvasElement);
    // Быстрый путь не рисует в canvas — держать 1280×720 незачем.
    expect(image.width).toBe(2);
    expect(image.height).toBe(2);
  });

  it("декодирует через createImageBitmap, а не через <img> + object URL", () => {
    const createObjectURL = vi.fn(() => "blob:stub");
    g.URL.createObjectURL = createObjectURL as unknown as typeof URL.createObjectURL;

    expect(panel.ingestJpeg(JPEG)).toBe(true);

    expect(createBitmapSpy).toHaveBeenCalledTimes(1);
    expect(createObjectURL).not.toHaveBeenCalled();
    // Переворот заказан у декодера: three.js игнорирует flipY для ImageBitmap.
    expect(lastOptions).toEqual({ imageOrientation: "flipY" });
  });

  it("заливает непустой ImageBitmap прямо в текстуру (без 2D-canvas)", async () => {
    const texture = textureOf(panel);
    const versionBefore = texture.version;

    panel.ingestJpeg(JPEG);
    const bitmap = makeBitmap(1920, 1080);
    pending[0].resolve(bitmap);
    await flush();

    expect(texture.image).toBe(bitmap);
    expect((texture.image as FakeBitmap).width).toBeGreaterThan(0);
    expect((texture.image as FakeBitmap).height).toBeGreaterThan(0);
    // needsUpdate у THREE.Texture — сеттер, читаем эффект через version.
    expect(texture.version).toBeGreaterThan(versionBefore);
    // flipY выключен: битмап уже перевёрнут декодером.
    expect(texture.flipY).toBe(false);
  });

  it("закрывает предыдущий ImageBitmap после замены (нет утечки)", async () => {
    panel.ingestJpeg(JPEG);
    const first = makeBitmap();
    pending[0].resolve(first);
    await flush();

    panel.ingestJpeg(JPEG);
    const second = makeBitmap();
    pending[1].resolve(second);
    await flush();

    expect(first.closed).toBe(true);
    // Текущий кадр закрывать нельзя — он в текстуре.
    expect(second.closed).toBe(false);
    expect(textureOf(panel).image).toBe(second);
  });

  it("dispose закрывает последний битмап", async () => {
    panel.ingestJpeg(JPEG);
    const bitmap = makeBitmap();
    pending[0].resolve(bitmap);
    await flush();

    panel.dispose();
    expect(bitmap.closed).toBe(true);
  });

  it("кадр, доехавший после dispose, закрывается и не трогает текстуру", async () => {
    panel.ingestJpeg(JPEG);
    panel.dispose();
    const bitmap = makeBitmap();
    pending[0].resolve(bitmap);
    await flush();

    expect(bitmap.closed).toBe(true);
    expect(textureOf(panel).image).not.toBe(bitmap);
  });
});

describe("VideoPanel.ingestJpeg — drop-oldest и статистика", () => {
  let panel: VideoPanel;

  beforeEach(() => {
    panel = new VideoPanel(STATE, { showLabel: false });
  });

  afterEach(() => {
    panel.dispose();
  });

  it("пока предыдущий кадр декодируется — новый дропается", async () => {
    expect(panel.ingestJpeg(JPEG)).toBe(true);
    expect(panel.ingestJpeg(JPEG)).toBe(false);
    expect(panel.ingestJpeg(JPEG)).toBe(false);

    expect(panel.getStats()).toEqual({ frameCount: 3, droppedCount: 2, uploadCount: 0 });
    expect(createBitmapSpy).toHaveBeenCalledTimes(1);

    // Декод завершился — следующий кадр снова принимается.
    pending[0].resolve(makeBitmap());
    await flush();
    expect(panel.ingestJpeg(JPEG)).toBe(true);
    // В текстуру лёг один кадр — тот, что декодировался; пропущенные не заливаются.
    expect(panel.getStats()).toEqual({ frameCount: 4, droppedCount: 2, uploadCount: 1 });
  });

  it("провал декодирования считается дропом и не блокирует поток", async () => {
    panel.ingestJpeg(JPEG);
    pending[0].reject(new Error("broken jpeg"));
    await flush();

    expect(panel.getStats()).toEqual({ frameCount: 1, droppedCount: 1, uploadCount: 0 });
    expect(panel.ingestJpeg(JPEG)).toBe(true);
  });
});

describe("VideoPanel.ingestJpeg — панель с подписью (showLabel: true)", () => {
  let panel: VideoPanel;

  beforeEach(() => {
    panel = new VideoPanel(STATE, { showLabel: true, canvasWidth: 640, canvasHeight: 360 });
  });

  afterEach(() => {
    panel.dispose();
  });

  it("кадр идёт тем же путём, что без подписи: битмап в текстуру, без блита в canvas (#5539)", async () => {
    const texture = textureOf(panel);
    panel.ingestJpeg(JPEG);
    expect(lastOptions).toEqual({ imageOrientation: "flipY" });

    const bitmap = makeBitmap();
    pending[0].resolve(bitmap);
    await flush();

    // Раньше кадр блитовался в canvas 640×360 и canvas целиком заливался
    // на GPU на каждый кадр потока.
    expect(drawImage).not.toHaveBeenCalled();
    expect(texture.image).toBe(bitmap);
    expect(bitmap.closed).toBe(false);
  });

  it("подпись — отдельный меш: setLabel не трогает текстуру видео", () => {
    const video = textureOf(panel);
    const label = panel.label;
    if (!label) throw new Error("panel with showLabel has no label mesh");
    const labelTexture = (label.material as THREE.MeshBasicMaterial).map;
    if (!labelTexture) throw new Error("label mesh has no texture");
    const videoVersion = video.version;
    const labelVersion = labelTexture.version;
    // До первой подписи пустую плашку не показываем.
    expect(label.visible).toBe(false);

    panel.setLabel("/ceiling/image_raw/compressed");

    expect(label.visible).toBe(true);
    expect(fillText.mock.calls.map((c) => c[0])).toContain("/ceiling/image_raw/compressed");
    expect(labelTexture.version).toBeGreaterThan(labelVersion);
    expect(video.version).toBe(videoVersion);
  });

  it("тот же текст подписи — без перерисовки и заливки", () => {
    const label = panel.label;
    if (!label) throw new Error("panel with showLabel has no label mesh");
    const labelTexture = (label.material as THREE.MeshBasicMaterial).map;
    if (!labelTexture) throw new Error("label mesh has no texture");
    panel.setLabel("camera_oak_depth");
    const version = labelTexture.version;
    fillText.mockClear();

    panel.setLabel("camera_oak_depth");

    expect(fillText).not.toHaveBeenCalled();
    expect(labelTexture.version).toBe(version);
  });

  it("подпись стоит в левом верхнем углу и следует за размером панели", () => {
    const label = panel.label;
    if (!label) throw new Error("panel with showLabel has no label mesh");
    const corner = (): { left: number; top: number } => ({
      left: label.position.x - label.scale.x / 2,
      top: label.position.y + label.scale.y / 2
    });
    expect(corner().left).toBeCloseTo(-STATE.size.width / 2, 6);
    expect(corner().top).toBeCloseTo(STATE.size.height / 2, 6);

    panel.setState({ ...STATE, size: { width: 2.4, height: 1.35 } });

    expect(corner().left).toBeCloseTo(-1.2, 6);
    expect(corner().top).toBeCloseTo(0.675, 6);
    expect(label.scale.x).toBeCloseTo(2.4 * (200 / 640), 6);
  });

  it("панель без подписи меша подписи не создаёт", () => {
    const plain = new VideoPanel(STATE, { showLabel: false });
    expect(plain.label).toBeNull();
    plain.dispose();
  });
});

describe("VideoPanel.ingestJpeg — фолбэк без createImageBitmap", () => {
  it("не падает и уходит на <img> + object URL", () => {
    delete g.createImageBitmap;
    const createObjectURL = vi.fn(() => "blob:fallback");
    const revokeObjectURL = vi.fn();
    g.URL.createObjectURL = createObjectURL as unknown as typeof URL.createObjectURL;
    g.URL.revokeObjectURL = revokeObjectURL as unknown as typeof URL.revokeObjectURL;

    const panel = new VideoPanel(STATE, { showLabel: false });
    expect(() => panel.ingestJpeg(JPEG)).not.toThrow();
    expect(panel.getStats()).toEqual({ frameCount: 1, droppedCount: 0, uploadCount: 0 });
    expect(createObjectURL).toHaveBeenCalledTimes(1);
    panel.dispose();
  });

  it("не падает, если createImageBitmap бросает синхронно", () => {
    g.createImageBitmap = vi.fn(() => {
      throw new TypeError("options not supported");
    });
    const createObjectURL = vi.fn(() => "blob:fallback");
    g.URL.createObjectURL = createObjectURL as unknown as typeof URL.createObjectURL;

    const panel = new VideoPanel(STATE, { showLabel: false });
    expect(() => panel.ingestJpeg(JPEG)).not.toThrow();
    expect(createObjectURL).toHaveBeenCalledTimes(1);
    panel.dispose();
  });
});

describe("VideoPanel.setPlaceholder — поток выключен (#3150)", () => {
  it("быстрый путь: битмап закрыт, в текстуре canvas-заглушка с текстом; поздние кадры не затирают её", async () => {
    const panel = new VideoPanel(STATE, { showLabel: false });
    panel.ingestJpeg(JPEG);
    const bmp = makeBitmap();
    pending.shift()!.resolve(bmp);
    await flush();
    expect(textureOf(panel).image).toBe(bmp);

    // Кадр уже летел, когда поток выключили.
    panel.ingestJpeg(JPEG);
    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН", "профиль «Интернет»"]);
    expect(panel.hasPlaceholder()).toBe(true);
    expect(bmp.closed).toBe(true);
    const tex = textureOf(panel);
    expect(tex.image).toBeInstanceOf(HTMLCanvasElement);
    expect(tex.flipY).toBe(true);
    expect(fillText.mock.calls.map((c) => c[0])).toEqual(["ПОТОК ВЫКЛЮЧЕН", "профиль «Интернет»"]);
    const late = makeBitmap();
    pending.shift()!.resolve(late);
    await flush();
    expect(tex.image).toBeInstanceOf(HTMLCanvasElement);
    expect(late.closed).toBe(true);

    // Тот же текст — не перерисовываем.
    fillText.mockClear();
    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН", "профиль «Интернет»"]);
    expect(fillText).not.toHaveBeenCalled();

    // Поток снова включён — следующий кадр ложится как обычно.
    panel.setPlaceholder(null);
    expect(panel.hasPlaceholder()).toBe(false);
    panel.ingestJpeg(JPEG);
    const next = makeBitmap();
    pending.shift()!.resolve(next);
    await flush();
    expect(tex.image).toBe(next);
    expect(tex.flipY).toBe(false);
    panel.dispose();
  });

  it("панель с подписью: заглушка ложится в текстуру видео, подпись топика остаётся поверх", () => {
    const panel = new VideoPanel(STATE, { showLabel: true });
    panel.setLabel(STATE.topic);
    fillText.mockClear();
    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН"]);
    expect(fillText.mock.calls.map((c) => c[0])).toEqual(["ПОТОК ВЫКЛЮЧЕН"]);
    expect(textureOf(panel).image).toBeInstanceOf(HTMLCanvasElement);
    // Подпись — отдельный меш: заглушка её не стирает и не перерисовывает.
    expect(panel.label?.visible).toBe(true);
    panel.dispose();
  });
});

describe("VideoPanel — смена размера кадра (issue #5788)", () => {
  let panel: VideoPanel;

  beforeEach(() => {
    panel = new VideoPanel(STATE, { showLabel: false, canvasWidth: 640, canvasHeight: 360 });
  });

  afterEach(() => {
    panel.dispose();
  });

  /** Довести кадр заданного размера до текстуры. */
  async function show(width: number, height: number): Promise<FakeBitmap> {
    const bmp = makeBitmap(width, height);
    expect(panel.ingestJpeg(JPEG)).toBe(true);
    pending.shift()!.resolve(bmp);
    await flush();
    return bmp;
  }

  /** Сколько раз текстуру панели освободили (three.js по этому событию удаляет её с GPU). */
  function watchDispose(): ReturnType<typeof vi.fn> {
    const disposed = vi.fn();
    textureOf(panel).addEventListener("dispose", disposed);
    return disposed;
  }

  it("первый кадр освобождает заглушку 2×2: память выделится под размер кадра", async () => {
    const disposed = watchDispose();
    expect(panel.sourceSize()).toEqual({ width: 2, height: 2 });

    await show(1280, 720);

    expect(disposed).toHaveBeenCalledTimes(1);
    expect(panel.sourceSize()).toEqual({ width: 1280, height: 720 });
  });

  it("кадры одного размера текстуру не трогают", async () => {
    await show(800, 450);
    const disposed = watchDispose();

    await show(800, 450);
    await show(800, 450);

    expect(disposed).not.toHaveBeenCalled();
  });

  it("кадр другого размера освобождает текстуру — и меньший, и больший", async () => {
    await show(1280, 720);
    const disposed = watchDispose();

    // Оператор отошёл: сервер прислал кадр под размер экрана в кадре.
    const small = await show(800, 450);
    expect(disposed).toHaveBeenCalledTimes(1);
    expect(panel.sourceSize()).toEqual({ width: 800, height: 450 });
    expect(textureOf(panel).image).toBe(small);

    // Подошёл обратно: кадр снова полный.
    await show(1280, 720);
    expect(disposed).toHaveBeenCalledTimes(2);
    expect(panel.sourceSize()).toEqual({ width: 1280, height: 720 });
  });

  it("та же ширина при другой высоте — тоже другой размер", async () => {
    await show(640, 360);
    const disposed = watchDispose();

    await show(640, 480);

    expect(disposed).toHaveBeenCalledTimes(1);
  });

  it("объект текстуры и материал остаются теми же", async () => {
    const before = textureOf(panel);

    await show(1280, 720);
    await show(640, 360);

    expect(textureOf(panel)).toBe(before);
  });

  it("предыдущий кадр закрывается и при смене размера", async () => {
    const first = await show(1280, 720);
    const second = await show(800, 450);

    expect(first.closed).toBe(true);
    expect(second.closed).toBe(false);
  });

  it("заглушка того же размера, что кадр, текстуру не освобождает; другого — освобождает", async () => {
    await show(640, 360);
    const disposed = watchDispose();

    // Заглушка панели — canvas 640×360: размер тот же.
    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН"]);
    expect(disposed).not.toHaveBeenCalled();
    expect(panel.sourceSize()).toEqual({ width: 640, height: 360 });

    panel.setPlaceholder(null);
    await show(1280, 720);
    expect(disposed).toHaveBeenCalledTimes(1);

    // Теперь заглушка меньше лежащего кадра.
    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН", "ещё строка"]);
    expect(disposed).toHaveBeenCalledTimes(2);
    expect(panel.sourceSize()).toEqual({ width: 640, height: 360 });
  });
});

describe("VideoPanel.distanceFrom — расстояние до панели для выбора ширины потока (issue #5788)", () => {
  let panel: VideoPanel;

  beforeEach(() => {
    panel = new VideoPanel(STATE, { showLabel: false });
  });

  afterEach(() => {
    panel.dispose();
  });

  it("с места оператора до экрана-стены 3,9 м", () => {
    expect(panel.widthM).toBe(4.8);
    expect(panel.distanceFrom(new THREE.Vector3(0, 1.6, 0))).toBeCloseTo(3.9, 6);
  });

  it("оператор подошёл на 1,2 м и сместился вбок — расстояние до плоскости экрана", () => {
    expect(panel.distanceFrom(new THREE.Vector3(1.5, 1.2, -1.2))).toBeCloseTo(2.7, 6);
  });

  it("сбоку от экрана — расстояние до ближайшего края", () => {
    // 3 м правее правого края (x = 2,4), в плоскости экрана.
    expect(panel.distanceFrom(new THREE.Vector3(5.4, 1.5, -3.9))).toBeCloseTo(3.0, 6);
  });

  it("повёрнутая панель считает от своей плоскости", () => {
    const side = new VideoPanel(
      { ...STATE, id: "side", position: { x: -3, y: 1.5, z: 0 }, facing: { x: 1, z: 0 }, size: { width: 1.6, height: 0.9 } },
      { showLabel: false }
    );
    try {
      expect(side.distanceFrom(new THREE.Vector3(0, 1.5, 0))).toBeCloseTo(3.0, 6);
      // Панель переставили — расстояние считается от нового места.
      side.setState({ ...STATE, id: "side", position: { x: -1, y: 1.5, z: 0 }, facing: { x: 1, z: 0 }, size: { width: 1.6, height: 0.9 } });
      expect(side.distanceFrom(new THREE.Vector3(0, 1.5, 0))).toBeCloseTo(1.0, 6);
    } finally {
      side.dispose();
    }
  });
});

describe("VideoPanel.setInView — кадр не заливается, пока на панель не смотрят (issue #5797)", () => {
  let panel: VideoPanel;

  /** Очередной кадр потока доехал до панели (декодирован). */
  async function frameArrives(bitmap: FakeBitmap): Promise<void> {
    panel.ingestJpeg(JPEG);
    pending[pending.length - 1].resolve(bitmap);
    await flush();
  }

  beforeEach(() => {
    panel = new VideoPanel(STATE, { showLabel: false, canvasWidth: 1280, canvasHeight: 720 });
  });

  afterEach(() => {
    panel.dispose();
    activateTextureUploads(null);
  });

  it("пока сцена не сказала иного, панель на виду и кадры заливаются", async () => {
    expect(panel.isInView()).toBe(true);
    const bitmap = makeBitmap();
    await frameArrives(bitmap);
    expect(textureOf(panel).image).toBe(bitmap);
    expect(panel.getStats().uploadCount).toBe(1);
  });

  it("вне поля зрения кадр в текстуру не идёт, но и не теряется", async () => {
    const seen = makeBitmap();
    await frameArrives(seen);
    const texture = textureOf(panel);
    const versionBefore = texture.version;

    panel.setInView(false);
    const unseen = makeBitmap();
    await frameArrives(unseen);

    // В текстуре — последний залитый кадр, новая заливка не заказана.
    expect(texture.image).toBe(seen);
    expect(texture.version).toBe(versionBefore);
    expect(seen.closed).toBe(false);
    // Кадр декодирован и ждёт: закрывать его нельзя.
    expect(unseen.closed).toBe(false);
    expect(panel.getStats()).toMatchObject({ frameCount: 2, uploadCount: 1 });
  });

  it("из ждущих остаётся последний: прежний закрывается, память не течёт", async () => {
    panel.setInView(false);
    const older = makeBitmap();
    const newer = makeBitmap();
    await frameArrives(older);
    await frameArrives(newer);

    expect(older.closed).toBe(true);
    expect(newer.closed).toBe(false);
    expect(panel.getStats().uploadCount).toBe(0);
  });

  it("на панель посмотрели — последний кадр заливается сразу, один раз", async () => {
    const seen = makeBitmap();
    await frameArrives(seen);
    panel.setInView(false);
    const older = makeBitmap();
    const newer = makeBitmap();
    await frameArrives(older);
    await frameArrives(newer);
    const texture = textureOf(panel);
    const versionBefore = texture.version;

    panel.setInView(true);

    expect(texture.image).toBe(newer);
    expect(texture.version).toBe(versionBefore + 1);
    expect(seen.closed).toBe(true);
    expect(panel.getStats().uploadCount).toBe(2);
    // Повторное «на виду» ничего не заливает заново.
    panel.setInView(true);
    expect(texture.version).toBe(versionBefore + 1);
  });

  it("посмотрели на панель, а новых кадров не было — заливать нечего", async () => {
    const seen = makeBitmap();
    await frameArrives(seen);
    const texture = textureOf(panel);
    const versionBefore = texture.version;

    panel.setInView(false);
    panel.setInView(true);

    expect(texture.version).toBe(versionBefore);
    expect(texture.image).toBe(seen);
    expect(seen.closed).toBe(false);
  });

  it("с планировщиком кадров: вне поля зрения заявок нет, после взгляда — одна, и она уходит в ближайшем кадре", async () => {
    const scheduler = new TextureUploadScheduler();
    activateTextureUploads(scheduler);
    const initTexture = vi.fn();
    panel.setInView(false);

    await frameArrives(makeBitmap(960, 540));
    await frameArrives(makeBitmap(960, 540));
    const latest = makeBitmap(960, 540);
    await frameArrives(latest);

    expect(scheduler.pendingCount()).toBe(0);
    expect(scheduler.flush({ initTexture }).uploaded).toBe(0);

    panel.setInView(true);
    expect(scheduler.pendingCount()).toBe(1);
    const flushed = scheduler.flush({ initTexture });
    expect(flushed).toMatchObject({ uploaded: 1, bytes: 960 * 540 * 4, pending: 0 });
    expect(initTexture).toHaveBeenCalledExactlyOnceWith(textureOf(panel));
    expect(textureOf(panel).image).toBe(latest);
  });

  it("заглушка «поток выключен» ложится и на панель, на которую не смотрят: вернётся взгляд — увидит правду", async () => {
    await frameArrives(makeBitmap());
    panel.setInView(false);
    const waiting = makeBitmap();
    await frameArrives(waiting);

    panel.setPlaceholder(["ПОТОК ВЫКЛЮЧЕН"]);

    expect(textureOf(panel).image).toBeInstanceOf(HTMLCanvasElement);
    expect(waiting.closed).toBe(true);
    // Взгляд вернулся: ждущего кадра нет, заглушка остаётся.
    panel.setInView(true);
    expect(textureOf(panel).image).toBeInstanceOf(HTMLCanvasElement);
  });

  it("dispose закрывает кадр, который ждал взгляда", async () => {
    panel.setInView(false);
    const waiting = makeBitmap();
    await frameArrives(waiting);
    panel.dispose();
    expect(waiting.closed).toBe(true);
  });

  it("счётчики панели лежат в mesh.userData.video — их читает отладка со шлема и эмулятор", async () => {
    expect(panel.mesh.userData.video).toEqual({ topic: STATE.topic, uploads: 0, inView: true });
    await frameArrives(makeBitmap());
    panel.setInView(false);
    await frameArrives(makeBitmap());
    expect(panel.mesh.userData.video).toEqual({ topic: STATE.topic, uploads: 1, inView: false });
  });
});

describe("VideoPanel.cornersIn — углы панели для проверки поля зрения (issue #5797)", () => {
  const identity = new THREE.Matrix4();

  it("экран-стена: четыре угла в мировых осях, по обходу от левого нижнего", () => {
    const panel = new VideoPanel(STATE, { showLabel: false });
    const corners = panel.cornersIn(identity).map((corner) => [corner.x, corner.y, corner.z]);
    const expected = [
      [-2.4, 0.15, -3.9],
      [2.4, 0.15, -3.9],
      [2.4, 2.85, -3.9],
      [-2.4, 2.85, -3.9]
    ];
    corners.forEach((corner, index) => {
      corner.forEach((value, axis) => expect(value).toBeCloseTo(expected[index][axis], 9));
    });
    panel.dispose();
  });

  it("переводит углы в оси наблюдателя: голова в месте оператора, взгляд на экран", () => {
    const panel = new VideoPanel(STATE, { showLabel: false });
    const head = new THREE.Matrix4().makeTranslation(0, 1.6, 0);
    const corners = panel.cornersIn(head.clone().invert());
    expect(corners[0].y).toBeCloseTo(0.15 - 1.6, 9);
    expect(corners[2].y).toBeCloseTo(2.85 - 1.6, 9);
    expect(corners.every((corner) => Math.abs(corner.z + 3.9) < 1e-9)).toBe(true);
    panel.dispose();
  });

  it("учитывает поворот меша: потолочный экран лежит плашмя над оператором", () => {
    const panel = new VideoPanel(
      { ...STATE, position: { x: 0, y: 2.85, z: 0 }, size: { width: 3.2, height: 2.4 } },
      { showLabel: false }
    );
    panel.mesh.rotation.x = Math.PI / 2;
    const corners = panel.cornersIn(identity);
    expect(corners.every((corner) => Math.abs(corner.y - 2.85) < 1e-9)).toBe(true);
    expect(Math.max(...corners.map((corner) => corner.z))).toBeCloseTo(1.2, 9);
    expect(Math.min(...corners.map((corner) => corner.z))).toBeCloseTo(-1.2, 9);
    expect(Math.max(...corners.map((corner) => corner.x))).toBeCloseTo(1.6, 9);
    panel.dispose();
  });
});
