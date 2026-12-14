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
import { VideoPanel } from "../src/scene/video_panel";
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

    expect(panel.getStats()).toEqual({ frameCount: 3, droppedCount: 2 });
    expect(createBitmapSpy).toHaveBeenCalledTimes(1);

    // Декод завершился — следующий кадр снова принимается.
    pending[0].resolve(makeBitmap());
    await flush();
    expect(panel.ingestJpeg(JPEG)).toBe(true);
    expect(panel.getStats()).toEqual({ frameCount: 4, droppedCount: 2 });
  });

  it("провал декодирования считается дропом и не блокирует поток", async () => {
    panel.ingestJpeg(JPEG);
    pending[0].reject(new Error("broken jpeg"));
    await flush();

    expect(panel.getStats()).toEqual({ frameCount: 1, droppedCount: 1 });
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
    expect(panel.getStats()).toEqual({ frameCount: 1, droppedCount: 0 });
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
