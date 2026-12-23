// Пол мостика: шейдер карты и эмблемы собирается до сеанса, а не с первой
// картой с робота (issue #5579).
//
// three.js собирает программу при первом показе материала с новым набором
// признаков и ждёт её прямо в кадре. Материал, который до первой карты был
// скрыт и без текстуры, пересобирался в первые секунды сеанса: на ПК это
// 0,2 с главного потока, а пауза дольше 0,5 с останавливает робота под рулём. Здесь
// проверяется, что материалы пола с первого кадра стоят в конечном виде и
// первая картинка их не пересобирает.

import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import { PLAIN_VIEW, toView } from "../src/nav/world_view";
import { createFloorOverlay, pngFingerprint, transparentPixel, type FloorOverlayHandle } from "../src/scene/floor_overlay";
import { robotEyesView } from "../src/scene/robot_eyes";
import { encodeMsgpackMap } from "../src/wire/msgpack";

/** Карта (renderOrder 5) и эмблема (renderOrder 6) — меши оверлея. */
function floorMeshes(overlay: FloorOverlayHandle): { map: THREE.Mesh; logo: THREE.Mesh } {
  const meshes: THREE.Mesh[] = [];
  overlay.object.traverse((object) => {
    if ((object as THREE.Mesh).isMesh) meshes.push(object as THREE.Mesh);
  });
  const map = meshes.find((mesh) => mesh.renderOrder === 5);
  const logo = meshes.find((mesh) => mesh.renderOrder === 6);
  if (!map || !logo) throw new Error("у оверлея пола нет меша карты или эмблемы");
  return { map, logo };
}

function basic(mesh: THREE.Mesh): THREE.MeshBasicMaterial {
  return mesh.material as THREE.MeshBasicMaterial;
}

const PNG_A = [0x89, 0x50, 0x4e, 0x47, 1, 2, 3];
const PNG_B = [0x89, 0x50, 0x4e, 0x47, 1, 2, 4];

/** Лёгкий кадр map_2d: поза робота без картинки. */
function poseFrame(over: Record<string, number | null> = {}): Uint8Array {
  return encodeMsgpackMap({
    resolution: 0.05,
    width: 420,
    height: 200,
    origin_x: -10.5,
    origin_y: -5,
    robot_x: 0,
    robot_y: 0,
    robot_yaw: 0,
    ts_ms: 1700000000000,
    ...over
  });
}

/** Кадр map_2d с позой робота и PNG (bin8 дописан руками — кодер клиента bin не умеет). */
function mapFrame(over: Record<string, number | null> = {}, pngBytes: number[] = PNG_A): Uint8Array {
  const base = poseFrame(over);
  const png = new Uint8Array(pngBytes);
  const key = new Uint8Array([0xa3, 0x70, 0x6e, 0x67]); // fixstr "png"
  const value = new Uint8Array([0xc4, png.length, ...png]); // bin8
  const out = new Uint8Array(base.length + key.length + value.length);
  out.set(base, 0);
  out.set(key, base.length);
  out.set(value, base.length + key.length);
  out[0] = 0x80 | ((base[0] & 0x0f) + 1);
  return out;
}

describe("transparentPixel", () => {
  it("is one fully transparent sRGB texel with data ready for upload", () => {
    const texture = transparentPixel();

    expect(texture.image.width).toBe(1);
    expect(texture.image.height).toBe(1);
    expect(Array.from(texture.image.data as Uint8Array)).toEqual([0, 0, 0, 0]);
    expect(texture.colorSpace).toBe(THREE.SRGBColorSpace);
    // Без планировщика заливок (как здесь) текстура помечена сразу; на мостике
    // её заливает планировщик в начале первого кадра.
    expect(texture.version).toBeGreaterThan(0);
  });
});

describe("floor overlay materials", () => {
  let overlay: FloorOverlayHandle;

  beforeEach(() => {
    overlay = createFloorOverlay();
  });

  afterEach(() => {
    overlay.dispose();
    vi.unstubAllGlobals();
  });

  it("are in the scene with a texture from the first frame", () => {
    const { map, logo } = floorMeshes(overlay);

    for (const mesh of [map, logo]) {
      const material = basic(mesh);
      // Скрытый материал three.js не компилирует вовсе — программа появилась бы
      // только с первой картой, посреди сеанса.
      expect(material.visible).toBe(true);
      expect(mesh.visible).toBe(true);
      expect(material.map).not.toBeNull();
      expect(material.map!.image.width).toBe(1);
      expect(material.map!.colorSpace).toBe(THREE.SRGBColorSpace);
    }
  });

  it("draw in one pass, so one shader program serves both", () => {
    const { map, logo } = floorMeshes(overlay);

    for (const mesh of [map, logo]) {
      const material = basic(mesh);
      // Прозрачный двусторонний материал three.js рисует в два прохода —
      // это две программы и пересборка ключа программы дважды за кадр.
      expect(material.transparent).toBe(true);
      expect(material.side).toBe(THREE.DoubleSide);
      expect(material.forceSinglePass).toBe(true);
      expect(material.fog).toBe(false);
      expect(material.toneMapped).toBe(false);
    }
  });

  it("does not report the map as visible while only the placeholder is shown", () => {
    expect(overlay.isMapVisible()).toBe(false);
  });

  it("swaps only the texture when the first map arrives — the material is not rebuilt", async () => {
    // jsdom картинки не декодирует: подменяем Image, чтобы onload пришёл сам.
    class LoadedImage {
      width = 420;
      height = 200;
      onload: (() => void) | null = null;
      onerror: (() => void) | null = null;
      set src(_value: string) {
        queueMicrotask(() => this.onload?.());
      }
    }
    vi.stubGlobal("Image", LoadedImage);
    vi.stubGlobal("URL", { createObjectURL: () => "blob:map", revokeObjectURL: () => undefined });

    const { map } = floorMeshes(overlay);
    const material = basic(map);
    const placeholder = material.map!;
    const disposed = vi.fn();
    placeholder.addEventListener("dispose", disposed);
    const versionBefore = material.version;

    expect(overlay.ingestMapPayload(mapFrame())).toBe(true);
    await Promise.resolve();
    await Promise.resolve();

    expect(material.map).not.toBe(placeholder);
    expect(material.map!.image.width).toBe(420);
    expect(disposed).toHaveBeenCalledTimes(1);
    // needsUpdate у материала подняло бы version — и three.js пересобрал бы программу в кадре.
    expect(material.version).toBe(versionBefore);
    expect(overlay.isMapVisible()).toBe(true);
  });

  it("hides the map again when a frame comes without the robot pose", async () => {
    class LoadedImage {
      width = 420;
      height = 200;
      onload: (() => void) | null = null;
      onerror: (() => void) | null = null;
      set src(_value: string) {
        queueMicrotask(() => this.onload?.());
      }
    }
    vi.stubGlobal("Image", LoadedImage);
    vi.stubGlobal("URL", { createObjectURL: () => "blob:map", revokeObjectURL: () => undefined });

    overlay.ingestMapPayload(mapFrame());
    await Promise.resolve();
    await Promise.resolve();
    expect(overlay.isMapVisible()).toBe(true);

    expect(overlay.ingestMapPayload(mapFrame({ robot_x: null, robot_y: null, robot_yaw: null }))).toBe(false);

    expect(overlay.isMapVisible()).toBe(false);
  });
});

describe("вид «глазами робота» (issue #5796)", () => {
  /** Углы меша в координатах сцены. */
  function corners(mesh: THREE.Mesh): THREE.Vector3[] {
    mesh.updateWorldMatrix(true, false);
    const position = mesh.geometry.getAttribute("position");
    return Array.from({ length: position.count }, (_, index) =>
      new THREE.Vector3().fromBufferAttribute(position, index).applyMatrix4(mesh.matrixWorld)
    );
  }

  it("карта увеличивается вокруг точки под камерой и ложится ниже, эмблема на палубе остаётся как есть", () => {
    const overlay = createFloorOverlay();
    // Робот стоит не в начале карты и повёрнут: перевод вида идёт после поворота карты к курсу.
    overlay.ingestMapPayload(poseFrame({ robot_x: 3, robot_y: -1.5, robot_yaw: 0.7 }));
    const { map, logo } = floorMeshes(overlay);
    const plain = corners(map);
    const emblem = corners(logo);
    const eyes = robotEyesView(1.6);

    overlay.setView(eyes);
    corners(map).forEach((corner, index) => {
      const expected = toView(eyes, plain[index]);
      expect(corner.x).toBeCloseTo(expected.x, 6);
      expect(corner.z).toBeCloseTo(expected.z, 6);
      expect(corner.y).toBeCloseTo(plain[index].y / eyes.scale, 9);
    });
    expect(corners(logo)).toEqual(emblem);

    overlay.setView(PLAIN_VIEW);
    expect(corners(map)).toEqual(plain);
    overlay.dispose();
  });
});

describe("pngFingerprint (issue #5779)", () => {
  it("одни и те же байты — один отпечаток; другой байт, другая длина — другой", () => {
    expect(pngFingerprint(new Uint8Array(PNG_A))).toBe(pngFingerprint(new Uint8Array(PNG_A)));
    expect(pngFingerprint(new Uint8Array(PNG_A))).not.toBe(pngFingerprint(new Uint8Array(PNG_B)));
    expect(pngFingerprint(new Uint8Array([1, 2, 3]))).not.toBe(pngFingerprint(new Uint8Array([1, 2, 3, 0])));
    expect(pngFingerprint(new Uint8Array([1, 2, 3]))).not.toBe(pngFingerprint(new Uint8Array([3, 2, 1])));
  });

  it("состоит из длины и двух хешей: пустая картинка — начальные значения обоих", () => {
    expect(pngFingerprint(new Uint8Array([]))).toBe("0:811c9dc5:1505");
    // FNV-1a и djb2 одного байта 0x61 — известные значения.
    expect(pngFingerprint(new Uint8Array([0x61]))).toBe("1:e40c292c:2b606");
  });
});

describe("карта не перезаливается, пока не изменилась (issue #5779)", () => {
  let overlay: FloorOverlayHandle;
  /** Все картинки, которые страница начала декодировать. */
  let decodes: FakeImage[];
  /** Как ведёт себя следующая картинка: загрузится сама, упадёт сама или ждёт команды теста. */
  let nextImage: "load" | "fail" | "manual";

  class FakeImage {
    width = 420;
    height = 200;
    onload: (() => void) | null = null;
    onerror: (() => void) | null = null;
    constructor() {
      decodes.push(this);
    }
    set src(_value: string) {
      const mode = nextImage;
      if (mode === "load") queueMicrotask(() => this.onload?.());
      if (mode === "fail") queueMicrotask(() => this.onerror?.());
    }
  }

  const settle = async (): Promise<void> => {
    await Promise.resolve();
    await Promise.resolve();
  };
  const mapTexture = (): THREE.Texture => basic(floorMeshes(overlay).map).map!;

  beforeEach(() => {
    decodes = [];
    nextImage = "load";
    vi.stubGlobal("Image", FakeImage);
    vi.stubGlobal("URL", { createObjectURL: () => "blob:map", revokeObjectURL: () => undefined });
    overlay = createFloorOverlay();
  });

  afterEach(() => {
    overlay.dispose();
    vi.unstubAllGlobals();
  });

  it("тот же PNG второй и третий раз: ни декодирования, ни новой текстуры", async () => {
    overlay.ingestMapPayload(mapFrame());
    await settle();
    const first = mapTexture();
    const disposed = vi.fn();
    first.addEventListener("dispose", disposed);
    expect(decodes).toHaveLength(1);

    // Узел шлёт PNG заново раз в 4 с: робот уехал, картинка та же.
    expect(overlay.ingestMapPayload(mapFrame({ robot_x: 1.5, robot_yaw: 0.4 }))).toBe(true);
    expect(overlay.ingestMapPayload(mapFrame({ robot_x: 3 }))).toBe(true);
    await settle();

    expect(decodes).toHaveLength(1);
    expect(mapTexture()).toBe(first);
    expect(disposed).not.toHaveBeenCalled();
    expect(overlay.isMapVisible()).toBe(true);
  });

  it("другой PNG — новая текстура, прежняя освобождена; вернулся прежний — заливается снова", async () => {
    overlay.ingestMapPayload(mapFrame());
    await settle();
    const first = mapTexture();
    const firstDisposed = vi.fn();
    first.addEventListener("dispose", firstDisposed);

    overlay.ingestMapPayload(mapFrame({}, PNG_B));
    await settle();
    const second = mapTexture();
    expect(decodes).toHaveLength(2);
    expect(second).not.toBe(first);
    expect(firstDisposed).toHaveBeenCalledTimes(1);

    overlay.ingestMapPayload(mapFrame());
    await settle();
    expect(decodes).toHaveLength(3);
    expect(mapTexture()).not.toBe(second);
  });

  it("картинка не декодировалась — тот же PNG со следующим кадром пробуется снова", async () => {
    nextImage = "fail";
    overlay.ingestMapPayload(mapFrame());
    await settle();
    expect(decodes).toHaveLength(1);
    expect(overlay.isMapVisible()).toBe(false);

    nextImage = "load";
    overlay.ingestMapPayload(mapFrame());
    await settle();
    expect(decodes).toHaveLength(2);
    expect(overlay.isMapVisible()).toBe(true);
  });

  it("сбой новой картинки не забывает ту, что на полу: старый PNG не перезаливается, новый пробуется снова", async () => {
    overlay.ingestMapPayload(mapFrame());
    await settle();
    const first = mapTexture();

    nextImage = "fail";
    overlay.ingestMapPayload(mapFrame({}, PNG_B));
    await settle();
    expect(decodes).toHaveLength(2);
    expect(mapTexture()).toBe(first);

    nextImage = "load";
    overlay.ingestMapPayload(mapFrame());
    await settle();
    expect(decodes).toHaveLength(2);
    overlay.ingestMapPayload(mapFrame({}, PNG_B));
    await settle();
    expect(decodes).toHaveLength(3);
    expect(mapTexture()).not.toBe(first);
  });

  it("пока PNG декодируется: такой же не начинает второго декодирования, другой ждёт следующего кадра", async () => {
    nextImage = "manual";
    overlay.ingestMapPayload(mapFrame());
    overlay.ingestMapPayload(mapFrame());
    expect(decodes).toHaveLength(1);

    // Другой PNG во время декодирования отбрасывается (очереди нет) и запомнен быть не должен.
    overlay.ingestMapPayload(mapFrame({}, PNG_B));
    expect(decodes).toHaveLength(1);

    decodes[0].onload?.();
    await settle();
    const first = mapTexture();
    expect(overlay.isMapVisible()).toBe(true);

    nextImage = "load";
    overlay.ingestMapPayload(mapFrame({}, PNG_B));
    await settle();
    expect(decodes).toHaveLength(2);
    expect(mapTexture()).not.toBe(first);
  });

  it("поза пропала и вернулась: карта снова на полу сразу, нового PNG для этого не нужно", async () => {
    overlay.ingestMapPayload(mapFrame());
    await settle();
    const first = mapTexture();

    expect(overlay.ingestMapPayload(poseFrame({ robot_x: null, robot_y: null, robot_yaw: null }))).toBe(false);
    expect(overlay.isMapVisible()).toBe(false);

    expect(overlay.ingestMapPayload(poseFrame({ robot_x: 2 }))).toBe(true);
    expect(overlay.isMapVisible()).toBe(true);
    // И тот же PNG следом карту не перезаливает.
    overlay.ingestMapPayload(mapFrame({ robot_x: 2 }));
    await settle();
    expect(decodes).toHaveLength(1);
    expect(mapTexture()).toBe(first);
  });

  it("лёгкий кадр с позой до первой картинки заглушку картой не объявляет", () => {
    expect(overlay.ingestMapPayload(poseFrame())).toBe(true);
    expect(overlay.isMapVisible()).toBe(false);
  });

  it("картинка дозалилась после кадра без позы: карта скрыта, пока поза не вернётся", async () => {
    nextImage = "manual";
    overlay.ingestMapPayload(mapFrame());
    overlay.ingestMapPayload(poseFrame({ robot_x: null, robot_y: null, robot_yaw: null }));

    decodes[0].onload?.();
    await settle();
    expect(overlay.isMapVisible()).toBe(false);
    expect(basic(floorMeshes(overlay).map).visible).toBe(false);

    overlay.ingestMapPayload(poseFrame());
    expect(overlay.isMapVisible()).toBe(true);
    expect(decodes).toHaveLength(1);
  });

  describe("слушатель картинки карты — для плана этажа (issue #5766)", () => {
    const GRID = { resolution: 0.05, width: 420, height: 200, originX: -10.5, originY: -5 };

    it("получает ту же текстуру, что легла на пол, и решётку, которой она принадлежит", async () => {
      const seen: Array<{ texture: THREE.Texture | null; grid: unknown }> = [];
      overlay.onMapTexture((texture, grid) => seen.push({ texture, grid }));
      // Карты ещё нет — слушателя не зовут.
      expect(seen).toHaveLength(0);
      overlay.ingestMapPayload(mapFrame());
      await settle();
      expect(seen).toHaveLength(1);
      expect(seen[0].texture).toBe(mapTexture());
      expect(seen[0].grid).toEqual(GRID);
    });

    it("та же картинка повторно — слушателя не зовут; другая картинка — зовут с новой решёткой", async () => {
      const seen: Array<{ texture: THREE.Texture | null; grid: unknown }> = [];
      overlay.onMapTexture((texture, grid) => seen.push({ texture, grid }));
      overlay.ingestMapPayload(mapFrame());
      await settle();
      overlay.ingestMapPayload(mapFrame({ robot_x: 2 }));
      overlay.ingestMapPayload(poseFrame({ robot_x: 3 }));
      await settle();
      expect(seen).toHaveLength(1);

      // Робот открыл новое: карта выросла на 40 клеток к западу.
      overlay.ingestMapPayload(mapFrame({ width: 460, origin_x: -12.5 }, PNG_B));
      await settle();
      expect(seen).toHaveLength(2);
      expect(seen[1].texture).toBe(mapTexture());
      expect(seen[1].texture).not.toBe(seen[0].texture);
      expect(seen[1].grid).toEqual({ ...GRID, width: 460, originX: -12.5 });
    });

    it("решётка — та, с которой пришла картинка, а не та, что в лёгком кадре после неё", async () => {
      nextImage = "manual";
      const seen: Array<{ grid: unknown }> = [];
      overlay.onMapTexture((_texture, grid) => seen.push({ grid }));
      overlay.ingestMapPayload(mapFrame());
      // Пока картинка декодируется, пришёл лёгкий кадр с другой решёткой.
      overlay.ingestMapPayload(poseFrame({ width: 500, origin_x: -14 }));
      decodes[0].onload?.();
      await settle();
      expect(seen).toEqual([{ grid: GRID }]);
    });

    it("слушатель, пришедший позже карты, получает её сразу", async () => {
      overlay.ingestMapPayload(mapFrame());
      await settle();
      const seen: Array<{ texture: THREE.Texture | null; grid: unknown }> = [];
      overlay.onMapTexture((texture, grid) => seen.push({ texture, grid }));
      expect(seen).toEqual([{ texture: mapTexture(), grid: GRID }]);
    });

    it("отписка прекращает вызовы; остальные слушатели остаются", async () => {
      const first = vi.fn();
      const second = vi.fn();
      const stop = overlay.onMapTexture(first);
      overlay.onMapTexture(second);
      stop();
      overlay.ingestMapPayload(mapFrame());
      await settle();
      expect(first).not.toHaveBeenCalled();
      expect(second).toHaveBeenCalledTimes(1);
    });

    it("несостоявшаяся картинка слушателя не зовёт", async () => {
      nextImage = "fail";
      const listener = vi.fn();
      overlay.onMapTexture(listener);
      overlay.ingestMapPayload(mapFrame());
      await settle();
      expect(listener).not.toHaveBeenCalled();
    });

    it("оверлей разобран — слушатель узнаёт, что карты больше нет, и больше его не зовут", async () => {
      const local = createFloorOverlay();
      const seen: Array<THREE.Texture | null> = [];
      local.onMapTexture((texture) => seen.push(texture));
      local.ingestMapPayload(mapFrame());
      await settle();
      local.dispose();
      expect(seen).toHaveLength(2);
      expect(seen[1]).toBeNull();
    });
  });
});
