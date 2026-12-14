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
import { createFloorOverlay, transparentPixel, type FloorOverlayHandle } from "../src/scene/floor_overlay";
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

/** Кадр map_2d с позой робота и PNG (bin8 дописан руками — кодер клиента bin не умеет). */
function mapFrame(over: Record<string, number | null> = {}): Uint8Array {
  const base = encodeMsgpackMap({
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
  const png = new Uint8Array([0x89, 0x50, 0x4e, 0x47, 1, 2, 3]);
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
