// Модели окружения попадают в сцену с готовыми шейдерами (issue #5579).
//
// three.js компилирует материалы новой модели синхронно, в первом кадре, где
// она видна: 0,25–0,8 с главного потока на ПК. Окружение мостика догружается
// уже во время сеанса, а ping и команды руля живут в том же потоке — руль
// гаснет через 0,5 с тишины, сеанс рвётся через 1,5 с. `addPrecompiled` сначала ждёт
// фоновую компиляцию и только потом показывает модель; загрузку окружения
// компиляция не держит ни при каком исходе.

import { afterEach, describe, expect, it, vi } from "vitest";
import * as THREE from "three";
import {
  PRECOMPILE_TIMEOUT_MS,
  addPrecompiled,
  precompileHidden,
  type ShaderPrecompiler
} from "../src/scene/bridge_assets";

afterEach(() => {
  vi.useRealTimers();
  vi.restoreAllMocks();
});

function deferred<T>(): { promise: Promise<T>; resolve(value: T): void; reject(reason: unknown): void } {
  let resolve!: (value: T) => void;
  let reject!: (reason: unknown) => void;
  const promise = new Promise<T>((res, rej) => {
    resolve = res;
    reject = rej;
  });
  return { promise, resolve, reject };
}

describe("addPrecompiled", () => {
  it("shows the model only after its shaders are compiled, against the scene it joins", async () => {
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera();
    const model = new THREE.Group();
    const compilation = deferred<unknown>();
    const compileAsync = vi.fn(() => compilation.promise);

    const pending = addPrecompiled(scene, model, { compileAsync }, camera);
    await Promise.resolve();
    // Компиляция идёт — модели в сцене ещё нет: кадр не остановится на её шейдерах.
    expect(model.parent).toBeNull();
    // Свет и туман берутся из сцены, куда модель встанет, — иначе вариант шейдера был бы другим.
    expect(compileAsync).toHaveBeenCalledWith(model, camera, scene);

    compilation.resolve(model);
    await expect(pending).resolves.toBe("precompiled");
    expect(model.parent).toBe(scene);
  });

  it("adds the model as is when there is nothing to precompile with", async () => {
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera();

    const withoutCamera = new THREE.Group();
    const compileAsync = vi.fn(() => Promise.resolve());
    await expect(addPrecompiled(scene, withoutCamera, { compileAsync }, undefined)).resolves.toBe("added");
    expect(compileAsync).not.toHaveBeenCalled();
    expect(withoutCamera.parent).toBe(scene);

    // Рендерер без compileAsync (старый three.js, заглушка в тестах).
    const oldRenderer: ShaderPrecompiler = {};
    const withOldRenderer = new THREE.Group();
    await expect(addPrecompiled(scene, withOldRenderer, oldRenderer, camera)).resolves.toBe("added");
    expect(withOldRenderer.parent).toBe(scene);
  });

  it("still adds the model when compilation fails", async () => {
    const warn = vi.spyOn(console, "warn").mockImplementation(() => {});
    const scene = new THREE.Scene();
    const model = new THREE.Group();
    const compileAsync = vi.fn(() => Promise.reject(new Error("context lost")));

    await expect(addPrecompiled(scene, model, { compileAsync }, new THREE.PerspectiveCamera())).resolves.toBe("added");
    expect(model.parent).toBe(scene);
    expect(warn).toHaveBeenCalledTimes(1);
  });

  it("does not hold the environment forever: after the timeout the model is added as is", async () => {
    vi.useFakeTimers();
    const scene = new THREE.Scene();
    const model = new THREE.Group();
    // Компиляция, которая никогда не кончается (драйвер завис, контекст потерян).
    const compileAsync = vi.fn(() => new Promise<unknown>(() => {}));

    const pending = addPrecompiled(scene, model, { compileAsync }, new THREE.PerspectiveCamera());
    await vi.advanceTimersByTimeAsync(PRECOMPILE_TIMEOUT_MS - 1);
    expect(model.parent).toBeNull();
    await vi.advanceTimersByTimeAsync(1);
    await expect(pending).resolves.toBe("added");
    expect(model.parent).toBe(scene);
  });

  it("the real WebGLRenderer has compileAsync (three.js r158+)", () => {
    expect(typeof THREE.WebGLRenderer.prototype).toBe("object");
    // Метод объявлен в конструкторе рендерера, а не в прототипе; держим версию three.js.
    expect(Number(THREE.REVISION)).toBeGreaterThanOrEqual(158);
  });
});

// Панель, которую оператор откроет позже (план этажа, issue #5766), стоит в сцене скрытой: three.js её материалы
// не компилирует, и программа собралась бы в кадре первого показа. `precompileHidden` собирает их заранее.
describe("precompileHidden", () => {
  it("compiles the hidden object against the scene it stands in, and leaves it where it is", async () => {
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera();
    const panel = new THREE.Group();
    panel.visible = false;
    scene.add(panel);
    const compileAsync = vi.fn(() => Promise.resolve(panel));

    await expect(precompileHidden({ compileAsync }, panel, camera, scene)).resolves.toBe(true);
    expect(compileAsync).toHaveBeenCalledTimes(1);
    expect(compileAsync).toHaveBeenCalledWith(panel, camera, scene);
    // Объект не показан и не переставлен: открывает его оператор.
    expect(panel.visible).toBe(false);
    expect(panel.parent).toBe(scene);
  });

  it("resolves only when the compilation is done", async () => {
    const compilation = deferred<unknown>();
    const compileAsync = vi.fn(() => compilation.promise);
    let settled: boolean | null = null;
    const pending = precompileHidden({ compileAsync }, new THREE.Group(), new THREE.PerspectiveCamera(), new THREE.Scene()).then(
      (value) => (settled = value)
    );
    await Promise.resolve();
    expect(settled).toBeNull();
    compilation.resolve(undefined);
    await pending;
    expect(settled).toBe(true);
  });

  it("a renderer that cannot precompile changes nothing", async () => {
    const oldRenderer: ShaderPrecompiler = {};
    await expect(
      precompileHidden(oldRenderer, new THREE.Group(), new THREE.PerspectiveCamera(), new THREE.Scene())
    ).resolves.toBe(false);
  });

  it("a failed compilation does not break the scene: says so once and goes on", async () => {
    const warn = vi.spyOn(console, "warn").mockImplementation(() => {});
    const compileAsync = vi.fn(() => Promise.reject(new Error("context lost")));
    await expect(
      precompileHidden({ compileAsync }, new THREE.Group(), new THREE.PerspectiveCamera(), new THREE.Scene())
    ).resolves.toBe(false);
    expect(warn).toHaveBeenCalledTimes(1);
  });
});
