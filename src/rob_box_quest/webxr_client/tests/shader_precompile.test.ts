// Программы шейдеров собираются до сеанса, а не посреди него (issue #5805).
//
// Скрытый объект three.js не компилирует: программа его материала собирается в кадре первого показа. До правки так
// собирались три программы посреди сеанса: одна — при первом наведении луча на любую кнопку (изнанка рамки
// наведения и курсора луча), две — когда робот первый раз тронулся (след на полу, лицо и изнанка). В шлеме сборка
// программы — долгий кадр.
//
// Правка из двух частей, и у каждой здесь свой тест:
//   1) всё, что показывается позже, рисуется в один проход — у прозрачного двустороннего материала three.js иначе
//      два прохода и две программы;
//   2) сцена собирает программы всех своих объектов, вместе со скрытыми, один раз при создании
//      (`precompileHidden` на всю сцену). Для этого вариант шейдера обязан быть конечным с самого начала — у следа
//      он зависит от геометрии (цвет вершины с альфой).
//
// Сама сборка идёт в WebGL, которого в jsdom нет: число программ после входа считает эмулятор шлема
// (перехват `linkProgram`), а тесты держат условия, при которых это число не растёт.

import { describe, expect, it } from "vitest";
import * as THREE from "three";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { countShaderPrograms } from "../src/scene/bridge_assets";
import { createHoverFrame } from "../src/scene/hover_frame";
import { createNavOverlay, TRAIL_COLOR_ITEM_SIZE } from "../src/scene/nav_overlay";
import { createPointerBeam } from "../src/interaction/pointer_beam";
import { createSimDebugApi } from "../src/dev/sim_entry";
import type { MockRobot } from "../src/dev/mock_robot";

const here = dirname(fileURLToPath(import.meta.url));
const bridgeSource = readFileSync(join(here, "..", "src", "scene", "captain_bridge.ts"), "utf-8");
const mainSource = readFileSync(join(here, "..", "src", "main.ts"), "utf-8");
const entrySource = readFileSync(join(here, "..", "src", "entry.ts"), "utf-8");

/** Материалы всех мешей объекта. */
function meshMaterials(root: THREE.Object3D): THREE.Material[] {
  const found: THREE.Material[] = [];
  root.traverse((object) => {
    const mesh = object as THREE.Mesh;
    if (!mesh.isMesh) return;
    for (const material of Array.isArray(mesh.material) ? mesh.material : [mesh.material]) found.push(material);
  });
  return found;
}

/** three.js рисует такой материал в два прохода (изнанка, потом лицо) — двумя программами шейдера. */
function drawsInTwoPasses(material: THREE.Material): boolean {
  return material.transparent === true && material.side === THREE.DoubleSide && material.forceSinglePass === false;
}

describe("то, что показывается посреди сеанса, рисуется в один проход", () => {
  it("рамка наведения", () => {
    const frame = createHoverFrame();
    const materials = meshMaterials(frame.object);
    expect(materials).toHaveLength(1);
    expect(materials.filter(drawsInTwoPasses)).toEqual([]);
    // Двусторонней рамка остаётся: цель бывает повёрнута к оператору изнанкой.
    expect(materials[0].side).toBe(THREE.DoubleSide);
    frame.dispose();
  });

  it("слой навигации на полу: путь, след, траектория, цель, прицел, метки точек, костмап", () => {
    const overlay = createNavOverlay();
    const materials = meshMaterials(overlay.object);
    // Путь (ядро и свечение), след, траектория, два пина по три меша, прицел, кнопка отмены, стойки и таблички,
    // костмап — не меньше тринадцати материалов; меньше — значит, обход ничего не нашёл.
    expect(materials.length).toBeGreaterThanOrEqual(13);
    expect(materials.filter(drawsInTwoPasses)).toEqual([]);
    overlay.dispose();
  });

  it("луч указателя: курсор и кольцо", () => {
    const beam = createPointerBeam();
    const materials = meshMaterials(beam.object);
    expect(materials.length).toBeGreaterThanOrEqual(3);
    expect(materials.filter(drawsInTwoPasses)).toEqual([]);
    beam.dispose();
  });
});

describe("след робота: вариант шейдера конечный с самого начала", () => {
  /** Меш следа — единственный в слое с цветом по вершинам. */
  function trailOf(root: THREE.Object3D): THREE.Mesh {
    const meshes: THREE.Mesh[] = [];
    root.traverse((object) => {
      const mesh = object as THREE.Mesh;
      if (mesh.isMesh && (mesh.material as THREE.MeshBasicMaterial).vertexColors === true) meshes.push(mesh);
    });
    expect(meshes).toHaveLength(1);
    return meshes[0];
  }

  it("цвет вершины с альфой есть до первой точки следа — программа «с альфой» собирается заранее", () => {
    // three.js выбирает вариант программы по геометрии: USE_COLOR_ALPHA — когда у атрибута color четыре знака.
    // Без атрибута сцена заранее собрала бы программу без альфы, а настоящая собиралась бы посреди сеанса.
    const overlay = createNavOverlay();
    const trail = trailOf(overlay.object);
    expect(trail.visible).toBe(false);
    const color = trail.geometry.getAttribute("color");
    expect(color).toBeDefined();
    expect(color.itemSize).toBe(4);
    expect(TRAIL_COLOR_ITEM_SIZE).toBe(4);
    overlay.dispose();
  });

  it("с точками следа и после того, как след погас, вариант тот же", () => {
    const overlay = createNavOverlay();
    const trail = trailOf(overlay.object);

    overlay.setTrail([
      { x: 0, z: 0, freshness: 0.2 },
      { x: 0.5, z: 0, freshness: 0.6 },
      { x: 1, z: 0.2, freshness: 1 }
    ]);
    expect(trail.visible).toBe(true);
    const color = trail.geometry.getAttribute("color");
    expect(color.itemSize).toBe(4);
    // Две вершины на точку следа, альфа — свежесть точки.
    expect(color.count).toBe(6);
    expect(color.getW(0)).toBeCloseTo(0.85 * 0.2, 5);
    expect(color.getW(5)).toBeCloseTo(0.85, 5);

    overlay.setTrail([]);
    expect(trail.visible).toBe(false);
    expect(trail.geometry.getAttribute("color").itemSize).toBe(4);
    overlay.dispose();
  });
});

describe("мостик: программы всей сцены собираются один раз, при создании", () => {
  /** Исходник без комментариев: слово в пояснении не должно сходить за код. */
  const code = bridgeSource
    .replace(/\/\*[\s\S]*?\*\//g, "")
    .split("\n")
    .map((line) => line.replace(/\/\/.*$/, ""))
    .join("\n");

  it("один вызов precompileHidden — на всю сцену", () => {
    const calls = code.split("\n").filter((line) => line.includes("precompileHidden("));
    expect(calls.map((line) => line.trim())).toEqual(["void precompileHidden(renderer, scene, camera, scene);"]);
  });

  it("он стоит после всего, что сцена получает при создании, — прямо перед возвратом мостика", () => {
    const call = code.indexOf("void precompileHidden(renderer, scene, camera, scene);");
    expect(call).toBeGreaterThan(-1);
    // Позже в исходнике в сцену ничего не добавляется: объект, добавленный после вызова, остался бы без программы.
    expect(code.indexOf("scene.add(", call)).toBe(-1);
    expect(code.slice(call).replace(/\s+/g, " ")).toMatch(
      /^void precompileHidden\(renderer, scene, camera, scene\); return \{ scene, renderer, camera,/
    );
  });
});

describe("число программ шейдеров видно из шлема — в сводке client_report", () => {
  it("countShaderPrograms: длина списка программ рендерера; списка нет — ноль", () => {
    expect(countShaderPrograms({ programs: [{}, {}, {}] })).toBe(3);
    expect(countShaderPrograms({ programs: [] })).toBe(0);
    expect(countShaderPrograms({ programs: null })).toBe(0);
    expect(countShaderPrograms({})).toBe(0);
    expect(countShaderPrograms(null)).toBe(0);
    expect(countShaderPrograms(undefined)).toBe(0);
  });

  it("мостик считает программы своего рендерера и отдаёт число наружу", () => {
    expect(bridgeSource).toMatch(/function shaderPrograms\(\): number \{\s*return countShaderPrograms\(renderer\.info\);\s*\}/);
    expect(bridgeSource).toMatch(/\n {4}xrSnapshot,\n {4}shaderPrograms,\n/);
  });

  it("страница кладёт число в каждую сводку", () => {
    const ticker = /const reportTicker = setInterval\(\(\) => \{[\s\S]*?\n {2}\}, REPORT_INTERVAL_MS\);/.exec(mainSource);
    expect(ticker).not.toBeNull();
    expect(ticker![0]).toContain("programs: () => bridge.shaderPrograms()");
  });
});

describe("число программ шейдеров можно спросить из консоли браузера", () => {
  it("настоящая страница: __robBoxBridge.shaderPrograms() — для удалённых DevTools шлема", () => {
    expect(mainSource).toContain("shaderPrograms: () => bridge.shaderPrograms(),");
    expect(entrySource).toContain("shaderPrograms: () => handle.shaderPrograms(),");
  });

  it("симулятор: __robBoxSim.shaderPrograms() отдаёт то же число, что мостик", () => {
    let programs = 24;
    const handle = {
      setWalkPose: () => undefined,
      scene: new THREE.Scene(),
      uploadStats: () => {
        throw new Error("в этом тесте не нужен");
      },
      shaderPrograms: () => programs
    } as Parameters<typeof createSimDebugApi>[1];
    const api = createSimDebugApi({} as MockRobot, handle);
    expect(api.shaderPrograms()).toBe(24);
    programs = 26;
    expect(api.shaderPrograms()).toBe(26);
  });
});
