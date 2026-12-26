// Метки точек навигации на мостике (issue #5698): меши, атлас подписей, цена кадра.

import { describe, it, expect, beforeAll } from "vitest";
import * as THREE from "three";
import { MAX_WAYPOINT_MARKS } from "../src/nav/waypoints";
import {
  ATLAS_ROWS,
  ATLAS_ROW_PX,
  ATLAS_WIDTH_PX,
  MARK_FLOOR_Y,
  createWaypointMarks,
  layoutAtlas
} from "../src/scene/waypoint_marks";

// jsdom без npm-пакета canvas: getContext не реализован и шумит в stderr.
// Без 2D-контекста таблички однотонные, ширина — по числу знаков; геометрии тестам достаточно.
beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

const positionsOf = (mesh: THREE.Mesh): Float32Array =>
  (mesh.geometry as THREE.BufferGeometry).getAttribute("position").array as Float32Array;

describe("метки точек: меши", () => {
  it("пока точек нет — ничего не рисуется", () => {
    const marks = createWaypointMarks();
    const plates = marks.object.getObjectByName("nav_waypoint_plates") as THREE.Mesh;
    const stems = marks.object.getObjectByName("nav_waypoint_stems") as THREE.Mesh;
    expect(plates.visible).toBe(false);
    expect(stems.visible).toBe(false);
    expect(marks.visibleCount()).toBe(0);
    marks.dispose();
  });

  it("две точки — две таблички; стойка идёт от пола до нижнего края таблички", () => {
    const marks = createWaypointMarks();
    marks.set([
      { name: "холл", point: { x: 0, z: -4 } },
      { name: "столовая", point: { x: 9, z: 3 } }
    ]);
    const plates = marks.object.getObjectByName("nav_waypoint_plates") as THREE.Mesh;
    const stems = marks.object.getObjectByName("nav_waypoint_stems") as THREE.Mesh;
    expect(marks.visibleCount()).toBe(2);
    expect(plates.visible).toBe(true);
    expect((plates.geometry as THREE.BufferGeometry).drawRange.count).toBe(2 * 6);
    // «холл» в четырёх метрах — с кружком у основания (стойка + ромб), «столовая» в 9,5 м — только стойка.
    expect((stems.geometry as THREE.BufferGeometry).drawRange.count).toBe(3 * 6);

    const [hall] = marks.placements();
    const plate = positionsOf(plates);
    // Нижний левый и верхний правый углы первой таблички.
    expect(plate[0]).toBeCloseTo(hall.x - hall.width / 2, 6);
    expect(plate[1]).toBeCloseTo(hall.y - hall.height / 2, 6);
    expect(plate[2]).toBeCloseTo(-4, 6);
    expect(plate[6]).toBeCloseTo(hall.x + hall.width / 2, 6);
    expect(plate[7]).toBeCloseTo(hall.y + hall.height / 2, 6);

    const stem = positionsOf(stems);
    expect(stem[1]).toBeCloseTo(MARK_FLOOR_Y, 6);
    expect(stem[7]).toBeCloseTo(hall.y - hall.height / 2, 6);
    expect((stem[0] + stem[3]) / 2).toBeCloseTo(0, 6);
    expect(stem[2]).toBeCloseTo(-4, 6);
    marks.dispose();
  });

  it("дальние таблички не закрывают середину камеры в коридоре", () => {
    const marks = createWaypointMarks();
    marks.set([4, 10, 13, 16, 20, 32].map(d => ({ name: "аудитория " + d, point: { x: 0, z: -d } })));
    const shown = marks.placements().filter(p => p.visible);
    expect(shown[0].distance).toBe(4);
    expect(shown.length).toBeGreaterThan(1);
    expect(shown.every(p => p.elevation <= -3 * Math.PI / 180)).toBe(true);
    marks.dispose();
  });

  it("место за крылом ТАРС 2 — без таблички: крылья для текста (#5866)", () => {
    const marks = createWaypointMarks();
    marks.set([
      // 45° вправо, 11 м — за правым крылом (его сектор 34°…88°).
      { name: "аудитория 207", point: { x: 8, z: -8 } },
      { name: "холл", point: { x: 0, z: -4 } }
    ]);
    const [behindWing, hall] = marks.placements();
    expect(behindWing.visible).toBe(false);
    expect(hall.visible).toBe(true);
    expect(marks.visibleCount()).toBe(1);
    marks.dispose();
  });

  it("пустой список убирает метки", () => {
    const marks = createWaypointMarks();
    marks.set([{ name: "холл", point: { x: 0, z: -4 } }]);
    marks.set([]);
    expect(marks.visibleCount()).toBe(0);
    expect((marks.object.getObjectByName("nav_waypoint_plates") as THREE.Mesh).visible).toBe(false);
    expect((marks.object.getObjectByName("nav_waypoint_stems") as THREE.Mesh).visible).toBe(false);
    marks.dispose();
  });

  it("сколько бы ни было точек — два меша, и лишние сверх предела не рисуются", () => {
    const marks = createWaypointMarks();
    const many = Array.from({ length: MAX_WAYPOINT_MARKS + 20 }, (_, index) => {
      const angle = (index / (MAX_WAYPOINT_MARKS + 20)) * 2 * Math.PI;
      return { name: `т${index}`, point: { x: 12 * Math.sin(angle), z: -12 * Math.cos(angle) } };
    });
    marks.set(many);
    let drawables = 0;
    marks.object.traverse((child) => {
      if ((child as THREE.Mesh).isMesh) drawables += 1;
    });
    expect(drawables).toBe(2);
    expect(marks.placements()).toHaveLength(MAX_WAYPOINT_MARKS);
    expect(marks.visibleCount()).toBeLessThanOrEqual(MAX_WAYPOINT_MARKS);
    expect(marks.visibleCount()).toBeGreaterThan(MAX_WAYPOINT_MARKS / 2);
    marks.dispose();
  });

  it("метки рисуются как слои навигации: без проверки и записи глубины, над полом, под пультами", () => {
    const marks = createWaypointMarks();
    for (const name of ["nav_waypoint_plates", "nav_waypoint_stems"]) {
      const mesh = marks.object.getObjectByName(name) as THREE.Mesh;
      const material = mesh.material as THREE.MeshBasicMaterial;
      expect(material.depthTest, name).toBe(false);
      expect(material.depthWrite, name).toBe(false);
      expect(material.fog, name).toBe(false);
      expect(mesh.renderOrder, name).toBeGreaterThan(10); // лидар — 10
      expect(mesh.renderOrder, name).toBeLessThan(12); // кнопка отмены — 12, пульты — 15
      expect(mesh.frustumCulled, name).toBe(false);
    }
    marks.dispose();
  });
});

describe("метки точек: атлас подписей", () => {
  const monoWidth = (name: string): number => name.length * 16;

  it("холст одного размера на всё время: текстура не пересоздаётся посреди кадра", () => {
    expect(ATLAS_WIDTH_PX * ATLAS_ROWS * ATLAS_ROW_PX * 4).toBeLessThanOrEqual(3_000_000);
  });

  it("подписи идут строками слева направо и не пересекаются", () => {
    const names = Array.from({ length: 30 }, (_, index) => `аудитория ${200 + index}`);
    const cells = layoutAtlas(names, monoWidth);
    expect(cells.every((cell) => cell !== null)).toBe(true);
    for (let i = 0; i < cells.length; i += 1) {
      const a = cells[i]!;
      expect(a.u0).toBeGreaterThanOrEqual(0);
      expect(a.u1).toBeLessThanOrEqual(1);
      expect(a.v0).toBeGreaterThanOrEqual(0);
      expect(a.v1).toBeLessThanOrEqual(1);
      expect(a.v1 - a.v0).toBeCloseTo(1 / ATLAS_ROWS, 9);
      for (let j = i + 1; j < cells.length; j += 1) {
        const b = cells[j]!;
        const apart = a.u1 <= b.u0 + 1e-9 || b.u1 <= a.u0 + 1e-9 || a.v1 <= b.v0 + 1e-9 || b.v1 <= a.v0 + 1e-9;
        expect(apart, `${i}×${j}`).toBe(true);
      }
    }
  });

  it("ширина таблички — по длине имени", () => {
    const [short, long] = layoutAtlas(["зал", "аудитория 101"], monoWidth);
    expect(long!.aspect).toBeGreaterThan(short!.aspect);
    expect(short!.aspect).toBeCloseTo((3 * 16 + 24) / ATLAS_ROW_PX, 6);
  });

  it("64 имени вроде «аудитория 101» помещаются; чему строки не хватило — без таблички, а не поверх чужой", () => {
    const usual = layoutAtlas(Array.from({ length: MAX_WAYPOINT_MARKS }, (_, index) => `аудитория ${100 + index}`), monoWidth);
    expect(usual.filter((cell) => cell === null)).toHaveLength(0);
    const huge = layoutAtlas(Array.from({ length: MAX_WAYPOINT_MARKS }, () => "о".repeat(48)), monoWidth);
    expect(huge.filter((cell) => cell !== null)).toHaveLength(ATLAS_ROWS);
    expect(huge[ATLAS_ROWS]).toBeNull();
  });
});

describe("метки точек: атлас подписей для плана этажа (issue #5766)", () => {
  it("отдаёт место каждого имени в атласе — то же, что у таблички на полу", () => {
    const marks = createWaypointMarks();
    marks.set([
      { name: "холл", point: { x: 0, z: -4 } },
      { name: "столовая", point: { x: 9, z: 3 } }
    ]);
    const { cells } = marks.atlas();
    expect([...cells.keys()]).toEqual(["холл", "столовая"]);
    const [hall, canteen] = layoutAtlas(["холл", "столовая"], (name) => name.length * 26 * 0.6);
    const hallCell = cells.get("холл")!;
    // Первая подпись — с левого края верхней строки атласа.
    expect(hallCell.u0).toBe(0);
    expect(hallCell.v1).toBe(1);
    expect(hallCell.v0).toBeCloseTo(1 - 1 / ATLAS_ROWS, 9);
    expect(hallCell.aspect).toBeCloseTo((hallCell.u1 - hallCell.u0) * ATLAS_WIDTH_PX / ATLAS_ROW_PX, 9);
    // Вторая стоит вплотную за первой.
    expect(cells.get("столовая")!.u0).toBeCloseTo(hallCell.u1, 9);
    expect(hall).not.toBeNull();
    expect(canteen).not.toBeNull();
    marks.dispose();
  });

  it("без холста текстуры атласа нет — места имён всё равно известны", () => {
    const marks = createWaypointMarks();
    marks.set([{ name: "холл", point: { x: 0, z: -4 } }]);
    expect(marks.atlas().texture).toBeNull();
    expect(marks.atlas().cells.size).toBe(1);
    marks.dispose();
  });

  it("набор имён не изменился — таблица мест та же самая; изменился — новая", () => {
    const marks = createWaypointMarks();
    marks.set([{ name: "холл", point: { x: 0, z: -4 } }]);
    const first = marks.atlas().cells;
    // Робот поехал: точки те же, места в сцене другие.
    marks.set([{ name: "холл", point: { x: 1, z: -3 } }]);
    expect(marks.atlas().cells).toBe(first);
    marks.set([
      { name: "холл", point: { x: 1, z: -3 } },
      { name: "вход", point: { x: 4, z: 0 } }
    ]);
    expect(marks.atlas().cells).not.toBe(first);
    expect(marks.atlas().cells.size).toBe(2);
    // Точек не стало — таблица пустая.
    marks.set([]);
    expect(marks.atlas().cells.size).toBe(0);
    marks.dispose();
  });

  it("имена мебели — свои места после имён точек; одинаковые — одно место, и на пол они не ложатся (issue #5473)", () => {
    const marks = createWaypointMarks();
    marks.set([{ name: "стул", point: { x: 0, z: -4 } }]);
    const before = marks.atlas();
    marks.setPlanNames(["стул", "диван Барсик", "стул"]);
    const { cells, planCells } = marks.atlas();
    expect([...cells.keys()]).toEqual(["стул"]);
    expect([...planCells.keys()]).toEqual(["стул", "диван Барсик"]);
    expect(cells.get("стул")).toEqual(before.cells.get("стул"));
    expect(planCells.get("стул")!.u0).toBeCloseTo(cells.get("стул")!.u1, 9);
    expect(marks.visibleCount()).toBe(1);
    // Мебель та же — таблицы те же: план не перерисовывается.
    marks.setPlanNames(["стул", "диван Барсик"]);
    expect(marks.atlas().planCells).toBe(planCells);
    marks.dispose();
  });

  it("подпись, которой не хватило места в атласе, в таблицу не попадает", () => {
    const marks = createWaypointMarks();
    const many = Array.from({ length: MAX_WAYPOINT_MARKS }, (_, index) => ({
      name: `очень длинное название кабинета номер ${index}`,
      point: { x: index, z: -4 }
    }));
    marks.set(many);
    const { cells } = marks.atlas();
    expect(cells.size).toBeGreaterThan(0);
    expect(cells.size).toBeLessThan(MAX_WAYPOINT_MARKS);
    marks.dispose();
  });
});
