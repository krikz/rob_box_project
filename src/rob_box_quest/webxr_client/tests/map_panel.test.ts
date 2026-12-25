// Панель «КАРТА» мостика (issue #5766): меши, слои, цели луча, цена кадра.

import { beforeAll, describe, expect, it } from "vitest";
import * as THREE from "three";
import { MAP_BUTTON_LABELS, type MapButtonId } from "../src/nav/map_panel_layout";
import { mapToPanel, type MapRect, type PanelSize } from "../src/nav/map_panel_view";
import type { MapWall } from "../src/nav/map_items";
import { RING_SEGMENTS } from "../src/scene/map_furniture";
import {
  MAP_AREA_TARGET_ID,
  SEEN_TAG_OPACITY,
  createMapPanel,
  mapButtonTargetId,
  parseMapTargetId,
  type LabelCell,
  type MapPanelHandle,
  type MapPanelPlan
} from "../src/scene/map_panel";

// jsdom без npm-пакета canvas: getContext не реализован и шумит в stderr.
// Без 2D-контекста полосы подсказки и кнопок однотонные; геометрии и целей луча тестам достаточно.
beforeAll(() => {
  HTMLCanvasElement.prototype.getContext = (() => null) as unknown as HTMLCanvasElement["getContext"];
});

// Экран-стена мостика: 4,8 × 2,7 м, смотрят с 3,9 м.
const WALL = { width: 4.8, height: 2.7 };
const DISTANCE_M = 3.9;
// Этаж стенда: 61 × 16 м.
const FLOOR: MapRect = { minX: -3.2, minY: -8.1, maxX: 57.85, maxY: 8.05 };
const HALL = { name: "холл", x: 0, y: 0, yaw: 0 };
const ROOM_101 = { name: "аудитория 101", x: 5.6, y: 2.1, yaw: Math.PI / 2 };
const CANTEEN = { name: "столовая", x: 6.0, y: -2.2, yaw: -Math.PI / 2 };
const ROBOT = { x: 5.6, y: 2.15, yaw: 1.5 };

const EMPTY_PLAN: MapPanelPlan = { robot: null, path: [], waypoints: [], goal: null, nav: null };

function mesh(panel: MapPanelHandle, name: string): THREE.Mesh {
  const found = panel.object.getObjectByName(name) as THREE.Mesh | undefined;
  if (!found) throw new Error(`у панели нет меша ${name}`);
  return found;
}

function basic(object: THREE.Mesh): THREE.MeshBasicMaterial {
  return object.material as THREE.MeshBasicMaterial;
}

function positions(object: THREE.Mesh): Float32Array {
  return object.geometry.getAttribute("position").array as Float32Array;
}

function quads(object: THREE.Mesh): number {
  return object.geometry.drawRange.count / 6;
}

/** Область карты панели и точка карты на ней. */
function areaOf(panel: MapPanelHandle): PanelSize {
  return { width: panel.layout.map.width, height: panel.layout.map.height };
}

function onPanel(panel: MapPanelHandle, point: { x: number; y: number }): { u: number; v: number } {
  const view = panel.controller.snapshot().view;
  if (!view) throw new Error("у панели нет вида: карта не задана");
  return mapToPanel(view, areaOf(panel), point);
}

/** Точка области карты (м от её центра) → мир: как её отдал бы луч указателя. */
function world(panel: MapPanelHandle, at: { u: number; v: number }): THREE.Vector3 {
  panel.object.updateWorldMatrix(true, true);
  return mesh(panel, MAP_AREA_TARGET_ID).localToWorld(new THREE.Vector3(at.u, at.v, 0));
}

/** Курок нажат и отпущен в точке карты. */
function clickMap(panel: MapPanelHandle, point: { x: number; y: number }): void {
  const at = world(panel, onPanel(panel, point));
  panel.pointer(at, false);
  panel.pointer(at, true);
  panel.pointer(at, false);
}

function make(): MapPanelHandle {
  const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
  panel.setMap(new THREE.Texture(), FLOOR);
  return panel;
}

describe("панель «КАРТА»: цели луча", () => {
  it("область карты и семь кнопок — у каждой своя цель и свой меш", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    const targets = panel.targets();
    const ids = targets.map((target) => target.id);
    expect(ids).toEqual([
      MAP_AREA_TARGET_ID,
      ...panel.layout.buttons.map((button) => mapButtonTargetId(button.id))
    ]);
    expect(new Set(ids).size).toBe(8);
    expect(new Set(targets.map((target) => target.object)).size).toBe(8);
    for (const target of targets) {
      // Цель — потомок панели: скрытая панель луч не ловит (PointerSystem проверяет видимость предков).
      let node: THREE.Object3D | null = target.object;
      while (node && node !== panel.object) node = node.parent;
      expect(node).toBe(panel.object);
      expect(target.object.name).toBe(target.id);
    }
    panel.dispose();
  });

  it("цели не рисуются, но луч их ловит: материал скрыт, меш виден", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    for (const target of panel.targets()) {
      const object = target.object as THREE.Mesh;
      expect(object.visible).toBe(true);
      expect(basic(object).visible).toBe(false);
    }
    // Луч three.js попадает в цель области карты.
    panel.object.updateWorldMatrix(true, true);
    const ray = new THREE.Raycaster(new THREE.Vector3(0.3, 0.2, 3.9), new THREE.Vector3(0, 0, -1));
    const hits = ray.intersectObject(mesh(panel, MAP_AREA_TARGET_ID), false);
    expect(hits).toHaveLength(1);
    panel.dispose();
  });

  it("цель кнопки стоит там, где кнопку кладёт раскладка, и того же размера", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    for (const button of panel.layout.buttons) {
      const object = mesh(panel, mapButtonTargetId(button.id));
      expect(object.position.x).toBeCloseTo(button.rect.x, 9);
      expect(object.position.y).toBeCloseTo(button.rect.y, 9);
      const size = (object.geometry as THREE.PlaneGeometry).parameters;
      expect(size.width).toBeCloseTo(button.rect.width, 9);
      expect(size.height).toBeCloseTo(button.rect.height, 9);
    }
    const area = mesh(panel, MAP_AREA_TARGET_ID);
    expect(area.position.x).toBeCloseTo(panel.layout.map.x, 9);
    expect(area.position.y).toBeCloseTo(panel.layout.map.y, 9);
    panel.dispose();
  });

  it("id цели разбирается обратно; чужие id — не наши", () => {
    for (const id of Object.keys(MAP_BUTTON_LABELS) as MapButtonId[]) {
      expect(parseMapTargetId(mapButtonTargetId(id))).toBe(id);
    }
    expect(parseMapTargetId(MAP_AREA_TARGET_ID)).toBe("area");
    expect(parseMapTargetId("map:nope")).toBeNull();
    expect(parseMapTargetId("map:")).toBeNull();
    expect(parseMapTargetId("nav:cancel")).toBeNull();
    expect(parseMapTargetId("xmap:go")).toBeNull();
    // Имена из прототипа объекта кнопками не считаются.
    expect(parseMapTargetId("map:toString")).toBe("toString" in MAP_BUTTON_LABELS ? "toString" : null);
  });
});

describe("панель «КАРТА»: слои и глубина", () => {
  const ORDER = [
    "map_panel_backing",
    "map_panel_map",
    "map_panel_walls",
    "map_panel_furniture",
    "map_panel_path",
    "map_panel_markers",
    "map_panel_labels",
    "map_panel_goal",
    "map_panel_candidate_ring",
    "map_panel_candidate",
    "map_panel_robot",
    // Видимая метка потолка — поверх стрелки робота (#5888): робот стоит под ней.
    "map_panel_ceiling_tags_seen"
  ];

  it("слои идут снизу вверх по renderOrder, все — между слоями пола (12) и пультами (15)", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    const orders = ORDER.map((name) => mesh(panel, name).renderOrder);
    for (let i = 1; i < orders.length; i += 1) expect(orders[i]).toBeGreaterThan(orders[i - 1]);
    panel.object.traverse((object) => {
      if (!(object as THREE.Mesh).isMesh) return;
      expect(object.renderOrder).toBeGreaterThanOrEqual(13);
      expect(object.renderOrder).toBeLessThan(14);
    });
    // Подсказка и кнопки — над подложкой.
    expect(mesh(panel, "map_panel_hint").renderOrder).toBeGreaterThan(mesh(panel, "map_panel_backing").renderOrder);
    expect(mesh(panel, "map_panel_bar").renderOrder).toBeGreaterThan(mesh(panel, "map_panel_backing").renderOrder);
    panel.dispose();
  });

  it("глубину панель проверяет, но не пишет: вставка камеры перед ней её закрывает, свои слои друг друга — нет", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    panel.object.traverse((object) => {
      const item = object as THREE.Mesh;
      if (!item.isMesh || !basic(item).visible) return;
      expect(basic(item).depthTest).toBe(true);
      expect(basic(item).depthWrite).toBe(false);
      expect(basic(item).transparent).toBe(true);
    });
    panel.dispose();
  });

  it("подложка закрывает то, что за панелью: размер — во всю панель, почти непрозрачная", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    const backing = mesh(panel, "map_panel_backing");
    const size = (backing.geometry as THREE.PlaneGeometry).parameters;
    expect(size.width).toBe(WALL.width);
    expect(size.height).toBe(WALL.height);
    expect(basic(backing).opacity).toBeGreaterThan(0.9);
    panel.dispose();
  });
});

describe("панель «КАРТА»: карта", () => {
  it("до первой карты меш карты скрыт, но материал уже с текстурой — шейдер посреди сеанса не пересобирается", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    const map = mesh(panel, "map_panel_map");
    expect(map.visible).toBe(false);
    expect(basic(map).map).not.toBeNull();
    const versionBefore = basic(map).version;

    const texture = new THREE.Texture();
    panel.setMap(texture, FLOOR);
    expect(map.visible).toBe(true);
    expect(basic(map).map).toBe(texture);
    // needsUpdate у материала не поднимался: программа та же.
    expect(basic(map).version).toBe(versionBefore);
    panel.dispose();
  });

  it("весь этаж: карта лежит на своей области целиком и по центру, вся текстура", () => {
    const panel = make();
    const area = areaOf(panel);
    const corners = positions(mesh(panel, "map_panel_map"));
    const us = [corners[0], corners[3], corners[6], corners[9]];
    const vs = [corners[1], corners[4], corners[7], corners[10]];
    expect(Math.min(...us)).toBeGreaterThanOrEqual(-area.width / 2);
    expect(Math.max(...us)).toBeLessThanOrEqual(area.width / 2);
    expect(Math.min(...vs)).toBeGreaterThanOrEqual(-area.height / 2);
    expect(Math.max(...vs)).toBeLessThanOrEqual(area.height / 2);
    // По ширине карта стоит симметрично.
    expect(Math.min(...us) + Math.max(...us)).toBeCloseTo(0, 6);
    // Карта 61 × 16 м: на панели она втрое-вчетверо шире, чем выше.
    const ratio = (Math.max(...us) - Math.min(...us)) / (Math.max(...vs) - Math.min(...vs));
    expect(ratio).toBeCloseTo((FLOOR.maxX - FLOOR.minX) / (FLOOR.maxY - FLOOR.minY), 6);
    const uv = mesh(panel, "map_panel_map").geometry.getAttribute("uv").array as Float32Array;
    [0, 0, 1, 0, 1, 1, 0, 1].forEach((expected, index) => expect(uv[index]).toBeCloseTo(expected, 9));
    expect(quads(mesh(panel, "map_panel_map"))).toBe(1);
    panel.dispose();
  });

  it("карты не стало — меш скрыт, материал вернулся к заглушке, вид сброшен", () => {
    const panel = make();
    const map = mesh(panel, "map_panel_map");
    const texture = basic(map).map;
    panel.setMap(null, null);
    expect(map.visible).toBe(false);
    expect(basic(map).map).not.toBe(texture);
    expect(basic(map).map).not.toBeNull();
    expect(panel.controller.snapshot().view).toBeNull();
    // Текстура без границ карты — тоже «карты нет».
    panel.setMap(new THREE.Texture(), null);
    expect(map.visible).toBe(false);
    panel.setMap(null, FLOOR);
    expect(map.visible).toBe(false);
    panel.dispose();
  });

  it("занятый угол (вставка камеры): длинный этаж встаёт под ним, комната — слева от него", () => {
    const CORNER = { width: 1.5, height: 0.9 };
    const edges = (panel: MapPanelHandle): { top: number; right: number } => {
      const corners = positions(mesh(panel, "map_panel_map"));
      return {
        top: Math.max(corners[1], corners[4], corners[7], corners[10]),
        right: Math.max(corners[0], corners[3], corners[6], corners[9])
      };
    };
    const plain = make();
    const withInset = createMapPanel({ size: WALL, distanceM: DISTANCE_M, clearCorner: CORNER });
    withInset.setMap(new THREE.Texture(), FLOOR);
    const area = areaOf(withInset);
    expect(edges(withInset).top).toBeLessThanOrEqual(area.height / 2 - CORNER.height + 1e-6);
    expect(edges(withInset).top).toBeLessThan(edges(plain).top);
    // Этаж по ширине стоит как без вставки.
    expect(edges(withInset).right).toBeCloseTo(edges(plain).right, 6);

    // Комната 6,4 × 4,1 м под вставку не встаёт — встаёт слева от неё, по высоте по центру.
    const room: MapRect = { minX: -1, minY: -2, maxX: 5.4, maxY: 2.1 };
    const roomPanel = createMapPanel({ size: WALL, distanceM: DISTANCE_M, clearCorner: CORNER });
    roomPanel.setMap(new THREE.Texture(), room);
    expect(edges(roomPanel).right).toBeLessThanOrEqual(area.width / 2 - CORNER.width + 1e-6);
    expect(edges(roomPanel).top).toBeGreaterThan(area.height / 2 - CORNER.height);
    plain.dispose();
    withInset.dispose();
    roomPanel.dispose();
  });
});

describe("панель «КАРТА»: робот, цель, точки, путь", () => {
  it("робот и цель стоят там, где они на карте, и повёрнуты по своему курсу", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, goal: { x: 20, y: -1, yaw: -0.7 } });
    const robot = mesh(panel, "map_panel_robot");
    const goal = mesh(panel, "map_panel_goal");
    expect(robot.visible).toBe(true);
    expect(robot.position.x).toBeCloseTo(onPanel(panel, ROBOT).u, 9);
    expect(robot.position.y).toBeCloseTo(onPanel(panel, ROBOT).v, 9);
    // Север вверху: курс в map — поворот вокруг нормали панели.
    expect(robot.rotation.z).toBeCloseTo(1.5, 9);
    expect(goal.visible).toBe(true);
    expect(goal.position.x).toBeCloseTo(onPanel(panel, { x: 20, y: -1 }).u, 9);
    expect(goal.rotation.z).toBeCloseTo(-0.7, 9);
    // Позы и цели нет — стрелок нет.
    panel.setPlan(EMPTY_PLAN);
    expect(robot.visible).toBe(false);
    expect(goal.visible).toBe(false);
    panel.dispose();
  });

  it("робот за краем вида не рисуется поверх кнопок", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT });
    panel.press("robot");
    // Вид у робота: дальний конец этажа на панель не попадает.
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, goal: { x: 55, y: 0, yaw: 0 } });
    expect(mesh(panel, "map_panel_robot").visible).toBe(true);
    expect(mesh(panel, "map_panel_goal").visible).toBe(false);
    panel.dispose();
  });

  it("точки — метки по одной на точку; подписи — только когда есть атлас и место имени в нём", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, waypoints: [HALL, ROOM_101, CANTEEN] });
    const markers = mesh(panel, "map_panel_markers");
    const labels = mesh(panel, "map_panel_labels");
    expect(markers.visible).toBe(true);
    expect(quads(markers)).toBe(3);
    expect(labels.visible).toBe(false);
    expect(panel.visibleLabels()).toBe(0);
    // Первая метка — ромб вокруг точки «холл».
    const diamond = positions(markers);
    const hall = onPanel(panel, HALL);
    expect((diamond[0] + diamond[6]) / 2).toBeCloseTo(hall.u, 6);
    expect((diamond[1] + diamond[7]) / 2).toBeCloseTo(hall.v, 6);
    expect(diamond[4]).toBeLessThan(hall.v);
    expect(diamond[10]).toBeGreaterThan(hall.v);

    const cell = (row: number): LabelCell => ({ u0: 0, u1: 0.25, v0: 1 - (row + 1) / 8, v1: 1 - row / 8, aspect: 4 });
    const atlas = new THREE.Texture();
    panel.setLabelAtlas(atlas, new Map([[HALL.name, cell(0)], [CANTEEN.name, cell(1)]]));
    expect(labels.visible).toBe(true);
    // У «аудитории 101» места в атласе нет: метка есть, подписи нет.
    expect(panel.visibleLabels()).toBe(2);
    expect(basic(labels).map).toBe(atlas);
    const uv = labels.geometry.getAttribute("uv").array as Float32Array;
    expect([...uv.slice(0, 8)]).toEqual([0, 0.875, 0.25, 0.875, 0.25, 1, 0, 1]);
    // Подпись — прямоугольник с пропорцией ячейки атласа.
    const plate = positions(labels);
    // Вершины лежат в Float32Array: пропорция сходится до пятого знака.
    expect((plate[3] - plate[0]) / (plate[7] - plate[1])).toBeCloseTo(4, 4);

    // Атласа не стало — подписей нет, метки остались.
    panel.setLabelAtlas(null, new Map());
    expect(labels.visible).toBe(false);
    expect(quads(markers)).toBe(3);
    panel.dispose();
  });

  it("точка под лучом и выбранная точка — крупнее остальных", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, waypoints: [HALL, CANTEEN] });
    const width = (index: number): number => {
      const diamond = positions(mesh(panel, "map_panel_markers"));
      return diamond[index * 12 + 6] - diamond[index * 12];
    };
    const plain = width(1);
    panel.pointer(world(panel, onPanel(panel, CANTEEN)), false);
    expect(width(1)).toBeGreaterThan(plain * 1.5);
    expect(width(0)).toBeCloseTo(plain, 9);
    // Луч ушёл — метка прежняя; выбрана — снова крупная.
    panel.pointer(null, false);
    expect(width(1)).toBeCloseTo(plain, 9);
    clickMap(panel, CANTEEN);
    panel.pointer(null, false);
    expect(width(1)).toBeGreaterThan(plain * 1.5);
    panel.dispose();
  });

  it("путь — по четырёхугольнику на отрезок; за краем области карты он обрезан", () => {
    const panel = make();
    const inside = [
      { x: 0, y: 0 },
      { x: 5, y: 0 },
      { x: 5, y: 3 },
      { x: 9, y: 3 }
    ];
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, path: inside });
    const path = mesh(panel, "map_panel_path");
    expect(path.visible).toBe(true);
    expect(panel.visiblePathPieces()).toBe(3);
    expect(quads(path)).toBe(3);
    // Первый отрезок идёт на восток: лента лежит вдоль него, шириной в несколько миллиметров на метр расстояния.
    const strip = positions(path);
    const from = onPanel(panel, inside[0]);
    const to = onPanel(panel, inside[1]);
    expect((strip[0] + strip[3]) / 2).toBeCloseTo(from.u, 6);
    expect((strip[1] + strip[4]) / 2).toBeCloseTo(from.v, 6);
    expect((strip[6] + strip[9]) / 2).toBeCloseTo(to.u, 6);
    const widthM = Math.abs(strip[1] - strip[4]);
    expect(widthM).toBeGreaterThan(0.01);
    expect(widthM).toBeLessThan(0.05);

    // Крупный план у робота: путь через весь этаж виден только куском, и ни одна вершина не выходит за край.
    panel.press("robot");
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, path: [{ x: -3, y: 2 }, { x: 5.6, y: 2 }, { x: 57, y: 2 }, { x: 57, y: 7 }] });
    expect(panel.visiblePathPieces()).toBe(2);
    const area = areaOf(panel);
    const clipped = positions(path);
    for (let vertex = 0; vertex < panel.visiblePathPieces() * 4; vertex += 1) {
      // Полуширина ленты может выступать за край поперёк хода, вдоль хода отрезок обрезан точно.
      expect(Math.abs(clipped[vertex * 3])).toBeLessThanOrEqual(area.width / 2 + 1e-6);
    }
    // Точка без длины и путь из одной точки ленты не дают.
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, path: [{ x: 5, y: 2 }, { x: 5, y: 2 }] });
    expect(panel.visiblePathPieces()).toBe(0);
    expect(path.visible).toBe(false);
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, path: [{ x: 5, y: 2 }] });
    expect(path.visible).toBe(false);
    panel.dispose();
  });
});

describe("панель «КАРТА»: мебель и стены карты (issue #5473)", () => {
  const COUCH = { name: "диван Барсик", x: 6, y: 4, width: 2, stale: false };
  const CHAIR = { name: "стул", x: 20, y: 0, width: 0, stale: true };
  const cell: LabelCell = { u0: 0, u1: 0.25, v0: 0.875, v1: 1, aspect: 4 };

  it("предмет — кольцо своей ширины, пропавший с места — прерывистое, мелкий виден", () => {
    const panel = make();
    const rings = mesh(panel, "map_panel_furniture");
    panel.setPlan({ ...EMPTY_PLAN, mapItems: { items: [COUCH], walls: [] } });
    expect(rings.visible).toBe(true);
    expect(quads(rings)).toBe(RING_SEGMENTS);
    const us = Array.from({ length: RING_SEGMENTS * 4 }, (_, vertex) => positions(rings)[vertex * 3]);
    const metres = areaOf(panel).width / panel.controller.snapshot().view!.span;
    // Линия кольца — три dmm.
    expect(Math.max(...us) - Math.min(...us)).toBeCloseTo(COUCH.width * metres + 3 * (DISTANCE_M / 1000), 2);
    expect((Math.max(...us) + Math.min(...us)) / 2).toBeCloseTo(onPanel(panel, COUCH).u, 6);

    panel.setPlan({ ...EMPTY_PLAN, mapItems: { items: [CHAIR], walls: [] } });
    expect(quads(rings)).toBe(RING_SEGMENTS / 2);
    // Ширина неизвестна — кольцо в семь dmm: две первые вершины — два края линии на его восточной точке.
    const east = (positions(rings)[0] + positions(rings)[3]) / 2;
    expect(east - onPanel(panel, CHAIR).u).toBeCloseTo(7 * (DISTANCE_M / 1000), 4);
    panel.dispose();
  });

  it("стены — линиями, обрезаны краем плана; слой замолчал или карты нет — пусто", () => {
    const panel = make();
    const walls = mesh(panel, "map_panel_walls");
    const mapItems = { items: [COUCH], walls: [[-3, 2, 57, 2], [50, -8, 57, -8]] as MapWall[] };
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, mapItems });
    expect(quads(walls)).toBe(2);
    // Крупный план у робота: первая стена — куском, вторая — за краем.
    panel.press("robot");
    expect(quads(walls)).toBe(1);
    const half = areaOf(panel).width / 2;
    for (let vertex = 0; vertex < 4; vertex += 1) {
      expect(Math.abs(positions(walls)[vertex * 3])).toBeLessThanOrEqual(half + 1e-6);
    }
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, mapItems: null });
    expect(walls.visible).toBe(false);
    panel.setPlan({ ...EMPTY_PLAN, mapItems });
    panel.setMap(null, null);
    expect(walls.visible).toBe(false);
    expect(mesh(panel, "map_panel_furniture").visible).toBe(false);
    panel.dispose();
  });

  it("подпись предмета — за его кольцом; тесно — уступает подписи точки", () => {
    const panel = make();
    panel.setLabelAtlas(new THREE.Texture(), new Map([[HALL.name, cell]]), new Map([[COUCH.name, cell]]));
    panel.setPlan({ ...EMPTY_PLAN, mapItems: { items: [COUCH], walls: [] } });
    expect(panel.visibleLabels()).toBe(1);
    const plate = positions(mesh(panel, "map_panel_labels"));
    const ringTop = Math.max(...Array.from({ length: RING_SEGMENTS * 4 }, (_, vertex) => positions(mesh(panel, "map_panel_furniture"))[vertex * 3 + 1]));
    expect(plate[1]).toBeGreaterThan(ringTop);

    // Предмет на точке: одна подпись — над ним, вторая — под, третьей места нет.
    const crowd = [COUCH, COUCH].map((item) => ({ ...item, x: HALL.x, y: HALL.y, width: 0 }));
    panel.setPlan({ ...EMPTY_PLAN, waypoints: [HALL], mapItems: { items: crowd, walls: [] } });
    expect(panel.visibleLabels()).toBe(2);
    panel.dispose();
  });

  it("поза робота вершин мебели не трогает: они правятся с видом и с новой мебелью, и на GPU уходят только нужные", () => {
    const panel = make();
    const mapItems = { items: [COUCH], walls: [] };
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, mapItems });
    const vertices = mesh(panel, "map_panel_furniture").geometry.getAttribute("position") as THREE.BufferAttribute;
    const uploads = () => vertices.version;
    const before = uploads();
    panel.setPlan({ ...EMPTY_PLAN, robot: { ...ROBOT, x: ROBOT.x + 1 }, mapItems });
    expect(uploads()).toBe(before);
    panel.press("robot");
    expect(uploads()).toBe(before + 1);
    expect(vertices.updateRanges).toEqual([{ start: 0, count: quads(mesh(panel, "map_panel_furniture")) * 12 }]);
    panel.dispose();
  });
});

describe("панель «КАРТА»: луч и кнопки", () => {
  it("курок по сохранённой точке ставит булавку на неё; «ЕХАТЬ» отдаёт цель с курсом точки", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, waypoints: [HALL, CANTEEN] });
    expect(panel.press("go")).toBeNull();
    clickMap(panel, CANTEEN);
    const candidate = mesh(panel, "map_panel_candidate");
    const ring = mesh(panel, "map_panel_candidate_ring");
    expect(candidate.visible).toBe(true);
    expect(ring.visible).toBe(true);
    expect(candidate.position.x).toBeCloseTo(onPanel(panel, CANTEEN).u, 9);
    expect(candidate.rotation.z).toBeCloseTo(CANTEEN.yaw, 9);
    // Кольцо булавки не вращается.
    expect(ring.rotation.z).toBe(0);
    expect(panel.press("go")).toEqual({ kind: "go", goal: { x: 6.0, y: -2.2, yaw: -Math.PI / 2, name: "столовая" } });
    // Цель ушла — булавки нет.
    expect(candidate.visible).toBe(false);
    expect(ring.visible).toBe(false);
    panel.dispose();
  });

  it("панель стоит в сцене где угодно: точка луча в мире переводится в точку карты", () => {
    const panel = make();
    panel.object.position.set(1.5, 2, -3);
    panel.object.rotation.y = 0.6;
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT });
    clickMap(panel, { x: 30, y: 1 });
    const pin = panel.controller.snapshot().candidate;
    expect(pin).not.toBeNull();
    expect(pin!.x).toBeCloseTo(30, 6);
    expect(pin!.y).toBeCloseTo(1, 6);
    expect(pin!.name).toBeNull();
    panel.dispose();
  });

  it("луч не на карте (null) булавку не ставит и протяжку не начинает", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT });
    panel.pointer(null, true);
    panel.pointer(null, false);
    expect(panel.controller.snapshot().candidate).toBeNull();
    expect(mesh(panel, "map_panel_candidate").visible).toBe(false);
    panel.dispose();
  });

  it("протяжка двигает карту: под лучом едет другой кусок текстуры", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT });
    panel.press("robot");
    const uvOf = (): number[] => [...(mesh(panel, "map_panel_map").geometry.getAttribute("uv").array as Float32Array)];
    const before = uvOf();
    const start = world(panel, { u: 0.2, v: 0 });
    const end = world(panel, { u: -0.6, v: 0 });
    panel.pointer(start, false);
    panel.pointer(start, true);
    panel.pointer(end, true);
    const during = uvOf();
    // Луч увёл карту влево: на панели теперь то, что восточнее.
    expect(during[0]).toBeGreaterThan(before[0]);
    expect(during[2]).toBeGreaterThan(before[2]);
    panel.pointer(end, false);
    // Протяжка — не щелчок: булавки нет.
    expect(panel.controller.snapshot().candidate).toBeNull();
    panel.dispose();
  });

  it("кнопки масштаба меняют вид, «КАМЕРА» и «ОТМЕНА» отдают команды сцене", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, goal: { x: 20, y: 0, yaw: 0 }, nav: { text: "ЕДЕТ 14.4 м", live: true } });
    const span = (): number => panel.controller.snapshot().view!.span;
    const whole = span();
    expect(panel.press("zoom_in")).toBeNull();
    expect(span()).toBeLessThan(whole);
    expect(panel.press("fit")).toBeNull();
    expect(span()).toBeCloseTo(whole, 9);
    expect(panel.press("close")).toEqual({ kind: "close" });
    // Цель жива, булавки нет: «ОТМЕНА» останавливает робота.
    expect(panel.press("cancel")).toEqual({ kind: "cancel_goal" });
    // Булавка есть: «ОТМЕНА» сначала снимает её, робота не трогает.
    clickMap(panel, { x: 30, y: 1 });
    expect(panel.press("cancel")).toBeNull();
    expect(panel.controller.snapshot().candidate).toBeNull();
    panel.dispose();
  });

  it("робота ведёт не пульт: цели на плане нет, а «ОТМЕНА» его останавливает; поездка кончилась — нечего", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, nav: { text: "ЕДЕТ → холл · 4,2 м", live: true } });
    expect(panel.press("cancel")).toEqual({ kind: "cancel_goal" });
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, nav: { text: "ПРИЕХАЛ", live: false } });
    expect(panel.press("cancel")).toBeNull();
    panel.dispose();
  });
});

describe("панель «КАРТА»: скрытая панель", () => {
  it("скрытая панель луч не слушает", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT });
    const at = world(panel, onPanel(panel, { x: 30, y: 1 }));
    panel.setVisible(false);
    expect(panel.isVisible()).toBe(false);
    panel.pointer(at, false);
    panel.pointer(at, true);
    panel.pointer(at, false);
    expect(panel.controller.snapshot().candidate).toBeNull();
    panel.dispose();
  });

  it("скрытая панель не перерисовывается на каждый план; показали — на ней свежее", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, waypoints: [HALL] });
    const robot = mesh(panel, "map_panel_robot");
    const shownAt = robot.position.x;
    panel.setVisible(false);
    // Робот уехал на 20 м, появилась вторая точка — вершины и стрелка не тронуты.
    panel.setPlan({ ...EMPTY_PLAN, robot: { ...ROBOT, x: ROBOT.x + 20 }, waypoints: [HALL, CANTEEN] });
    expect(robot.position.x).toBe(shownAt);
    expect(quads(mesh(panel, "map_panel_markers"))).toBe(1);
    panel.setVisible(true);
    expect(robot.position.x).toBeCloseTo(onPanel(panel, { x: ROBOT.x + 20, y: ROBOT.y }).u, 9);
    expect(quads(mesh(panel, "map_panel_markers"))).toBe(2);
    panel.dispose();
  });

  it("карта пришла, пока панель скрыта: показали — карта на месте", () => {
    const panel = createMapPanel({ size: WALL, distanceM: DISTANCE_M });
    panel.setVisible(false);
    panel.setMap(new THREE.Texture(), FLOOR);
    expect(mesh(panel, "map_panel_map").visible).toBe(false);
    panel.setVisible(true);
    expect(mesh(panel, "map_panel_map").visible).toBe(true);
    panel.dispose();
  });

  it("тот же атлас с каждым планом панель не перерисовывает", () => {
    const panel = make();
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, waypoints: [HALL] });
    const atlas = new THREE.Texture();
    const cells = new Map<string, LabelCell>([[HALL.name, { u0: 0, u1: 0.25, v0: 0.875, v1: 1, aspect: 4 }]]);
    panel.setLabelAtlas(atlas, cells);
    expect(panel.visibleLabels()).toBe(1);
    // Портим счётчик вершин руками: если панель перерисуется, он вернётся.
    mesh(panel, "map_panel_labels").geometry.setDrawRange(0, 0);
    panel.setLabelAtlas(atlas, cells);
    expect(quads(mesh(panel, "map_panel_labels"))).toBe(0);
    // Новый набор имён — новая таблица ячеек: перерисовка.
    panel.setLabelAtlas(atlas, new Map(cells));
    expect(quads(mesh(panel, "map_panel_labels"))).toBe(1);
    panel.dispose();
  });

  it("dispose освобождает геометрии, материалы и заглушки", () => {
    const panel = make();
    const backing = mesh(panel, "map_panel_backing");
    let disposed = 0;
    backing.geometry.addEventListener("dispose", () => (disposed += 1));
    basic(backing).addEventListener("dispose", () => (disposed += 1));
    panel.dispose();
    expect(disposed).toBe(2);
  });
});

describe("панель «КАРТА»: метки потолка (issue #5888)", () => {
  it("метки в области карты — квадраты, видимые — ромбы поверх; метки вне карты не рисуются", () => {
    const panel = make();
    panel.setVisible(true);
    const inside = { id: 100, x: ROBOT.x, y: ROBOT.y };
    const seen = { id: 101, x: ROBOT.x + 1, y: ROBOT.y };
    const far = { id: 102, x: 500, y: 500 };
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, ceilingTags: { tags: [inside, seen, far], seen: [101] } });
    expect(panel.visibleCeilingTags()).toEqual({ all: 2, seen: 1 });
    expect(quads(mesh(panel, "map_panel_ceiling_tags"))).toBe(2);
    expect(quads(mesh(panel, "map_panel_ceiling_tags_seen"))).toBe(1);
    // Ромб видимой метки — вокруг её точки на панели.
    const at = onPanel(panel, seen);
    const corners = positions(mesh(panel, "map_panel_ceiling_tags_seen")).slice(0, 12);
    const cu = (corners[0] + corners[3] + corners[6] + corners[9]) / 4;
    const cv = (corners[1] + corners[4] + corners[7] + corners[10]) / 4;
    expect(cu).toBeCloseTo(at.u, 6);
    expect(cv).toBeCloseTo(at.v, 6);
    // Робот видит метку над собой, и на плане она под его стрелкой: ромб — поверх стрелки и полупрозрачный, чтобы
    // курс робота читался сквозь него (стенд 18.12.2026: стрелка закрывала ромб целиком).
    const seenMesh = mesh(panel, "map_panel_ceiling_tags_seen");
    expect(seenMesh.renderOrder).toBeGreaterThan(mesh(panel, "map_panel_robot").renderOrder);
    expect((seenMesh.material as THREE.MeshBasicMaterial).opacity).toBe(SEEN_TAG_OPACITY);
    expect(SEEN_TAG_OPACITY).toBeLessThan(0.8);
    // Меток нет — нет и квадратов.
    panel.setPlan({ ...EMPTY_PLAN, robot: ROBOT, ceilingTags: null });
    expect(panel.visibleCeilingTags()).toEqual({ all: 0, seen: 0 });
    expect(mesh(panel, "map_panel_ceiling_tags").visible).toBe(false);
    panel.dispose();
  });
});
