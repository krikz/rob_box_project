// Тесты слоя указателя: математика драга, машина состояний
// (наведение / клик / перетаскивание) и выбор XR-контроллера.

import { describe, it, expect, vi } from "vitest";
import * as THREE from "three";
import {
  cornerFromUv,
  dragTargetPosition,
  intersectRaySphere,
  facingToward,
  horizontalRadius,
  isDrag,
  clampPanelY,
  PANEL_MIN_Y,
  PANEL_MAX_Y,
  RESIZE_CORNER_UV_FRACTION,
  resizeSize
} from "../src/interaction/pointer_math";
import { PointerSystem } from "../src/interaction/pointer";
import { pickSource, isPointerPressed, POINTER_BUTTON } from "../src/interaction/xr_pointer";

const CENTER = { x: 0, y: 1.6, z: 0 };

function panel(x: number, y: number, z: number): THREE.Mesh {
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(1.2, 0.7),
    new THREE.MeshBasicMaterial()
  );
  mesh.position.set(x, y, z);
  mesh.lookAt(CENTER.x, y, CENTER.z);
  mesh.updateMatrixWorld(true);
  return mesh;
}

describe("pointer_math — sphere intersection", () => {
  it("hits the sphere ahead of the operator", () => {
    const p = intersectRaySphere(CENTER, { x: 0, y: 0, z: -1 }, CENTER, 2);
    expect(p).not.toBeNull();
    expect(p!.z).toBeCloseTo(-2, 5);
    expect(p!.x).toBeCloseTo(0, 5);
  });

  it("takes the far root, not the one behind the operator", () => {
    // Оператор в центре сферы: ближний корень отрицательный (за спиной).
    const p = intersectRaySphere(CENTER, { x: 1, y: 0, z: 0 }, CENTER, 2)!;
    expect(p.x).toBeCloseTo(2, 5);
  });

  it("returns null when the ray misses", () => {
    const origin = { x: 10, y: 1.6, z: 0 };
    expect(intersectRaySphere(origin, { x: 0, y: 0, z: -1 }, CENTER, 2)).toBeNull();
  });
});

describe("pointer_math — drag target", () => {
  it("keeps the panel at the same distance from the operator", () => {
    const p = dragTargetPosition(CENTER, { x: 1, y: 0, z: -1 }, CENTER, 2);
    expect(Math.hypot(p.x - CENTER.x, p.y - CENTER.y, p.z - CENTER.z)).toBeCloseTo(2, 4);
  });

  it("falls back to the ray direction when the ray misses the sphere", () => {
    const origin = { x: 10, y: 1.6, z: 0 };
    const p = dragTargetPosition(origin, { x: 0, y: 0, z: -1 }, CENTER, 2);
    // Панель не залипает: кладём её на сферу по направлению луча.
    expect(p.z).toBeCloseTo(-2, 4);
  });

  it("clamps height so the panel cannot go under the floor or the ceiling", () => {
    const low = dragTargetPosition(CENTER, { x: 0, y: -1, z: -0.05 }, CENTER, 2);
    expect(low.y).toBeCloseTo(PANEL_MIN_Y, 5);
    const high = dragTargetPosition(CENTER, { x: 0, y: 1, z: -0.05 }, CENTER, 2);
    expect(high.y).toBeCloseTo(PANEL_MAX_Y, 5);
    expect(clampPanelY(1.5)).toBe(1.5);
  });
});

describe("pointer_math — helpers", () => {
  it("facing always points back at the operator", () => {
    const f = facingToward({ x: 2, y: 1.6, z: 0 }, CENTER);
    expect(f.x).toBeCloseTo(-1, 5);
    expect(f.z).toBeCloseTo(0, 5);
  });

  it("horizontal radius ignores height", () => {
    expect(horizontalRadius({ x: 0, y: 5, z: -2 }, CENTER)).toBeCloseTo(2, 5);
  });

  it("small moves are clicks, large ones are drags", () => {
    const a = { x: 0, y: 1.6, z: -2 };
    expect(isDrag(a, { x: 0.01, y: 1.6, z: -2 })).toBe(false);
    expect(isDrag(a, { x: 0.5, y: 1.6, z: -2 })).toBe(true);
  });
});

describe("PointerSystem", () => {
  function setup(draggable = true) {
    const handlers = {
      onHover: vi.fn(),
      onSelect: vi.fn(),
      onDragStart: vi.fn(),
      onDrag: vi.fn(),
      onDragEnd: vi.fn(),
      onResizeStart: vi.fn(),
      onResize: vi.fn(),
      onResizeEnd: vi.fn()
    };
    const sys = new PointerSystem({ center: CENTER, handlers });
    const mesh = panel(0, 1.6, -2);
    sys.addTarget({ id: "p1", object: mesh, draggable });
    return { sys, handlers, mesh };
  }

  const forward = (pressed: boolean) => ({
    origin: CENTER,
    direction: { x: 0, y: 0, z: -1 },
    pressed
  });
  const aside = (pressed: boolean) => ({
    origin: CENTER,
    direction: { x: 1, y: 0, z: -0.2 },
    pressed
  });

  it("reports hover when the ray enters and leaves the target", () => {
    const { sys, handlers } = setup();
    sys.update(forward(false));
    expect(handlers.onHover).toHaveBeenLastCalledWith("p1");
    expect(sys.getHovered()).toBe("p1");
    sys.update(aside(false));
    expect(handlers.onHover).toHaveBeenLastCalledWith(null);
  });

  it("does not repeat the hover callback for the same target", () => {
    const { sys, handlers } = setup();
    sys.update(forward(false));
    sys.update(forward(false));
    expect(handlers.onHover).toHaveBeenCalledTimes(1);
  });

  it("press and release without moving is a select, not a drag", () => {
    const { sys, handlers } = setup();
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(forward(false));
    expect(handlers.onSelect).toHaveBeenCalledWith("p1");
    expect(handlers.onDragStart).not.toHaveBeenCalled();
  });

  it("press then move is a drag, and no select fires", () => {
    const { sys, handlers } = setup();
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(aside(true));
    expect(handlers.onDragStart).toHaveBeenCalledWith("p1");
    expect(handlers.onDrag).toHaveBeenCalled();
    expect(sys.isDragging()).toBe(true);
    sys.update(aside(false));
    expect(handlers.onDragEnd).toHaveBeenCalledWith("p1");
    expect(handlers.onSelect).not.toHaveBeenCalled();
  });

  it("keeps the dragged panel at its original radius", () => {
    const { sys, handlers } = setup();
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(aside(true));
    const pos = handlers.onDrag.mock.calls.at(-1)![1];
    expect(Math.hypot(pos.x - CENTER.x, pos.z - CENTER.z)).toBeCloseTo(2, 2);
  });

  // Regression #2143 §1.2 (radiusOf как 3D): при захвате без движения
  // луча панель не должна подтягиваться к оператору. Панель стоит на
  // y=1.4 при центре y=1.6, поэтому 3D-радиус = √(2² + 0.2²) ≈ 2.01.
  // Если бы `radiusOf` отдавал горизонтальный (2.0), каждое пересечение
  // луча со сферой давало бы радиус 2.0 < реального 3D, и панель бы
  // «прилипала» ближе. Этот тест ловит именно «3D стабильно при
  // повторных update с тем же лучом».
  it("does not creep inward across repeated updates with the same ray (#2143)", () => {
    const handlers = {
      onHover: vi.fn(), onSelect: vi.fn(),
      onDragStart: vi.fn(), onDrag: vi.fn(), onDragEnd: vi.fn(),
      onResizeStart: vi.fn(), onResize: vi.fn(), onResizeEnd: vi.fn()
    };
    const sys = new PointerSystem({ center: CENTER, handlers });
    // Панель на y=1.4 (≠ center.y) — имитируем voice pipeline panel.
    const mesh = new THREE.Mesh(
      new THREE.PlaneGeometry(1.2, 0.7),
      new THREE.MeshBasicMaterial()
    );
    mesh.position.set(0, 1.4, -2);
    mesh.lookAt(CENTER.x, 1.4, CENTER.z);
    mesh.updateMatrixWorld(true);
    sys.addTarget({ id: "vpl", object: mesh, draggable: true });

    // 1) hover по центру (press=true ещё нет).
    // 2) press (центр) → pressedId = "vpl", pressOrigin = forward ray point.
    // 3) move луч вбок — CLICK_SLOP_M пройден, drag стартует.
    // 4-5) те же лучи — drag продолжается с той же позицией.
    const forward = { origin: CENTER, direction: { x: 0, y: 0, z: -1 }, pressed: false };
    const press = { origin: CENTER, direction: { x: 0, y: 0, z: -1 }, pressed: true };
    const drag = { origin: CENTER, direction: { x: 0.2, y: 0, z: -0.98 }, pressed: true };
    sys.update(forward);
    sys.update(press); // press
    sys.update(drag); // start drag
    sys.update(drag);
    sys.update(drag);

    expect(handlers.onDrag).toHaveBeenCalled();
    const dragCalls = handlers.onDrag.mock.calls as Array<[string, { x: number; y: number; z: number }]>;
    const initialPos = dragCalls[0][1];
    const initialDist = Math.hypot(
      initialPos.x - CENTER.x,
      initialPos.y - CENTER.y,
      initialPos.z - CENTER.z
    );
    // Каждый последующий вызов onDrag с тем же лучом должен сохранять
    // 3D-расстояние до центра. Если бы фикса не было — каждое
    // повторение чуть уменьшало бы дистанцию (накопление).
    for (const [, pos] of dragCalls) {
      const d = Math.hypot(pos.x - CENTER.x, pos.y - CENTER.y, pos.z - CENTER.z);
      expect(d).toBeCloseTo(initialDist, 2);
    }
  });

  // Regression #2143 §1.1 (setCenter): панель должна кататься вокруг
  // фактической позиции оператора, а не вокруг (0, 1.6, 0). Сдвигаем
  // центр на +1 по x, захватываем панель в стороне — drag должен
  // держать панель на том же 3D-расстоянии от НОВОГО центра.
  it("drags around the operator's actual position, not the spawn origin (#2143)", () => {
    const handlers = {
      onHover: vi.fn(), onSelect: vi.fn(),
      onDragStart: vi.fn(), onDrag: vi.fn(), onDragEnd: vi.fn(),
      onResizeStart: vi.fn(), onResize: vi.fn(), onResizeEnd: vi.fn()
    };
    const sys = new PointerSystem({ center: CENTER, handlers });
    const mesh = panel(0, 1.6, -2);
    sys.addTarget({ id: "p1", object: mesh, draggable: true });

    // Оператор отошёл на +1 по x. Панель (0, 1.6, -2) теперь на
    // расстоянии √5 от оператора (1, 1.6, 0), а не 2.
    const operatorAt = { x: 1, y: 1.6, z: 0 };
    const initialDist = Math.hypot(0 - 1, 0, -2 - 0);
    sys.setCenter(operatorAt);
    // Луч из operatorAt в направлении (panel - operatorAt) нормализованный.
    sys.update({
      origin: operatorAt,
      direction: { x: -1, y: 0, z: -2 }, // попадёт в панель (нормализуется внутри)
      pressed: false
    });
    sys.update({
      origin: operatorAt,
      direction: { x: -1, y: 0, z: -2 },
      pressed: true
    });
    sys.update({
      origin: operatorAt,
      direction: { x: -0.6, y: 0, z: -2.1 },
      pressed: true
    });
    sys.update({
      origin: operatorAt,
      direction: { x: -0.6, y: 0, z: -2.1 },
      pressed: true
    });

    expect(handlers.onDrag).toHaveBeenCalled();
    const dragCalls = handlers.onDrag.mock.calls as Array<[string, { x: number; y: number; z: number }]>;
    for (const [, pos] of dragCalls) {
      const d = Math.hypot(
        pos.x - operatorAt.x,
        pos.y - operatorAt.y,
        pos.z - operatorAt.z
      );
      // 3D-расстояние от НОВОГО центра должно быть ≈initialDist.
      // До фикса setCenter не вызывался → радиус был бы √(2²+0²)=2
      // от СТАРОГО центра (и панель к нему бы и катилась), а от
      // нового — искажённое расстояние.
      expect(d).toBeCloseTo(initialDist, 2);
    }
  });

  it("a still press on a panel at another radius than the last grab is a click, not a drag", () => {
    // Порог «клик или драг» считался от точки на сфере ПРОШЛОГО захвата:
    // после панели в 2 м нажатие на панель в 1,2 м сразу давало «увёл на 0,8 м»,
    // и панель прыгала под луч вместо клика.
    const handlers = { onSelect: vi.fn(), onDragStart: vi.fn(), onDrag: vi.fn(), onDragEnd: vi.fn() };
    const sys = new PointerSystem({ center: CENTER, handlers });
    const far = panel(0, 1.6, -2);
    const near = panel(1.2, 1.6, 0);
    sys.addTarget({ id: "far", object: far, draggable: true });
    sys.addTarget({ id: "near", object: near, draggable: true });

    // Первый захват — дальняя панель (радиус 2 м).
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(forward(false));
    expect(handlers.onSelect).toHaveBeenLastCalledWith("far");

    // Второй — ближняя (радиус 1,2 м), луч не двигается.
    const right = (pressed: boolean) => ({ origin: CENTER, direction: { x: 1, y: 0, z: 0 }, pressed });
    sys.update(right(false));
    sys.update(right(true));
    sys.update(right(true));
    sys.update(right(false));
    expect(handlers.onDragStart).not.toHaveBeenCalled();
    expect(handlers.onSelect).toHaveBeenLastCalledWith("near");
  });

  it("measures the drag radius from the target's world position (consoles ride in a moving group)", () => {
    const handlers = { onDragStart: vi.fn(), onDrag: vi.fn(), onDragEnd: vi.fn() };
    const sys = new PointerSystem({ center: CENTER, handlers });
    // Группа пультов опущена на 0,4 м (оператор сел); цель в ней — в 1,2 м от центра сферы.
    const rig = new THREE.Group();
    rig.position.y = -0.4;
    const mesh = new THREE.Mesh(new THREE.PlaneGeometry(0.7, 0.8), new THREE.MeshBasicMaterial());
    mesh.position.set(0, 2.0, -1.2); // мировая точка (0, 1.6, −1.2)
    rig.add(mesh);
    rig.updateMatrixWorld(true);
    sys.addTarget({ id: "console", object: mesh, draggable: true, minY: 0.2 });

    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(aside(true));
    const pos = handlers.onDrag.mock.calls.at(-1)![1];
    expect(Math.hypot(pos.x - CENTER.x, pos.y - CENTER.y, pos.z - CENTER.z)).toBeCloseTo(1.2, 3);
  });

  it("a target's own minY replaces the video-panel floor limit", () => {
    const handlers = { onDragStart: vi.fn(), onDrag: vi.fn(), onDragEnd: vi.fn() };
    const sys = new PointerSystem({ center: CENTER, handlers });
    const mesh = panel(0, 1.6, -1.2);
    sys.addTarget({ id: "console", object: mesh, draggable: true, minY: 0.2 });
    sys.update(forward(false));
    sys.update(forward(true));
    // Луч вниз-вперёд под 45°: точка на сфере 1,2 м — на высоте 1,6 − 0,85 = 0,75 м.
    sys.update({ origin: CENTER, direction: { x: 0, y: -1, z: -1 }, pressed: true });
    const pos = handlers.onDrag.mock.calls.at(-1)![1];
    expect(pos.y).toBeCloseTo(1.6 - 1.2 * Math.SQRT1_2, 3);
    expect(pos.y).toBeLessThan(PANEL_MIN_Y);
  });

  it("never drags a target marked non-draggable (buttons)", () => {
    const { sys, handlers } = setup(false);
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(aside(true));
    expect(handlers.onDragStart).not.toHaveBeenCalled();
    expect(handlers.onDrag).not.toHaveBeenCalled();
  });

  it("releasing over a different target does not select", () => {
    const { sys, handlers } = setup(false);
    sys.update(forward(true));
    sys.update(aside(false));
    expect(handlers.onSelect).not.toHaveBeenCalled();
  });

  it("losing the ray mid-drag ends the drag instead of sticking", () => {
    const { sys, handlers } = setup();
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(aside(true));
    sys.update(null);
    expect(handlers.onDragEnd).toHaveBeenCalledWith("p1");
    expect(sys.isDragging()).toBe(false);
    expect(handlers.onHover).toHaveBeenLastCalledWith(null);
  });

  it("ignores removed targets", () => {
    const { sys, handlers } = setup();
    sys.removeTarget("p1");
    sys.update(forward(true));
    sys.update(forward(false));
    expect(handlers.onSelect).not.toHaveBeenCalled();
    expect(sys.getHovered()).toBeNull();
  });

  it("hidden targets (or targets under a hidden parent) do not catch the ray", () => {
    const handlers = { onHover: vi.fn() };
    const sys = new PointerSystem({ center: CENTER, handlers });
    const group = new THREE.Group();
    const near = panel(0, 1.6, -2);
    group.add(near);
    group.updateMatrixWorld(true);
    sys.addTarget({ id: "far", object: panel(0, 1.6, -4) });
    sys.addTarget({ id: "near", object: near });
    group.visible = false; // как скрытая панель режимов/потоков
    sys.update(forward(false));
    expect(handlers.onHover).toHaveBeenLastCalledWith("far");
    group.visible = true;
    sys.update(forward(false));
    expect(handlers.onHover).toHaveBeenLastCalledWith("near");
  });

  it("picks the nearest target when two overlap", () => {
    const handlers = { onHover: vi.fn() };
    const sys = new PointerSystem({ center: CENTER, handlers });
    sys.addTarget({ id: "far", object: panel(0, 1.6, -4) });
    sys.addTarget({ id: "near", object: panel(0, 1.6, -2) });
    sys.update(forward(false));
    expect(handlers.onHover).toHaveBeenLastCalledWith("near");
  });
});

describe("PointerSystem — resize via corner UV", () => {
  /**
   * Создаёт Object3D, чей raycast всегда сообщает нужный UV в точке
   * пересечения — без подмены private API PointerSystem. Это позволяет
   * тестировать cornerFromUv-ветку в update() без настоящего рейкаста
   * по углам.
   */
  function meshWithUv(uv: { x: number; y: number }): THREE.Object3D {
    const obj = new THREE.Object3D();
    obj.position.set(0, 1.6, -2);
    obj.updateMatrixWorld(true);
    obj.raycast = (
      _raycaster: THREE.Raycaster,
      intersects: THREE.Intersection[]
    ): void => {
      intersects.push({
        distance: 2,
        point: new THREE.Vector3(0, 1.6, -2),
        object: obj,
        uv: new THREE.Vector2(uv.x, uv.y)
      } as THREE.Intersection);
    };
    return obj;
  }

  function setupAt(uv: { x: number; y: number }) {
    const handlers = {
      onHover: vi.fn(),
      onSelect: vi.fn(),
      onDragStart: vi.fn(),
      onDrag: vi.fn(),
      onDragEnd: vi.fn(),
      onResizeStart: vi.fn(),
      onResize: vi.fn(),
      onResizeEnd: vi.fn()
    };
    const sys = new PointerSystem({ center: CENTER, handlers });
    sys.addTarget({ id: "p1", object: meshWithUv(uv), draggable: true });
    return { sys, handlers };
  }

  const forward = (pressed: boolean) => ({
    origin: CENTER,
    direction: { x: 0, y: 0, z: -1 },
    pressed
  });

  it("press in br corner starts resize, not drag", () => {
    const { sys, handlers } = setupAt({ x: 1, y: 0 });
    sys.update(forward(false));
    sys.update(forward(true));
    expect(handlers.onResizeStart).toHaveBeenCalledWith("p1", "br");
    expect(handlers.onDragStart).not.toHaveBeenCalled();
  });

  it("resize follows the ray on subsequent frames", () => {
    const { sys, handlers } = setupAt({ x: 1, y: 0 });
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(forward(true));
    sys.update(forward(true));
    expect(handlers.onResize).toHaveBeenCalledTimes(2); // два кадра после start
    expect(handlers.onDrag).not.toHaveBeenCalled();
  });

  it("release on corner ends resize with the corner", () => {
    const { sys, handlers } = setupAt({ x: 0, y: 1 });
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(forward(false));
    expect(handlers.onResizeEnd).toHaveBeenCalledWith("p1", "tl");
    expect(handlers.onSelect).not.toHaveBeenCalled();
  });

  it("press in the corner of a button is a click: only draggable targets have resize corners", () => {
    const handlers = {
      onSelect: vi.fn(),
      onResizeStart: vi.fn(),
      onResizeEnd: vi.fn()
    };
    const sys = new PointerSystem({ center: CENTER, handlers });
    sys.addTarget({ id: "button", object: meshWithUv({ x: 0.97, y: 0.04 }), draggable: false });
    sys.update(forward(false));
    sys.update(forward(true));
    sys.update(forward(false));
    expect(handlers.onResizeStart).not.toHaveBeenCalled();
    expect(handlers.onResizeEnd).not.toHaveBeenCalled();
    expect(handlers.onSelect).toHaveBeenCalledWith("button");
  });

  it("press in center is a drag, not a resize", () => {
    const { sys, handlers } = setupAt({ x: 0.5, y: 0.5 });
    sys.update(forward(false));
    sys.update(forward(true));
    expect(handlers.onResizeStart).not.toHaveBeenCalled();
    // Move sideways to trigger drag.
    sys.update({
      origin: CENTER,
      direction: { x: 1, y: 0, z: -0.2 },
      pressed: true
    });
    expect(handlers.onDragStart).toHaveBeenCalledWith("p1");
  });
});

describe("pointer_math — cornerFromUv (resize hit-test)", () => {
  it("returns null for non-finite UV", () => {
    expect(cornerFromUv({ x: NaN, y: 0 })).toBeNull();
    expect(cornerFromUv({ x: 0.5, y: NaN })).toBeNull();
  });

  it("detects each of the four corners within the configured fraction", () => {
    const f = RESIZE_CORNER_UV_FRACTION;
    // Bottom-left
    expect(cornerFromUv({ x: 0, y: 0 })).toBe("bl");
    expect(cornerFromUv({ x: f / 2, y: f / 2 })).toBe("bl");
    // Bottom-right
    expect(cornerFromUv({ x: 1, y: 0 })).toBe("br");
    expect(cornerFromUv({ x: 1 - f / 2, y: f / 2 })).toBe("br");
    // Top-right
    expect(cornerFromUv({ x: 1, y: 1 })).toBe("tr");
    expect(cornerFromUv({ x: 1 - f / 2, y: 1 - f / 2 })).toBe("tr");
    // Top-left
    expect(cornerFromUv({ x: 0, y: 1 })).toBe("tl");
    expect(cornerFromUv({ x: f / 2, y: 1 - f / 2 })).toBe("tl");
  });

  it("returns null for the panel center (drag zone, not resize)", () => {
    expect(cornerFromUv({ x: 0.5, y: 0.5 })).toBeNull();
    expect(cornerFromUv({ x: 0.3, y: 0.7 })).toBeNull();
  });
});

describe("pointer_math — resizeSize", () => {
  // Панель pos=(0, 1.6, -2), size 1.2×0.7, facing=(0, 1) → оператор в (0,0,0)
  // смотрит на -z, его «право» = +x. Старые углы: tl=(-0.6, 1.95, -2),
  // tr=(+0.6, 1.95, -2), bl=(-0.6, 1.25, -2), br=(+0.6, 1.25, -2).
  // Семантика: противоположный угол фиксирован, схваченный переезжает.
  const pos = { x: 0, y: 1.6, z: -2 };
  const size = { width: 1.2, height: 0.7 };
  const facing = { x: 0, z: 1 };

  it("br corner: tl stays, br moves → new size = |br - tl|", () => {
    // Тянем br на (1.0, 0.9, -2). tl остаётся на (-0.6, 1.95, -2).
    // Новая ширина = |1.0 - (-0.6)| = 1.6, высота = |0.9 - 1.95| = 1.05.
    const cornerPos = { x: 1.0, y: 0.9, z: -2 };
    const next = resizeSize(pos, size, cornerPos, facing, "br");
    expect(next.width).toBeCloseTo(1.6, 4);
    expect(next.height).toBeCloseTo(1.05, 4);
  });

  it("bl corner: tr stays, bl moves", () => {
    // Тянем bl на (-1.5, 0.9, -2). tr фиксирован на (0.6, 1.95, -2).
    const cornerPos = { x: -1.5, y: 0.9, z: -2 };
    const next = resizeSize(pos, size, cornerPos, facing, "bl");
    expect(next.width).toBeCloseTo(2.1, 4);
    expect(next.height).toBeCloseTo(1.05, 4);
  });

  it("tr corner: bl stays, tr moves", () => {
    // Тянем tr на (1.0, 2.6, -2). bl фиксирован на (-0.6, 1.25, -2).
    const cornerPos = { x: 1.0, y: 2.6, z: -2 };
    const next = resizeSize(pos, size, cornerPos, facing, "tr");
    expect(next.width).toBeCloseTo(1.6, 4);
    expect(next.height).toBeCloseTo(1.35, 4);
  });

  it("no-op when corner returns to its original position", () => {
    // Угол br в исходной точке (+0.6, 1.25, -2) → размер не меняется.
    const cornerPos = { x: 0.6, y: 1.25, z: -2 };
    const next = resizeSize(pos, size, cornerPos, facing, "br");
    expect(next.width).toBeCloseTo(1.2, 4);
    expect(next.height).toBeCloseTo(0.7, 4);
  });

  it("returns non-negative sizes (clamping happens in PanelManager.resize)", () => {
    // Угол br в центре панели — вектор короче старой диагонали,
    // ширина/высота меньше старых но >=0.
    const cornerPos = { x: 0, y: 1.6, z: -2 };
    const next = resizeSize(pos, size, cornerPos, facing, "br");
    expect(next.width).toBeGreaterThanOrEqual(0);
    expect(next.height).toBeGreaterThanOrEqual(0);
    expect(next.width).toBeLessThan(1.2);
    expect(next.height).toBeLessThan(0.7);
  });
});

describe("xr_pointer", () => {
  const src = (handedness: string, buttons: Array<{ pressed: boolean; value: number }>) =>
    ({ handedness, gamepad: { buttons, axes: [] } }) as unknown as XRInputSource;

  it("prefers the right hand", () => {
    const left = src("left", []);
    const right = src("right", []);
    expect(pickSource([left, right])).toBe(right);
  });

  it("falls back to whatever controller has a gamepad", () => {
    const left = src("left", []);
    expect(pickSource([{ handedness: "none" } as XRInputSource, left])).toBe(left);
  });

  it("reads the trigger as the select button", () => {
    const buttons = Array.from({ length: 6 }, () => ({ pressed: false, value: 0 }));
    const source = src("right", buttons);
    expect(isPointerPressed(source)).toBe(false);
    buttons[POINTER_BUTTON] = { pressed: false, value: 0.8 }; // аналоговый ход
    expect(isPointerPressed(source)).toBe(true);
  });

  it("survives a controller without a gamepad", () => {
    expect(isPointerPressed({ handedness: "right" } as XRInputSource)).toBe(false);
  });
});
