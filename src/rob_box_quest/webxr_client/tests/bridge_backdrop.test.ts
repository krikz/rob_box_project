// Открытое пространство мостика (issue #5663): небо, звёзды, палуба, сетка.

import { describe, it, expect } from "vitest";
import * as THREE from "three";
import {
  BRIDGE_SURROUNDINGS,
  DECK_GRID_FADE,
  DECK_RADIUS_M,
  DEFAULT_SURROUNDINGS,
  HORIZON_GLOW_DEG,
  BLACK_HOLE,
  OPEN_CAMERA_FAR_M,
  OPEN_FOG,
  SKY_COLORS,
  SKY_RADIUS_M,
  STAR_COUNT,
  STAR_MIN_ELEVATION_DEG,
  blackHoleMotion,
  createBridgeBackdrop,
  diskView,
  deckGridVertices,
  skyColorAt,
  starField,
  surroundingsFromSearch
} from "../src/scene/bridge_backdrop";
import { shadowEdge, SHADOW_CENTER, traceDisk } from "../src/scene/kerr_disk";
import { MAIN_SCREEN_CENTER } from "../src/scene/captain_bridge";

describe("вид окружения из адреса страницы", () => {
  it("?env=room возвращает комнату, остальные виды — по имени", () => {
    for (const kind of BRIDGE_SURROUNDINGS) expect(surroundingsFromSearch(`?sim=1&env=${kind}`)).toBe(kind);
    expect(surroundingsFromSearch("?env=ROOM")).toBe("room");
  });

  it("без параметра и с неизвестным значением — вид по умолчанию, и это не комната", () => {
    expect(surroundingsFromSearch("")).toBe(DEFAULT_SURROUNDINGS);
    expect(surroundingsFromSearch("?env=castle")).toBe(DEFAULT_SURROUNDINGS);
    expect(DEFAULT_SURROUNDINGS).not.toBe("room");
  });

  it("по умолчанию — Гаргантюа", () => {
    expect(DEFAULT_SURROUNDINGS).toBe("blackhole");
  });
});

describe("небо", () => {
  const hex = (c: THREE.Color) => c.getHex();

  it("у горизонта и ниже — цвет горизонта: палуба в дымке уходит в него без шва", () => {
    expect(hex(skyColorAt(0))).toBe(SKY_COLORS.horizon);
    expect(hex(skyColorAt(-30))).toBe(SKY_COLORS.horizon);
  });

  it("выше горизонта небо только темнеет и к зениту становится цветом зенита", () => {
    const luminance = (e: number) => {
      const c = skyColorAt(e);
      return c.r + c.g + c.b;
    };
    for (let e = 1; e <= 90; e += 1) expect(luminance(e), `${e}°`).toBeLessThanOrEqual(luminance(e - 1));
    expect(luminance(HORIZON_GLOW_DEG)).toBeLessThan(luminance(0) * 0.6);
    const zenith = skyColorAt(90);
    const target = new THREE.Color(SKY_COLORS.zenith);
    expect(Math.abs(zenith.r - target.r) + Math.abs(zenith.g - target.g) + Math.abs(zenith.b - target.b)).toBeLessThan(1e-3);
  });

  it("небо тёмное: слои на полу остаются самым ярким в кадре", () => {
    const horizon = new THREE.Color(SKY_COLORS.horizon);
    expect(Math.max(horizon.r, horizon.g, horizon.b)).toBeLessThan(0.06); // линейная яркость
  });
});

describe("звёзды", () => {
  const stars = starField(STAR_COUNT);

  it("стоят одинаково в каждом сеансе", () => {
    expect(starField(STAR_COUNT)).toEqual(stars);
    expect(starField(STAR_COUNT, 1)).not.toEqual(stars);
  });

  it("все выше горизонта и на единичной сфере", () => {
    const minY = Math.sin((STAR_MIN_ELEVATION_DEG * Math.PI) / 180);
    for (const s of stars) {
      expect(s.y).toBeGreaterThanOrEqual(minY - 1e-9);
      expect(Math.hypot(s.x, s.y, s.z)).toBeCloseTo(1, 6);
      expect(s.brightness).toBeGreaterThan(0);
      expect(s.brightness).toBeLessThanOrEqual(1);
    }
  });

  it("тусклых больше, чем ярких, и их немного", () => {
    const bright = stars.filter((s) => s.brightness > 0.7).length;
    expect(bright).toBeLessThan(stars.length / 4);
    expect(stars.length).toBeLessThanOrEqual(600);
  });
});

describe("палуба и её сетка", () => {
  it("сетка у ног яркая и к десяти метрам гаснет в ноль — резкого края нет", () => {
    const { positions, fade } = deckGridVertices();
    expect(positions.length).toBe(fade.length * 3);
    for (let i = 0; i < fade.length; i += 1) {
      const r = Math.hypot(positions[i * 3], positions[i * 3 + 2]);
      if (r <= DECK_GRID_FADE.from) expect(fade[i]).toBe(1);
      if (r >= DECK_GRID_FADE.to) expect(fade[i]).toBe(0);
      expect(positions[i * 3 + 1]).toBe(0);
    }
    // Самая дальняя вершина сетки — за границей гашения.
    const farthest = Math.max(...fade.map((_, i) => Math.hypot(positions[i * 3], positions[i * 3 + 2])));
    expect(farthest).toBeGreaterThanOrEqual(DECK_GRID_FADE.to);
  });

  it("линии вдали не тянутся: сетка кончается в десяти метрах", () => {
    const { positions } = deckGridVertices();
    for (let i = 0; i < positions.length; i += 3) {
      expect(Math.abs(positions[i])).toBeLessThanOrEqual(10);
      expect(Math.abs(positions[i + 2])).toBeLessThanOrEqual(10);
    }
  });

  it("палуба лежит под куполом, купол — внутри дальней плоскости камеры, край палубы скрыт дымкой", () => {
    expect(DECK_RADIUS_M).toBeLessThan(SKY_RADIUS_M);
    expect(SKY_RADIUS_M).toBeLessThan(OPEN_CAMERA_FAR_M);
    expect(OPEN_FOG.far).toBeLessThan(DECK_RADIUS_M);
  });

  it("дымка не трогает экран-стену и панели мостика", () => {
    expect(OPEN_FOG.near).toBeGreaterThan(Math.hypot(MAIN_SCREEN_CENTER.x, MAIN_SCREEN_CENTER.z) + 2.4);
  });
});

describe("лучи диска Керра", () => {
  it("по разные стороны аналитической критической кривой луч захвачен или уходит на бесконечность", () => {
    expect(shadowEdge(0).x).toBeCloseTo(6.31565, 4);
    expect(shadowEdge(Math.PI).x).toBeCloseTo(-3.83849, 4);
    for (let i = 0; i < 32; i++) {
      const { x, y } = shadowEdge(i * Math.PI / 16);
      expect(traceDisk(x * 0.998, y * 0.998, 0).captured).toBe(true);
      expect(traceDisk(x * 1.002, y * 1.002, 0).captured).toBe(false);
    }
  });

  it("с ребра видны обе дуги, между ними и передним газом — тень, за внешним краем свет гаснет", () => {
    const at = (y: number) => traceDisk(SHADOW_CENTER, y, 0).light;
    expect(at(0)).toBeGreaterThan(at(6.9));
    expect(at(6.9)).toBeGreaterThan(0);
    expect(at(6.9)).toBeCloseTo(at(-6.9), 10);
    expect(at(3)).toBeLessThan(at(6.9) / 100);
    expect(at(20)).toBe(0);
    expect(traceDisk(31, 0, 0).light).toBe(0);
  });

  it("набегающая сторона ярче и смещена в синюю область, уходящая — в красную", () => {
    const left = traceDisk(-7, 0, 0);
    const right = traceDisk(7, 0, 0);
    expect(left.shift).toBeGreaterThan(1);
    expect(right.shift).toBeLessThan(1);
    expect(left.light).toBeGreaterThan(right.light);
  });

  it("смена широты отражает поток, уменьшение шага вчетверо меняет яркость контрольных лучей менее чем на 1%", () => {
    for (const [x, y] of [[0, 0], [1.24, 6.9], [1.24, 5.25], [-7, 0.5], [10, 0]]) {
      const ray = traceDisk(x, y, 0.05);
      expect(traceDisk(x, -y, -0.05)).toEqual(ray);
      const fine = traceDisk(x, y, 0.05, 0.01);
      expect(Math.abs(ray.light / fine.light - 1)).toBeLessThan(0.01);
    }
  });
});

describe("движение Гаргантюа", () => {
  it("за 7,5 секунд внутренний пояс проходит четверть оборота, внешний отстаёт", () => {
    const p = blackHoleMotion(7500);
    expect(p.x).toBeCloseTo(Math.PI / 2);
    expect(p.y).toBeCloseTo(2 * Math.PI * 7500 / 70000);
    expect(blackHoleMotion(30000).x).toBe(0);
    expect(blackHoleMotion(70000).y).toBe(0);
    expect(blackHoleMotion(5250).z).toBeCloseTo(1.04);
    expect(blackHoleMotion(15750).z).toBeCloseTo(0.96);
    expect(blackHoleMotion(210000 + 7500)).toEqual(p);
  });

  const day = Date.UTC(2026, 11, 16, -3);
  const hour = 3600000;
  it("утром диск сверху, в полдень с ребра, вечером снизу, в полночь ракурс непрерывен (МСК)", () => {
    expect(diskView(day + 6 * hour)).toBeCloseTo(1);
    expect(diskView(day + 12 * hour)).toBeCloseTo(0);
    expect(diskView(day + 18 * hour)).toBeCloseTo(-1);
    expect(diskView(day - 1)).toBeCloseTo(diskView(day + 1), 6);
    expect(diskView(day + 30 * hour)).toEqual(diskView(day + 6 * hour));
  });

  it("три ракурса в сетке совпадают с прямой трассировкой выборочных лучей", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const glow = backdrop.object.getObjectByName("bridge_blackhole_glow") as THREE.Mesh;
    const { position, flow, edge, above, below } = glow.geometry.attributes;
    const scale = THREE.MathUtils.degToRad(BLACK_HOLE.shadowRadiusDeg) / Math.sqrt(27);
    const latitude = THREE.MathUtils.degToRad(BLACK_HOLE.latitudeDeg);
    let lit = 0;
    for (let i = 0; i < position.count; i += 83) {
      // У кольца микроскопическая погрешность координат Float32 меняет число оборотов луча.
      if (Math.abs(flow.getY(i) - 1) < 0.1) continue;
      const x = Math.atan2(position.getX(i), BLACK_HOLE.distanceM - position.getZ(i)) / scale + SHADOW_CENTER;
      const y = Math.asin(position.getY(i) / BLACK_HOLE.distanceM) / scale;
      for (const [view, angle] of [[edge, 0], [above, latitude], [below, -latitude]] as const) {
        const ray = traceDisk(x, y, angle);
        expect(view.getX(i)).toBeCloseTo(ray.light, 6);
        if (ray.light > 1e-6) {
          expect(view.getY(i)).toBeCloseTo(ray.radius, 3);
          expect(view.getZ(i)).toBeCloseTo(ray.shift, 4);
          lit++;
        }
      }
    }
    expect(lit).toBeGreaterThan(10);
    backdrop.dispose();
  });

  it("на каждом ребре сетки в движущемся газе набег фазы каждой волны не превышает 0,5 рад", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const glow = backdrop.object.getObjectByName("bridge_blackhole_glow") as THREE.Mesh;
    const { phase0, flow } = glow.geometry.attributes;
    const indices = glow.geometry.index!.array;
    // Время добавляет одинаковый сдвиг по обе стороны ребра, разность постоянна.
    let maxStep = 0;
    for (let i = 0; i < indices.length; i++) {
      const a = indices[i], b = indices[i % 3 === 2 ? i - 2 : i + 1];
      if (flow.getW(a) === 0 && flow.getW(b) === 0) continue;
      for (let k = 0; k < 4; k++) {
        const step = phase0.array[a * 4 + k] - phase0.array[b * 4 + k];
        maxStep = Math.max(maxStep, Math.abs(Math.atan2(Math.sin(step), Math.cos(step))));
      }
    }
    expect(maxStep).toBeGreaterThan(0);
    expect(maxStep).toBeLessThanOrEqual(0.5);
    expect(indices.length / 3).toBeLessThan(18000);
    backdrop.dispose();
  });

  it("между кадрами меняются только параметры материала и поворот, буферы и программа прежние", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const glow = backdrop.object.getObjectByName("bridge_blackhole_glow") as THREE.Mesh<THREE.BufferGeometry, THREE.ShaderMaterial>;
    const { geometry, material } = glow;
    const buffers = [...Object.values(geometry.attributes), geometry.index!] as THREE.BufferAttribute[];
    const copies = buffers.map((attr) => attr.array.slice());
    const uniforms = material.uniforms;
    const orbit = uniforms.orbit.value;
    const version = material.version;
    for (let i = 0; i <= 96; i++) {
      backdrop.tick(1000 * i, day + i * hour / 4);
      expect(uniforms.orbit.value).toBe(orbit);
      expect(orbit).toEqual(blackHoleMotion(i * 1000));
      expect(uniforms.view.value).toBeCloseTo(diskView(day + i * hour / 4));
      expect(glow.parent!.rotation.z).toBeCloseTo(THREE.MathUtils.degToRad(BLACK_HOLE.rollDeg * uniforms.view.value));
    }
    expect(glow.geometry).toBe(geometry);
    expect(glow.material).toBe(material);
    expect(material.version).toBe(version);
    buffers.forEach((attr, i) => {
      expect(attr.version).toBe(0);
      expect(attr.array.every((n, j) => n === copies[i][j])).toBe(true);
    });
    backdrop.dispose();
  });

  it("диск занимает около половины неба сзади, обе стороны и тень помещаются в дальнюю плоскость", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const glow = backdrop.object.getObjectByName("bridge_blackhole_glow") as THREE.Mesh;
    for (const h of [6, 12, 18]) {
      backdrop.tick(0, day + h * hour);
      backdrop.object.updateMatrixWorld(true);
      const positions = glow.geometry.getAttribute("position");
      const point = new THREE.Vector3();
      let min = Infinity, max = -Infinity, far = 0;
      for (let i = 0; i < positions.count; i++) {
        point.fromBufferAttribute(positions, i).applyMatrix4(glow.matrixWorld);
        const bearing = THREE.MathUtils.radToDeg(Math.atan2(point.x, point.z));
        min = Math.min(min, bearing);
        max = Math.max(max, bearing);
        far = Math.max(far, point.length());
      }
      expect(max - min).toBeGreaterThan(135);
      expect(Math.max(-min, max)).toBeLessThan(90);
      expect(far).toBeLessThan(OPEN_CAMERA_FAR_M);
    }
    backdrop.dispose();
  });

  it("тень и свечение стоят там, где сказано, и повёрнуты к оператору", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const hole = backdrop.object.getObjectByName("bridge_blackhole") as THREE.Group;
    hole.updateMatrixWorld(true);
    const direction = hole.position.clone().normalize();
    const elevation = (Math.asin(direction.y) * 180) / Math.PI;
    const azimuth = (Math.atan2(direction.x, -direction.z) * 180) / Math.PI;
    expect(elevation).toBeCloseTo(BLACK_HOLE.elevationDeg, 4);
    expect(azimuth).toBeCloseTo(BLACK_HOLE.azimuthDeg, 4);
    expect(hole.position.length()).toBeCloseTo(BLACK_HOLE.distanceM, 4);
    // Нормаль плоскости (+Z группы) смотрит на оператора.
    const normal = new THREE.Vector3(0, 0, 1).transformDirection(hole.matrixWorld);
    expect(normal.dot(direction)).toBeCloseTo(-1, 4);
    backdrop.dispose();
  });
});

describe("сцена открытого пространства", () => {
  const names = (kind: "void" | "stars" | "blackhole") => {
    const backdrop = createBridgeBackdrop(kind);
    const list = backdrop.object.children.map((child) => child.name);
    backdrop.dispose();
    return list;
  };

  it("«void» — небо, палуба и сетка; «stars» — ещё звёзды; «blackhole» — ещё чёрная дыра", () => {
    expect(names("void")).toEqual(["bridge_sky", "bridge_deck", "bridge_deck_grid"]);
    expect(names("stars")).toEqual(["bridge_sky", "bridge_deck", "bridge_deck_grid", "bridge_stars"]);
    expect(names("blackhole")).toEqual(["bridge_sky", "bridge_deck", "bridge_deck_grid", "bridge_stars", "bridge_blackhole"]);
  });

  it("ни одной текстуры: заливок на GPU окружение не добавляет", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    backdrop.object.traverse((child) => {
      const material = (child as THREE.Mesh).material as (THREE.Material & { map?: THREE.Texture | null }) | undefined;
      if (material) expect(material.map ?? null).toBeNull();
    });
    backdrop.dispose();
  });

  it("небо, звёзды и чёрная дыра рисуются первыми и не пишут глубину — мостик всегда поверх", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    for (const name of ["bridge_sky", "bridge_stars", "bridge_blackhole_glow"]) {
      const object = backdrop.object.getObjectByName(name) as THREE.Mesh;
      expect(object.renderOrder, name).toBeLessThan(0);
      expect((object.material as THREE.Material).depthWrite, name).toBe(false);
      expect((object.material as THREE.Material & { fog: boolean }).fog, name).toBe(false);
    }
    expect(backdrop.fogColor).toBe(SKY_COLORS.horizon);
    backdrop.dispose();
  });

  it("тень закрывает звёзды в том же проходе, что и поток, а у внешнего края газ гаснет", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const stars = backdrop.object.getObjectByName("bridge_stars") as THREE.Points;
    const glow = backdrop.object.getObjectByName("bridge_blackhole_glow") as THREE.Mesh;
    const material = glow.material as THREE.ShaderMaterial;
    expect((stars.material as THREE.Material).transparent).toBe(true);
    expect(material.transparent).toBe(true);
    expect(material.premultipliedAlpha).toBe(true);
    expect(glow.renderOrder).toBeGreaterThan(stars.renderOrder);
    const { flow, edge, above, below } = glow.geometry.attributes;
    let badMask = 0, darkEdge = 0, animated = 0;
    for (let i = 0; i < flow.count; i++) {
      const d = flow.getY(i);
      if (flow.getZ(i) !== (d <= 1 ? 1 : 0)) badMask++;
      if (flow.getW(i) > 0) {
        if (d <= 1.04) badMask++;
        if (edge.getX(i) > 0) animated++;
      }
      if (d >= 5.84 && edge.getX(i) + above.getX(i) + below.getX(i) === 0) darkEdge++;
    }
    expect(badMask).toBe(0);
    expect(animated).toBeGreaterThan(0);
    expect(darkEdge).toBeGreaterThan(0);
    backdrop.dispose();
  });

  it("окружение рисуется не больше чем пятью вызовами", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    let drawables = 0;
    backdrop.object.traverse((child) => {
      if ((child as THREE.Mesh).geometry) drawables += 1;
    });
    expect(drawables).toBeLessThanOrEqual(5);
    backdrop.dispose();
  });
});
