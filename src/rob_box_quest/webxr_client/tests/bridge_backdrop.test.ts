// Открытое пространство мостика (issue #5663): небо, звёзды, палуба, сетка.

import { describe, it, expect } from "vitest";
import * as THREE from "three";
import {
  BRIDGE_SURROUNDINGS,
  DECK_GRID_FADE,
  DECK_RADIUS_M,
  DEFAULT_SURROUNDINGS,
  HORIZON_GLOW_DEG,
  ACCRETION_DISK_STOPS,
  BLACK_HOLE,
  LENS_RING_STOPS,
  OPEN_CAMERA_FAR_M,
  OPEN_FOG,
  SKY_COLORS,
  SKY_RADIUS_M,
  STAR_COUNT,
  STAR_MIN_ELEVATION_DEG,
  createBridgeBackdrop,
  accretionDiskAngular,
  deckGridVertices,
  holeGlowColor,
  lensRingAngular,
  skyColorAt,
  starField,
  surroundingsFromSearch
} from "../src/scene/bridge_backdrop";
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

  it("по умолчанию — чёрная дыра вдалеке: выбор владельца", () => {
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

describe("чёрная дыра вдалеке", () => {
  const halfWidthDeg = (radii: number): number => radii * BLACK_HOLE.shadowRadiusDeg;
  const lensOuter = LENS_RING_STOPS[LENS_RING_STOPS.length - 1].radius;
  const diskOuter = ACCRETION_DISK_STOPS[ACCRETION_DISK_STOPS.length - 1].radius;

  it("висит не в рабочей зоне: сбоку-сзади, целиком над горизонтом и над поясом без звёзд", () => {
    expect(Math.abs(BLACK_HOLE.azimuthDeg)).toBeGreaterThan(100);
    const bottom = BLACK_HOLE.elevationDeg - halfWidthDeg(lensOuter);
    expect(bottom).toBeGreaterThan(STAR_MIN_ELEVATION_DEG);
    // Диск наклонён: его край поднимается и опускается на sin(наклона) от своей полуширины.
    const diskDrop = halfWidthDeg(diskOuter) * Math.sin((BLACK_HOLE.tiltDeg * Math.PI) / 180);
    expect(BLACK_HOLE.elevationDeg - diskDrop).toBeGreaterThan(STAR_MIN_ELEVATION_DEG);
  });

  it("вдалеке, а не на полнеба: вся вместе не шире 25° и умещается до дальней плоскости камеры", () => {
    expect(2 * halfWidthDeg(diskOuter)).toBeLessThan(25);
    expect(2 * halfWidthDeg(diskOuter)).toBeGreaterThan(12);
    const edge = BLACK_HOLE.distanceM * (1 + Math.tan((halfWidthDeg(diskOuter) * Math.PI) / 180));
    expect(edge).toBeLessThan(OPEN_CAMERA_FAR_M);
  });

  it("свечение гаснет в ноль по обоим краям кольца и по краю диска: резких краёв нет", () => {
    expect(LENS_RING_STOPS[0].level).toBe(0);
    expect(LENS_RING_STOPS[LENS_RING_STOPS.length - 1].level).toBe(0);
    expect(ACCRETION_DISK_STOPS[ACCRETION_DISK_STOPS.length - 1].level).toBe(0);
    expect(holeGlowColor(0).getHex()).toBe(0x000000);
  });

  it("кольцо линзы — не линия в один пиксель: яркая часть шире 0,2° (в шлеме около 5 пикселей)", () => {
    // Ширина на половине яркости: между ступенями яркость меняется линейно.
    const crossings: number[] = [];
    for (let index = 0; index < LENS_RING_STOPS.length - 1; index += 1) {
      const a = LENS_RING_STOPS[index];
      const b = LENS_RING_STOPS[index + 1];
      if ((a.level - 0.5) * (b.level - 0.5) <= 0 && a.level !== b.level) {
        crossings.push(a.radius + ((0.5 - a.level) / (b.level - a.level)) * (b.radius - a.radius));
      }
    }
    expect(crossings.length).toBeGreaterThanOrEqual(2);
    const widthDeg = (Math.max(...crossings) - Math.min(...crossings)) * BLACK_HOLE.shadowRadiusDeg;
    expect(widthDeg).toBeGreaterThan(0.2);
  });

  it("ярче всего кольцо вплотную к тени, а диск — у её края", () => {
    const peak = (stops: typeof LENS_RING_STOPS) => stops.reduce((best, stop) => (stop.level > best.level ? stop : best));
    expect(peak(LENS_RING_STOPS).radius).toBeGreaterThan(1);
    expect(peak(LENS_RING_STOPS).radius).toBeLessThan(1.15);
    expect(peak(ACCRETION_DISK_STOPS).radius).toBeGreaterThan(1.2);
    expect(peak(ACCRETION_DISK_STOPS).radius).toBeLessThan(2);
  });

  it("дуга над тенью ярче дуги под ней; сторона диска, летящая к наблюдателю, ярче уходящей", () => {
    expect(lensRingAngular(Math.PI / 2)).toBeGreaterThan(lensRingAngular(-Math.PI / 2));
    expect(lensRingAngular(-Math.PI / 2)).toBeGreaterThan(0.15);
    expect(accretionDiskAngular(Math.PI)).toBeGreaterThan(accretionDiskAngular(0));
    for (let step = 0; step < 16; step += 1) {
      const theta = (step / 16) * 2 * Math.PI;
      expect(lensRingAngular(theta)).toBeLessThanOrEqual(1);
      expect(accretionDiskAngular(theta)).toBeLessThanOrEqual(1);
      expect(accretionDiskAngular(theta)).toBeGreaterThan(0);
    }
  });

  it("цвет свечения: от тёмно-рыжего к почти белому, тёплый на холодном небе", () => {
    const dim = holeGlowColor(0.3);
    const bright = holeGlowColor(1);
    expect(bright.getHex()).toBe(SKY_COLORS.holeGlowCore);
    expect(dim.r).toBeGreaterThan(dim.b);
    expect(bright.r + bright.g + bright.b).toBeGreaterThan(dim.r + dim.g + dim.b);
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
    const shadow = hole.getObjectByName("bridge_blackhole_shadow") as THREE.Mesh;
    expect((shadow.material as THREE.MeshBasicMaterial).color.getHex()).toBe(0x000000);
    const glow = hole.getObjectByName("bridge_blackhole_glow") as THREE.Mesh;
    expect((glow.material as THREE.Material).blending).toBe(THREE.AdditiveBlending);
    expect(glow.renderOrder).toBeGreaterThan(shadow.renderOrder);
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
    for (const name of ["bridge_sky", "bridge_stars", "bridge_blackhole_shadow", "bridge_blackhole_glow"]) {
      const object = backdrop.object.getObjectByName(name) as THREE.Mesh;
      expect(object.renderOrder, name).toBeLessThan(0);
      expect((object.material as THREE.Material).depthWrite, name).toBe(false);
      expect((object.material as THREE.Material & { fog: boolean }).fog, name).toBe(false);
    }
    expect(backdrop.fogColor).toBe(SKY_COLORS.horizon);
    backdrop.dispose();
  });

  it("звёзды за тенью не видны: тень рисуется в том же проходе, что и звёзды, и после них; свечение — после тени", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    const stars = backdrop.object.getObjectByName("bridge_stars") as THREE.Points;
    const shadow = backdrop.object.getObjectByName("bridge_blackhole_shadow") as THREE.Mesh;
    const glow = backdrop.object.getObjectByName("bridge_blackhole_glow") as THREE.Mesh;
    // three.js рисует непрозрачное раньше прозрачного при любом renderOrder: порядок сравним только внутри прохода.
    expect((stars.material as THREE.Material).transparent).toBe(true);
    expect((shadow.material as THREE.Material).transparent).toBe(true);
    expect((glow.material as THREE.Material).transparent).toBe(true);
    expect((shadow.material as THREE.Material).opacity).toBe(1);
    expect(shadow.renderOrder).toBeGreaterThan(stars.renderOrder);
    expect(glow.renderOrder).toBeGreaterThan(shadow.renderOrder);
    backdrop.dispose();
  });

  it("окружение рисуется не больше чем шестью вызовами", () => {
    const backdrop = createBridgeBackdrop("blackhole");
    let drawables = 0;
    backdrop.object.traverse((child) => {
      if ((child as THREE.Mesh).geometry) drawables += 1;
    });
    expect(drawables).toBeLessThanOrEqual(6);
    backdrop.dispose();
  });
});
