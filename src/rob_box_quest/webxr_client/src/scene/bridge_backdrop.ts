// Открытое пространство мостика (issue #5663): небо, горизонт и палуба
// вместо комнаты со стенами.
//
// Зачем. Мостик был комнатой 11,6 × 9,12 м (bridge_shell.ts и
// bridge_walls.optimized.glb). Карта, лидар, путь и костмап рисуются без
// проверки глубины и на большом этаже уходят на десятки метров — дальше
// стен: дальний конец коридора и путь оказывались нарисованы поверх стены.
// Владелец (13.12.2026): «уберём стены… лучше будет открытое пространство».
//
// Что вместо стен:
//   * купол неба — тёмный зенит и слабое свечение у горизонта;
//   * звёзды — редкие точки выше горизонта (вид «stars» и «blackhole»);
//   * чёрная дыра вдалеке (вид «blackhole», по умолчанию; владелец 13.12.2026:
//     «нравится идея с чёрной дырой вдалеке, типа Гаргантюа»): чёрная тень,
//     светлое кольцо линзы вокруг неё и полоса аккреционного диска поперёк —
//     справа за плечом оператора, над горизонтом;
//   * палуба — тёмный диск до горизонта, в дымке уходит в цвет горизонта;
//   * сетка палубы — метр на метр у ног, гаснет к 10 м.
//
// Чего здесь нет нарочно:
//   * тонких линий вдали: линия в один пиксель у горизонта при повороте
//     головы мерцает — это рябь, а не украшение;
//   * предметов в пределах карты: карта едет под оператором, а мостик стоит;
//     неподвижный столб посреди карты читался бы препятствием.
//
// Всё процедурно: цвет на вершину, без текстур и без новых GLB — до шести
// draw-вызовов вместо двух у оболочки со стенами, заливок текстур нет.

import * as THREE from "three";

/**
 * Вид окружения:
 *   «void»  — открытая палуба, небо без звёзд;
 *   «stars» — то же со звёздами;
 *   «blackhole» — звёзды и чёрная дыра вдалеке;
 *   «room»  — прежняя комната со стенами (для сравнения).
 */
export type BridgeSurroundings = "void" | "stars" | "blackhole" | "room";

export const BRIDGE_SURROUNDINGS: readonly BridgeSurroundings[] = ["void", "stars", "blackhole", "room"];

/** Вид по умолчанию — выбор владельца (13.12.2026). */
export const DEFAULT_SURROUNDINGS: BridgeSurroundings = "blackhole";

/** `?env=room` и т.п. в адресе страницы; неизвестное значение — вид по умолчанию. */
export function surroundingsFromSearch(search: string): BridgeSurroundings {
  const value = (new URLSearchParams(search).get("env") ?? "").toLowerCase();
  return BRIDGE_SURROUNDINGS.find((kind) => kind === value) ?? DEFAULT_SURROUNDINGS;
}

/** Радиус купола неба, м. Дальняя плоскость камеры должна быть дальше. */
export const SKY_RADIUS_M = 120;
/** Дальняя плоскость камеры в открытом пространстве, м. */
export const OPEN_CAMERA_FAR_M = 150;
/** Радиус палубы, м: край скрыт дымкой и лежит под куполом. */
export const DECK_RADIUS_M = 110;
/** Дымка: до `near` предметы мостика не тронуты, к `far` палуба уходит в цвет горизонта. */
export const OPEN_FOG = { near: 8, far: 70 } as const;

export const SKY_COLORS = {
  zenith: 0x04060a,
  horizon: 0x0f2a38,
  deck: 0x14181f,
  gridLine: 0x39424d,
  star: 0xcfe6ff,
  // Свечение у чёрной дыры: от белого накала у кольца к тёмно-рыжему по краю — тёплое пятно на холодном небе.
  holeGlowCore: 0xfff0d2,
  holeGlowWarm: 0xff9a3a,
  holeGlowDeep: 0x8a2c08
} as const;

/** Насколько высоко поднимается свечение горизонта, градусы (спад по Гауссу). */
export const HORIZON_GLOW_DEG = 13;

function mix(a: THREE.Color, b: THREE.Color, t: number): THREE.Color {
  return a.clone().lerp(b, Math.min(1, Math.max(0, t)));
}

/**
 * Цвет неба на возвышении `elevationDeg`. Ниже горизонта — цвет горизонта:
 * туда же в дымке уходит палуба, шва между ними нет.
 */
export function skyColorAt(elevationDeg: number): THREE.Color {
  const e = Math.max(0, elevationDeg);
  const glow = Math.exp(-((e / HORIZON_GLOW_DEG) ** 2));
  return mix(new THREE.Color(SKY_COLORS.zenith), new THREE.Color(SKY_COLORS.horizon), glow);
}

/** Детерминированный генератор (mulberry32): звёзды стоят одинаково в каждом сеансе. */
function seededRandom(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export interface Star {
  /** Единичное направление от оператора. */
  x: number;
  y: number;
  z: number;
  /** Яркость 0…1. */
  brightness: number;
}

/** Ниже этого возвышения звёзд нет: у горизонта их гасит свечение. */
export const STAR_MIN_ELEVATION_DEG = 7;

/** Звёзды: равномерно по небу выше `STAR_MIN_ELEVATION_DEG`, тусклых больше, чем ярких. */
export function starField(count: number, seed = 5663): Star[] {
  const random = seededRandom(seed);
  const minSin = Math.sin((STAR_MIN_ELEVATION_DEG * Math.PI) / 180);
  const stars: Star[] = [];
  for (let i = 0; i < count; i += 1) {
    const azimuth = random() * 2 * Math.PI;
    const y = minSin + random() * (1 - minSin);
    const horizontal = Math.sqrt(1 - y * y);
    stars.push({
      x: horizontal * Math.sin(azimuth),
      y,
      z: -horizontal * Math.cos(azimuth),
      brightness: 0.25 + 0.75 * random() ** 3
    });
  }
  return stars;
}

/**
 * Чёрная дыра вдалеке: где висит и как велика. Справа за плечом оператора — в рабочей зоне (экран, пульты, карта
 * под ногами) её нет, она видна, когда оператор оглядывается. Вся целиком над горизонтом и над поясом без звёзд.
 */
export const BLACK_HOLE = {
  azimuthDeg: 128,
  elevationDeg: 16,
  /** Угловой радиус тени, градусы. Диск тянется на `diskOuterRadii` таких радиусов в стороны. */
  shadowRadiusDeg: 2.6,
  distanceM: 100,
  /** Наклон диска к горизонту, градусы. */
  tiltDeg: 13,
  /** Диск виден почти с ребра: во столько раз он сплющен по вертикали. */
  diskFlatten: 0.085
} as const;

/** Ступень яркости: радиус в радиусах тени и яркость 0…1 на нём. Между ступенями — линейно. */
export interface GlowStop {
  radius: number;
  level: number;
}

/**
 * Кольцо линзы — свет дальней стороны диска, обогнувший дыру: ярче всего вплотную к тени, наружу гаснет в ноль.
 * Полуширина яркой части — десятая радиуса тени: в шлеме это около 6 пикселей, не линия в один пиксель.
 */
export const LENS_RING_STOPS: readonly GlowStop[] = [
  { radius: 0.94, level: 0 },
  { radius: 1.0, level: 0.6 },
  { radius: 1.07, level: 1 },
  { radius: 1.2, level: 0.5 },
  { radius: 1.5, level: 0.16 },
  { radius: 2.0, level: 0 }
];

/** Аккреционный диск: слабый перед самой тенью, ярче всего у её края, к внешнему краю гаснет в ноль. */
export const ACCRETION_DISK_STOPS: readonly GlowStop[] = [
  { radius: 0.02, level: 0.55 },
  { radius: 1.1, level: 0.85 },
  { radius: 1.6, level: 1 },
  { radius: 2.5, level: 0.5 },
  { radius: 3.4, level: 0.16 },
  { radius: 4.2, level: 0 }
];

/** Яркость кольца линзы по углу (0 — вправо, π/2 — вверх): дуга над тенью ярче дуги под ней. */
export function lensRingAngular(thetaRad: number): number {
  return 0.62 + 0.38 * Math.sin(thetaRad);
}

/** Яркость диска по углу: сторона, что летит к наблюдателю (левая), ярче уходящей — как у настоящего диска. */
export function accretionDiskAngular(thetaRad: number): number {
  return 0.72 - 0.28 * Math.cos(thetaRad);
}

/** Цвет свечения по яркости 0…1: тёмно-рыжий → оранжевый → почти белый, и в ноль — в чёрный (свет складывается). */
export function holeGlowColor(level: number): THREE.Color {
  const k = Math.min(1, Math.max(0, level));
  const deep = new THREE.Color(SKY_COLORS.holeGlowDeep);
  const warm = new THREE.Color(SKY_COLORS.holeGlowWarm);
  const core = new THREE.Color(SKY_COLORS.holeGlowCore);
  const hue = k < 0.5 ? mix(deep, warm, k / 0.5) : mix(warm, core, (k - 0.5) / 0.5);
  return hue.multiplyScalar(k);
}

function createSkyDome(): THREE.Mesh {
  const geometry = new THREE.SphereGeometry(SKY_RADIUS_M, 32, 24);
  const position = geometry.getAttribute("position");
  const colors = new Float32Array(position.count * 3);
  for (let i = 0; i < position.count; i += 1) {
    const elevation = (Math.asin(Math.min(1, Math.max(-1, position.getY(i) / SKY_RADIUS_M))) * 180) / Math.PI;
    const color = skyColorAt(elevation);
    colors.set([color.r, color.g, color.b], i * 3);
  }
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geometry.deleteAttribute("uv");
  geometry.deleteAttribute("normal");
  const material = new THREE.MeshBasicMaterial({
    vertexColors: true,
    side: THREE.BackSide,
    fog: false,
    toneMapped: false,
    depthWrite: false
  });
  const dome = new THREE.Mesh(geometry, material);
  dome.name = "bridge_sky";
  dome.renderOrder = -10; // небо рисуется первым, всё остальное — поверх
  dome.frustumCulled = false;
  return dome;
}

function createStars(count: number): THREE.Points {
  const stars = starField(count);
  const positions = new Float32Array(stars.length * 3);
  const colors = new Float32Array(stars.length * 3);
  const base = new THREE.Color(SKY_COLORS.star);
  stars.forEach((star, i) => {
    const r = SKY_RADIUS_M * 0.98;
    positions.set([star.x * r, star.y * r, star.z * r], i * 3);
    colors.set([base.r * star.brightness, base.g * star.brightness, base.b * star.brightness], i * 3);
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  const material = new THREE.PointsMaterial({
    size: 2,
    sizeAttenuation: false,
    vertexColors: true,
    fog: false,
    toneMapped: false,
    depthWrite: false,
    blending: THREE.AdditiveBlending,
    transparent: true
  });
  const points = new THREE.Points(geometry, material);
  points.name = "bridge_stars";
  points.renderOrder = -9;
  points.frustumCulled = false;
  return points;
}

/**
 * Лента вокруг центра: кольца по ступеням яркости, цвет на вершину. `flatten` сплющивает ленту по вертикали
 * (диск с ребра). Вершины и индексы дописываются в общие массивы — кольцо линзы и диск рисуются одним вызовом.
 */
function appendGlowBand(
  positions: number[],
  colors: number[],
  indices: number[],
  stops: readonly GlowStop[],
  angular: (thetaRad: number) => number,
  shadowRadius: number,
  flatten: number,
  segments = 96
): void {
  const base = positions.length / 3;
  const rings = stops.length;
  for (let step = 0; step <= segments; step += 1) {
    const theta = (step / segments) * 2 * Math.PI;
    const weight = angular(theta);
    for (const stop of stops) {
      const r = stop.radius * shadowRadius;
      positions.push(r * Math.cos(theta), r * Math.sin(theta) * flatten, 0);
      const color = holeGlowColor(stop.level * weight);
      colors.push(color.r, color.g, color.b);
    }
  }
  for (let step = 0; step < segments; step += 1) {
    for (let ring = 0; ring < rings - 1; ring += 1) {
      const a = base + step * rings + ring;
      const b = a + rings;
      indices.push(a, b, a + 1, b, b + 1, a + 1);
    }
  }
}

/** Чёрная дыра: тень и свечение на плоскости, повёрнутой к оператору. */
function createBlackHole(): THREE.Group {
  const rad = Math.PI / 180;
  const azimuth = BLACK_HOLE.azimuthDeg * rad;
  const elevation = BLACK_HOLE.elevationDeg * rad;
  const center = new THREE.Vector3(
    Math.cos(elevation) * Math.sin(azimuth),
    Math.sin(elevation),
    -Math.cos(elevation) * Math.cos(azimuth)
  ).multiplyScalar(BLACK_HOLE.distanceM);
  const shadowRadius = BLACK_HOLE.distanceM * Math.tan(BLACK_HOLE.shadowRadiusDeg * rad);

  const shadowGeometry = new THREE.CircleGeometry(shadowRadius, 64);
  shadowGeometry.deleteAttribute("uv");
  shadowGeometry.deleteAttribute("normal");
  // transparent: three.js рисует непрозрачное раньше прозрачного при любом renderOrder, а звёзды — прозрачные
  // (складываются с небом). Непрозрачная тень легла бы под них, и звёзды светили бы сквозь дыру.
  const shadow = new THREE.Mesh(
    shadowGeometry,
    new THREE.MeshBasicMaterial({
      color: 0x000000,
      fog: false,
      toneMapped: false,
      depthWrite: false,
      transparent: true
    })
  );
  shadow.name = "bridge_blackhole_shadow";
  shadow.renderOrder = -8; // после звёзд (-9): за тенью звёзд нет
  shadow.frustumCulled = false;

  const positions: number[] = [];
  const colors: number[] = [];
  const indices: number[] = [];
  appendGlowBand(positions, colors, indices, LENS_RING_STOPS, lensRingAngular, shadowRadius, 1);
  appendGlowBand(positions, colors, indices, ACCRETION_DISK_STOPS, accretionDiskAngular, shadowRadius, BLACK_HOLE.diskFlatten);
  const glowGeometry = new THREE.BufferGeometry();
  glowGeometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(positions), 3));
  glowGeometry.setAttribute("color", new THREE.BufferAttribute(new Float32Array(colors), 3));
  glowGeometry.setIndex(indices);
  const glow = new THREE.Mesh(
    glowGeometry,
    new THREE.MeshBasicMaterial({
      vertexColors: true,
      fog: false,
      toneMapped: false,
      depthWrite: false,
      transparent: true,
      blending: THREE.AdditiveBlending,
      side: THREE.DoubleSide
    })
  );
  glow.name = "bridge_blackhole_glow";
  glow.renderOrder = -7; // свет складывается с небом и ложится поверх тени: полоса диска идёт перед дырой
  glow.frustumCulled = false;

  const hole = new THREE.Group();
  hole.name = "bridge_blackhole";
  hole.add(shadow, glow);
  hole.position.copy(center);
  // Плоскость смотрит на оператора; затем диск наклонён к горизонту.
  hole.lookAt(0, 0, 0);
  hole.rotateZ(BLACK_HOLE.tiltDeg * rad);
  return hole;
}

/** Палуба: тёмный диск до горизонта; в цвет горизонта его уводит дымка сцены. */
function createDeck(): THREE.Mesh {
  const geometry = new THREE.CircleGeometry(DECK_RADIUS_M, 64);
  const material = new THREE.MeshStandardMaterial({ color: SKY_COLORS.deck, roughness: 0.95, metalness: 0 });
  const deck = new THREE.Mesh(geometry, material);
  deck.name = "bridge_deck";
  deck.rotation.x = -Math.PI / 2;
  return deck;
}

/** Где сетка палубы начинает гаснуть и где её уже нет, м от оператора. */
export const DECK_GRID_FADE = { from: 5, to: 10 } as const;

/**
 * Вершины сетки палубы: линии через метр, порезанные на метровые отрезки,
 * с яркостью 0…1 на вершину — к `DECK_GRID_FADE.to` сетка гаснет в ноль.
 * Чистая функция: тест проверяет, что у сетки нет резкого края.
 */
export function deckGridVertices(halfSize = 10): { positions: number[]; fade: number[] } {
  const positions: number[] = [];
  const fade: number[] = [];
  const brightness = (x: number, z: number): number =>
    1 - THREE.MathUtils.smoothstep(Math.hypot(x, z), DECK_GRID_FADE.from, DECK_GRID_FADE.to);
  const push = (x: number, z: number): void => {
    positions.push(x, 0, z);
    fade.push(brightness(x, z));
  };
  for (let line = -halfSize; line <= halfSize; line += 1) {
    for (let step = -halfSize; step < halfSize; step += 1) {
      push(line, step);
      push(line, step + 1);
      push(step, line);
      push(step + 1, line);
    }
  }
  return { positions, fade };
}

function createDeckGrid(): THREE.LineSegments {
  const { positions, fade } = deckGridVertices();
  const line = new THREE.Color(SKY_COLORS.gridLine);
  const deck = new THREE.Color(SKY_COLORS.deck);
  const colors = new Float32Array(fade.length * 3);
  fade.forEach((k, i) => {
    const color = mix(deck, line, k);
    colors.set([color.r, color.g, color.b], i * 3);
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(positions), 3));
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  const grid = new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ vertexColors: true, toneMapped: false }));
  grid.name = "bridge_deck_grid";
  grid.position.y = 0.002;
  return grid;
}

export interface BridgeBackdropHandle {
  object: THREE.Group;
  /** Цвет дымки сцены и фона: цвет горизонта. */
  fogColor: number;
  dispose(): void;
}

/** Сколько звёзд на небе. */
export const STAR_COUNT = 420;

/** Открытое пространство вокруг мостика. Для вида «room» не создаётся. */
export function createBridgeBackdrop(kind: Exclude<BridgeSurroundings, "room">): BridgeBackdropHandle {
  const object = new THREE.Group();
  object.name = "bridge_backdrop";
  object.add(createSkyDome(), createDeck(), createDeckGrid());
  if (kind === "stars" || kind === "blackhole") object.add(createStars(STAR_COUNT));
  if (kind === "blackhole") object.add(createBlackHole());
  return {
    object,
    fogColor: SKY_COLORS.horizon,
    dispose(): void {
      object.traverse((child) => {
        const mesh = child as THREE.Mesh;
        mesh.geometry?.dispose?.();
        (mesh.material as THREE.Material | undefined)?.dispose?.();
      });
    }
  };
}
