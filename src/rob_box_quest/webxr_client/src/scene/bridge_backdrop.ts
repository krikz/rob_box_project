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
//   * чёрная дыра — тень и линзированный диск за спиной оператора (#5784);
//   * палуба — тёмный диск до горизонта, в дымке уходит в цвет горизонта;
//   * сетка палубы — метр на метр у ног, гаснет к 10 м.
//
// Чего здесь нет нарочно:
//   * тонких линий вдали: линия в один пиксель у горизонта при повороте
//     головы мерцает — это рябь, а не украшение;
//   * предметов в пределах карты: карта едет под оператором, а мостик стоит;
//     неподвижный столб посреди карты читался бы препятствием.
//
// Всё процедурно, без текстур и без новых GLB — до пяти
// draw-вызовов вместо двух у оболочки со стенами, заливок текстур нет.

import * as THREE from "three";
import { shadowEdge, SHADOW_CENTER, traceDisk } from "./kerr_disk";

/**
 * Вид окружения:
 *   «void»  — открытая палуба, небо без звёзд;
 *   «stars» — то же со звёздами;
 *   «blackhole» — звёзды и чёрная дыра;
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
  star: 0xcfe6ff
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

/** В просвете за спиной оператора, между боковыми панелями и потолочным экраном. */
export const BLACK_HOLE = {
  azimuthDeg: 179,
  elevationDeg: 21.8,
  shadowRadiusDeg: 13.1,
  distanceM: 68,
  latitudeDeg: 3.7,
  rollDeg: 8
} as const;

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

function phase(ms: number, period: number): number {
  return ((ms % period) / period) * 2 * Math.PI;
}

/** Два периода обращения и мягкая пульсация. Отсчёт от монотонных часов, без накопления ошибки. */
export function blackHoleMotion(nowMs: number, out = new THREE.Vector3()): THREE.Vector3 {
  return out.set(phase(nowMs, 30000), phase(nowMs, 70000), 1 + 0.04 * Math.sin(phase(nowMs, 21000)));
}

/** +1 — взгляд сверху утром, 0 — с ребра в полдень, −1 — снизу вечером. Часы Москвы (UTC+3). */
export function diskView(unixMs: number): number {
  return Math.sin(phase(unixMs + 3 * 3600000, 86400000));
}

// Три ракурса рассчитаны заранее. Смешиваем интенсивности и красное смещение в вершинах.
// Целые угловые гармоники не дают скачка на шве и при переходе через 2π.
const glowVertex = `
  uniform vec3 orbit;
  uniform float view;
  attribute vec3 above;
  attribute vec3 edge;
  attribute vec3 below;
  attribute vec4 flow;
  varying vec4 light;
  void main() {
    vec3 ray = mix(edge, view > 0.0 ? above : below, abs(view));
    float theta = flow.x;
    float d = flow.y;
    float r = ray.y;
    float x = cos(theta) * d;
    float y = sin(theta) * d;
    float belt = smoothstep(0.10, 0.60, abs(y)) * (1.0 - smoothstep(1.48, 1.94, d));
    float inner = sin(3.0*(theta - orbit.x) + 10.0*d) + 0.6*sin(8.0*(theta - orbit.x) - 6.0*d);
    float outer = sin(2.0*(theta - orbit.y) - 8.0*d) + 0.5*sin(6.0*(theta - orbit.y) + 6.0*d);
    float filaments = sin(48.0*d + inner + 0.6*outer) * sin(18.0*d - 1.7*outer);
    float arc = 0.26*mix(inner, outer, smoothstep(6.0, 12.0, r)) + 0.36*filaments;
    float wind = 0.42*sin(2.0*x - 4.0*orbit.y + 4.0*y) + 0.31*sin(4.0*x - 6.0*orbit.x - 6.0*y);
    float stream = sin(30.0*y/(1.0+0.3*d) + wind) * sin(19.0*y - wind);
    float heat = 1.0 + flow.w * mix(0.84*wind + 0.52*stream, arc, belt);
    float e = ray.x * 9800.0 * heat * heat * orbit.z;
    float halo = max(0.0, d - 1.22);
    e *= mix(1.0, exp(-25.0 * halo * halo), 1.0 - exp(-7.0*y*y));
    float g = clamp(ray.z, 0.45, 1.4);
    vec3 rgb = vec3(6.5, 1.16*g, 0.28*g*g) * e;
    rgb = mix(rgb, vec3(7.0, 5.0, 3.2)*e, smoothstep(0.15, 0.55, abs(y)) * (1.0 - smoothstep(0.0, 0.026, abs(d-1.014))));
    rgb = rgb / (1.0 + rgb);
    light = vec4(rgb, max(flow.z, min(1.0, e * 4.0)));
    gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
  }
`;

const glowFragment = `
  varying vec4 light;
  void main() {
    gl_FragColor = light;
    #include <colorspace_fragment>
  }
`;

/** Соединяем соседние лучи. Ближе к полюсам ряд короче, край заканчивается веером. */
function connectRows(indices: number[], left: number[], right: number[]): void {
  for (let i = 1; i < Math.max(left.length, right.length); i++) {
    const a = left[Math.min(i - 1, left.length - 1)];
    const b = right[Math.min(i - 1, right.length - 1)];
    const c = left[Math.min(i, left.length - 1)];
    const d = right[Math.min(i, right.length - 1)];
    if (a !== c) indices.push(a, c, d, a + 1, d + 1, c + 1);
    if (b !== d && i > 1) indices.push(a, d, b, a + 1, b + 1, d + 1);
  }
}

/** Сетка лучей сгущается вдоль диска и вблизи критической кривой. Одна поверхность на весь эффект. */
function diskGeometry(): THREE.BufferGeometry {
  const positions: number[] = [], flow: number[] = [], indices: number[] = [];
  const edge: number[] = [], above: number[] = [], below: number[] = [];
  const segments = 176;
  const rings = [
    ...Array.from({ length: 29 }, (_, i) => i * 0.035),
    0.994, 1.002, 1.008, 1.014, 1.021, 1.032, 1.05, 1.075,
    ...Array.from({ length: 32 }, (_, i) => 1.10 + i * 0.025),
    ...Array.from({ length: 18 }, (_, i) => 1.9 + i * 0.06),
    ...Array.from({ length: 20 }, (_, i) => 3 + i * 0.15)
  ];
  const scale = THREE.MathUtils.degToRad(BLACK_HOLE.shadowRadiusDeg) / Math.sqrt(27);
  const distance = BLACK_HOLE.distanceM;
  const latitude = THREE.MathUtils.degToRad(BLACK_HOLE.latitudeDeg);
  // Симметрия экватора: нижняя половина для +широты совпадает с верхней для −широты.
  // Храним вершины парами. Внизу меняются местами ракурсы и порядок обхода треугольников.
  let previous: number[] = [];
  for (let i = 0; i <= segments / 2; i++) {
    const row: number[] = [];
    const t = (i / segments) * 2 * Math.PI;
    const rim = shadowEdge(t - 0.385 * Math.sin(2 * t));
    for (const d of rings) {
      const x = d * (rim.x - SHADOW_CENTER);
      const y = d * rim.y;
      const front = traceDisk(x + SHADOW_CENTER, y, 0);
      const top = traceDisk(x + SHADOW_CENTER, y, latitude);
      const bottom = traceDisk(x + SHADOW_CENTER, y, -latitude);
      row.push(positions.length / 3);
      // Проецируем на купол вокруг оператора, чтобы диск продолжался по бокам.
      const azimuth = x * scale, elevation = y * scale;
      const horizontal = distance * Math.cos(elevation);
      const dx = horizontal * Math.sin(azimuth), dy = distance * Math.sin(elevation);
      const dz = distance - horizontal * Math.cos(azimuth);
      positions.push(dx, dy, dz, dx, -dy, dz);
      const theta = Math.atan2(y, x), mask = d <= 1 ? 1 : 0;
      // Ближняя сторона светит и перед тенью. Сгустки видны только за её краем.
      const contrast = THREE.MathUtils.smoothstep(d, 1.04, 1.32);
      flow.push(theta, d, mask, contrast, -theta, d, mask, contrast);
      edge.push(front.light, front.radius, front.shift, front.light, front.radius, front.shift);
      above.push(top.light, top.radius, top.shift, bottom.light, bottom.radius, bottom.shift);
      below.push(bottom.light, bottom.radius, bottom.shift, top.light, top.radius, top.shift);
      if (y > 1.74 * Math.sqrt(27)) break; // один тёмный ряд за краем свечения
    }
    if (i > 0) connectRows(indices, previous, row);
    previous = row;
  }
  const geometry = new THREE.BufferGeometry();
  for (const [name, data] of Object.entries({ position: positions, flow, edge, above, below })) {
    geometry.setAttribute(name, new THREE.Float32BufferAttribute(data, name === "flow" ? 4 : 3));
  }
  geometry.setIndex(indices);
  return geometry;
}

function createBlackHole(orbit: THREE.Vector3, view: THREE.IUniform<number>): THREE.Group {
  const azimuth = THREE.MathUtils.degToRad(BLACK_HOLE.azimuthDeg);
  const elevation = THREE.MathUtils.degToRad(BLACK_HOLE.elevationDeg);
  const hole = new THREE.Group();
  hole.name = "bridge_blackhole";
  hole.position.setFromSphericalCoords(BLACK_HOLE.distanceM, Math.PI / 2 - elevation, Math.PI - azimuth);
  hole.rotation.set(elevation, -azimuth, THREE.MathUtils.degToRad(BLACK_HOLE.rollDeg * view.value), "YXZ");
  const material = new THREE.ShaderMaterial({
    uniforms: { orbit: { value: orbit }, view },
    vertexShader: glowVertex,
    fragmentShader: glowFragment,
    toneMapped: false,
    depthWrite: false,
    transparent: true,
    premultipliedAlpha: true
  });
  const glow = new THREE.Mesh(diskGeometry(), material);
  glow.name = "bridge_blackhole_glow";
  glow.renderOrder = -8; // после звёзд (-9), тень закрывает звёзды в том же проходе
  hole.add(glow);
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
  tick(nowMs: number, unixMs?: number): void;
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
  const orbit = kind === "blackhole" ? blackHoleMotion(0) : null;
  const view = { value: diskView(Date.now()) };
  const hole = orbit && createBlackHole(orbit, view);
  if (hole) object.add(hole);
  return {
    object,
    fogColor: SKY_COLORS.horizon,
    tick(nowMs, unixMs) {
      if (!orbit || !hole) return;
      blackHoleMotion(nowMs, orbit);
      view.value = diskView(unixMs ?? Date.now());
      hole.rotation.z = THREE.MathUtils.degToRad(BLACK_HOLE.rollDeg * view.value);
    },
    dispose(): void {
      object.traverse((child) => {
        const mesh = child as THREE.Mesh;
        mesh.geometry?.dispose?.();
        (mesh.material as THREE.Material | undefined)?.dispose?.();
      });
    }
  };
}
