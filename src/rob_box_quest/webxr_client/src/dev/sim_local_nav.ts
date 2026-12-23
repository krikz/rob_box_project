// Слои местной навигации в симуляторе мостика (issue #5660): локальный
// костмап и траектория контроллера, как их отдаёт Nav2 на роботе.
//
// Зеркало серверной стороны (rob_box_quest/streams/local_nav.py) и
// настроек Nav2 (docker/main/config/nav2/nav2_params.yaml, local_costmap):
//   * окно 5×5 м вокруг робота, клетка 0,05 м, оси — по кадру `odom`;
//   * препятствия — из скана лидара не дальше 2,5 м (obstacle_max_range);
//   * раздутие: до вписанного радиуса 0,3225 м цена 99, дальше спад
//     252·exp(−3·(d − 0,3225)) до радиуса 0,57 м;
//   * цена клетки — как в OccupancyGrid у Costmap2DPublisher: 0 свободно,
//     1…98 раздутие, 99 вписанный радиус, 100 препятствие;
//   * траектория — выкат текущей команды (v, w) на 1,5 с (sim_time DWB).
//
// Кадр `odom` в симуляторе нарочно не совпадает с `map`: он сдвинут и
// повёрнут. Если клиент положит слой по позе из чужого кадра, костмап в
// симуляторе съедет со стен — ошибку видно глазами, а не только в тесте.
//
// Чистый модуль (без DOM/Three.js).

import { lidarPose, type SimScan } from "./sim_world";

export interface SimPose {
  x: number;
  y: number;
  yaw: number;
}

/** Где начало кадра `odom` симулятора лежит в `map`. */
export const SIM_ODOM_IN_MAP: Readonly<SimPose> = Object.freeze({ x: 1.2, y: -0.7, yaw: 0.4 });

export const LOCAL_COSTMAP_SIZE_M = 5;
export const LOCAL_COSTMAP_RESOLUTION_M = 0.05;
export const OBSTACLE_MAX_RANGE_M = 2.5;
export const INSCRIBED_RADIUS_M = 0.3225;
export const INFLATION_RADIUS_M = 0.57;
export const COST_SCALING_FACTOR = 3.0;
/** Горизонт траектории контроллера, с (sim_time DWB). */
export const LOCAL_PLAN_HORIZON_S = 1.5;
const LOCAL_PLAN_STEP_S = 0.1;

/** Поза в `map` → поза в `odom` симулятора. */
export function mapPoseToOdom(pose: SimPose, odomInMap: SimPose = SIM_ODOM_IN_MAP): SimPose {
  const dx = pose.x - odomInMap.x;
  const dy = pose.y - odomInMap.y;
  const c = Math.cos(odomInMap.yaw);
  const s = Math.sin(odomInMap.yaw);
  return { x: c * dx + s * dy, y: -s * dx + c * dy, yaw: pose.yaw - odomInMap.yaw };
}

/** Точка в `odom` симулятора → точка в `map` (обратное к `mapPoseToOdom`). */
export function odomPointToMap(p: { x: number; y: number }, odomInMap: SimPose = SIM_ODOM_IN_MAP): { x: number; y: number } {
  const c = Math.cos(odomInMap.yaw);
  const s = Math.sin(odomInMap.yaw);
  return { x: odomInMap.x + c * p.x - s * p.y, y: odomInMap.y + s * p.x + c * p.y };
}

/**
 * Траектория контроллера: куда робот приедет за `LOCAL_PLAN_HORIZON_S`, если
 * команда (v, w) не изменится. Точки — в кадре позы. Стоящий робот
 * траектории не даёт (контроллер молчит) — пустой массив.
 */
export function simLocalPlan(pose: SimPose, v: number, w: number): Array<{ x: number; y: number }> {
  if (Math.abs(v) < 0.01 && Math.abs(w) < 0.01) return [];
  const points = [{ x: pose.x, y: pose.y }];
  let { x, y, yaw } = pose;
  for (let t = LOCAL_PLAN_STEP_S; t <= LOCAL_PLAN_HORIZON_S + 1e-9; t += LOCAL_PLAN_STEP_S) {
    yaw += w * LOCAL_PLAN_STEP_S;
    x += v * Math.cos(yaw) * LOCAL_PLAN_STEP_S;
    y += v * Math.sin(yaw) * LOCAL_PLAN_STEP_S;
    points.push({ x, y });
  }
  return points;
}

/** Цена клетки на расстоянии `distanceM` от препятствия (0 — сама клетка препятствия). */
export function inflationCost(distanceM: number): number {
  if (distanceM <= 0) return 100;
  if (distanceM <= INSCRIBED_RADIUS_M) return 99;
  if (distanceM > INFLATION_RADIUS_M) return 0;
  const raw = 252 * Math.exp(-COST_SCALING_FACTOR * (distanceM - INSCRIBED_RADIUS_M));
  return Math.max(1, Math.min(98, 1 + Math.round((97 * (raw - 1)) / 251)));
}

export interface SimLocalCostmap {
  resolution: number;
  width: number;
  height: number;
  /** Нижний левый угол окна в кадре `odom`. */
  originX: number;
  originY: number;
  /** Построчно от (originX, originY): 0…100. */
  cells: Uint8Array;
}

interface KernelCell {
  dx: number;
  dy: number;
  cost: number;
}

let inflationKernel: KernelCell[] | null = null;

function kernel(): KernelCell[] {
  if (inflationKernel) return inflationKernel;
  const reach = Math.ceil(INFLATION_RADIUS_M / LOCAL_COSTMAP_RESOLUTION_M);
  const cells: KernelCell[] = [];
  for (let dy = -reach; dy <= reach; dy += 1) {
    for (let dx = -reach; dx <= reach; dx += 1) {
      const cost = inflationCost(Math.hypot(dx, dy) * LOCAL_COSTMAP_RESOLUTION_M);
      if (cost > 0) cells.push({ dx, dy, cost });
    }
  }
  inflationKernel = cells;
  return cells;
}

/**
 * Локальный костмап из скана лидара. `pose` — поза робота в `odom`; окно
 * стоит по осям `odom` и привязано к сетке клеток, как rolling_window Nav2.
 */
export function simLocalCostmap(pose: SimPose, scan: SimScan): SimLocalCostmap {
  const resolution = LOCAL_COSTMAP_RESOLUTION_M;
  const side = Math.round(LOCAL_COSTMAP_SIZE_M / resolution);
  const originX = Math.floor((pose.x - LOCAL_COSTMAP_SIZE_M / 2) / resolution) * resolution;
  const originY = Math.floor((pose.y - LOCAL_COSTMAP_SIZE_M / 2) / resolution) * resolution;
  const cells = new Uint8Array(side * side);
  const stamp = kernel();
  const lidar = lidarPose(pose);
  for (let i = 0; i < scan.ranges.length; i += 1) {
    const range = scan.ranges[i];
    if (!Number.isFinite(range) || range < scan.rangeMin || range > OBSTACLE_MAX_RANGE_M) continue;
    const angle = lidar.yaw + scan.angleMin + i * scan.angleIncrement;
    const cx = Math.floor((lidar.x + range * Math.cos(angle) - originX) / resolution);
    const cy = Math.floor((lidar.y + range * Math.sin(angle) - originY) / resolution);
    if (cx < 0 || cy < 0 || cx >= side || cy >= side) continue;
    if (cells[cy * side + cx] === 100) continue; // эту клетку уже раздули
    for (const k of stamp) {
      const x = cx + k.dx;
      const y = cy + k.dy;
      if (x < 0 || y < 0 || x >= side || y >= side) continue;
      const index = y * side + x;
      if (cells[index] < k.cost) cells[index] = k.cost;
    }
  }
  return { resolution, width: side, height: side, originX, originY, cells };
}
