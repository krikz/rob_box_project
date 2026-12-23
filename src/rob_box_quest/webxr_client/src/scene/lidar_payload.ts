// Парсер LiDAR 2D payload (документация: docs/architecture/meta-quest-api.md §4,
// реализация сервера: src/rob_box_quest/rob_box_quest/streams/lidar.py +
// protocol.topics.encode_lidar_2d).
//
// Формат (little-endian float32):
//   [8 × float32 header: angle_min, angle_max, angle_inc, range_min, range_max,
//                        time_increment, scan_time, n_points]
//   [n_points × float32 ranges]
//   [n_points × float32 intensities]
//
// ВНИМАНИЕ про n_points: заголовок целиком float32 — включая счётчик точек.
// Сервер пишет его как `float(n)` (`protocol/topics.py: _LIDAR_HEADER_FMT =
// "<ffffffff"`). Раньше клиент читал это поле как uint32 и получал битовое
// представление float'а (для n=450 → 1 138 163 712), после чего проверка
// длины payload'а всегда падала, parseLidar2d кидал LidarParseError, а
// LidarOverlay.ingestPayload молча его глотал — лидар не рисовался вообще.

export interface LidarHeader {
  angle_min: number;
  angle_max: number;
  angle_increment: number;
  range_min: number;
  range_max: number;
  time_increment: number;
  scan_time: number;
  n_points: number;
}

export interface LidarScan {
  header: LidarHeader;
  ranges: Float32Array;
  intensities: Float32Array;
}

const HEADER_FLOATS = 8;
const HEADER_BYTES = HEADER_FLOATS * 4;

export class LidarParseError extends Error {}

export function parseLidar2d(payload: Uint8Array): LidarScan {
  if (payload.length < HEADER_BYTES) {
    throw new LidarParseError(`payload too short for header: ${payload.length} < ${HEADER_BYTES}`);
  }
  const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const header: LidarHeader = {
    angle_min: view.getFloat32(0, true),
    angle_max: view.getFloat32(4, true),
    angle_increment: view.getFloat32(8, true),
    range_min: view.getFloat32(12, true),
    range_max: view.getFloat32(16, true),
    time_increment: view.getFloat32(20, true),
    scan_time: view.getFloat32(24, true),
    // float32, а не uint32 — см. шапку файла.
    n_points: Math.round(view.getFloat32(28, true))
  };
  if (!Number.isFinite(header.n_points) || header.n_points < 0) {
    throw new LidarParseError(`bad n_points: ${header.n_points}`);
  }
  const expected = HEADER_BYTES + header.n_points * 4 * 2;
  if (payload.length < expected) {
    throw new LidarParseError(
      `payload truncated: expected ${expected} bytes for ${header.n_points} points, got ${payload.length}`
    );
  }
  // Читаем через DataView, а не `new Float32Array(payload.buffer, offset)`:
  // payload — это subarray кадра после 5-байтового заголовка и LEB128-длины
  // (wire/protocol.ts decodeFrame), его byteOffset обычно НЕ кратен 4
  // (5 + 2 байта LEB = 7). Float32Array-вью на таком смещении бросает
  // RangeError, LidarOverlay.ingestPayload его глотает — и лидар молча
  // не рисовался. Всплыло на симуляторе мостика (#3149).
  const n = header.n_points;
  const ranges = new Float32Array(n);
  const intensities = new Float32Array(n);
  for (let i = 0; i < n; i += 1) {
    ranges[i] = view.getFloat32(HEADER_BYTES + i * 4, true);
    intensities[i] = view.getFloat32(HEADER_BYTES + n * 4 + i * 4, true);
  }
  return { header, ranges, intensities };
}

/**
 * Лидар стоит позади центра робота, м (`rob_box.xacro`: x = −0.170806; вбок — 0,3 мм, не считаем).
 * Одно число на всех, кто рисует скан: сцена мостика, карта пульта, симулятор. С URDF его сверяет
 * `test/unit/test_robot_eyes_camera.py`.
 */
export const LIDAR_OFFSET_Z_M = 0.170806;

// Преобразует LiDAR-scan в точки СЦЕНЫ (x, z) вокруг центра робота.
//
// Системы координат (это место раньше было перепутано — скан выходил
// повёрнутым на 90°, «перед робота» показывался справа от оператора):
//
//   ROS REP-103 (LaserScan): x — вперёд, y — влево, угол растёт против
//     часовой от +x. Точка луча: x_ros = r·cos(a), y_ros = r·sin(a).
//     Угол 0 — вперёд робота, а не лидара: курс, с которым лидар стоит
//     на корпусе, к углам уже прибавил сервер (streams/lidar.py).
//   three.js (сцена мостика): камера смотрит в −Z (там экран-стена),
//     +X — вправо от оператора, +Y — вверх.
//
// Значит «вперёд робота» = −Z сцены, «влево робота» = −X сцены:
//
//   x_scene = −y_ros = −r·sin(a)
//   z_scene = −x_ros = −r·cos(a) + LIDAR_OFFSET_Z_M
//
// Дальность мерится от лидара, а не от центра робота, поэтому прибавлен его сдвиг назад. Карта и
// путь считаются от центра: без сдвига стены скана стоят в 17 см от стен карты — так и было на
// карте пульта, пока сдвиг прибавляла одна сцена мостика.
//
// Так «что впереди робота» оказывается перед оператором — там же, где
// картинка фронтальной камеры на экране-стене.
export interface LidarPoint {
  /** X в координатах сцены (вправо от оператора). */
  x: number;
  /** Z в координатах сцены (−Z = вперёд, к экрану-стене). */
  z: number;
  range: number;
  intensity: number;
}

export function scanToFloorPoints(scan: LidarScan): LidarPoint[] {
  const { header, ranges, intensities } = scan;
  const out: LidarPoint[] = [];
  const { angle_min, angle_increment, range_min, range_max } = header;
  for (let i = 0; i < header.n_points; i += 1) {
    const r = ranges[i];
    if (!Number.isFinite(r) || r < range_min || r > range_max) continue;
    const a = angle_min + i * angle_increment;
    out.push({
      x: -r * Math.sin(a),
      z: -r * Math.cos(a) + LIDAR_OFFSET_Z_M,
      range: r,
      intensity: intensities[i] ?? 0
    });
  }
  return out;
}