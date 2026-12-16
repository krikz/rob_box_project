// Трассировка в единицах G = c = M = 1. Потенциалы Керра и экран удалённого наблюдателя:
// Gralla & Lupsasca, Lensing by Kerr Black Holes, §II, https://arxiv.org/abs/1910.12873.
// Один раз при сборке Vite. На GPU уходят значения интеграла по лучу, без цикла трассировки в кадре.
const SPIN = 0.6;
const A2 = SPIN * SPIN;
const HORIZON = 1 + Math.sqrt(1 - A2);
const prograde = 2 * (1 + Math.cos(2 * Math.acos(-SPIN) / 3));
const retrograde = 2 * (1 + Math.cos(2 * Math.acos(SPIN) / 3));

/** Критическая кривая для вида с ребра. Её параметр — радиус сферической фотонной орбиты. */
export function shadowEdge(angle: number) {
  const r = prograde + (retrograde - prograde) * (1 + Math.cos(angle)) / 2;
  const x = (r * r * (r - 3) + A2 * (r + 1)) / (SPIN * (r - 1));
  const q = r ** 3 * (4 * A2 - r * (r - 3) ** 2) / (A2 * (r - 1) ** 2);
  return { x, y: Math.sign(Math.sin(angle)) * Math.sqrt(Math.max(0, q)) };
}

export const SHADOW_CENTER = (shadowEdge(0).x + shadowEdge(Math.PI).x) / 2;

/** Частота на бесконечности относительно газа на прямой круговой орбите. */
function frequencyShift(u: number, lambda: number): number {
  const u32 = u * Math.sqrt(u);
  return Math.sqrt(1 - 3 * u + 2 * SPIN * u32) / (1 + (SPIN - lambda) * u32);
}

/**
 * Луч из (x,y) на экране. u = 1/r, m = cos(полярный угол). Вторые производные по времени Мино
 * из разделённых потенциалов позволяют пройти точки разворота без смены знака корня вручную.
 * Газ оптически тонкий. Толщина, границы диска и профиль излучения выбраны для мостика.
 */
export function traceDisk(x: number, y: number, latitude: number, step = 0.04) {
  const lambda = -x * Math.cos(latitude);
  const q = y * y + (x * x - A2) * Math.sin(latitude) ** 2;
  const k = A2 - lambda * lambda - q;
  const b = (lambda - SPIN) ** 2 + q;
  const radial = (u: number) => u * (k + u * (3 * b - 2 * A2 * q * u));
  const polar = (m: number) => m * (k - 2 * A2 * m * m);
  const h = step / Math.max(3, Math.hypot(x, y));
  let u = 0, du = 1, m = Math.sin(latitude), dm = y * Math.cos(latitude);
  let light = 0, radius = 0, shift = 0;
  // Рунге — Кутта — Нистрём. Ограничиваем число витков вблизи неустойчивой орбиты.
  for (let t = 0; t < 12; t += step) {
    const a0 = radial(u), a1 = radial(u + h * (du / 2 + h * a0 / 8));
    const a2 = radial(u + h * (du + h * a1 / 2));
    u += h * (du + h * (a0 + 2 * a1) / 6);
    du += h * (a0 + 4 * a1 + a2) / 6;
    if (u <= 0 || u >= 1 / HORIZON) break;
    const c0 = polar(m), c1 = polar(m + h * (dm / 2 + h * c0 / 8));
    const c2 = polar(m + h * (dm + h * c1 / 2));
    m += h * (dm + h * (c0 + 2 * c1) / 6);
    dm += h * (c0 + 4 * c1 + c2) / 6;
    if (u < 1 / 28 || u > 1 / 4.1 || Math.abs(m) > 0.17) continue;
    const r = 1 / u;
    const g = frequencyShift(u, lambda);
    const vertical = Math.exp(-0.5 * (m / 0.03) ** 2);
    const emission = (1 - 4.1 * u) * (1 - (r / 28) ** 2) ** 2 * u * u * u * u * u * 18;
    const intensity = h * (r * r + A2 * m * m) * vertical * emission * g ** 3;
    light += intensity;
    radius += intensity * r;
    shift += intensity * g;
  }
  return { light, radius: light ? radius / light : 0, shift: light ? shift / light : 0, captured: u >= 1 / HORIZON };
}

// Сетка сгущается вдоль диска и у критической кривой. Нижняя половина получается
// отражением верхней со сменой знака широты, поэтому храним только верхнюю.
export function bakeKerrDisk() {
  const segments = 128;
  const latitudeDeg = 3.7;
  const latitude = latitudeDeg * Math.PI / 180;
  const rings = [
    0, 0.024, 0.048, 0.072, 0.096, 0.12,
    ...Array.from({ length: 18 }, (_, i) => (i + 3) * 0.049),
    0.994, 1.002, 1.008, 1.014, 1.021, 1.032, 1.05, 1.075,
    ...Array.from({ length: 20 }, (_, i) => 1.10 + i * 0.04),
    ...Array.from({ length: 11 }, (_, i) => 1.9 + i * 0.10),
    ...Array.from({ length: 16 }, (_, i) => 3 + i * 0.19)
  ];
  const rows: number[] = [];
  const samples: number[] = [];
  for (let i = 0; i <= segments / 2; i++) {
    const t = (i / segments) * 2 * Math.PI;
    const rim = shadowEdge(t - 0.385 * Math.sin(2 * t));
    let count = 0;
    for (const d of rings) {
      const x = d * (rim.x - SHADOW_CENTER);
      const y = d * rim.y;
      samples.push(x, y, d);
      for (const angle of [0, latitude, -latitude]) {
        const ray = traceDisk(x + SHADOW_CENTER, y, angle);
        samples.push(ray.light, ray.radius, ray.shift);
      }
      count++;
      if (y > 1.74 * Math.sqrt(27)) break;
    }
    rows.push(count);
  }
  return { latitudeDeg, rows, samples: new Float32Array(samples) };
}
