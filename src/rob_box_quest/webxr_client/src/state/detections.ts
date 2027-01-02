// Рамки детекций на главном экране (#6037): кадр потока person_detections и подписи — чистая логика.
//
// Консоль собирает события детектора робота (`/vision/hailo/events`) в кадры не чаще 5 Гц (`streams/detections.py`):
// MessagePack `{ts_ms, detections: [{id, cls, x, y, z, w, h, conf, name?, pid?}]}`, рамка — доли кадра камеры главного
// экрана (центр и размер). Подписи — по-русски, словарь классов как у личности
// (`rob_box_mcp_tools/perception_projection.py`, `COCO_RU`; сверку держит тест).

import { decodeMsgpackMap } from "../wire/msgpack";

export interface Detection {
  cls: string;
  /** Центр и размер рамки, доли кадра (y — вниз). */
  x: number;
  y: number;
  w: number;
  h: number;
  /** Уверенность 0..1. */
  conf: number;
  /** Расстояние, м; `null` — неизвестно. */
  distanceM: number | null;
  /** Узнанное лицо — имя. */
  name: string | null;
  /** Узнанное лицо — id человека в базе лиц (`embedding_id`): по нему карточка «кто перед роботом» (#5767). */
  personId: string | null;
}

/** Рамки старше этого без нового кадра — гаснут, мс (консоль шлёт пустой кадр через 1 с тишины, это — страховка). */
export const DETECTIONS_STALE_MS = 1500;
/** Рамок на экране не больше (консоль шлёт до 24). */
export const DETECTIONS_MAX = 24;

/** Классы детектора (COCO) по-русски — копия `COCO_RU` личности. */
export const COCO_RU: Readonly<Record<string, string>> = {
  "bicycle": "велосипед",
  "car": "машина",
  "motorcycle": "мотоцикл",
  "airplane": "самолёт",
  "bus": "автобус",
  "train": "поезд",
  "truck": "грузовик",
  "boat": "лодка",
  "traffic light": "светофор",
  "fire hydrant": "гидрант",
  "stop sign": "знак стоп",
  "parking meter": "паркомат",
  "bench": "скамейка",
  "bird": "птица",
  "cat": "кошка",
  "dog": "собака",
  "horse": "лошадь",
  "sheep": "овца",
  "cow": "корова",
  "elephant": "слон",
  "bear": "медведь",
  "zebra": "зебра",
  "giraffe": "жираф",
  "backpack": "рюкзак",
  "umbrella": "зонт",
  "handbag": "сумка",
  "tie": "галстук",
  "suitcase": "чемодан",
  "frisbee": "фрисби",
  "skis": "лыжи",
  "snowboard": "сноуборд",
  "sports ball": "мяч",
  "kite": "воздушный змей",
  "baseball bat": "бейсбольная бита",
  "baseball glove": "бейсбольная перчатка",
  "skateboard": "скейтборд",
  "surfboard": "сёрфборд",
  "tennis racket": "теннисная ракетка",
  "bottle": "бутылка",
  "wine glass": "бокал",
  "cup": "чашка",
  "fork": "вилка",
  "knife": "нож",
  "spoon": "ложка",
  "bowl": "миска",
  "banana": "банан",
  "apple": "яблоко",
  "sandwich": "сэндвич",
  "orange": "апельсин",
  "broccoli": "брокколи",
  "carrot": "морковь",
  "hot dog": "хот-дог",
  "pizza": "пицца",
  "donut": "пончик",
  "cake": "торт",
  "chair": "стул",
  "couch": "диван",
  "potted plant": "комнатное растение",
  "bed": "кровать",
  "dining table": "обеденный стол",
  "toilet": "унитаз",
  "tv": "телевизор",
  "laptop": "ноутбук",
  "mouse": "компьютерная мышь",
  "remote": "пульт",
  "keyboard": "клавиатура",
  "cell phone": "телефон",
  "microwave": "микроволновка",
  "oven": "духовка",
  "toaster": "тостер",
  "sink": "раковина",
  "refrigerator": "холодильник",
  "book": "книга",
  "clock": "часы",
  "vase": "ваза",
  "scissors": "ножницы",
  "teddy bear": "плюшевый мишка",
  "hair drier": "фен",
  "toothbrush": "зубная щётка",
  // не класс детектора: лицо, которое десять минут не шелохнулось (`rob_box_perception/portrait_watch.py`)
  "portrait": "лицо на картинке"
};

const EXTRA_RU: Readonly<Record<string, string>> = { person: "человек", face: "лицо" };

function num(value: unknown, fallback: number): number {
  return typeof value === "number" && Number.isFinite(value) ? value : fallback;
}

/** Кадр детекций; битый — `null`. */
export function parseDetections(payload: Uint8Array): Detection[] | null {
  const map = decodeMsgpackMap(payload);
  if (!map || !Array.isArray(map.detections)) return null;
  const out: Detection[] = [];
  for (const raw of map.detections) {
    if (raw === null || typeof raw !== "object" || Array.isArray(raw) || raw instanceof Uint8Array) continue;
    const d = raw as Record<string, unknown>;
    const w = num(d.w, 0);
    const h = num(d.h, 0);
    if (w <= 0 || h <= 0) continue;
    const z = num(d.z, -1);
    out.push({
      cls: typeof d.cls === "string" && d.cls ? d.cls : "?",
      x: Math.min(1, Math.max(0, num(d.x, 0.5))),
      y: Math.min(1, Math.max(0, num(d.y, 0.5))),
      w: Math.min(1, w),
      h: Math.min(1, h),
      conf: Math.min(1, Math.max(0, num(d.conf, 0))),
      distanceM: z > 0 ? z : null,
      name: typeof d.name === "string" && d.name ? d.name : null,
      personId: typeof d.pid === "string" && /^[0-9a-f][0-9a-f-]{7,63}$/.test(d.pid) ? d.pid : null
    });
    if (out.length >= DETECTIONS_MAX) break;
  }
  return out;
}

/** Подпись рамки: имя узнанного лица или класс по-русски (без процентов — подпись не меняется каждый кадр). */
export function detectionLabel(detection: Detection): string {
  if (detection.name) return detection.name;
  return EXTRA_RU[detection.cls] ?? COCO_RU[detection.cls] ?? detection.cls;
}
