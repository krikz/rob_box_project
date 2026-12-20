"""Topic registry + payload-кодеки rob_box_quest.

Источник истины: docs/architecture/meta-quest-api.md §4 +
:mod:`rob_box_core.bridge_protocol` (single source of truth, voice-vr 07
/ issue #2192). ``TOPIC_IDS`` тут — re-export из каталога; payload-кодеки
(:func:`encode_lidar_2d`, :func:`encode_robot_status`,
:func:`encode_person_detections`, :func:`encode_voice_state`) — это
чистая логика сериализации и остаётся здесь.

Этот модуль — чистая логика без зависимостей от ROS/Zenoh. Все форматы —
ровно те, что в meta-quest-api.md. Phase 2/3 расширят payload'ы
(person_detections, lidar_3d) без поломки существующих контрактов.
"""

from __future__ import annotations

import struct
from typing import Any, Sequence

import msgpack

# [voice-vr 07] / issue #2192: ``TOPIC_IDS`` — re-export из
# rob_box_core.bridge_protocol. Раньше объявлялся здесь как литерал-dict
# из 8 записей, что приводило к расхождению с ``streams/registry.py``
# (9 записей, частично пересекающихся) и с потолочными/передними
# камерами, появившимися после Phase 1.4 v2.
# Канон — ``bridge_protocol.STREAMS``; legacy-импортеры
# (``from rob_box_quest.protocol.topics import TOPIC_IDS``) получают
# тот же объект.
from rob_box_core.bridge_protocol import STREAMS as _BRIDGE_STREAMS
from rob_box_core.bridge_protocol import TOPIC_IDS  # noqa: F401  (re-export)


# --- lidar_2d payload (meta-quest-api.md §4) -----------------------------
# Формат: little-endian float32
#   [angle_min, angle_max, angle_inc, range_min, range_max,
#    time_increment, scan_time, n_points]
# + n_points × float32 ranges
# + n_points × float32 intensities
# Соответствует sensor_msgs/LaserScan.
_LIDAR_HEADER_FMT = "<ffffffff"  # 8 × float32 LE = 32 байта
_LIDAR_HEADER_STRUCT = struct.Struct(_LIDAR_HEADER_FMT)


def encode_lidar_2d(
    *,
    angle_min: float,
    angle_max: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    time_increment: float,
    scan_time: float,
    ranges: Sequence[float],
    intensities: Sequence[float],
) -> bytes:
    """Encode sensor_msgs/LaserScan → bytes (little-endian float32)."""
    n = len(ranges)
    if len(intensities) != n:
        raise ValueError(f"ranges ({n}) and intensities ({len(intensities)}) length mismatch")
    header = _LIDAR_HEADER_STRUCT.pack(
        float(angle_min),
        float(angle_max),
        float(angle_increment),
        float(range_min),
        float(range_max),
        float(time_increment),
        float(scan_time),
        float(n),
    )
    ranges_bytes = struct.pack(f"<{n}f", *ranges)
    intensities_bytes = struct.pack(f"<{n}f", *intensities)
    return header + ranges_bytes + intensities_bytes


# --- robot_status payload (meta-quest-api.md §4) -------------------------
def encode_robot_status(
    *,
    battery_pct: int,
    wifi_rssi: int,
    mode: str,
    vel_linear: float,
    vel_angular: float,
    ts_ms: int,
    battery_v: float | None = None,
    robot_age_ms: int = -1,
    supervisor_service: str = "unknown",
    type_mismatch_count: int = 0,
    dock_service: str = "unknown",
) -> bytes:
    """Encode robot_status (1 Hz) → MessagePack.

    ``battery_v`` — аддитивное поле (meta-quest-api.md §11.2): процентов
    заряда на роботе сегодня нет ни от одного источника, а напряжение с
    VESC есть. ``None`` кладём явно, чтобы клиент отличал «нет источника»
    от «0 вольт».

    ``robot_age_ms`` — аддитивное поле (#5768): сколько миллисекунд назад узел получил одометрию робота;
    ``-1`` — ещё не получал. У консоли площадки это единственный показатель линка робот — площадка.

    ``supervisor_service`` — аддитивное поле (#5817): видна ли узлу служба ``/supervisor/execute``, через которую
    идут руль и режимы: ``"ok"``, ``"missing"`` (робот слышен, а службы нет — руль с мостика не возьмётся) или
    ``"unknown"`` (робот не слышен либо узел не проверял).

    ``type_mismatch_count`` — аддитивное поле (#6302): сколько тем и служб консоль и робот не слышат друг у друга
    из-за разных версий сообщения (``core/type_watch.py``). Имена — в ``/healthz`` узла (``robot.type_mismatch``) и в
    его журнале; оператору на мостике хватает числа: «часть данных робота не идёт, нужен образ консоли с коммита плат».

    ``dock_service`` — аддитивное поле (#6302): видит ли узел сервер стыковки робота (действие ``/dock_robot``) — те же
    слова, что у ``supervisor_service``. ``"missing"`` — робот слышен, а сервера нет (станции пока нет): плитка
    «СТАНЦИЯ» не даёт нажать «НА СТАНЦИЮ» впустую.
    """
    return msgpack.packb(
        {
            "battery_pct": int(battery_pct),
            "battery_v": float(battery_v) if battery_v is not None else None,
            "wifi_rssi": int(wifi_rssi),
            "mode": str(mode),
            "vel_linear": float(vel_linear),
            "vel_angular": float(vel_angular),
            "ts_ms": int(ts_ms),
            "robot_age_ms": int(robot_age_ms),
            "supervisor_service": str(supervisor_service),
            "type_mismatch_count": max(0, int(type_mismatch_count)),
            "dock_service": str(dock_service),
        },
        use_bin_type=True,
    )


# --- person_detections payload (Phase 2, контракт в Phase 1) -------------
def encode_person_detections(
    *,
    ts_ms: int,
    detections: list[dict],
) -> bytes:
    """Encode person_detections → MessagePack.

    Контракт задаётся в Phase 1, источник данных появится в Phase 2 (R11):
    OAK-D/depthai или отдельный YOLO (Q10).
    """
    return msgpack.packb(
        {
            "ts_ms": int(ts_ms),
            "detections": list(detections),
        },
        use_bin_type=True,
    )


# --- voice_state payload (meta-quest-api.md §4: voice_state 0x1202) -------
def encode_voice_state(
    *,
    state: str,
    ts_ms: int,
    detail: str | None = None,
) -> bytes:
    """Encode voice_state → MessagePack.

    Контракт (meta-quest-api.md §4, voice_state 0x1202):
        ``{state: "idle"|"listening"|"thinking"|"speaking",
           ts_ms: int, detail?: str}``

    ``state`` берётся из ``rob_box_core.voice_state.VoiceStateTracker``
    (issue #3911) — здесь никакой маппинг не
    делаем, только сериализация. ``detail`` — опциональная строка для
    UI-подсказок (``"silenced"`` для ``SILENCED``, ``"thinking"`` если
    позже захотим разделить LLM-фазу и TTS-фазу). Кладём ключ только
    если значение непустое, чтобы старые клиенты не ломались на лишних
    полях.
    """
    body: dict[str, Any] = {
        "state": str(state),
        "ts_ms": int(ts_ms),
    }
    if detail:
        body["detail"] = str(detail)
    return msgpack.packb(body, use_bin_type=True)
