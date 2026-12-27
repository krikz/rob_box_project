"""Dataclasses and msgpack (de)serialization for /avatar/state (ADR-0028 §4.3).

Schema is encoded as msgpack and wrapped in ``std_msgs/String`` on the wire
to avoid introducing a new IDL for a high-frequency introspection topic.

This is the **single** place where the transport format of ``/avatar/state``
is defined. The arbiter (``arbiter_node``) and any client (currently the
helmet console, ``rob_box_quest``) MUST round-trip via
:func:`encode_for_ros_string` / :func:`decode_from_ros_string` and MUST NOT
hand-roll their own msgpack packb + JSON/utf-8 conversion. Centralising the
codec here is the fix for the silent desync where the publisher
(msgpack-as-latin-1-string) and the consumer (json.loads) spoke different
languages and Telegram never saw any state (issue #1906, audit
``docs/plans/2026-09-02-avatar-epic-state-audit.md`` §1.2 G3).

Forward-compatibility policy (v1):
    If a payload arrives with ``version > SCHEMA_VERSION`` we **raise**
    ``StateVersionError``. Rationale: silently dropping unknown fields on a
    safety-critical control topic (floors) is worse than rejecting the frame
    and letting the supervisor surface the mismatch in logs/metrics. Callers
    that prefer "ignore and continue" must catch ``StateVersionError``
    themselves; this module never swallows it.

Backward-compatibility policy (v1):
    Missing fields fall back to dataclass defaults (e.g. older clients that
    predate ``last_event`` produce ``last_event=None``).

Typical payload budget:
    The idle frame (all floors None, no event) must
    serialize to <=200 bytes (1 Hz publication leaves headroom under the
    ROS2 default 1 KB/s introspection budget). See ``test_state.py::5``.

Вид в строке: ``b64:`` + base64 от msgpack (issue #5559).
    ``std_msgs/String`` — не контейнер для байтов. rclpy переводит строку в
    C-строку и при публикации, и при приёме: всё после первого нулевого
    байта теряется. В msgpack-кадре состояния нулевые байты есть всегда
    (``since_ms`` — время эпохи в мс — пишется как ``cf 00 00 01 …``).

    До #5559 кодек клал msgpack в строку как latin-1 (байт → символ).
    Тесты гоняли строку через ``encode("utf-8").decode("utf-8")`` и считали
    это путём ROS, а на роботе кадр из 76 символов доходил обрезанным до 59,
    и разобрать его не мог ни один потребитель: ни Telegram, ни консоль
    Quest. Проверка в образе ``quest`` (``serialize_message`` →
    ``deserialize_message``): ``"ab\x00cd"`` возвращается как ``"ab"``.

    base64 даёт строку из ASCII без нулевых байтов; +33 % к размеру —
    104 символа вместо 76 раз в секунду. Свой IDL (``.msg`` + rosidl) под
    одну тему — по-прежнему лишнее до Phase 2.
"""

from __future__ import annotations

import base64
import binascii
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, Optional, cast

import msgpack

SCHEMA_VERSION: int = 1

#: Метка вида в строке ``/avatar/state``: за ней base64 от msgpack-кадра.
WIRE_PREFIX: str = "b64:"

#: Режимов аватара нет (ADR-0028 §4.1), а поле ``mode`` в кадре остаётся на один набор: страница консоли до №35
#: кадр без него не разбирает, и руль в шлеме стал бы «неизвестен», пока консоль площадки не обновится.
LEGACY_MODE: str = "off"


class StateVersionError(ValueError):
    """Raised when an incoming payload has a higher schema version than we know.

    Forward-compatibility policy: refuse to interpret unknown future payloads
    rather than silently dropping fields on a safety-relevant control topic.
    """


@dataclass(frozen=True)
class FloorState:
    """Holder of a single resource floor (teleop or voice)."""

    client_id: str
    since_ms: int
    last_heartbeat_ms: int


@dataclass(frozen=True)
class AvatarEvent:
    """Last meaningful event observed by the supervisor."""

    timestamp_ms: int
    client_id: str
    kind: str
    args: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class AvatarState:
    """Top-level /avatar/state payload published at 1 Hz (latched, transient_local).

    Fields are intentionally flat (msgpack-encoded as a single dict) so external
    ``msgpack.unpackb`` callers can read it without any helper code — see
    ``test_state.py::6`` for the external-decoder contract test.
    """

    teleop_floor: Optional[FloorState]
    voice_floor: Optional[FloorState]
    last_event: Optional[AvatarEvent]
    since_ms: int
    version: int = SCHEMA_VERSION


# ---------------------------------------------------------------------------
# Serialization
# ---------------------------------------------------------------------------


def _floor_to_dict(f: Optional[FloorState]) -> Optional[Dict[str, Any]]:
    return None if f is None else asdict(f)


def _event_to_dict(e: Optional[AvatarEvent]) -> Optional[Dict[str, Any]]:
    return None if e is None else asdict(e)


def pack(state: AvatarState) -> bytes:
    """Serialize ``AvatarState`` to msgpack bytes.

    Uses ``use_bin_type=True`` so any ``bytes`` values land as msgpack ``bin``
    (not the legacy ``str`` type) — keeps the payload self-describing for
    future fields.
    """
    payload: Dict[str, Any] = {
        "mode": LEGACY_MODE,
        "teleop_floor": _floor_to_dict(state.teleop_floor),
        "voice_floor": _floor_to_dict(state.voice_floor),
        "last_event": _event_to_dict(state.last_event),
        "since_ms": state.since_ms,
        "version": state.version,
    }
    return cast(bytes, msgpack.packb(payload, use_bin_type=True))


def _dict_to_floor(d: Optional[Dict[str, Any]]) -> Optional[FloorState]:
    if d is None:
        return None
    return FloorState(
        client_id=str(d.get("client_id", "")),
        since_ms=int(d.get("since_ms", 0)),
        last_heartbeat_ms=int(d.get("last_heartbeat_ms", 0)),
    )


def _dict_to_event(d: Optional[Dict[str, Any]]) -> Optional[AvatarEvent]:
    if d is None:
        return None
    return AvatarEvent(
        timestamp_ms=int(d.get("timestamp_ms", 0)),
        client_id=str(d.get("client_id", "")),
        kind=str(d.get("kind", "")),
        args=dict(d.get("args") or {}),
    )


def unpack(data: bytes) -> AvatarState:
    """Deserialize msgpack bytes back into an ``AvatarState``.

    Raises:
        StateVersionError: if ``data.version > SCHEMA_VERSION``.
        msgpack.exceptions.*: on malformed payloads (propagated).
    """
    raw = msgpack.unpackb(data, raw=False, strict_map_key=False)
    if not isinstance(raw, dict):
        raise ValueError(f"avatar/state: expected msgpack map, got {type(raw).__name__}")

    version = int(raw.get("version", 0))
    if version > SCHEMA_VERSION:
        raise StateVersionError(
            f"avatar/state: payload version={version} > known "
            f"SCHEMA_VERSION={SCHEMA_VERSION}; refusing to interpret future "
            f"payload (forward-compat policy: raise)"
        )

    return AvatarState(
        teleop_floor=_dict_to_floor(raw.get("teleop_floor")),
        voice_floor=_dict_to_floor(raw.get("voice_floor")),
        last_event=_dict_to_event(raw.get("last_event")),
        since_ms=int(raw.get("since_ms", 0)),
        version=version,
    )


# ---------------------------------------------------------------------------
# Transport (publisher / ROS String consumer)
# ---------------------------------------------------------------------------


class StateTransportError(ValueError):
    """Raised by :func:`decode_from_ros_string` for malformed / unsupportable payloads.

    Distinguishes wire-level problems (no ``b64:`` prefix, broken base64,
    non-dict payload) from schema-level :class:`StateVersionError`. Callers
    in production code (``quest_node``) should catch
    this AND log at WARN (rate-limited), not silently swallow — silent
    failure is exactly what issues #1906 and #5559 were.
    """


def ros_string_as_delivered(text: str) -> str:
    """Строка такой, какой её получит подписчик ``std_msgs/String`` через rclpy.

    rclpy переводит ``str`` в UTF-8 и дальше работает с ним как с C-строкой:
    конец строки — первый нулевой байт. Функция нужна тестам кодека и его
    потребителей вместо ``encode("utf-8").decode("utf-8")``, который нулевых
    байтов не замечает (issue #5559).
    """
    return text.encode("utf-8").split(b"\x00", 1)[0].decode("utf-8", "replace")


def encode_for_ros_string(state: AvatarState) -> str:
    """Serialize ``state`` to the on-wire string carried by ``std_msgs/String``.

    Pipeline: ``AvatarState`` → msgpack bytes → base64 → ``"b64:" + text``.
    The reverse trip is :func:`decode_from_ros_string`. This is the **only**
    sanctioned way to put an ``AvatarState`` on the wire — see the module
    docstring for rationale (issues #1906 and #5559).

    Raises:
        msgpack.exceptions.PackException: if the state is not serializable
            (should never happen for a well-formed dataclass; surfaces
            immediately so the publisher can decide whether to skip the
            tick or fall back — see :func:`is_ros_string_safe`).
    """
    return WIRE_PREFIX + base64.b64encode(pack(state)).decode("ascii")


def payload_from_ros_string(data: str) -> bytes:
    """msgpack-кадр из строки ``/avatar/state``.

    Нужен потребителю, который пересылает состояние дальше как есть (консоль
    Quest кладёт кадр в STATE_UPDATE). Остальным — :func:`decode_from_ros_string`.

    Raises:
        StateTransportError: не строка, пустая строка, строка без метки
            ``b64:`` (старый вид latin-1 или мусор) или битый base64.
    """
    if not isinstance(data, str):
        raise StateTransportError(f"avatar/state: expected str, got {type(data).__name__}")
    if not data:
        # Empty payload is a wire-contract violation (latched topic should
        # at minimum carry a msgpack frame). Raise the typed error so the
        # consumer counter can categorise it instead of catching the bare
        # msgpack ValueError downstream.
        raise StateTransportError("avatar/state: empty payload (no msgpack frame)")
    if not data.startswith(WIRE_PREFIX):
        raise StateTransportError(
            f"avatar/state: строка без метки {WIRE_PREFIX!r} ({len(data)} симв.): издатель старой версии "
            "(msgpack как latin-1, до #5559) или мусор — через std_msgs/String такой кадр доходит "
            "обрезанным по первому нулевому байту"
        )
    try:
        return base64.b64decode(data.removeprefix(WIRE_PREFIX), validate=True)
    except (binascii.Error, ValueError) as exc:
        raise StateTransportError(f"avatar/state: битый base64 ({exc})") from exc


def decode_from_ros_string(data: str) -> AvatarState:
    """Parse the on-wire string from ``/avatar/state`` into an ``AvatarState``.

    Pipeline: ``str`` → :func:`payload_from_ros_string` → msgpack bytes →
    :func:`unpack` → :class:`AvatarState`. Symmetric inverse of
    :func:`encode_for_ros_string`.

    This function does **not** fall back to JSON, latin-1 or any other
    encoding — the constraint is "one codec, one place", and a silent
    fallback on the consumer side is exactly the bug of #1906. If the
    string is not ``b64:`` + a valid msgpack frame,
    :class:`StateTransportError` is raised (or :class:`StateVersionError`
    if the frame is one we cannot interpret by version policy).
    """
    payload_bytes = payload_from_ros_string(data)
    try:
        return unpack(payload_bytes)
    except StateVersionError:
        raise
    except (ValueError, msgpack.exceptions.UnpackException) as exc:
        # Кадр не msgpack или обрезан: одна ошибка одного типа, чтобы
        # потребитель считал её отказом транспорта.
        raise StateTransportError(f"avatar/state: кадр не разбирается как msgpack ({exc})") from exc


def is_ros_string_safe(state: AvatarState) -> bool:
    """Quick gate for callers that prefer to skip a publication rather than raise.

    Returns True iff the state survives the trip through ``std_msgs/String``
    as rclpy delivers it (:func:`ros_string_as_delivered`). Used by
    supervisors that publish at 1 Hz and would rather skip the tick than
    crash the publisher callback.
    """
    try:
        delivered = ros_string_as_delivered(encode_for_ros_string(state))
        roundtrip = decode_from_ros_string(delivered)
    except (StateTransportError, StateVersionError, msgpack.exceptions.PackException):
        return False
    return roundtrip == state


__all__ = (
    "SCHEMA_VERSION",
    "StateVersionError",
    "StateTransportError",
    "FloorState",
    "AvatarEvent",
    "AvatarState",
    "pack",
    "unpack",
    "WIRE_PREFIX",
    "encode_for_ros_string",
    "payload_from_ros_string",
    "decode_from_ros_string",
    "ros_string_as_delivered",
    "is_ros_string_safe",
)
