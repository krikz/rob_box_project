"""Ядро арбитра руля без rclpy: кто держит руль, сторож мёртвой руки, кадр ``/avatar/state``.

- :class:`LockManager` — единственный владелец руля и права на голос: сроки, продление, отказ чужому
  (ADR-0028 §4.2, ADR-0051 §2.2).
- :class:`StateAggregator` — последние ``/odom`` и ``/device/snapshot`` и последнее срабатывание сторожа.
- :class:`DeadManCounter` — счётчик ``dead_man_trips_total{client_id}`` (ADR-0028 §6 Q4).
- :mod:`core.state` — единственный вид ``/avatar/state`` на проводе: ``AvatarState`` и пара
  ``encode_for_ros_string`` / ``decode_from_ros_string`` (``b64:`` + base64 от msgpack, #1906, #5559). Издатель
  (``arbiter_node``) и потребитель (консоль шлема, ``rob_box_quest``) ходят только через них.

Автомата режимов аватара здесь больше нет: режимы никто не просил (ADR-0028 §4.1).
"""

from rob_box_supervisor.core.locks import (
    ConflictError as LockConflictError,
    Floor,
    LockManager,
)
from .aggregator import StateAggregator
from .dead_man import DeadManCounter
from .state import (
    AvatarEvent,
    AvatarState,
    FloorState,
    SCHEMA_VERSION,
    WIRE_PREFIX,
    StateTransportError,
    StateVersionError,
    decode_from_ros_string,
    encode_for_ros_string,
    is_ros_string_safe,
    pack,
    payload_from_ros_string,
    ros_string_as_delivered,
    unpack,
)

__all__ = (
    "LockConflictError",
    "Floor",
    "LockManager",
    "StateAggregator",
    "DeadManCounter",
    # AV-14: single-source-of-truth codec for /avatar/state.
    "AvatarState",
    "AvatarEvent",
    "FloorState",
    "SCHEMA_VERSION",
    "StateVersionError",
    "StateTransportError",
    "pack",
    "unpack",
    "WIRE_PREFIX",
    "encode_for_ros_string",
    "payload_from_ros_string",
    "decode_from_ros_string",
    "ros_string_as_delivered",
    "is_ros_string_safe",
)
