"""Avatar Supervisor core helpers.

Pure-Python building blocks that do NOT import rclpy:

AV-3 (issue #1597) — state-machine of avatar modes
(:class:`ModeManager`, :class:`Mode`, :class:`FSMConflictError`).

AV-6 (issue #1600) — Phase 1 monitor helpers used by
``supervisor_node.py``:

- :class:`StateAggregator` — assembles ``/avatar/state`` from inputs
  (``/odom``, ``/device/snapshot``).
- :class:`DeadManCounter` — ``dead_man_trips_total{client_id}`` counter
  (ADR-0028 §6 Q4, Phase 1 metric).

W3-2 (issue #968 wave2 gap G2/G3) + ADR-0051 §2.2 — резолвит
дубликат floor-логики между :mod:`core.fsm` и :mod:`core.locks`
(ADR-0028 §4.2): реальная выдача ``voice_floor``/``teleop_floor``
идёт через :class:`LockManager` (dead-man 500 мс, независимые
floor-ы). :class:`ModeManager` остаётся только за режимами
аватара (``off``/``telegram_active``/... ) и с ADR-0051 §2.2
**не хранит holder-ов floor-ов вообще** — ``voice_held_by`` /
``teleop_held_by`` удалены из FSM. Источник истины по floor-ам
единственный — :class:`LockManager`.

AV-14 (issue #1906) — :mod:`core.state` is the **single source of truth**
for the ``/avatar/state`` wire format: ``AvatarState`` dataclass +
``encode_for_ros_string`` / ``decode_from_ros_string`` codec. The
publisher (``supervisor_node._publish_avatar_state``) and every consumer
(currently ``supervisor_client`` in ``rob_box_telegram``) MUST round-trip
through these helpers and not hand-roll their own msgpack/JSON encoding.
No silent fallback, no second codec — see the module docstring of
:mod:`core.state` and the audit
``docs/plans/2026-09-02-avatar-epic-state-audit.md`` §1.2 G3 for why.
Вид в строке — ``b64:`` + base64 от msgpack (issue #5559): нулевых байтов
``std_msgs/String`` не переносит.

Living them in a dedicated sub-package keeps the ROS-dependent
``supervisor_node`` module thin and lets us unit-test the aggregator,
the dead-man counter and the lock manager without spinning up ``rclpy``.
"""

from rob_box_supervisor.core.fsm import (
    ConflictError as FSMConflictError,
    Mode,
    ModeManager,
)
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
    "FSMConflictError",
    "Mode",
    "ModeManager",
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
