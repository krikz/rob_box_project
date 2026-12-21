"""Докстанция с мостика (#6302; владелец 20.12.2026: «будет зарядная станция», заезд задом): правила без rclpy.

Оператор в шлеме нажимает «НА СТАНЦИЮ» или «СО СТАНЦИИ»; консоль зовёт действия opennav_docking (Nav2 1.5):
``DockRobot`` — по имени станции (``dock_id``), ``UndockRobot`` — по её типу (``dock_type``). Станция у робота одна,
поэтому имя и тип — параметры узла консоли, а шлем шлёт только «что сделать» (команда ``dock`` каталога моста ядра,
``action``: ``dock`` | ``undock``).

Здесь — разбор команды, шаги стыковки по ``DockRobot.Feedback.state`` и причины отказа по коду итога. Таблицы
строятся из установленного ``nav2_msgs`` (как причины Nav2 в ``core.nav_goal.nav2_error_names``): имя константы —
причина, ``DOCK_NOT_IN_DB`` → ``dock_not_in_db``. Мост к ROS — ``rob_box_quest.dock_bridge``.
"""

from __future__ import annotations

from typing import Any, Mapping, Optional

from .nav_goal import STATE_ACCEPTED, STATE_ABORTED, STATE_ACTIVE, STATE_CANCELED, STATE_REJECTED, STATE_SUCCEEDED

#: Что сделать: встать на станцию или съехать с неё (поле ``action`` команды ``dock``).
ACTION_DOCK: str = "dock"
ACTION_UNDOCK: str = "undock"
ACTIONS: tuple[str, ...] = (ACTION_DOCK, ACTION_UNDOCK)

#: Имена действий ``docking_server`` (умолчания opennav_docking; сим Штурмана 20.12.2026 — они же).
DOCK_ACTION_NAME: str = "dock_robot"
UNDOCK_ACTION_NAME: str = "undock_robot"
#: Станция в базе ``docking_server`` и её тип — умолчания параметров узла ``dock_id`` / ``dock_type``.
DEFAULT_DOCK_ID: str = "home"
DEFAULT_DOCK_TYPE: str = "simple_charging_dock"

#: Сколько секунд даём серверу стыковки на подъезд к точке ожидания (``DockRobot.Goal.max_staging_time``; у
#: сообщения умолчание 1000 с). Подъезд — обычная цель Nav2, обратной связи стыковки в это время нет.
DOCK_MAX_STAGING_TIME_S: float = 120.0
#: ``UndockRobot.Goal.max_undocking_time`` — умолчание сообщения.
UNDOCK_MAX_TIME_S: float = 30.0
#: Консоль сама обрывает стыковку, если сервер молчит дольше этого (нет ни ответа, ни обратной связи, ни итога):
#: подъезд к точке ожидания молчит до ``DOCK_MAX_STAGING_TIME_S``, поэтому срок — с запасом сверх него.
DOCK_RESULT_TIMEOUT_S: float = DOCK_MAX_STAGING_TIME_S + 30.0
UNDOCK_RESULT_TIMEOUT_S: float = UNDOCK_MAX_TIME_S + 30.0

#: Причины ``dock_nack`` — команда не ушла в сервер стыковки.
NACK_BAD_PAYLOAD: str = "bad_payload"
NACK_DOCK_UNAVAILABLE: str = "dock_unavailable"
NACK_DOCK_BUSY: str = "dock_busy"
#: ``dock_status{state:aborted, reason}``: консоль не дождалась сервера (см. ``DOCK_RESULT_TIMEOUT_S``).
DOCK_TIMEOUT_REASON: str = "dock_timeout"
#: Сервер не принял цель.
DOCK_REJECTED_REASON: str = "dock_rejected"

STATES: tuple[str, ...] = (STATE_ACCEPTED, STATE_REJECTED, STATE_ACTIVE, STATE_SUCCEEDED, STATE_ABORTED, STATE_CANCELED)


def _constants(message_cls: Any) -> dict[str, int]:
    """Именованные константы класса сообщения ROS больше нуля: ``{"DOCK_NOT_IN_DB": 901, …}``.

    ``…__DEFAULT`` — не константы, а умолчания полей (``NUM_RETRIES__DEFAULT``), нуль — ``NONE``.
    """
    found: dict[str, int] = {}
    for name in dir(message_cls):
        if name.startswith("_") or not name.isupper() or name.endswith("__DEFAULT"):
            continue
        value = getattr(message_cls, name, None)
        if isinstance(value, int) and not isinstance(value, bool) and value > 0:
            found[name] = value
    return found


def dock_step_names(feedback_cls: Any) -> dict[int, str]:
    """``DockRobot.Feedback.state`` → шаг для шлема: ``NAV_TO_STAGING_POSE`` (1) → ``nav_to_staging_pose``.

    ``NONE`` шагом не считается. Нет класса (образ без ``nav2_msgs``) — пустая таблица.
    """
    if feedback_cls is None:
        return {}
    return {value: name.lower() for name, value in _constants(feedback_cls).items()}


def dock_error_names(*result_classes: Any) -> dict[int, str]:
    """Коды итога ``DockRobot`` и ``UndockRobot`` → причина: ``FAILED_TO_DETECT_DOCK`` (904) → её имя строчными.

    Один код под одним именем в обоих действиях (``DOCK_NOT_VALID``, ``TIMEOUT``…) — одна причина. Код, который
    действия называют по-разному, в таблицу не попадает: причина тогда честно числом (:func:`dock_error_reason`).
    """
    by_code: dict[int, set[str]] = {}
    for result_cls in result_classes:
        if result_cls is None:
            continue
        for name, value in _constants(result_cls).items():
            by_code.setdefault(value, set()).add(name.lower())
    return {code: next(iter(names)) for code, names in by_code.items() if len(names) == 1}


def dock_error_reason(result: Any, names: Mapping[int, str]) -> Optional[str]:
    """Причина отказа из итога стыковки (``error_code``); ``None`` — кода нет или он нулевой."""
    code = getattr(result, "error_code", None)
    if not isinstance(code, int) or isinstance(code, bool) or code == 0:
        return None
    return names.get(code, f"dock_error_{code}")


def parse_dock_command(payload: Mapping[str, Any]) -> tuple[Optional[int], Optional[str]]:
    """Команда шлема ``dock`` → ``(seq, action)``; что-то не так — ``action`` ``None`` (ответ ``bad_payload``)."""
    raw_seq = payload.get("seq")
    seq = raw_seq if isinstance(raw_seq, int) and not isinstance(raw_seq, bool) else None
    action = payload.get("action")
    if seq is None or action not in ACTIONS:
        return seq, None
    return seq, action


def dock_status_event(
    seq: int,
    action: str,
    state: str,
    *,
    ts_ms: int,
    step: Optional[str] = None,
    retries: Optional[int] = None,
    elapsed_s: Optional[float] = None,
    reason: Optional[str] = None,
) -> dict[str, Any]:
    """Событие ``dock_status`` каталога моста; необязательные поля — только когда есть что сказать."""
    event: dict[str, Any] = {"type": "dock_status", "state": state, "seq": seq, "action": action, "ts_ms": ts_ms}
    if step is not None:
        event["step"] = step
    if retries is not None:
        event["retries"] = retries
    if elapsed_s is not None:
        event["elapsed_s"] = round(elapsed_s, 1)
    if reason is not None:
        event["reason"] = reason
    return event


def duration_s(value: Any) -> Optional[float]:
    """``builtin_interfaces/Duration`` → секунды; не похоже на длительность — ``None``."""
    sec = getattr(value, "sec", None)
    nanosec = getattr(value, "nanosec", 0)
    if not isinstance(sec, int) or isinstance(sec, bool) or not isinstance(nanosec, int) or sec < 0:
        return None
    return sec + nanosec / 1e9
