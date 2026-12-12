"""Unit-тесты Bridge.execute(Command) — ADR-0051 §2.1, issue #2002.

Покрывает:

* Сервис ``/supervisor/execute`` зарегистрирован в ``__init__`` AvatarSupervisor
  через srv-тип с nested ``.Request``/``.Response`` (issue #1904).
* ``AvatarSupervisor.execute(Command)`` корректно маршрутизирует по ``kind``:
  ACQUIRE/RELEASE_FLOOR/SET_AVATAR_MODE → facade_only/monitor_mode;
  SET_VOICE_MODE → локально через ``_apply_voice_mode``;
  EMERGENCY_STOP → not_implemented/emergency_off;
  HEARTBEAT → noop (с client_id);
  UNKNOWN (включая 0 и 99) → unknown_kind.
* ``_on_execute_command`` корректно заполняет ``response.response``.

Матрица: 6 команд × {accepted, applied, reason, held_by, actual_mode}
+ 1 unknown + 3 edge-кейса (empty client_id, magicmock kind, empty payload).
Цель по DoD карточки #2002: ``Bridge.execute(Command)`` обрабатывает все
команды, покрытые прежними 25 методами (Phase 1: facade-only для floor/mode).
"""

from __future__ import annotations

import sys
import threading
import time
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import rob_box_supervisor.supervisor_node as supervisor_node_module
from rob_box_supervisor import arbiter_proxy

from rob_box_supervisor.supervisor_node import (
    EXEC_REASON_BAD_REQUEST,
    EXEC_REASON_EMERGENCY_OFF,
    EXEC_REASON_HEARTBEAT_NOOP,
    EXEC_REASON_MONITOR_MODE,
    EXEC_REASON_NOT_IMPLEMENTED,
    EXEC_REASON_UNKNOWN_KIND,
    EXEC_REASON_VOICE_MODE_REJECTED,
    EXECUTE_COMMAND_SERVICE,
    KIND_ACQUIRE_FLOOR,
    KIND_EMERGENCY_STOP,
    KIND_HEARTBEAT,
    KIND_RELEASE_FLOOR,
    KIND_SET_AVATAR_MODE,
    KIND_SET_VOICE_MODE,
    KIND_UNKNOWN,
    AvatarSupervisor,
)


def _make_command(**kwargs: object) -> SimpleNamespace:
    """Собрать Command-подобный объект с разумными дефолтами."""
    base = {
        "kind": 0,
        "client_id": "",
        "floor": "",
        "avatar_event": "",
        "voice_mode": "",
        "emergency": False,
    }
    base.update(kwargs)
    return SimpleNamespace(**base)


class TestExecuteServiceRegistered(unittest.TestCase):
    """Сервис ``/supervisor/execute`` зарегистрирован (ADR-0051 §2.1)."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_execute_service_registered(self) -> None:
        names = [s.name for s in self.node._services]
        self.assertIn(EXECUTE_COMMAND_SERVICE, names)

    def test_execute_service_has_full_srv_type(self) -> None:
        """Регресс #1904: create_service должен получить ПОЛНЫЙ srv-класс,
        иначе RuntimeError в __init__. Этот тест ловит, если кто-то
        по ошибке передал ``ExecuteCommand.Request``.
        """
        names = [s.name for s in self.node._services]
        idx = names.index(EXECUTE_COMMAND_SERVICE)
        srv_obj = self.node._services[idx]
        srv_type = srv_obj.srv_type
        self.assertTrue(hasattr(srv_type, "Request"))
        self.assertTrue(hasattr(srv_type, "Response"))

    def test_execute_service_callback_wired(self) -> None:
        """Callback сервиса — :py:meth:`AvatarSupervisor._on_execute_command`."""
        names = [s.name for s in self.node._services]
        idx = names.index(EXECUTE_COMMAND_SERVICE)
        srv_obj = self.node._services[idx]
        # callback bound к self.node, не свободная функция
        self.assertTrue(callable(srv_obj.callback))


class TestExecuteAcquisitionCommands(unittest.TestCase):
    """ACQUIRE/RELEASE_FLOOR и SET_AVATAR_MODE → arbiter proxy (Phase 2, issue #2002).

    В Phase 2 (issue #2002) supervisor.execute(Command) для floor/mode
    реально проксирует в avatar_arbiter через client.call_async(). На
    mock-rclpy (CI) arbiter-клиенты — MagicMock-и с дефолтным .result()
    → response.applied=True. Тесты, которые хотят детальный контроль,
    настраивают ``node._arbiter_*_client.result.return_value`` явно
    (см. :class:`TestExecuteArbiterProxy` ниже).

    Здесь — базовая матрица «всё, что НЕ зависит от arbiter-ответа»:
    пустой client_id, monitor-режим, невалидный floor.
    """

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_acquire_floor_active_proxies_to_arbiter(self) -> None:
        """В active-режиме ACQUIRE_FLOOR реально зовёт arbiter.AcquireFloor.

        mock-стенд: ``client.result()`` → MagicMock → все bool-поля True.
        Проверяем что contacted_service указывает на arbiter-AcquireFloor
        (а не на facade_only). Это закрывает фасад-only gap из Phase 1.
        """
        self.node._mode = "active"
        cmd = _make_command(kind=KIND_ACQUIRE_FLOOR, client_id="quest", floor="teleop")
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.applied)
        # contacted_service — это имя arbiter-сервиса, через который прошёл запрос.
        self.assertEqual(resp.contacted_service, "/avatar_arbiter/acquire_floor")
        # held_by — client_id (mock-rclpy не заполняет .held_by).
        self.assertEqual(resp.held_by, "quest")

    def test_release_floor_active_proxies_to_arbiter(self) -> None:
        self.node._mode = "active"
        cmd = _make_command(kind=KIND_RELEASE_FLOOR, client_id="telegram", floor="voice")
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.applied)
        self.assertEqual(resp.contacted_service, "/avatar_arbiter/release_floor")

    def test_set_avatar_mode_active_proxies_to_arbiter(self) -> None:
        self.node._mode = "active"
        cmd = _make_command(
            kind=KIND_SET_AVATAR_MODE,
            client_id="quest",
            avatar_event="avatar_present",
        )
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.applied)
        self.assertEqual(
            resp.contacted_service, "/avatar_arbiter/set_avatar_mode"
        )

    def test_acquire_floor_monitor_returns_monitor_mode(self) -> None:
        """В monitor supervisor принимает, но не делает (S12)."""
        cmd = _make_command(kind=KIND_ACQUIRE_FLOOR, client_id="quest")
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_MONITOR_MODE)

    def test_release_floor_monitor_returns_monitor_mode(self) -> None:
        cmd = _make_command(kind=KIND_RELEASE_FLOOR, client_id="telegram")
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_MONITOR_MODE)

    def test_set_avatar_mode_monitor_returns_monitor_mode(self) -> None:
        cmd = _make_command(kind=KIND_SET_AVATAR_MODE, client_id="quest")
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_MONITOR_MODE)

    def test_acquire_floor_empty_client_id_rejected(self) -> None:
        """Пустой client_id — bad_request, даже в active."""
        self.node._mode = "active"
        cmd = _make_command(kind=KIND_ACQUIRE_FLOOR, client_id="")
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_BAD_REQUEST)

    def test_set_avatar_mode_empty_client_id_rejected(self) -> None:
        self.node._mode = "active"
        cmd = _make_command(kind=KIND_SET_AVATAR_MODE, client_id="")
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertEqual(resp.reason, EXEC_REASON_BAD_REQUEST)

    def test_acquire_floor_invalid_floor_rejected(self) -> None:
        """Невалидный floor (не teleop/voice) — bad_request, без service-call."""
        self.node._mode = "active"
        cmd = _make_command(
            kind=KIND_ACQUIRE_FLOOR,
            client_id="quest",
            floor="garbage",
        )
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertEqual(resp.reason, EXEC_REASON_BAD_REQUEST)

    def test_arbiter_proxy_does_not_leak_avatar_event_for_set_mode(self) -> None:
        """applied=False → actual_mode="" (честный FAIL, ADR-0018).

        Тест-проверка: в случае arbiter_failure (ниже настроим клиент
        на возврат applied=False), actual_mode пустой даже если
        avatar_event был передан.
        """
        from types import SimpleNamespace

        self.node._mode = "active"
        # Симулируем, что arbiter-клиенты уже созданы и отдают нужный ответ.
        # Устанавливаем все три, потому что ``_ensure_arbiter_clients``
        # проверяет ВСЕ поля сразу (acquire/release/set_mode) и считает
        # себя инициализированным только если все три не-None.
        arbiter_response = SimpleNamespace(
            applied=False,
            mode="",
            reason="conflict",
            granted=False,
            held_by="",
        )
        for attr in (
            "_arbiter_acquire_client",
            "_arbiter_release_client",
            "_arbiter_set_mode_client",
        ):
            client = MagicMock()
            client.srv_type.Request.return_value = SimpleNamespace()
            # MagicMock.call_async() возвращает chained mock; нам нужно
            # настроить .result() ДЛЯ ЭТОГО chained mock-а (не для
            # ``client.result``).
            client.call_async.return_value.result.return_value = arbiter_response
            setattr(self.node, attr, client)
        cmd = _make_command(
            kind=KIND_SET_AVATAR_MODE,
            client_id="quest",
            avatar_event="avatar_present",
        )
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, "conflict")
        self.assertEqual(resp.actual_mode, "")  # applied=False → actual_mode=""


class TestExecuteVoiceMode(unittest.TestCase):
    """SET_VOICE_MODE → локально через :py:meth:`_apply_voice_mode`.

    После удаления ``voice_input_mode`` (ADR-0066 §6.7) legacy-контракт
    маппит ``respeaker`` → ``resume``, ``off`` → ``pause``. Остальные
    значения (quest_*, etc) — отвергаются как ``voice_mode_deprecated``.
    """

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_set_voice_mode_active_applied(self) -> None:
        """``respeaker`` в active → applied=true (publish на /dialogue/control)."""
        self.node._mode = "active"
        # Spy publish: applied=True → publish должен сработать.
        self.node._publish_dialogue_control = MagicMock(return_value=True)
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode="respeaker")
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.applied)
        self.assertEqual(resp.reason, "applied")
        self.assertEqual(resp.actual_mode, "respeaker")
        # Publish вызван с action=resume (respeaker→resume mapping).
        self.node._publish_dialogue_control.assert_called_once()
        args, kwargs = self.node._publish_dialogue_control.call_args
        # Сигнатура ``_publish_dialogue_control(action, reason="")`` —
        # вызов внутри supervisor через keyword arg ``reason=...``, поэтому
        # action приходит позиционно (args[0]), reason — в kwargs.
        self.assertEqual(args[0], "resume")
        self.assertIn("respeaker", kwargs.get("reason", ""))

    def test_set_voice_mode_monitor_rejected_monitor_reason(self) -> None:
        """monitor-режим → reason=MONITOR_MODE_REASON (S12)."""
        # mode=monitor по умолчанию
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode="respeaker")
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_MONITOR_MODE)

    def test_set_voice_mode_off_active_applied(self) -> None:
        """``off`` в active → publish pause, applied=true."""
        self.node._mode = "active"
        self.node._publish_dialogue_control = MagicMock(return_value=True)
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode="off")
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.applied)
        self.assertEqual(resp.reason, "applied")
        self.node._publish_dialogue_control.assert_called_once()
        args, kwargs = self.node._publish_dialogue_control.call_args
        self.assertEqual(args[0], "pause")
        self.assertIn("off", kwargs.get("reason", ""))

    def test_set_voice_mode_legacy_quest_rejected(self) -> None:
        """``quest_ttts`` (и прочие устаревшие) → ``voice_mode_rejected``.
        Подробности (какой именно mode отвергнут) — в логах супервизора,
        facade отдаёт единый reason-код клиенту. Никакого publish."""
        self.node._mode = "active"
        self.node._publish_dialogue_control = MagicMock()
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode="quest_ttts")
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_VOICE_MODE_REJECTED)
        self.node._publish_dialogue_control.assert_not_called()

    def test_set_voice_mode_invalid_mode_rejected(self) -> None:
        self.node._mode = "active"
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode="not_a_mode")
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_VOICE_MODE_REJECTED)

    def test_set_voice_mode_empty_string_rejected(self) -> None:
        self.node._mode = "active"
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode="")
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_VOICE_MODE_REJECTED)


class TestExecuteEmergencyStop(unittest.TestCase):
    """EMERGENCY_STOP → not_implemented в Phase 1 (ADR-0018)."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_emergency_stop_true_not_implemented(self) -> None:
        cmd = _make_command(kind=KIND_EMERGENCY_STOP, emergency=True)
        resp = self.node.execute(cmd)
        # Честный FAIL: приняли, но не сделали (ADR-0018).
        self.assertTrue(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_NOT_IMPLEMENTED)

    def test_emergency_stop_false_emergency_off(self) -> None:
        """emergency=false («снять стоп») — не ошибка, просто ничего
        делать не нужно (стопа, видимо, и не было)."""
        cmd = _make_command(kind=KIND_EMERGENCY_STOP, emergency=False)
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_EMERGENCY_OFF)

    def test_emergency_stop_default_false_treated_as_off(self) -> None:
        """Если клиент забыл выставить emergency — трактуем как off."""
        cmd = _make_command(kind=KIND_EMERGENCY_STOP)
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_EMERGENCY_OFF)


class TestExecuteHeartbeat(unittest.TestCase):
    """HEARTBEAT → noop в Phase 1 (Phase 2 заменит на floor-refresh)."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_heartbeat_with_client_id_noop(self) -> None:
        cmd = _make_command(kind=KIND_HEARTBEAT, client_id="telegram")
        resp = self.node.execute(cmd)
        self.assertTrue(resp.accepted)
        self.assertTrue(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_HEARTBEAT_NOOP)
        self.assertEqual(resp.held_by, "telegram")

    def test_heartbeat_empty_client_id_rejected(self) -> None:
        cmd = _make_command(kind=KIND_HEARTBEAT, client_id="")
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_BAD_REQUEST)


class TestExecuteUnknownKind(unittest.TestCase):
    """UNKNOWN kind → unknown_kind (явный FAIL)."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_kind_zero_is_unknown(self) -> None:
        """KIND_UNKNOWN=0 → unknown_kind."""
        cmd = _make_command(kind=KIND_UNKNOWN)
        resp = self.node.execute(cmd)
        self.assertFalse(resp.accepted)
        self.assertFalse(resp.applied)
        self.assertEqual(resp.reason, EXEC_REASON_UNKNOWN_KIND)

    def test_kind_out_of_range_is_unknown(self) -> None:
        """kind=99 (за пределами [1..6]) → unknown_kind."""
        cmd = _make_command(kind=99)
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_UNKNOWN_KIND)

    def test_kind_negative_is_unknown(self) -> None:
        cmd = _make_command(kind=-1)
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_UNKNOWN_KIND)

    def test_kind_missing_attribute_is_unknown(self) -> None:
        """Если у command вообще нет атрибута ``kind`` → unknown_kind."""
        cmd = SimpleNamespace(client_id="x")  # без kind
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_UNKNOWN_KIND)


class TestExecuteRobustness(unittest.TestCase):
    """execute() не валится на битом payload (MagicMock и пр.)."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def test_magicmock_kind_falls_back_to_unknown(self) -> None:
        """Битый ``kind`` (строка без int-значения) → UNKNOWN.

        MagicMock сам по себе поддерживает ``__int__`` (возвращает 1),
        поэтому как payload он проходит как ``KIND_ACQUIRE_FLOOR``. Чтобы
        действительно пробить fallback ``_coerce_kind``, подсунем объект,
        который не конвертится в ``int`` (строковый литерал).
        """
        cmd = MagicMock()
        cmd.kind = "not-a-number"  # int() → ValueError → _coerce_kind → UNKNOWN
        cmd.client_id = "x"
        resp = self.node.execute(cmd)
        self.assertEqual(resp.reason, EXEC_REASON_UNKNOWN_KIND)

    def test_voice_mode_non_string_normalized(self) -> None:
        """Не-строковый voice_mode (например, MagicMock или None)
        нормализуется и не валит ноду.

        После ADR-0066 §6.7 None нормализуется в ``""``, что не является
        ни ``respeaker`` ни ``off`` → отвергается как ``voice_mode_rejected``.
        """
        self.node._mode = "active"
        self.node._publish_dialogue_control = MagicMock()
        cmd = _make_command(kind=KIND_SET_VOICE_MODE, voice_mode=None)
        resp = self.node.execute(cmd)
        # None нормализуется в "", это невалидный mode → voice_mode_rejected
        self.assertEqual(resp.reason, EXEC_REASON_VOICE_MODE_REJECTED)
        # Никакого publish не было (None не маппится в legacy).
        self.node._publish_dialogue_control.assert_not_called()


class TestOnExecuteCommandCallback(unittest.TestCase):
    """Callback ``/supervisor/execute`` заполняет ``response.response``."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _make_request(self, kind: int, client_id: str = "test") -> SimpleNamespace:
        return SimpleNamespace(
            command=_make_command(kind=kind, client_id=client_id)
        )

    def _make_response(self) -> SimpleNamespace:
        # srv-тип из conftest: ExecuteCommand.Response имеет вложенный response
        return SimpleNamespace(response=SimpleNamespace(
            accepted=False,
            applied=False,
            reason="",
            held_by="",
            actual_mode="",
            contacted_service="",
        ))

    def test_callback_unrecognized_kind_populates_unknown(self) -> None:
        request = self._make_request(kind=99)
        response = self._make_response()
        self.node._on_execute_command(request, response)
        self.assertFalse(response.response.accepted)
        self.assertEqual(response.response.reason, EXEC_REASON_UNKNOWN_KIND)

    def test_callback_voice_mode_applied_propagates(self) -> None:
        """``respeaker`` через сервисный callback → applied=true, actual_mode=respeaker."""
        self.node._mode = "active"
        self.node._publish_dialogue_control = MagicMock(return_value=True)
        request = self._make_request(
            kind=KIND_SET_VOICE_MODE, client_id="ignored"
        )
        request.command.voice_mode = "respeaker"
        response = self._make_response()
        self.node._on_execute_command(request, response)
        self.assertTrue(response.response.accepted)
        self.assertTrue(response.response.applied)
        self.assertEqual(response.response.actual_mode, "respeaker")


# ── #5594: фасад и настоящий арбитр ─────────────────────────────────────────


def _srv_response_fields(srv_name: str) -> dict:
    """Поля ответа из настоящего ``rob_box_supervisor_msgs/srv/<srv_name>.srv``: имя → тип."""
    for parent in Path(__file__).resolve().parents:
        srv_dir = parent / "rob_box_supervisor_msgs" / "srv"
        if srv_dir.is_dir():
            break
    else:
        raise FileNotFoundError("rob_box_supervisor_msgs/srv не найден рядом с пакетом rob_box_supervisor")
    response_part = (srv_dir / f"{srv_name}.srv").read_text(encoding="utf-8").split("\n---", 1)[1]
    fields = {}
    for raw_line in response_part.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if line:
            type_name, field_name = line.split()[:2]
            fields[field_name] = type_name
    return fields


def _arbiter_reply(srv_name: str, **values: object) -> object:
    """Ответ арбитра с полями ровно как в ``.srv``: поля, которого там нет, у объекта нет вовсе."""
    fields = _srv_response_fields(srv_name)

    class Reply:
        __slots__ = tuple(fields)

    reply = Reply()
    for name, type_name in fields.items():
        setattr(reply, name, False if type_name == "bool" else "")
    for name, value in values.items():
        setattr(reply, name, value)
    return reply


class _RclpyLikeFuture:
    """Запрос сервиса, каким его отдаёт ``rclpy`` в Humble.

    ``result()`` не ждёт и не принимает ``timeout``: пока ответа нет, он возвращает ``None``.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._done = False
        self._result: object = None
        self._callbacks: list = []

    def done(self) -> bool:
        return self._done

    def result(self) -> object:
        return self._result

    def add_done_callback(self, callback: object) -> None:
        with self._lock:
            if not self._done:
                self._callbacks.append(callback)
                return
        callback(self)

    def set_result(self, value: object) -> None:
        with self._lock:
            self._result = value
            self._done = True
            callbacks, self._callbacks = self._callbacks, []
        for callback in callbacks:
            callback(self)


class TestFacadeWaitsForArbiter(unittest.TestCase):
    """#5594: ``/supervisor/execute`` отдаёт клиенту настоящий ответ арбитра."""

    def setUp(self) -> None:
        self.node = AvatarSupervisor()
        self.node._mode = "active"
        self.futures: list = []

    def tearDown(self) -> None:
        self.node.destroy_node()

    def _install_arbiter(self, reply: object, delay_s: float = 0.03) -> MagicMock:
        """Клиенты арбитра, отвечающие ``reply`` через ``delay_s`` из другого потока; ``None`` — молчат."""

        def call_async(_request: object) -> _RclpyLikeFuture:
            future = _RclpyLikeFuture()
            self.futures.append(future)
            if reply is not None:
                threading.Timer(delay_s, future.set_result, args=(reply,)).start()
            return future

        client = MagicMock()
        client.srv_type.Request.return_value = SimpleNamespace()
        client.call_async.side_effect = call_async
        for attr in ("_arbiter_acquire_client", "_arbiter_release_client", "_arbiter_set_mode_client"):
            setattr(self.node, attr, client)
        return client

    def test_granted_acquire_reaches_the_client(self) -> None:
        self._install_arbiter(
            _arbiter_reply("AcquireFloor", granted=True, held_by="quest:abc", reason="granted", applied=True)
        )
        response = self.node.execute(_make_command(kind=KIND_ACQUIRE_FLOOR, client_id="quest:abc", floor="teleop"))
        self.assertEqual(
            (response.accepted, response.applied, response.reason, response.held_by),
            (True, True, "granted", "quest:abc"),
        )

    def test_refused_acquire_names_the_other_holder(self) -> None:
        self._install_arbiter(
            _arbiter_reply("AcquireFloor", granted=False, held_by="telegram:7", reason="held_by_other", applied=True)
        )
        response = self.node.execute(_make_command(kind=KIND_ACQUIRE_FLOOR, client_id="quest:abc", floor="teleop"))
        self.assertEqual(
            (response.accepted, response.reason, response.held_by),
            (False, "held_by_other", "telegram:7"),
        )

    def test_release_reply_has_no_granted_field_and_is_accepted(self) -> None:
        self._install_arbiter(_arbiter_reply("ReleaseFloor", success=True, reason="released", applied=True))
        response = self.node.execute(_make_command(kind=KIND_RELEASE_FLOOR, client_id="quest:abc", floor="teleop"))
        self.assertEqual((response.accepted, response.applied, response.reason), (True, True, "released"))

    def test_silent_arbiter_gives_timeout_and_request_is_forgotten(self) -> None:
        client = self._install_arbiter(None)
        started = time.monotonic()
        with patch.object(arbiter_proxy, "ARBITER_REPLY_TIMEOUT_S", 0.05):
            response = self.node.execute(
                _make_command(kind=KIND_ACQUIRE_FLOOR, client_id="quest:abc", floor="teleop")
            )
        waited = time.monotonic() - started
        self.assertFalse(response.applied)
        self.assertEqual(response.reason, supervisor_node_module.EXEC_REASON_ARBITER_TIMEOUT)
        # Ждал, а не вернулся сразу; порог ниже срока — на грубые часы Windows (шаг около 16 мс).
        self.assertGreater(waited, 0.02)
        client.remove_pending_request.assert_called_once_with(self.futures[0])

    def test_arbiter_clients_live_in_reentrant_group(self) -> None:
        """Иначе ответ арбитра не разбирается, пока обработчик ``/supervisor/execute`` его ждёт."""

        class ReentrantCallbackGroup:
            pass

        fake_module = types.ModuleType("rclpy.callback_groups")
        fake_module.ReentrantCallbackGroup = ReentrantCallbackGroup
        self.node.create_client = MagicMock(side_effect=lambda srv_type, name, **kwargs: MagicMock())
        with patch.dict(sys.modules, {"rclpy.callback_groups": fake_module}):
            self.assertTrue(self.node._ensure_arbiter_clients())
        groups = [call.kwargs.get("callback_group") for call in self.node.create_client.call_args_list]
        self.assertEqual(len(groups), 3)
        for group in groups:
            self.assertIsInstance(group, ReentrantCallbackGroup)

    def test_active_node_creates_arbiter_clients_at_start(self) -> None:
        """Первая заявка на руль не должна ждать, пока только что созданный клиент найдёт сервис."""
        original_declare = AvatarSupervisor.declare_parameter

        def declare_active(node: object, name: str, default: object = None) -> object:
            return original_declare(node, name, "active" if name == "mode" else default)

        with patch.object(AvatarSupervisor, "declare_parameter", declare_active):
            node = AvatarSupervisor()
        try:
            self.assertEqual(node._mode, "active")
            self.assertIsNotNone(node._arbiter_acquire_client)
            self.assertIsNotNone(node._arbiter_release_client)
            self.assertIsNotNone(node._arbiter_set_mode_client)
        finally:
            node.destroy_node()


if __name__ == "__main__":
    unittest.main()
