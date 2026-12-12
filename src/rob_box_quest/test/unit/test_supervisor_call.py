"""Вызов ``/supervisor/execute`` из узла консоли: ожидание ответа и разбор исхода (#5594).

До правки узел не получал ответ супервизора никогда: клиент на каждую команду (взять руль, отпустить, сменить
режим) видел отказ с пустой причиной. Ожидание и разбор теперь живут в ``rob_box_quest.supervisor_call`` без
зависимостей от ROS и проверяются здесь на машине без rclpy.
"""

from __future__ import annotations

import threading
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

from rob_box_quest.supervisor_call import (
    SUPERVISOR_EXECUTE_TIMEOUT_S,
    call_supervisor,
    execute_response_to_dict,
)


class _RclpyLikeFuture:
    """Запрос сервиса, каким его отдаёт ``rclpy`` в Humble: ``result()`` не ждёт и не принимает ``timeout``."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._done = False
        self._result: object = None
        self._callbacks: list = []

    def done(self) -> bool:
        return self._done

    def result(self) -> object:
        return self._result

    def add_done_callback(self, callback) -> None:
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


def _reply(**fields: object) -> SimpleNamespace:
    """``ExecuteCommand.Response`` с вложенным ``response`` (поля ``Response.msg``)."""
    inner = {
        "accepted": False,
        "applied": False,
        "reason": "",
        "held_by": "",
        "actual_mode": "",
        "contacted_service": "",
    }
    inner.update(fields)
    return SimpleNamespace(response=SimpleNamespace(**inner))


def _client_answering(reply: object, after_s: float = 0.03) -> tuple[MagicMock, list]:
    """Клиент сервиса, который отвечает ``reply`` из другого потока; ``None`` — молчит."""
    futures: list = []

    def call_async(_request: object) -> _RclpyLikeFuture:
        future = _RclpyLikeFuture()
        futures.append(future)
        if reply is not None:
            threading.Timer(after_s, future.set_result, args=(reply,)).start()
        return future

    client = MagicMock()
    client.call_async.side_effect = call_async
    return client, futures


def test_granted_floor_reaches_the_caller() -> None:
    """Ответ, пришедший из другого потока через 30 мс, доходит до вызвавшего."""
    client, _ = _client_answering(
        _reply(accepted=True, applied=True, reason="granted", held_by="quest:abc")
    )
    warnings: list = []

    result = call_supervisor(client, object(), "acquire_floor", warn=warnings.append)

    assert result["granted"] is True
    assert result["applied"] is True
    assert result["reason"] == "granted"
    assert result["held_by"] == "quest:abc"
    assert warnings == []


def test_silent_supervisor_is_a_named_timeout_and_the_request_is_forgotten() -> None:
    client, futures = _client_answering(None)
    warnings: list = []
    started = time.monotonic()

    result = call_supervisor(client, object(), "acquire_floor", warn=warnings.append, timeout_s=0.05)

    assert time.monotonic() - started > 0.02, "вызов ждал ответ, а не вернулся сразу"
    assert result == {
        "applied": False,
        "granted": False,
        "reason": "supervisor_service_timeout:acquire_floor",
    }
    client.remove_pending_request.assert_called_once_with(futures[0])
    assert len(warnings) == 1 and "нет ответа за 0.05 с" in warnings[0]


def test_failed_call_names_the_exception() -> None:
    """Причина отказа не бывает пустой: в ней класс и текст исключения."""
    client = MagicMock()
    client.call_async.side_effect = RuntimeError("сервис закрыт")
    warnings: list = []

    result = call_supervisor(client, object(), "set_avatar_mode", warn=warnings.append)

    assert result["granted"] is False
    assert result["reason"] == "supervisor_service_failed:set_avatar_mode:RuntimeError: сервис закрыт"
    assert len(warnings) == 1


def test_default_timeout_outlasts_the_supervisor_wait_for_the_arbiter() -> None:
    """Супервизор ждёт арбитр до 0,3 с; узел консоли обязан ждать дольше, иначе получит срок раньше ответа."""
    assert SUPERVISOR_EXECUTE_TIMEOUT_S > 0.3


def test_refused_acquire_is_not_granted() -> None:
    """Арбитр разобрал заявку и отказал («держит другой»): ``applied=True``, но руль не выдан."""
    result = execute_response_to_dict(
        _reply(accepted=False, applied=True, reason="held_by_other", held_by="telegram:7")
    )

    assert result["applied"] is True
    assert result["granted"] is False
    assert result["success"] is False
    assert result["reason"] == "held_by_other"
    assert result["held_by"] == "telegram:7"


def test_release_and_mode_change_are_granted_when_accepted() -> None:
    released = execute_response_to_dict(_reply(accepted=True, applied=True, reason="released"))
    mode = execute_response_to_dict(_reply(accepted=True, applied=True, reason="applied", actual_mode="avatar_present"))

    assert released["granted"] is True
    assert (mode["granted"], mode["mode"]) == (True, "avatar_present")


def test_arbiter_timeout_from_the_facade_is_not_granted() -> None:
    """Фасад принял команду, но арбитр не ответил: ``accepted=True, applied=False``."""
    result = execute_response_to_dict(_reply(accepted=True, applied=False, reason="arbiter_timeout"))

    assert result["granted"] is False
    assert result["reason"] == "arbiter_timeout"


def test_reply_without_fields_gives_empty_strings_not_mock_reprs() -> None:
    result = execute_response_to_dict(MagicMock())

    assert result["reason"] == ""
    assert result["held_by"] == ""
    assert result["mode"] == ""
