"""Вызов ``/supervisor/execute`` из узла консоли: ожидание ответа и разбор исхода (#5594).

До правки узел не получал ответ супервизора никогда: клиент на каждую команду (взять руль, отпустить, сменить
режим) видел отказ с пустой причиной. Ожидание и разбор теперь живут в ``rob_box_quest.supervisor_call`` без
зависимостей от ROS и проверяются здесь на машине без rclpy.
"""

from __future__ import annotations

import ast
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import msgpack

import rob_box_quest
from rob_box_quest.core.service_watch import SERVICE_MISSING, SERVICE_OK, SERVICE_UNKNOWN, ServiceWatch
from rob_box_quest.streams.status import StatusAggregator
from rob_box_quest.supervisor_call import (
    SUPERVISOR_EXECUTE_TIMEOUT_S,
    SUPERVISOR_SERVICE_UNAVAILABLE,
    call_supervisor,
    execute_response_to_dict,
    report_service_visibility,
    service_visible,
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


# --- Служба узлу не видна (#5817) -------------------------------------------------------------------------------


class _GraphClient:
    """Клиент сервиса с ответом графа ROS: видна служба или нет. Запросы считает."""

    def __init__(self, ready: object) -> None:
        self._ready = ready
        self.calls = 0

    def service_is_ready(self) -> object:
        if isinstance(self._ready, Exception):
            raise self._ready
        return self._ready

    def call_async(self, _request: object) -> _RclpyLikeFuture:
        self.calls += 1
        future = _RclpyLikeFuture()
        future.set_result(_reply(accepted=True, applied=True, reason="granted"))
        return future


class _Journal:
    """Журнал узла: что и каким уровнем записано."""

    def __init__(self) -> None:
        self.warnings: list[str] = []
        self.infos: list[str] = []

    def warning(self, text: str) -> None:
        self.warnings.append(text)

    def info(self, text: str) -> None:
        self.infos.append(text)


def test_graph_answer_is_knowledge_only_when_it_is_a_bool() -> None:
    assert service_visible(_GraphClient(True)) is True
    assert service_visible(_GraphClient(False)) is False
    # Подмена клиента в тестах, клиент без метода, исключение графа — «не знаю», а не «службы нет».
    assert service_visible(MagicMock()) is None
    assert service_visible(SimpleNamespace()) is None
    assert service_visible(None) is None
    assert service_visible(_GraphClient(RuntimeError("узел закрывается"))) is None


def test_invisible_service_is_refused_at_once_without_a_request() -> None:
    """14.12.2026: служба не видна, а узел 0,8 с ждал ответа, которого некому дать, и говорил «нет ответа»."""
    client = _GraphClient(False)
    warnings: list = []
    started = time.monotonic()

    result = call_supervisor(client, object(), "acquire_floor", warn=warnings.append)

    assert time.monotonic() - started < 0.2, "отказ сразу, без срока ожидания"
    assert result == {
        "applied": False,
        "granted": False,
        "reason": f"{SUPERVISOR_SERVICE_UNAVAILABLE}:acquire_floor",
    }
    assert client.calls == 0, "запрос в невидимую службу не уходит"
    assert len(warnings) == 1 and "служба узлу не видна" in warnings[0]


def test_visible_or_unknown_service_is_called_as_before() -> None:
    for ready in (True, "не логическое", RuntimeError("граф недоступен")):
        client = _GraphClient(ready)
        result = call_supervisor(client, object(), "acquire_floor", warn=lambda _text: None)
        assert result["granted"] is True, ready
        assert client.calls == 1, ready


def test_refusal_reason_reads_as_unavailable_for_the_page() -> None:
    """Страница пишет «руль недоступен» по слову unavailable в причине (supervisor_state.ts, floorRefusalNote)."""
    assert "unavailable" in SUPERVISOR_SERVICE_UNAVAILABLE
    assert "timeout" not in SUPERVISOR_SERVICE_UNAVAILABLE


def test_visibility_goes_to_robot_status_and_changes_go_to_the_journal() -> None:
    watch = ServiceWatch()
    status = StatusAggregator()
    journal = _Journal()
    client = _GraphClient(False)

    def tick(now: float, robot_heard: bool = True) -> str:
        report_service_visibility(watch, client, robot_heard, status, journal, now)
        return msgpack.unpackb(status.payload(), raw=False)["supervisor_service"]

    # Две проверки без службы — ещё не повод.
    assert tick(100.0) == SERVICE_UNKNOWN
    assert tick(101.0) == SERVICE_UNKNOWN
    assert journal.warnings == []

    assert tick(102.0) == SERVICE_MISSING
    assert len(journal.warnings) == 1
    assert "/supervisor/execute" in journal.warnings[0]
    assert "не видна 2 с" in journal.warnings[0]
    assert "quest-site-probe.md, раздел 3.8" in journal.warnings[0]

    # Служба так и не видна — в журнале одна строка, а не строка в секунду.
    assert tick(103.0) == SERVICE_MISSING
    assert len(journal.warnings) == 1

    client._ready = True
    assert tick(160.0) == SERVICE_OK
    assert journal.infos == ["quest: служба /supervisor/execute снова видна (не была видна 60 с)"]
    assert tick(161.0) == SERVICE_OK
    assert len(journal.infos) == 1


def test_silent_robot_is_not_reported_as_a_missing_service() -> None:
    """Арбитр молчит: оператору уже сказано «робот не отвечает» (#5621), служба тут ни при чём."""
    watch = ServiceWatch()
    status = StatusAggregator()
    journal = _Journal()
    for second in range(6):
        report_service_visibility(watch, _GraphClient(False), False, status, journal, float(second))
    assert status.supervisor_service == SERVICE_UNKNOWN
    assert journal.warnings == []


def test_node_without_a_service_client_reports_unknown() -> None:
    watch = ServiceWatch()
    status = StatusAggregator()
    report_service_visibility(watch, None, True, status, _Journal(), 0.0)
    assert status.supervisor_service == SERVICE_UNKNOWN


def test_status_says_unknown_until_the_node_has_checked() -> None:
    assert msgpack.unpackb(StatusAggregator().payload(), raw=False)["supervisor_service"] == SERVICE_UNKNOWN


def test_node_checks_the_service_every_status_tick_before_the_payload() -> None:
    """Узел зовёт проверку из таймера ``robot_status``, до сборки payload, и «слышен ли робот» берёт у арбитра.

    Разбираем исходник, а не импортируем узел: ему нужен ROS.
    """
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    node_class = next(
        node for node in ast.parse(source).body if isinstance(node, ast.ClassDef) and node.name == "QuestNode"
    )
    timer = next(
        node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == "_on_status_timer"
    )
    calls = {ast.unparse(node.func): node for node in ast.walk(timer) if isinstance(node, ast.Call)}

    assert "report_service_visibility" in calls
    assert calls["report_service_visibility"].lineno < calls["self._status.payload"].lineno
    arguments = [ast.unparse(argument) for argument in calls["report_service_visibility"].args]
    assert arguments == [
        "self._service_watch",
        "self._srv_execute",
        "not self.ws_server._arbiter_floor.is_silent()",
        "self._status",
        "self.get_logger()",
        "time.monotonic()",
    ]
    # Состояние проверки живёт в узле между тиками.
    init = next(node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == "__init__")
    assignments = [ast.unparse(node) for node in ast.walk(init) if isinstance(node, ast.Assign)]
    assert "self._service_watch = ServiceWatch()" in assignments


def test_node_checks_the_dock_server_on_the_same_tick_before_the_payload() -> None:
    """Сервер стыковки (#6302) проверяется тем же тиком и тем же «слышен ли робот», что служба руля."""
    source = (Path(rob_box_quest.__file__).parent / "quest_node.py").read_text(encoding="utf-8")
    node_class = next(
        node for node in ast.parse(source).body if isinstance(node, ast.ClassDef) and node.name == "QuestNode"
    )
    timer = next(
        node for node in node_class.body if isinstance(node, ast.FunctionDef) and node.name == "_on_status_timer"
    )
    calls = {ast.unparse(node.func): node for node in ast.walk(timer) if isinstance(node, ast.Call)}
    assert calls["report_dock_service"].lineno < calls["self._status.payload"].lineno
    arguments = [ast.unparse(argument) for argument in calls["report_dock_service"].args]
    assert arguments == [
        "self.bridge.goals",
        "not self.ws_server._arbiter_floor.is_silent()",
        "self._status",
        "self.get_logger()",
        "time.monotonic()",
    ]
