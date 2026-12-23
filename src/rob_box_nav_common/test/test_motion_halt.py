"""«Стой» снимает цели всех действий движения, никого не ждёт и пишет в журнал, что снял (#7002)."""

import types

import pytest

from rob_box_nav_common.follow_path_halt import FOLLOW_PATH_CANCEL_SRV
from rob_box_nav_common.motion_halt import MOTION_ACTIONS, MotionHalt, cancel_service


class _CancelGoal:
    """Тип сервиса вместо ``action_msgs.srv.CancelGoal``: пустой запрос - все цели действия."""

    class Request:
        pass


class _Future:
    def __init__(self):
        self.callbacks = []

    def add_done_callback(self, callback):
        self.callbacks.append(callback)


class _Client:
    """Клиент отмены: запомнить запросы и порядок. ``wait_for_service`` нет - ждать узлу «стой» нельзя."""

    def __init__(self, service, order):
        self.service = service
        self.ready = True
        self.broken = False
        self.requests = []
        self.futures = []
        self._order = order

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        if self.broken:
            raise RuntimeError("клиент сломан")
        self._order.append(self.service)
        self.requests.append(request)
        self.futures.append(_Future())
        return self.futures[-1]


class _Node:
    def __init__(self):
        self.clients = {}
        self.order = []
        self.lines = []

    def create_client(self, kind, service):
        assert kind is _CancelGoal
        self.clients[service] = _Client(service, self.order)
        return self.clients[service]

    def get_logger(self):
        return types.SimpleNamespace(
            info=lambda line: self.lines.append(("info", line)),
            warning=lambda line: self.lines.append(("warning", line)),
            error=lambda line: self.lines.append(("error", line)),
        )


class _Answered:
    """Готовое будущее: ответ сервера или исключение."""

    def __init__(self, goals=0, code=0, error=None):
        self._answer = types.SimpleNamespace(return_code=code, goals_canceling=[object()] * goals)
        self._error = error

    def result(self):
        if self._error is not None:
            raise self._error
        return self._answer


def _reply(node, action, answered, call=-1):
    """Сервер действия ответил на отмену (по умолчанию - на последнюю)."""
    for callback in node.clients[cancel_service(action)].futures[call].callbacks:
        callback(answered)


@pytest.fixture
def node():
    return _Node()


@pytest.fixture
def halt(node):
    return MotionHalt(node, _CancelGoal)


def test_service_name_is_the_one_the_followpath_halt_uses():
    assert cancel_service("follow_path") == FOLLOW_PATH_CANCEL_SRV


def test_clients_exist_before_the_first_stop(node, halt):
    """Клиент, созданный в момент остановки, сервера ещё не видит: первое «стой» пропадало."""
    assert list(node.clients) == [cancel_service(action) for action in MOTION_ACTIONS]
    assert node.order == []


def test_stop_cancels_every_goal_of_every_motion_action(node, halt):
    halt("стой")
    assert {service: len(client.requests) for service, client in node.clients.items()} == {
        cancel_service(action): 1 for action in MOTION_ACTIONS
    }
    for client in node.clients.values():
        assert vars(client.requests[0]) == {}, "запрос пустой: нулевой goal_id - все цели"


def test_trips_are_cancelled_before_their_own_steps(node, halt):
    """Дерево поездки принимает отмену шага за его успешный конец: пока поездка жива, она пошла бы дальше."""
    halt("стой")
    trips = [cancel_service("navigate_to_pose"), cancel_service("navigate_through_poses")]
    assert node.order[: len(trips)] == trips


def test_an_unseen_server_still_gets_the_request_and_a_line(node, halt):
    node.clients[cancel_service("spin")].ready = False
    node.clients[cancel_service("backup")].ready = False
    halt("стой")
    assert all(len(client.requests) == 1 for client in node.clients.values())
    assert node.lines == [("warning", "стой: сервера не видно, отмена послана вслепую: spin, backup")]


def test_a_broken_client_does_not_leave_the_others_running(node, halt):
    node.clients[cancel_service("navigate_to_pose")].broken = True
    halt("стой")
    stopped = [service for service, client in node.clients.items() if client.requests]
    assert stopped == [cancel_service(action) for action in MOTION_ACTIONS if action != "navigate_to_pose"]
    assert node.lines == [("error", "стой: отмена navigate_to_pose не ушла: клиент сломан")]


def test_the_log_says_what_was_stopped(node, halt):
    halt("стой")
    for action in MOTION_ACTIONS:
        _reply(node, action, _Answered(goals=1 if action == "spin" else 0))
    assert node.lines == [("info", "стой: снято spin, целей 1")]


@pytest.mark.parametrize("code", [0, 2, 3], ids=["нет целей", "нет такой цели", "цель уже кончилась"])
def test_nothing_to_cancel_is_one_line_after_the_last_answer(node, halt, code):
    halt("стой")
    for action in MOTION_ACTIONS[:-1]:
        _reply(node, action, _Answered(code=code))
    assert node.lines == []
    _reply(node, MOTION_ACTIONS[-1], _Answered(code=code))
    assert node.lines == [("info", "стой: отменять было нечего")]


def test_each_stop_counts_its_own_answers(node, halt):
    """Два «стой» подряд: ответы первого не закрывают второе."""
    halt("стой")
    halt("стой")
    for action in MOTION_ACTIONS[:3]:
        _reply(node, action, _Answered(), call=0)
    for action in MOTION_ACTIONS[3:]:
        _reply(node, action, _Answered(), call=1)
    assert node.lines == []


def test_a_refusal_is_a_warning(node, halt):
    halt("стой")
    for action in MOTION_ACTIONS:
        _reply(node, action, _Answered(code=1 if action == "follow_path" else 0))
    assert node.lines == [("warning", "стой: follow_path отказал в отмене, код 1")]


def test_a_failed_answer_does_not_raise_into_the_executor(node, halt):
    halt("стой")
    _reply(node, "backup", _Answered(error=RuntimeError("сервер пропал")))
    assert node.lines == [("error", "стой: отмена backup не прошла: сервер пропал")]
