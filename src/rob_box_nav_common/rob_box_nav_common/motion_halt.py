"""«Стой» для всего, чем Nav2 везёт робота (#7002): отмена целей каждого действия движения, без ожиданий.

До #7002 голосовое «стой» (Tier-1, ``command_node``) снимало только цели ``navigate_to_pose``. С #6137 поворот на
месте и шаг до 1,5 м идут прямо действиями ``behavior_server`` (``spin``, ``drive_on_heading``, ``backup``): «стой» их
не трогал, и робот доворачивал или доезжал сам. Тул ``stop_navigation`` снимает всё, но зовёт его LLM, а не «стой».

``MOTION_ACTIONS`` - единственный список действий, которые двигают робота. С конфигом Nav2, с тулами навигации и со
сторожем локализации его сверяет ``tests/unit/docker/test_motion_halt_wiring.py``: новый способ ехать, не внесённый
сюда, роняет тест.

Нуля скорости здесь нет намеренно: ``controller_server`` и ``behavior_server``, сняв цель, шлют его сами.
"""

from functools import partial
from typing import Any, Callable, Dict, List

#: Порядок важен: сначала поездки. Дерево поездки принимает отмену своего шага (``follow_path``, ``spin``) за его
#: успешный конец и пошло бы дальше, если бы сама поездка ещё не была снята.
MOTION_ACTIONS = (
    "navigate_to_pose",
    "navigate_through_poses",
    "follow_path",
    "spin",
    "drive_on_heading",
    "backup",
)

#: Коды ``action_msgs/srv/CancelGoal``, при которых ничего не едет: ошибки нет (а целей в ответе нет), такой цели нет,
#: цель уже кончилась. Остальное - отказ снять цель.
NOTHING_TO_CANCEL = (0, 2, 3)


def cancel_service(action: str) -> str:
    """Сервис отмены целей действия."""
    return f"/{action}/_action/cancel_goal"


class MotionHalt:
    """Снять все цели всех ``MOTION_ACTIONS``: ``halt("стой")``.

    Узел «стой» однопоточный, поэтому вызов ничего не ждёт: запросы уходят сразу, ответы разбирает исполнитель узла.
    Клиенты создаются вместе с узлом: клиент, созданный в момент остановки, сервера ещё не видит, и первое «стой»
    пропадало.

    Сервера не видно - запрос уходит всё равно: лишний запрос безвреден, а неотправленный оставил бы робота ехать.
    Сбой одного действия остальным не мешает.
    """

    def __init__(self, node: Any, cancel_type: Any) -> None:
        self._node = node
        self._request: Callable[[], Any] = cancel_type.Request
        self._clients: Dict[str, Any] = {
            action: node.create_client(cancel_type, cancel_service(action)) for action in MOTION_ACTIONS
        }

    def __call__(self, reason: str) -> None:
        unseen: List[str] = []
        idle: List[str] = []
        for action, client in self._clients.items():
            try:
                if not client.service_is_ready():
                    unseen.append(action)
                # Пустой запрос (нулевые uuid и время) - все цели действия.
                client.call_async(self._request()).add_done_callback(partial(self._on_answer, reason, action, idle))
            except Exception as exc:  # noqa: BLE001 - сбой одного действия не должен оставить остальные ехать
                self._node.get_logger().error(f"{reason}: отмена {action} не ушла: {exc}")
        if unseen:
            self._node.get_logger().warning(f"{reason}: сервера не видно, отмена послана вслепую: {', '.join(unseen)}")

    def _on_answer(self, reason: str, action: str, idle: List[str], future: Any) -> None:
        log = self._node.get_logger()
        try:
            answer = future.result()
        except Exception as exc:  # noqa: BLE001 - ответ разбирает исполнитель узла: исключение отсюда уронило бы узел
            log.error(f"{reason}: отмена {action} не прошла: {exc}")
            return
        goals = len(answer.goals_canceling)
        if goals:
            log.info(f"{reason}: снято {action}, целей {goals}")
        elif answer.return_code not in NOTHING_TO_CANCEL:
            log.warning(f"{reason}: {action} отказал в отмене, код {answer.return_code}")
        else:
            idle.append(action)
            if len(idle) == len(self._clients):
                log.info(f"{reason}: отменять было нечего")
