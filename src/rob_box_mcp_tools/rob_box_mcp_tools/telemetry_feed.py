"""Подача телеметрии тулам ``mcp_server``: частые постоянные подписки - в своём узле и своём исполнителе (#6604).

Робот на Lyrical, 20.12.2026: главный поток ``mcp_server`` - 24,5 % ядра Sound Pi. Это поток ``MultiThreadedExecutor``:
на каждое сообщение он просыпается, перебирает сущности узла сервера (их сотня: сервисы, клиенты действий Nav2,
подписки тулов) и отдаёт обработчик пулу. Частое сообщение - ``/odom`` (ICP-одометрия rtabmap, 10 Гц): на неё были
подписаны след ``face_group`` (#6270) и ``get_robot_status``, там же ``/battery_state`` (2 Гц). Проба на ПК (образ
голоса Lyrical): поддельная ``/odom`` 10 Гц поднимает главный поток с 2,8 до 8,4 %, а подписка в узле с одной
сущностью и своим ``SingleThreadedExecutor`` стоит около 1 %.

Здесь - узел ``<имя сервера>_telemetry`` и его исполнитель в фоновом потоке :data:`THREAD_NAME` (имя видно в
``docker top -eLo comm``): одна подписка на топик, сообщение - всем слушателям по очереди; упавший слушатель - строка в
журнал, остальные своё получают. Подписки постоянные и на ходу не снимаются - гонки снятия (#5631) здесь нет. QoS - у
первого подписчика топика.

Узел заводится без глобальных аргументов: launch даёт процессу ``__node:=mcp_server``, и он переименовал бы и этот узел
(два узла с одним именем в графе). Пространство имён - как у сервера; сервисов параметров нет - лишние сущности.

Подачи нет (тесты с подставной нодой, подача не завелась) - :func:`subscribe` подписывает саму ноду, как раньше.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Dict, List, Optional

#: Атрибут ноды сервера, в котором лежит подача (``MCPServer.telemetry_feed``).
ATTRIBUTE = "telemetry_feed"
#: Узел подачи - имя сервера с этим хвостом.
NODE_SUFFIX = "_telemetry"
#: Поток исполнителя подачи (Python 3.14 отдаёт имя потока ОС - его видно по потокам процесса).
THREAD_NAME = "mcp_telemetry"
#: Сколько ждать остановки исполнителя и потока при закрытии, с.
CLOSE_TIMEOUT_S = 2.0
#: Упавший слушатель - строка в журнал не чаще раза в столько секунд (сообщения идут 10 раз в секунду).
LISTENER_ERROR_THROTTLE_S = 60.0

Listener = Callable[[Any], None]


class TelemetryFeed:
    """Узел подачи и его исполнитель: :meth:`subscribe` - слушатель топика; :meth:`start` и :meth:`close` - поток."""

    def __init__(self, node: Any, executor: Any) -> None:
        self._node = node
        self._executor = executor
        self._listeners: Dict[str, List[Listener]] = {}
        self._types: Dict[str, Any] = {}
        self._subscriptions: List[Any] = []
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._closed = False
        executor.add_node(node)

    def topics(self) -> Dict[str, int]:
        """Топики подачи и сколько слушателей у каждого."""
        with self._lock:
            return {topic: len(listeners) for topic, listeners in self._listeners.items()}

    def subscribe(self, msg_type: Any, topic: str, callback: Listener, qos: Any = 10) -> None:
        """Слушатель топика. Первый слушатель заводит подписку узла подачи, следующие к ней только добавляются."""
        with self._lock:
            known = self._types.get(topic)
            if known is None:
                self._subscriptions.append(
                    self._node.create_subscription(msg_type, topic, self._deliverer(topic), qos)
                )
                self._types[topic] = msg_type
                self._listeners[topic] = []
            elif known is not msg_type:
                raise ValueError(f"#6604 подача {topic}: тип {msg_type!r}, а подписка уже на {known!r}")
            self._listeners[topic].append(callback)

    def _deliverer(self, topic: str) -> Listener:
        def deliver(message: Any) -> None:
            with self._lock:
                listeners = tuple(self._listeners.get(topic, ()))
            for listener in listeners:
                try:
                    listener(message)
                except Exception as exc:  # noqa: BLE001 - упавший слушатель не лишает сообщения остальных
                    self._node.get_logger().warning(
                        f"#6604 подача {topic}: слушатель {_name(listener)} упал: {exc!r}",
                        throttle_duration_sec=LISTENER_ERROR_THROTTLE_S,
                    )

        return deliver

    def start(self) -> None:
        """Поток исполнителя подачи. Фоновый: выход процесса его не ждёт."""
        if self._thread is None and not self._closed:
            self._thread = threading.Thread(target=self._spin, name=THREAD_NAME, daemon=True)
            self._thread.start()

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception as exc:  # noqa: BLE001 - поток подачи не роняет сервер, но и не умирает молча
            if self._closed or not self._node.context.ok():
                return  # остановка процесса: контекст закрыт сигналом или подачу закрыли
            self._node.get_logger().error(f"#6604 подача телеметрии остановилась: {exc!r}")

    def close(self) -> None:
        """Остановить исполнитель, дождаться потока, снять узел подачи. Повторный вызов ничего не делает."""
        if self._closed:
            return
        self._closed = True
        try:
            self._executor.shutdown(timeout_sec=CLOSE_TIMEOUT_S)
        except Exception:  # noqa: BLE001 - контекст уже закрыт сигналом: исполнитель и так стоит
            pass
        if self._thread is not None:
            self._thread.join(CLOSE_TIMEOUT_S)
        self._node.destroy_node()


def _name(listener: Listener) -> str:
    return getattr(listener, "__qualname__", None) or repr(listener)


def subscribe(node: Any, msg_type: Any, topic: str, callback: Listener, qos: Any = 10) -> None:
    """Постоянная подписка тула на частый топик: через подачу ноды, если она есть, иначе подпиской самой ноды."""
    feed = getattr(node, ATTRIBUTE, None)
    if isinstance(feed, TelemetryFeed):
        feed.subscribe(msg_type, topic, callback, qos)
    else:
        node.create_subscription(msg_type, topic, callback, qos)


def attach(server: Any) -> Optional[TelemetryFeed]:
    """Узел подачи рядом с ``server`` (тот же контекст) и запущенный поток его исполнителя.

    Не завелась - ``None`` и строка в журнал: подача экономит ЦП, а не нужна для работы, тулы подпишут ноду сервера.
    """
    from rclpy.executors import SingleThreadedExecutor  # noqa: PLC0415 - rclpy только в рантайме сервера
    from rclpy.node import Node  # noqa: PLC0415

    try:
        node = Node(
            server.get_name() + NODE_SUFFIX,
            namespace=server.get_namespace(),
            context=server.context,
            use_global_arguments=False,
            start_parameter_services=False,
        )
        feed = TelemetryFeed(node, SingleThreadedExecutor(context=server.context))
    except Exception as exc:  # noqa: BLE001 - без подачи сервер работает, как до #6604
        server.get_logger().error(f"#6604 подача телеметрии не завелась ({exc!r}): тулы подпишут ноду сервера")
        return None
    feed.start()
    server.get_logger().info(f"📡 #6604 подача телеметрии: узел {node.get_fully_qualified_name()}, поток {THREAD_NAME}")
    return feed


def close(server: Any) -> None:
    """Закрыть подачу сервера, если она есть (до ``destroy_node`` сервера)."""
    feed = getattr(server, ATTRIBUTE, None)
    if isinstance(feed, TelemetryFeed):
        feed.close()
