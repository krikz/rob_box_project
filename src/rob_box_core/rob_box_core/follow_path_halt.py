"""Общие имена остановки «сироты» FollowPath (#4435, #4458): один путь для тулов навигации и сторожа.

``FOLLOW_PATH_CANCEL_SRV`` — сервис отмены целей ``controller_server``; ``NAV_CMD_VEL_TOPIC`` — вход navigation
у ``twist_mux``: туда пишет ``controller_server``, а когда в цепочке сглаживатель Nav2 — сглаживатель.
Тулы навигации (``rob_box_mcp_tools.tools.navigation.ControllerHalt``) и нода-сторож
(``rob_box_teleop.followpath_watchdog_node``) берут имена отсюда.

``HaltTwist`` — нулевая скорость от имени Nav2 (#5455). Ею пользуется сторож. Тулы навигации пока публикуют ноль
сами, прямо в ``NAV_CMD_VEL_TOPIC``: образ ``voice-assistant`` ставит этот пакет из тега ``rob_box_dialog_core``
(ADR-0167), и новое имя появится там только после выпуска ядра и подъёма пина.
"""

from typing import Callable

FOLLOW_PATH_CANCEL_SRV = "/follow_path/_action/cancel_goal"
NAV_CMD_VEL_TOPIC = "/cmd_vel"
#: Вход сглаживателя Nav2 (#5455), когда он в цепочке: ``controller_server`` и ``behavior_server`` пишут сюда,
#: ``velocity_smoother`` — в ``NAV_CMD_VEL_TOPIC`` (docker/main/scripts/nav2/start_nav2_direct.sh,
#: ``NAV2_SMOOTH_CMD_VEL=true``).
NAV_RAW_CMD_VEL_TOPIC = "/cmd_vel_nav"
#: Имя узла сглаживателя. Подписан он на ``NAV_RAW_CMD_VEL_TOPIC`` — значит, стоит в цепочке.
VELOCITY_SMOOTHER_NODE = "velocity_smoother"
#: Разворот у цели (#4694): вход twist_mux priority 15, выше Nav2 (10), ниже замков руля.
YAW_AT_GOAL_CMD_VEL_TOPIC = "/cmd_vel_yaw"
#: Сколько нулевых ``Twist`` подряд публикуется при остановке (с запасом на потерю одного кадра).
ZERO_TWIST_REPEATS = 3


class HaltTwist:
    """Нулевая скорость от имени Nav2 — туда же, куда пишет сам контроллер (#5455).

    Сглаживатель в цепочке шлёт в ``/cmd_vel`` свой поток двадцать раз в секунду. Ноль, опубликованный рядом с
    этим потоком, живёт до следующего сообщения сглаживателя (≤50 мс): колёса получают рывок «стоп — снова
    вперёд», а остановка быстрее не становится. Поэтому при сглаживателе ноль идёт на его вход. Он тормозит с
    тем же пределом, что и по нулю самого контроллера, и не ждёт своего ``velocity_timeout`` (1 с), если
    контроллер замолчал, нуля не сказав. Сглаживателя в цепочке нет — ноль идёт прямо в ``/cmd_vel``, как раньше.

    В цепочке ли он, видно по графу: подписан ли узел ``velocity_smoother`` на ``/cmd_vel_nav``. Переменной
    окружения нет намеренно: остановку зовут с двух плат (сторож на Main, тулы навигации на Sound), и настройка,
    размазанная по двум compose, однажды разошлась бы с командой запуска Nav2. Чужой подписчик темы (запись bag
    на стенде) сглаживателем не считается. Граф не ответил или узла в нём нет — ноль идёт прямо в mux.

    Оба издателя создаются сразу: издатель, созданный в момент остановки, первое сообщение теряет.
    """

    def __init__(self, node, twist_type: Callable[[], object]) -> None:
        self._node = node
        self._twist_type = twist_type
        self._direct = node.create_publisher(twist_type, NAV_CMD_VEL_TOPIC, 10)
        self._raw = node.create_publisher(twist_type, NAV_RAW_CMD_VEL_TOPIC, 10)

    def smoother_in_chain(self) -> bool:
        """Подписан ли сглаживатель Nav2 на свой вход прямо сейчас."""
        try:
            endpoints = list(self._node.get_subscriptions_info_by_topic(NAV_RAW_CMD_VEL_TOPIC))
        except Exception:  # noqa: BLE001 - остановка не должна упасть на запросе графа: тогда как без сглаживателя
            return False
        return any(getattr(endpoint, "node_name", None) == VELOCITY_SMOOTHER_NODE for endpoint in endpoints)

    def publish(self) -> str:
        """Опубликовать ``ZERO_TWIST_REPEATS`` нулей. Возвращает тему, в которую они ушли, — для журнала."""
        smoothed = self.smoother_in_chain()
        publisher = self._raw if smoothed else self._direct
        for _ in range(ZERO_TWIST_REPEATS):
            publisher.publish(self._twist_type())
        return NAV_RAW_CMD_VEL_TOPIC if smoothed else NAV_CMD_VEL_TOPIC
