"""later.py - дела на потом (ADR-0182): таймер, напоминание, «через пять минут поезжай в столовую».

Разбор срока, список и слова - в ядре (``rob_box_dialog.later``). Здесь - тул модели, файл списка в ``/data`` и часы: раз в
секунду узел тулов смотрит, чей срок подошёл, и отдаёт дело диалогу темой :data:`TOPIC` (:meth:`LaterTool.tick`). Диалог
начинает ход: напоминание говорит код, просьбу исполняет модель теми же тулами, что и сразу. Весь список уходит диалогу
защёлкнутой темой :data:`PLAN_TOPIC` при каждом изменении: без него на «хватит, больше не объезжай» робот не знал, что отменять.

Откуда просили - из хода диалога, а не от модели (``llm_adapter.TURN_CONTEXT_ARGS``): дело из чата вернётся в тот же чат.

На проводе зарядки (``charging``) отложенную поездку робот не начинает, а говорит, что пора. Дела проверок - e2e и стенда HIL - в бой
не переходят (:meth:`LaterTool.trial`).
"""

from typing import Any, Callable, List

from rob_box_dialog.later import Later
from rob_box_dialog_host.later_registry import TOPIC as PLAN_TOPIC
from rob_box_dialog_host.later_turns import TOPIC
from rob_box_dialog_host.now_section import robot_zone

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, shared_publisher

#: Как часто смотрим на часы, с.
TICK_S = 1.0


class LaterTool(MCPTool):
    """Поставить, показать или отменить дело на потом."""

    event_source = "inproc:later"
    tick_s = TICK_S

    def __init__(self, node: Any = None, path: str = "", charging: Callable[[], bool] = lambda: False) -> None:
        super().__init__(node)
        self.book = Later(path, zone=robot_zone(), log=self.log_info, tell=self._tell, charging=charging)

    @property
    def name(self) -> str:
        return "later"

    @property
    def telegram_visible(self) -> bool:
        return True  # «напомни через час» из чата вернётся в чат

    @property
    def slice(self) -> str:
        return "personality"

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def description(self) -> str:
        return (
            "Дела на потом: таймер, напоминание и любая просьба не на сейчас, а на срок: «через пять минут поезжай в "
            "столовую», «в три часа включи музыку», «каждые десять минут объезжай этаж», «напомни через час "
            "выключить духовку», «разбуди в семь», «поставь таймер на пять минут». Зови его вместо самой поездки или "
            "музыки: в срок робот сделает это сам. «Постой в холле десять минут и вернись» - поездка в холл, за ней "
            "act «через 10 минут»: после поездки срок идёт с приезда. Запланированное видно в planned: «хватит», "
            "«больше не надо», «я передумал» о нём - cancel, «давай лучше раз в час», «в восемь», «добавь пять "
            "минут» - move, сколько осталось - list. Без этого тула словами не обещай: не сделаешь. Времени не "
            "назвали - спроси, не выдумывай. Ждать события («когда придёт Маша», «если кто войдёт», «следи за "
            "дверью») робот не умеет - так и скажи, не обещай. На когда поставлено, скажет код: сам не пиши."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="do",
                type="string",
                required=True,
                enum=["remind", "act", "timer", "list", "move", "cancel"],
                description=(
                    "remind - сказать человеку в срок, что сделать ему: «напомни через час позвонить, а в девять выключить "
                    "свет» - два remind; act - самому сделать в срок: поехать, включить, рассказать, спросить, "
                    "поздравить, позвать; timer - сообщить, что время вышло; list - что запланировано и сколько осталось; "
                    "move - другой срок тому, что уже запланировано; cancel - отменить."
                ),
            ),
            MCPToolParameter(
                name="when",
                type="string",
                required=False,
                description=(
                    "Срок словами человека, по-русски: «через 20 минут», «в три часа», «завтра в 7 утра», «в пятницу "
                    "в 18:30», «каждый день в 21:00», «по будням в 9 утра», «каждые 10 минут», «каждый час до "
                    "18:00». День и часть суток сам не добавляй. У timer - на сколько: «5 минут». У move - новый "
                    "срок или «ещё 5 минут», «на час раньше». У cancel - только если назвали."
                ),
            ),
            MCPToolParameter(
                name="what",
                type="string",
                required=False,
                description=(
                    "Без времени. remind - что напомнить: «выключить духовку», «пора вставать». act - просьба, как "
                    "её сказали бы в тот момент: «поезжай в столовую», «включи музыку». timer - для чего, если "
                    "сказали: «для пиццы». cancel и move - слова дела: «таймер», «столовая», «про врача»; «все» - "
                    "только если просят отменить всё."
                ),
            ),
            MCPToolParameter(
                name="promise",
                type="string",
                required=False,
                description=(
                    "Только для act: то же от первого лица: «поеду в столовую», «включу музыку»; у повтора - «буду "
                    "объезжать этаж»."
                ),
            ),
        ]

    def execute(self, do: Any, when: Any = "", what: Any = "", promise: Any = "", chat: str = "",
                known_speaker_name: str = "", heard_text: str = "", **_: Any) -> MCPToolResult:
        """``chat``, ``known_speaker_name`` и ``heard_text`` - скрытые аргументы хода: чат, откуда просят, чей это голос и что
        человек сказал."""
        reply = self.book.call({"do": do, "when": when, "what": what, "promise": promise}, chat or "",
                               known_speaker_name or "", heard_text or "")
        return MCPToolResult(success=reply.done, data=reply.data(), message=reply.said,
                             error=None if reply.done else reply.reason)

    def trial(self, on: bool) -> None:
        """Режим e2e владельца включили или выключили (``mcp_server._apply_e2e_mode``)."""
        self.book.trial(on)

    def tick(self) -> None:
        """Чей срок подошёл - диалогу. Слушать ещё некому (диалог перезапускается) - дело ждёт."""
        if not self.book.items:
            return
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме узла

        publisher = shared_publisher(self.node, String, TOPIC, 10)
        if not publisher.get_subscription_count():
            return
        for due in self.book.tick():
            message = String()
            message.data = due.wire()
            publisher.publish(message)
            self.log_info(f"⏰ [later] срок: {due.kind} → {due.chat or 'голос'}")

    def _tell(self, deeds: str) -> None:
        """Список сменился - диалогу; перезапущенный голос получит его сразу."""
        if self.node is None:
            return
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415
        from std_msgs.msg import String  # noqa: PLC0415

        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        message = String()
        message.data = deeds
        shared_publisher(self.node, String, PLAN_TOPIC, latched).publish(message)


__all__ = ["LaterTool", "PLAN_TOPIC", "TICK_S", "TOPIC"]
