"""later.py - дела на потом (ADR-0182): таймер, напоминание, «через пять минут поезжай в столовую».

Разбор срока, список и слова - в ядре (``rob_box_dialog.later``). Здесь - тул модели, файл списка в ``/data`` и часы: раз в
секунду узел тулов смотрит, чей срок подошёл, и отдаёт дело диалогу темой :data:`TOPIC` (:meth:`LaterTool.tick`). Диалог
начинает ход: напоминание говорит код, просьбу исполняет модель теми же тулами, что и сразу. Весь список уходит диалогу
защёлкнутой темой :data:`PLAN_TOPIC` при каждом изменении: без него на «хватит, больше не объезжай» робот не знал, что отменять.

Откуда просили - из хода диалога, а не от модели (``llm_adapter.TURN_CONTEXT_ARGS``): дело из чата вернётся в тот же чат.

На проводе зарядки (``charging``) отложенную поездку робот не начинает, а говорит, что пора. Дела проверок - e2e и стенда HIL - в бой
не переходят (:meth:`LaterTool.trial`).

«Когда придёт Маша, передай ей…»: кого робот видит и узнал по голосу, говорит диалог темой :data:`MET_TOPIC` (:meth:`LaterTool.on_met`);
«когда увидишь кошку», «когда залает собака», «когда все уйдут» - так же. Знает ли он Машу в лицо - из темы имён (``people_registry``): не
знает - так и скажет, ставя дело; звуки различает, пока включено ухо (``hears``). Провод зарядки (``charging``) и музыку (``playing``) -
«когда отключу провод», «когда закончится песня» - список смотрит сам, раз в секунду. Сам смотрит и на людей, пока ждёт поднятой руки
(``look``, :class:`~rob_box_mcp_tools.hand_look.HandLook`), но пора ли, решает диалог: он знает, свободен ли робот.
"""

from typing import Any, Callable, Iterable, List, Optional

from rob_box_dialog import later_sign
from rob_box_dialog.later import Due, Later
from rob_box_dialog.later_wait import seen_of
from rob_box_dialog_host.later_registry import TOPIC as PLAN_TOPIC
from rob_box_dialog_host.later_turns import TOPIC
from rob_box_dialog_host.meet_watch import TOPIC as MET_TOPIC
from rob_box_dialog_host.now_section import robot_zone
from rob_box_dialog_host.people_registry import TOPIC as PEOPLE_TOPIC
from rob_box_dialog_host.people_registry import PeopleRegistry

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, shared_publisher
from ..hand_look import HandLook

#: Как часто смотрим на часы, с.
TICK_S = 1.0


class LaterTool(MCPTool):
    """Поставить, показать или отменить дело на потом."""

    event_source = "inproc:later"
    tick_s = TICK_S

    def __init__(self, node: Any = None, path: str = "", charging: Callable[[], Optional[bool]] = lambda: None,
                 playing: Callable[[], Optional[bool]] = lambda: None, hears: Callable[[], bool] = lambda: False) -> None:
        super().__init__(node)
        self.people = PeopleRegistry()
        self.look = HandLook(node, lambda: later_sign.awaited(self.book.items))
        self.book = Later(path, zone=robot_zone(), log=self.log_info, tell=self._tell, charging=charging, people=self.people.names,
                          playing=playing, hears=hears, sees=self.look.able)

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
            "Дела на потом: таймер, напоминание и любая просьба не на сейчас, а на срок, до встречи с человеком или до "
            "события: "
            "«через пять минут поезжай в столовую», «в три часа включи музыку», «каждые десять минут объезжай "
            "этаж», «напомни через час выключить духовку», «разбуди в семь», «поставь таймер на пять минут», «когда "
            "придёт Маша, передай ей, что ужин в холодильнике», «передай Маше, что ужин готов», «когда встретишь "
            "Степаныча, спроси, где ключи», "
            "«когда я вернусь, напомни про цветы», «скажи, если кто войдёт», «когда увидишь кошку, пришли фото», "
            "«если заплачет малыш, напиши мне», «подъезжай к тому, кто поднимет руку», «когда помашу, "
            "сфотографируй нас», "
            "«когда отключу провод, поезжай в столовую», «когда закончится песня, расскажи анекдот», «когда "
            "освободишься, спой», «когда все уйдут, выключи музыку», «когда я скажу „вечеринка“, включи музыку и "
            "танцуй». Зови его вместо самой поездки или музыки: в срок "
            "робот сделает это сам. «Постой в "
            "холле десять минут и вернись» - поездка в холл, за ней "
            "act «через 10 минут»: после поездки срок идёт с приезда. Запланированное видно в planned: «хватит», "
            "«больше не надо», «я передумал», «забудь слово „вечеринка“» о нём - cancel, «давай лучше раз в час», «в "
            "восемь», «добавь пять "
            "минут» - move, сколько осталось - list. Без этого тула словами не обещай: не сделаешь. Времени не "
            "назвали - спроси, не выдумывай. Чего ждать, робот замечает сам: пришёл человек (узнаёт в лицо и по "
            "голосу), в кадре кошка, собака, птица, мяч, сумка, телефон или книга, залаяла собака, кто-то плачет, "
            "кричит, стучит, звонит в дверь, храпит, хлопает в ладоши, пищит датчик, разбилось стекло, льётся вода, "
            "кто-то поднял руку выше головы, "
            "отключили или вставили провод "
            "зарядки, закончилась музыка, он сам освободился, все ушли (так же - «когда я уйду», «когда Маша уйдёт»), "
            "сказали условное слово («когда я скажу…», «на слово…», «давай договоримся: я говорю „смирно“, а ты "
            "замираешь»). О "
            "другом («когда закипит чайник», «когда Маша уснёт», «когда зарядишься») тоже зови: чего он не дождётся и "
            "почему, скажет код. На когда поставлено, скажет код: сам не пиши."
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
                    "remind - сказать человеку в срок, что сделать ему: «напомни через час позвонить, а в девять "
                    "выключить свет» - два remind; передать слова тому, кто придёт, и сообщить, что он пришёл, - "
                    "тоже remind; act - самому сделать в срок: поехать, включить, прислать фото, рассказать, "
                    "спросить, поздороваться, поздравить, позвать; timer - сообщить, что время вышло; list - "
                    "что запланировано и сколько осталось; move - другой срок тому, что уже запланировано; "
                    "cancel - отменить."
                ),
            ),
            MCPToolParameter(
                name="when",
                type="string",
                required=False,
                description=(
                    "Срок словами человека, по-русски: «через 20 минут», «в три часа», «завтра в 7 утра», «в "
                    "пятницу в 18:30», «каждый день в 21:00», «по будням в 9 утра», «каждые 10 минут», «каждый час "
                    "до 18:00». День и часть суток сам не добавляй. Или чего ждать, словами человека: «когда придёт "
                    "Маша», «когда встретишь Степаныча», «когда я вернусь», «когда кто-нибудь придёт» (просят передать, "
                    "а когда - не сказали: «когда увидишь Машу»), «когда увидишь "
                    "кошку», «когда залает собака», «когда подниму руку», «когда отключу провод», «когда закончится "
                    "песня», «когда я скажу "
                    "„вечеринка“» (само слово - в "
                    "кавычках). У timer - на сколько: «5 минут». У move "
                    "- новый срок или «ещё 5 минут», «на час раньше». У cancel - только если назвали."
                ),
            ),
            MCPToolParameter(
                name="what",
                type="string",
                required=False,
                description=(
                    "Без времени. remind - что напомнить: «выключить духовку», «пора вставать»; что передать: «ужин "
                    "в холодильнике». act - просьба словами человека, как её сказали бы в тот момент: «поезжай в "
                    "столовую», «включи музыку», «спроси, где ключи», «полай»; чем её исполнить, решишь тогда. timer - "
                    "для чего, если сказали: «для пиццы». cancel и move - "
                    "слова дела: «таймер», «столовая», «про врача»; «все» - только если просят отменить всё."
                ),
            ),
            MCPToolParameter(
                name="promise",
                type="string",
                required=False,
                description=(
                    "Только для act: то же от первого лица: «поеду в столовую», «включу музыку», «спрошу, где "
                    "ключи»; у повтора - «буду объезжать этаж»."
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

    def listen(self) -> None:
        """Кто пришёл и кого робот знает в лицо - от диалога и зрения."""
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме узла

        self.node.create_subscription(String, MET_TOPIC, self.on_met, 10)
        self.node.create_subscription(String, PEOPLE_TOPIC, lambda message: self.people.feed(message.data), _latched())

    def tick(self) -> None:
        """Чей срок подошёл и чего дождались - диалогу. Слушать ещё некому (диалог перезапускается) - дело ждёт."""
        self.look.tick()
        if self._publisher().get_subscription_count():
            self._send(self.book.tick())

    def on_met(self, message: Any) -> None:
        """Диалог увидел или услышал человека: дела до этой встречи - ему же."""
        seen = seen_of(message.data)
        if seen is not None:
            self._send(self.book.met(seen))

    def _send(self, dues: Iterable[Due]) -> None:
        from std_msgs.msg import String  # noqa: PLC0415

        for due in dues:
            message = String()
            message.data = due.wire()
            self._publisher().publish(message)
            self.log_info(f"⏰ [later] {due.met or 'срок'}: {due.kind} → {due.chat or 'голос'}")

    def _publisher(self) -> Any:
        from std_msgs.msg import String  # noqa: PLC0415

        return shared_publisher(self.node, String, TOPIC, 10)

    def _tell(self, deeds: str) -> None:
        """Список сменился - диалогу; перезапущенный голос получит его сразу."""
        if self.node is None:
            return
        from std_msgs.msg import String  # noqa: PLC0415

        message = String()
        message.data = deeds
        shared_publisher(self.node, String, PLAN_TOPIC, _latched()).publish(message)


def _latched() -> Any:
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: PLC0415

    return QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


__all__ = ["LaterTool", "MET_TOPIC", "PEOPLE_TOPIC", "PLAN_TOPIC", "TICK_S", "TOPIC"]
