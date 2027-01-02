#!/usr/bin/env python3
"""camera_photo.py - тул ``camera_photo``: живой снимок с камеры - «пришли фото», «сфотографируй нас».

Тул называет камеру, а кадр берёт и отправляет бот - той же дорогой, что команда /photo (``rob_box_telegram.camera_photo``).
Просят из чата - снимок отдаёт чату ход диалога. Просят вслух - уходит хозяину: снимают людей - робот просит улыбнуться и
считает до одного, потом вспышка на лице, щелчок, снимок; дошёл ли он, скажет бот, вслух.
"""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from rob_box_core import expression_client
from rob_box_dialog import knowledge as kn

from ..base import MCPTool, MCPToolParameter, MCPToolResult, ToolExecutionType, shared_publisher
from .sound import TRIGGER_TOPIC

#: «Покажи карту»: не камера, а карта, которую построил робот; картинку бот берёт у себя, как /photo_map
#: (ядро ``map_photo``).
MAP = "map"
#: Подпись под снимком. Что на нём, никто не знает: его не смотрит ни код, ни модель.
CAPTIONS: Dict[str, str] = {
    "front": "📸 Фронтальная камера",
    "ceiling": "📸 Потолочная камера",
    MAP: "🗺 Карта, которую я построил",
}
#: Чат хозяина: какой он, знает бот (``rob_box_telegram.camera_photo.OWNER``).
OWNER = "telegram:owner"
SMILE = "Улыбнитесь! Три, два, один!"
#: Сколько ждать конца счёта: до него робот может договаривать своё. Не дождались - снимаем, люди уже стоят.
COUNT_WAIT_S = 25.0
POLL_S = 0.1
#: Раз в столько проверок (5 с) - просьба боту держать камеру включённой: без просьб он гасит её через десять секунд.
WARM_POLLS = 50
#: Вспышка и щелчок в миг съёмки: лицо улыбается само.
FLASH = {"fx": "flash", "eyes": "smile", "mouth": "grin", "duration_s": 3.0}
CLICK = "ui_button"
#: Хозяину слать нечем: бот не слушает темы диалога.
NO_BOT = "photo_no_bot"
NO_BOT_SAID = "Снимок отправить некуда: Telegram меня сейчас не слышит."


class CameraPhotoTool(MCPTool):
    """Снимок с камеры робота - в чат или хозяину."""

    def __init__(
        self,
        node: Any = None,
        say: Optional[Callable[[str], Any]] = None,
        post: Optional[Callable[..., None]] = None,
        sleep: Callable[[float], None] = time.sleep,
        pose: Optional[Callable[[], Any]] = None,
    ) -> None:
        """``say`` - сказать вслух и узнать, договорено ли (``set_intro.Spoken``), ``post(чат, текст, вид)`` - в чат,
        ``pose`` - где робот на карте (``map_pose.MapPoseSource``): её бот отметит на карте."""
        super().__init__(node)
        self._say, self._post, self._sleep, self._pose = say, post, sleep, pose

    @property
    def telegram_visible(self) -> bool:
        return True

    @property
    def execution_type(self) -> ToolExecutionType:
        return ToolExecutionType.FAST

    @property
    def name(self) -> str:
        return "camera_photo"

    @property
    def read_only(self) -> bool:
        return True

    @property
    def description(self) -> str:
        return (
            "Снять камерой робота то, что перед ним прямо сейчас, и отправить снимок в Telegram. Звать на «пришли "
            "фото», «сфотографируй меня», «сфоткай нас», «покажи комнату», «покажи, что видишь» (вслух - расскажи) и "
            "когда пора снять по просьбе на потом. Просят в чате - снимок придёт туда же; вслух - уйдёт хозяину, "
            "больше некуда. Снимает и отправляет код, вслух он сам просит улыбнуться и считает «три, два, один»: без "
            "вызова снимок не обещай, что на нём - не описывай. Просят и рассказать, что или кто там, - рядом "
            "get_perception_context; просят другое («и расскажи анекдот») - ответ в speech той же командой: после "
            "снимка слова тебе уже не дадут. Лицо из базы - это person_photo, предмет с карты - map_item_photo, "
            "а «покажи карту» - camera map: карта, которую построил робот."
        )

    @property
    def parameters(self) -> List[MCPToolParameter]:
        return [
            MCPToolParameter(
                name="camera",
                type="string",
                description=(
                    "front - перед роботом (по умолчанию); ceiling - та, что смотрит в потолок: только если просят её "
                    "или потолок; map - не камера, а карта, которую построил робот: «покажи карту», «пришли карту»."
                ),
                required=False,
                enum=["front", "ceiling", "map"],
                default="front",
            ),
            MCPToolParameter(
                name="people",
                type="boolean",
                description="true - снимают людей: «меня», «нас», «Машу»; комнату и что вокруг - false.",
                required=False,
                default=False,
            ),
        ]

    def execute(self, camera: str = "front", people: Any = False, chat: str = "") -> MCPToolResult:
        """``chat`` - скрытый аргумент хода: чат, откуда просят; просят вслух - пусто."""
        data = {"status": "done", "id": camera}
        if chat:  # «отправил» здесь не говорим: кадра ещё нет (как у ``person_photo``, ADR-0148)
            data.update(photo_id=self._photo_id(camera), photo_kind=kn.CAMERA_PHOTO_KIND, caption=CAPTIONS[camera])
            return MCPToolResult(success=True, message="", data=data)
        if not self._bot_hears():
            refused = {"status": "rejected", "reason": NO_BOT, "summary": NO_BOT_SAID}
            return MCPToolResult(success=False, error=NO_BOT, message=NO_BOT_SAID, data=refused)
        shot = threading.Thread(target=self.shoot, args=(camera, people is True), name="camera-photo", daemon=True)
        shot.start()  # счёт длится секунды, а ход диалога ждёт тул три
        return MCPToolResult(success=True, message="", data=data)

    def shoot(self, camera: str, people: bool) -> None:
        """Сняли вслух: счёт, вспышка, просьба боту. Карта - не снимок: ни счёта, ни вспышки."""
        if camera == MAP:
            self._ask_bot(self._photo_id(camera), caption=f"{CAPTIONS[camera]} — попросили вслух", aloud=True)
            self.log_info("🗺 карта - хозяину")
            return
        if people:
            self._count_down(camera)
        self._flash()
        self._ask_bot(camera, caption=f"{CAPTIONS[camera]} — попросили вслух", aloud=True)
        self.log_info(f"📸 снимок ({camera}) - хозяину")

    def _count_down(self, camera: str) -> None:
        """Счёт до конца. Камеру бот включает заранее: первый кадр идёт секунду, а улыбка столько не держится."""
        spoken, polls = self._say(SMILE), 0
        while spoken is not None and spoken.talking() and polls * POLL_S < COUNT_WAIT_S:
            if polls % WARM_POLLS == 0:
                self._ask_bot(camera, warm=True)
            self._sleep(POLL_S)
            polls += 1

    def _photo_id(self, camera: str) -> str:
        """Что просить у бота: камеру; у карты - ещё и где на ней робот, ``map:x:y:курс`` (метры и радианы
        в кадре ``map``). Позы нет (tf не ответил) - просто карта: отметки не будет, а не будет и неправды."""
        if camera != MAP or self._pose is None:
            return camera
        where = self._pose()
        if not getattr(where, "ok", False):
            self.log_info(f"🗺 карта без отметки: {getattr(where, 'reason', '') or 'позы нет'}")
            return camera
        return f"{MAP}:{where.x:.2f}:{where.y:.2f}:{where.theta:.3f}"

    def _ask_bot(self, camera: str, **how: Any) -> None:
        body = {"id": camera, "kind": kn.CAMERA_PHOTO_KIND, **how}
        self._post(OWNER, json.dumps(body, ensure_ascii=False), kind="photo")

    def _flash(self) -> None:
        from std_msgs.msg import String  # noqa: PLC0415 - ROS-типы только в рантайме узла

        expression_client.express(self.node, turn_id="", epoch=0, agent="personality", face=FLASH)
        click = String()
        click.data = json.dumps({"sound": CLICK, "request_id": f"photo-{time.monotonic_ns()}"})
        shared_publisher(self.node, String, TRIGGER_TOPIC, 10).publish(click)

    def _bot_hears(self) -> bool:
        from rob_box_dialog_msgs.msg import DialogOutput  # noqa: PLC0415 - как String выше

        return self._post is not None and shared_publisher(
            self.node, DialogOutput, "/dialog/output", 10
        ).get_subscription_count() > 0
