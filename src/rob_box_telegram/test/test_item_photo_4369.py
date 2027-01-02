"""Снимок предмета карты в чат (#4369, ADR-0169 §3): номер из ``DialogOutput(kind=photo)``, байты берёт у слоя карты
``fetch``, отправка - ``ChatSender``. Сеть и ROS не нужны: ``fetch`` и бот подставные.
"""

from __future__ import annotations

import asyncio
import json
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_nav_common import map_layer_status
from rob_box_telegram import item_photo, person_photo
from rob_box_telegram.chat_sender import ChatSender

ITEM = "2f1d6c1e-6d0b-4a53-9a43-0c5e8f1b7a90"
CAPTION = "диван Барсик (рыжая обивка)"
SRV = Path(__file__).resolve().parents[2] / "rob_box_perception_msgs" / "srv" / "MapItemPhoto.srv"


def fields(half):
    """Поля половины ``.srv``: 0 - запрос, 1 - ответ."""
    text = SRV.read_text(encoding="utf-8").split("---")[half]
    return [line.split()[1] for line in text.splitlines() if line and not line.startswith("#")]


#: Поля - из самого ``.srv``: другого бот не запишет.
Request = type("Request", (), {"__slots__": fields(0)})


def payload(**changes):
    body = {"id": ITEM, "caption": CAPTION, "kind": kn.ITEM_PHOTO_KIND, **changes}
    return json.dumps(body, ensure_ascii=False)


class Bot:
    def __init__(self):
        self.photos, self.messages = [], []

    async def send_photo(self, **kw):
        self.photos.append(kw)
        return SimpleNamespace(message_id=1)

    async def send_message(self, **kw):
        self.messages.append(kw)
        return SimpleNamespace(message_id=2)


class Layer:
    """Слой карты: ``reply`` - его ответ."""

    def __init__(self, reply):
        self.reply, self.asked = reply, []

    def __call__(self, item_id):
        self.asked.append(item_id)
        return self.reply


def deliver(bot, layer, text):
    asyncio.run(item_photo.deliver(ChatSender(bot, rich=False), 7, text, layer))


@pytest.mark.parametrize(
    "text, kind",
    [
        (payload(), kn.ITEM_PHOTO_KIND),
        (json.dumps({"id": "fff371fe", "caption": "лицо"}), ""),
        (json.dumps({"id": "fff371fe", "kind": kn.COLLAGE_KIND}), kn.COLLAGE_KIND),
        ("не json", ""),
        ("[]", ""),
    ],
)
def test_photo_of_an_item_is_told_from_the_photo_of_a_face(text, kind):
    assert item_photo.kind_of(text) == kind


def test_photo_goes_out_with_its_caption_and_nothing_is_said_after_it():
    bot, layer = Bot(), Layer((b"jpeg", ""))

    deliver(bot, layer, payload())

    assert layer.asked == [ITEM]
    assert bot.photos == [{"chat_id": 7, "photo": b"jpeg", "caption": CAPTION}]
    assert bot.messages == []


@pytest.mark.parametrize("caption, sent", [("", None), ("x" * 2000, "x" * item_photo.CAPTION_MAX)])
def test_caption_is_one_telegram_takes(caption, sent):
    bot = Bot()

    deliver(bot, Layer((b"jpeg", "")), payload(caption=caption))

    assert bot.photos[0]["caption"] == sent


@pytest.mark.parametrize(
    "reply, said",
    [
        ((b"", "Такого предмета на карте уже нет"), "Такого предмета на карте уже нет."),
        ((b"", item_photo.NO_ANSWER), "Слой карты не ответил, снимок не получил."),
        ((b"", ""), "Снимок получить не удалось."),
    ],
)
def test_without_a_photo_the_chat_is_told_why(reply, said):
    bot = Bot()

    deliver(bot, Layer(reply), payload())

    assert bot.photos == []
    assert bot.messages == [{"chat_id": 7, "text": said}]


def test_typing_stops_when_the_photo_comes():
    async def turn():
        sender = ChatSender(Bot(), rich=False)
        sender.begin(7)
        await item_photo.deliver(sender, 7, payload(), Layer((b"jpeg", "")))
        return await sender.stop(7)

    assert asyncio.run(turn()) is False


class DeadBot(Bot):
    async def send_photo(self, **kw):
        raise RuntimeError("telegram refused")


def test_photo_telegram_refused_is_not_called_sent():
    bot = DeadBot()

    deliver(bot, Layer((b"jpeg", "")), payload())

    assert bot.messages == [{"chat_id": 7, "text": person_photo.failed_phrase()}]


PHOTO = SimpleNamespace(ok=True, message="", jpeg=[255, 216])
NO_PHOTO = SimpleNamespace(ok=False, message="Такого предмета на карте уже нет", jpeg=[])


class Client:
    """Клиент сервиса слоя: ``reply`` - его ответ, ``None`` - молчит; ``error`` - ответ не прочитался; ``ready`` -
    сервис в сети."""

    def __init__(self, reply=PHOTO, error=None, ready=True):
        self._reply, self._error, self._ready = reply, error, ready
        self.asked = []

    def wait_for_service(self, timeout_sec):
        return self._ready

    def call_async(self, request):
        self.asked.append(request.item_id)
        return SimpleNamespace(
            add_done_callback=lambda done: self._reply and done(None),
            exception=lambda: self._error,
            result=lambda: self._reply,
        )


@pytest.fixture
def node_with(monkeypatch):
    """Нода с клиентом ``client``; ``created`` - заведённые клиенты сервисов."""
    srv = types.ModuleType("rob_box_perception_msgs.srv")
    srv.MapItemPhoto = SimpleNamespace(Request=Request)
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs", types.ModuleType("rob_box_perception_msgs"))
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs.srv", srv)
    monkeypatch.setattr(item_photo, "CALL_TIMEOUT_S", 0.01)

    def build(client):
        node = SimpleNamespace(created=[])
        node.create_client = lambda _type, name: node.created.append(name) or client
        return node

    return build


@pytest.mark.parametrize("client", [Client(ready=False), Client(reply=None), Client(error=ValueError())])
def test_layer_that_did_not_answer_gives_no_photo(node_with, client):
    assert item_photo.ros_fetch(node_with(client))(ITEM) == (b"", item_photo.NO_ANSWER)


@pytest.mark.parametrize("reply, given", [(PHOTO, (b"\xff\xd8", "")), (NO_PHOTO, (b"", NO_PHOTO.message))])
def test_layer_answers_with_a_photo_or_with_a_reason(node_with, reply, given):
    assert item_photo.ros_fetch(node_with(Client(reply)))(ITEM) == given
    assert set(vars(reply)) == set(fields(1))


def test_layer_is_asked_by_the_number_of_the_item_through_one_client(node_with):
    client = Client()
    node = node_with(client)

    item_photo.ros_fetch(node)(ITEM)
    item_photo.ros_fetch(node)("другой")

    assert client.asked == [ITEM, "другой"]
    assert node.created == [map_layer_status.PHOTO_SERVICE]
