"""Ролик наблюдения «понаблюдай» в чат (#6158): id из ``DialogOutput(kind=video)``, байты берёт у узла наблюдения
``fetch``, отправка - ``ChatSender``. Сеть и ROS не нужны: ``fetch`` и бот подставные.
"""

from __future__ import annotations

import asyncio
import json
import sys
import types
from types import SimpleNamespace

import pytest

from rob_box_telegram import observe_video
from rob_box_telegram.chat_sender import ChatSender

OID = "20261217T211100Z_Курит_ли"


def test_payload_parsing():
    text = json.dumps({"id": OID, "caption": "x" * 2000}, ensure_ascii=False)
    observation_id, caption = observe_video.parse_payload(text)
    assert observation_id == OID and len(caption) == observe_video.CAPTION_MAX


@pytest.mark.parametrize("bad", [
    "не json", "[]", '{"caption": "x"}', '{"id": 5}', '{"id": "../20261217T211100Z_x"}',
    '{"id": "20261217T211100Z_x/../../etc"}', '{"id": ".hidden"}', '{"id": "20261217T211100Z_"}',
    '{"id": "/data/observations/20261217T211100Z_x"}',
])
def test_payload_without_an_archive_folder_id_is_not_ours(bad):
    assert observe_video.parse_payload(bad) is None


class Bot:
    def __init__(self):
        self.videos, self.photos, self.messages = [], [], []

    async def send_video(self, **kw):
        self.videos.append(kw)
        return SimpleNamespace(message_id=1)

    async def send_photo(self, **kw):
        self.photos.append(kw)
        return SimpleNamespace(message_id=2)

    async def send_message(self, **kw):
        self.messages.append(kw)
        return SimpleNamespace(message_id=3)


class Owner:
    def __init__(self, reply):
        self.reply, self.asked = reply, []

    def __call__(self, observation_id, op):
        self.asked.append((observation_id, op))
        return self.reply


def _send(bot, owner, payload):
    asyncio.run(ChatSender(bot, rich=False).send_observation_video(7, payload, owner))


def _payload(caption="Курит ли человек? - нет"):
    return json.dumps({"id": OID, "caption": caption}, ensure_ascii=False)


def test_video_from_the_owner_goes_out_as_a_video_with_caption():
    bot, owner = Bot(), Owner((True, "", "video", b"mp4-bytes"))

    _send(bot, owner, _payload())

    assert owner.asked == [(OID, observe_video.OP_CLIP)]
    assert bot.videos == [
        {"chat_id": 7, "video": b"mp4-bytes", "caption": "Курит ли человек? - нет", "supports_streaming": True}
    ]
    assert bot.photos == [] and bot.messages == []


def test_mosaic_without_a_video_goes_out_as_a_photo():
    bot = Bot()

    _send(bot, Owner((True, "", "mosaic", b"jpeg")), _payload())

    assert bot.videos == [] and bot.photos == [{"chat_id": 7, "photo": b"jpeg", "caption": "Курит ли человек? - нет"}]


@pytest.mark.parametrize("reason, fragment", [
    ("bad_id", "нет в архиве"), ("no_clip", "ни ролика"), ("privacy_mode", "выставки"),
    ("owner_unavailable", "не ответило"), ("error", "не удалось"),
])
def test_owner_refusal_is_said_honestly_and_nothing_is_sent(reason, fragment):
    bot = Bot()

    _send(bot, Owner((False, reason, "", b"")), _payload())

    assert bot.videos == [] and bot.photos == []
    assert len(bot.messages) == 1 and fragment in bot.messages[0]["text"]


def test_ok_without_bytes_is_not_a_video():
    bot = Bot()

    _send(bot, Owner((True, "", "video", b"")), _payload())

    assert bot.videos == [] and len(bot.messages) == 1


def test_bad_payload_never_reaches_the_owner():
    bot, owner = Bot(), Owner((True, "", "video", b"x"))

    _send(bot, owner, '{"id": "../etc"}')

    assert owner.asked == [] and bot.videos == [] and len(bot.messages) == 1


class _DeadBot(Bot):
    async def send_video(self, **kw):
        raise RuntimeError("telegram refused")


def test_failed_send_video_says_it_did_not_go(monkeypatch):
    bot = _DeadBot()
    sender = ChatSender(bot, rich=False)

    async def no_wait(_seconds):
        return None

    monkeypatch.setattr(asyncio, "sleep", no_wait)
    asyncio.run(sender.send_observation_video(7, _payload(), Owner((True, "", "video", b"mp4"))))

    assert bot.videos == [] and bot.messages[-1] == {"chat_id": 7, "text": observe_video.SEND_FAILED}


def _fake_people(monkeypatch, client):
    srv = types.ModuleType("rob_box_perception_msgs.srv")
    srv.People = SimpleNamespace(Request=lambda: SimpleNamespace())
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs", types.ModuleType("rob_box_perception_msgs"))
    monkeypatch.setitem(sys.modules, "rob_box_perception_msgs.srv", srv)
    return SimpleNamespace(create_client=lambda _type, _name: client)


def test_ros_fetch_without_a_ready_service_is_owner_unavailable(monkeypatch):
    node = _fake_people(monkeypatch, SimpleNamespace(service_is_ready=lambda: False))

    assert observe_video.ros_fetch(node)(OID) == (False, "owner_unavailable", "", b"")


def test_ros_fetch_reads_kind_and_bytes_from_the_owner(monkeypatch):
    response = SimpleNamespace(ok=True, reason="", data_json=json.dumps({"kind": "video", "bytes": 3}), jpeg=[1, 2, 3])

    class Future:
        def add_done_callback(self, callback):
            callback(self)

        def result(self):
            return response

    asked = []

    class Client:
        def service_is_ready(self):
            return True

        def call_async(self, request):
            asked.append((request.op, request.person_id))
            return Future()

    node = _fake_people(monkeypatch, Client())

    assert observe_video.ros_fetch(node)(OID) == (True, "", "video", bytes([1, 2, 3]))
    assert asked == [(observe_video.OP_CLIP, OID)]
