"""«Забудь меня» (ADR-0123 §11, #7152): имя, голос, лицо, записи и встречи - у всех хозяев сразу.

Контракт:
  1. Сначала вопрос ``needs_forget_me_confirmation``; ``confirm`` без него не засчитывается.
  2. Стёрты голос, лица этого голоса, их встречи, записи о человеке и записи о его лице; чужое не тронуто.
  3. Что не вышло - названо в ``left``; не ответил никто - отказ, а не «забыл». Камера не ответила - голос цел: по нему
     ищется лицо, и просьбу можно повторить.
"""

import importlib.util
import json
import sys
import types
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from rob_box_dialog import knowledge as kn
from rob_box_dialog.memory import has_evidence
from rob_box_dialog.respond import ActionResult, phrase_from_result
from rob_box_dialog_host.voice_memory import VoiceMemory

_PKG = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools"
SASHA, BORIS = "spk_sasha", "spk_boris"
FACE = "fff371fe-0000-4000-8000-000000000001"

pytestmark = pytest.mark.unit


@pytest.fixture
def modules(monkeypatch):
    """Модули тулов без пакета: его ``__init__`` тянет ROS2."""
    for name in ("rclpy", "rclpy.action", "std_msgs", "std_msgs.msg"):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    tools_pkg = types.ModuleType("rob_box_mcp_tools.tools")
    tools_pkg.__path__ = [str(_PKG / "tools")]
    monkeypatch.setitem(sys.modules, "rob_box_mcp_tools.tools", tools_pkg)
    loaded = {}
    for short in ("face_notes", "people", "forget_person", "memory"):
        full = f"rob_box_mcp_tools.tools.{short}"
        monkeypatch.delitem(sys.modules, full, raising=False)
        spec = importlib.util.spec_from_file_location(full, _PKG / "tools" / f"{short}.py")
        module = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, full, module)
        spec.loader.exec_module(module)
        loaded[short] = module
    return SimpleNamespace(**loaded)


@pytest.fixture
def memory(tmp_path):
    store = VoiceMemory(db_path=str(tmp_path / "voice_memory.db"), session_id="issue_7152")
    store.save_fact("Любит зелёный чай", speaker_id=SASHA)
    store.save_fact("Разливал чай на бумаги", speaker_id="face:fff371fe")
    store.save_fact("Болеет за Спартак", speaker_id=BORIS)
    yield store
    store.close()


def _left(memory):
    return [row["speaker_id"] for row in memory.conn.execute("SELECT speaker_id FROM voice_facts ORDER BY id")]


def _tool(modules, memory, *, voice=True, faces=(FACE,)):
    """Тул с хозяевами-заглушками: что у кого просили - в ``asked``; часы идут сами - между вопросом и «да» 5 с."""
    asked = []

    def ask(owner, answer):
        return lambda whose: asked.append((owner, whose)) or answer

    owners = modules.forget_person.Owners(
        voice=ask("voice", voice), faces=ask("faces", None if faces is None else list(faces)), meetings=ask("meetings", 1))
    ticks = iter(range(0, 1000, 5))
    tool = modules.memory.MemoryForgetTool(SimpleNamespace(voice_memory=memory), clock=lambda: next(ticks), owners=owners)
    tool.log_info = lambda _line: None
    return tool, asked


def _said(result):
    data = result.data
    outcome = ActionResult("t", 1, "personality", kn.MEMORY_FORGET_TOOL, "action.local",
                           data.get("status", "done"), data.get("reason"), data)
    return phrase_from_result(outcome).text


def test_it_asks_and_then_every_owner_forgets(modules, memory):
    tool, asked = _tool(modules, memory)
    question = tool.execute(me=True, confirm=True, speaker_id=SASHA)
    assert question.data["reason"] == kn.FORGET_ME_CONFIRM_REASON and asked == [] and len(_left(memory)) == 3
    done = tool.execute(me=True, confirm=True, speaker_id=SASHA)
    assert done.success and has_evidence(kn.MEMORY_FORGET_TOOL, done.data) and done.data["count"] == 2
    assert asked == [("faces", SASHA), ("meetings", [FACE]), ("voice", SASHA)], "голос - последним: по нему ищется лицо"
    assert _left(memory) == [BORIS]
    assert _said(done) == "Забыл тебя: стёр имя, голос, лицо и записи. Встретимся — познакомимся заново."


def test_no_face_and_no_records_are_not_named(modules, memory):
    tool, _asked = _tool(modules, memory, faces=())
    tool.execute(me=True, speaker_id="spk_new")
    done = tool.execute(me=True, confirm=True, speaker_id="spk_new")
    assert _said(done) == "Забыл тебя: стёр имя и голос. Встретимся — познакомимся заново."
    assert len(_left(memory)) == 3


@pytest.mark.parametrize("silent, asked_owners, said", [
    ({"faces": None}, ["faces", "meetings"],
     "Стёр записи. А имя, голос и лицо — не вышло, попроси ещё раз чуть позже."),
    ({"voice": None}, ["faces", "meetings", "voice"],
     "Стёр лицо и записи. А имя и голос — не вышло, попроси ещё раз чуть позже."),
], ids=["camera", "biometrics"])
def test_what_was_not_erased_is_named_and_can_be_asked_again(modules, memory, silent, asked_owners, said):
    """Камера на другой плате молчит - голос не трогаем: стёртый голос оставил бы лицо с именем навсегда."""
    tool, asked = _tool(modules, memory, **silent)
    tool.execute(me=True, speaker_id=SASHA)
    done = tool.execute(me=True, confirm=True, speaker_id=SASHA)
    assert done.success and done.data["partly"] is True and [owner for owner, _whose in asked] == asked_owners
    assert _said(done) == said


def test_nobody_answered_is_not_forgotten(modules, memory):
    tool, _asked = _tool(modules, memory, voice=None, faces=None)
    tool.execute(me=True, speaker_id="spk_new")
    done = tool.execute(me=True, confirm=True, speaker_id="spk_new")
    assert not done.success
    assert _said(done) == "Не вышло: хозяева памяти не ответили, и я всё ещё помню тебя. Попроси ещё раз чуть позже."


def test_yes_to_all_records_does_not_forget_the_person(modules, memory):
    """Спросили про записи - «да» стирает записи, а не человека: вопросы разные."""
    tool, asked = _tool(modules, memory)
    tool.execute(everything=True, speaker_id=SASHA)
    crossed = tool.execute(me=True, confirm=True, speaker_id=SASHA)
    assert crossed.data["reason"] == kn.FORGET_ME_CONFIRM_REASON and asked == []


def test_faces_owner_is_tried_again_while_the_client_wakes_up(modules):
    """Клиент сервиса заводится при первом вызове и находит владельца не сразу; отказ владельца не повторяется."""
    answers = [(False, "owner_unavailable", {}), (True, "", {"ids": [FACE]})]
    calls = []

    def call(*args):
        calls.append(args)
        return answers.pop(0)

    clock = iter([0.0, 0.1, 0.7, 5.0])
    assert modules.forget_person.faces_by(call, clock=lambda: next(clock), sleep=lambda _s: None)(SASHA) == [FACE]
    assert calls[0] == (7, "", f"voice:{SASHA}", "") and len(calls) == 2
    refused = modules.forget_person.faces_by(lambda *_args: (False, "bad_id", {}), sleep=lambda _s: None)
    assert refused(SASHA) is None


def test_the_voice_owner_answers_by_the_request_id(modules):
    """Просьба уходит темой, ответ берётся по своему ``request_id``; чужой ответ не в счёт."""
    subscribed = {}
    node = SimpleNamespace(create_subscription=lambda _type, topic, callback, _depth: subscribed.update({topic: callback}))

    def publish(message):
        asked = json.loads(message.data)
        deliver = subscribed[modules.forget_person.VOICE_FORGOTTEN_TOPIC]
        deliver(SimpleNamespace(data=json.dumps({**asked, "request_id": "чужой", "ok": False})))
        deliver(SimpleNamespace(data=json.dumps({**asked, "ok": True})))

    node.create_publisher = lambda _type, topic, _depth: SimpleNamespace(publish=publish)
    assert modules.forget_person.ros_voice(node)(SASHA) is True


def test_meetings_of_the_forgotten_face_go_on_every_map(tmp_path):
    from rob_box_mcp_tools.sightings_store import SightingsStore

    store = SightingsStore(str(tmp_path / "maps.db"))
    row = {"t_start": 1.0, "t_end": 2.0, "samples": 3}
    for map_id, person in (("этаж", FACE), ("дом", FACE), ("этаж", FACE[:8]), ("этаж", "aaaa1111-другой")):
        store.add(map_id, {"person_id": person, **row})
    assert store.forget([FACE]) == 3 and store.count() == 1 and store.forget([]) == 0
