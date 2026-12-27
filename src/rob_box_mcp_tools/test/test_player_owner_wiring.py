"""Проводка владельца плеера v2 в ``mcp_server`` (ADR-0149 PR-4b, #3312).

С PR-13b старый путь удалён, с PR-15 снят и флаг выбора движка: ``PlayerOwner`` — единственный
писатель снимка, ``/fail`` идёт к нему; ``mcp_server.yaml`` в обеих копиях совпадает и объявлен нодой
с теми же типами.
"""

import json
import re
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from rob_box_dialog_host.music_player_state import parse_music_state
from rob_box_mcp_tools.engine.evening import live_evening
from rob_box_mcp_tools.engine.set_break import set_waits

from .test_mcp_server import _FakeLogger, _FakePublisher, _load_mcp_server_module

pytestmark = pytest.mark.unit


@pytest.fixture(autouse=True)
def _history_in_memory(monkeypatch):
    """``music_history`` сета (#3399) — не в общую ``/data`` хоста."""
    monkeypatch.setenv("VOICE_MEMORY_DB_PATH", ":memory:")


REPO = Path(__file__).resolve().parents[3]
#: YAML узлов — только у робота (#6302: копий в пакете нет).
CONFIG_DIRS = [REPO / "docker/sound/config/voice_assistant"]


class _Node:
    def __init__(self):
        self.params = {"music_clock_latency": 0.5, "music_reasoner": True,
                       "music_reasoner_deadline_s": 45.0, "music_dj_lines": True, "music_tracks_dir": "", "music_chooser": "deterministic"}
        self.music_state_pub = _FakePublisher()
        self.created = []
        self._logger = _FakeLogger()
        self.registry = SimpleNamespace(tools=[], execute=lambda name, **kw: None)
        self.registry.register = self.registry.tools.append

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_logger(self):
        return self._logger

    def create_publisher(self, msg_type, topic, qos):
        self.created.append(topic)
        return _FakePublisher()


def _manager():
    """Звуковой сервер (``RenardoRuntime``, #3614): контекст, палитра, ``send_osc``, слушатель ``/fail``."""
    return SimpleNamespace(context=lambda: {}, known_synth_names=lambda: frozenset(), send_osc=lambda *a: None,
                           osc_fail_listener=None, turn_master=lambda knobs: SimpleNamespace(applied=True))


def test_owner_is_attached_unconditionally(monkeypatch):
    """PR-13b/PR-15: старый путь и флаг удалены — владелец плеера v2 единственный."""
    module = _load_mcp_server_module(monkeypatch)
    node, manager = _Node(), _manager()
    assert module._attach_player_owner(node, manager) is not None
    assert [t.name for t in node.registry.tools] == ["dj_set", "request_music", "generate_music", "edit_music"]  # #4029


def test_no_manager_attaches_nothing_loudly(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)
    node = _Node()
    assert module._attach_player_owner(node, None) is None
    assert node.created == [] and node.registry.tools == []
    assert any("RenardoRuntime" in m for m in node._logger.error_messages)


def test_v2_owner_is_the_only_state_writer(monkeypatch):
    module = _load_mcp_server_module(monkeypatch)
    node, manager = _Node(), _manager()
    state_pub = node.music_state_pub
    owner = module._attach_player_owner(node, manager)
    # code — #6949 Ж4; levels — эквалайзер на лице (#3780); dialog/output — песня файлом в чат, где её просили (#5542)
    assert owner is not None and node.created == [
        "/voice/music/event", "/voice/music/code", "/voice/music/levels", "/dialog/output"]
    assert manager.osc_fail_listener == owner.on_server_fail
    # PR-5: сет v2 поверх владельца; PR-6: одиночный club-трек v2
    assert [t.name for t in node.registry.tools] == ["dj_set", "request_music", "generate_music", "edit_music"]  # #4029
    first = json.loads(state_pub.published[0])
    assert first["state"] == "idle" and first["dj"] == {"enabled": False}
    assert node.music_state_pub is None  # публикатор снимка — только у владельца
    assert not hasattr(module.MCPServer, "publish_music_state")  # старого писателя нет (PR-13)
    assert node._dj_set_tool is node.registry.tools[0]
    assert node._dj_set_tool.publish_code is not None  # код живого сета — на /voice/music/code (#6949 Ж4)
    node._dj_set_tool.editor.eq.edit(["more_bass"], "rec1")  # ручки записи (#6949): дека ставит их на старте трека
    assert owner._adapter.eq("rec1") == {"low": 4.0, "high": 0.0} and owner._adapter.eq("rec2") == {}
    node._dj_set_tool.render.evening.turn("live")  # «сегодня всё вживую» (#6949) — в снимке, его читает диалог
    assert live_evening(parse_music_state(state_pub.published[-1])) and len(state_pub.published) == 2
    node._dj_set_tool.breaks.session = object()  # сет ждёт конца заказанной песни — тоже в снимке
    owner.publish_state()
    assert set_waits(parse_music_state(state_pub.published[-1]))


def test_the_speech_of_a_set_start_is_spoken_by_speak_text_and_can_be_cut(monkeypatch):
    """#3609: начало сета говорит тем же ``speak_text``; сет видит, договорена ли речь, и может её оборвать."""
    module = _load_mcp_server_module(monkeypatch)
    node, asked, left, hushed = _Node(), [], ["a", "b"], []
    result = SimpleNamespace(data={"speech_ids": ["a", "b"]})
    tool = SimpleNamespace(unfinished=lambda ids: [i for i in ids if i in left], hush=hushed.append)
    node.registry.execute = lambda name, **kw: asked.append((name, kw)) or result
    node.registry.get_tool = {"speak_text": tool}.get
    module._attach_player_owner(node, _manager())
    dj_set = node._dj_set_tool
    assert dj_set.research is not None  # образ диджея есть у кого спросить
    spoken = dj_set.say("Добрый вечер")
    assert asked == [("speak_text", {"text": "Добрый вечер"})] and spoken.talking()
    spoken.hush()
    left.clear()
    assert hushed == [["a", "b"]] and not spoken.talking()
    result.data = None  # речь не принята - ждать нечего, бит входит сразу
    assert dj_set.say("Добрый вечер") is None


def test_a_ready_song_is_posted_to_the_chat_it_was_ordered_from(monkeypatch):
    """#5542: песня готова через минуту, ход чата давно кончился - в ``/dialog/output`` пишет сам владелец музыки, от
    имени агента чатов: сообщения других агентов бот в чат не несёт."""
    module, sent = _load_mcp_server_module(monkeypatch), []
    node = _Node()
    node.create_publisher = lambda msg_type, topic, qos: SimpleNamespace(publish=lambda msg: sent.append((topic, msg)))
    module._attach_player_owner(node, _manager())
    (request,) = [tool for tool in node.registry.tools if tool.name == "request_music"]
    sent.clear()

    request.choir._post("telegram:42", '{"id": "x"}', "song")
    request.choir._post("telegram:42", "Файл не вышел.")

    assert [(topic, m.agent, m.channel_ref, m.text, m.kind) for topic, m in sent] == [
        ("/dialog/output", "telegram", "telegram:42", '{"id": "x"}', "song"),
        ("/dialog/output", "telegram", "telegram:42", "Файл не вышел.", ""),
    ]


def _load(name):
    (config_dir,) = CONFIG_DIRS
    return yaml.safe_load((config_dir / name).read_text(encoding="utf-8"))


def test_yaml_copies_match_and_are_declared_with_the_same_types():
    # ADR-0004: один файл — одна секция; у mcp_server.yaml — только своя.
    assert _load("mcp_server.yaml") == {"mcp_server": {"ros__parameters": {
        "music_clock_latency": 0.5, "music_reasoner": True, "music_reasoner_deadline_s": 45.0,
        "music_dj_lines": True, "music_tracks_dir": "/data/music_v2/tracks",
        "music_chooser": "chain",
        "music_duck_db": -9.0, "music_duck_attack_ms": 80.0, "music_duck_release_ms": 400.0,  # PR-7d
        "later_file": "/data/later.json"}}}  # ADR-0182
    src = (REPO / "src/rob_box_mcp_tools/rob_box_mcp_tools/mcp_server.py").read_text(encoding="utf-8")
    assert re.search(r'declare_parameter\("music_clock_latency", V2_CLOCK_LATENCY_S\)', src)
    assert re.search(r'declare_parameter\("music_reasoner", True\)', src)
    assert re.search(r'declare_parameter\("music_reasoner_deadline_s", V2_REASONER_DEADLINE_S\)', src)
    assert re.search(r'declare_parameter\("music_dj_lines", True\)', src)  # В2 (06.10): реплика на переходе
    assert re.search(r'declare_parameter\("music_chooser", CHOOSER_DEFAULT_MODE\)', src)  # PR-7: режим выбора пьесы


def test_music_engine_flag_is_gone():
    """PR-15: флага выбора движка нет ни в нодах, ни в launch-файлах, ни в конфигах."""
    paths = [
        "src/rob_box_mcp_tools/rob_box_mcp_tools/mcp_server.py",
        "src/rob_box_voice/rob_box_voice/dialog_node.py",  # PR-15 15p: нода v1 удалена, диалог — v2
        "docker/sound/config/voice_assistant/voice_assistant_headless.launch.py",
        "src/rob_box_voice/launch/voice_assistant.launch.py",
    ]
    for rel in paths:
        assert "music_engine" not in (REPO / rel).read_text(encoding="utf-8"), rel
    for config_dir in CONFIG_DIRS:
        assert not (config_dir / "music_engine.yaml").exists(), config_dir
