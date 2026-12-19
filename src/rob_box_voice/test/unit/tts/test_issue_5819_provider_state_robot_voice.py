"""#5819 - ``/voice/tts/provider_state`` называет голос РОБОТА отдельно от голоса последней реплики.

Стенд, сеанс владельца 14.12.2026 15:12Z: ``tts_node`` синтезирует ``English_Jovialman`` (выбор владельца,
восстановлен из ``/data/tts_voice_state.json`` после пересоздания контейнера), а модель в ``tts_context`` видит
``male-qn-qingse`` - голос провайдера по умолчанию. Диалогу голос робота взять было неоткуда: поле ``voice`` сообщения
- голос последней реплики, у роли сказки он свой (#4045). Здесь - сторона ``tts_node``: поле ``robot_voice``.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.core import voice_owner  # noqa: E402
from rob_box_voice.core.voice_owner import VOICE_CHANGED, VoiceOwner, robot_voice_of  # noqa: E402
from rob_box_voice.tts_node import TTSNode  # noqa: E402

OWNER_CHOICE = {"provider": "minimax", "requested": "Весельчак", "applied": "English_Jovialman"}
MINIMAX_DEFAULT, YANDEX_DEFAULT = "male-qn-qingse", "anton"


def _node(state=None, sounding="minimax"):
    """То, что читает ``TTSNode._publish_provider_state``, без остального узла."""
    node = SimpleNamespace(
        provider_state_pub=MagicMock(),
        get_logger=MagicMock(),
        _effective_provider=lambda: sounding,
        _provider_dead_until={},
        _persist_provider_state=MagicMock(),
        _publish_voices_catalog=MagicMock(),
        _voice_owner=SimpleNamespace(state=dict(state or {})),
    )
    return node


def _published(node) -> dict:
    return json.loads(node.provider_state_pub.publish.call_args.args[0].data)


# -- владелец голоса: какой голос у робота ---------------------------------------------------------------------------


def test_robot_voice_is_the_choice_of_the_owner_for_the_sounding_provider():
    node = SimpleNamespace(_voice_owner=SimpleNamespace(state=dict(OWNER_CHOICE)))
    assert robot_voice_of(node, "minimax", MINIMAX_DEFAULT) == "English_Jovialman"
    assert robot_voice_of(node, "minimax", MINIMAX_DEFAULT, "synthesis_ok", "Russian_BrightHeroine") == "English_Jovialman"


def test_provider_without_a_choice_has_its_default_voice():
    """Звучит запасной после сбоя основного: выбор владельца - голос другого провайдера, здесь он ни при чём."""
    node = SimpleNamespace(_voice_owner=SimpleNamespace(state=dict(OWNER_CHOICE)))
    assert robot_voice_of(node, "yandex", YANDEX_DEFAULT) == YANDEX_DEFAULT


@pytest.mark.parametrize("node", [
    SimpleNamespace(),                                                 # владельца голоса на узле ещё нет
    SimpleNamespace(_voice_owner=SimpleNamespace(state={})),            # выбора не было: файла нет
    SimpleNamespace(_voice_owner=SimpleNamespace(state={"provider": "minimax", "applied": ""})),
    SimpleNamespace(_voice_owner=SimpleNamespace(state=None)),
])
def test_without_a_choice_the_robot_voice_is_the_default(node):
    assert robot_voice_of(node, "minimax", MINIMAX_DEFAULT) == MINIMAX_DEFAULT


def test_announcement_of_a_change_carries_the_new_voice_before_the_state_is_updated():
    """Владелец объявляет смену до того, как обновит своё состояние: новый голос - в самом объявлении."""
    node = SimpleNamespace(_voice_owner=SimpleNamespace(state=dict(OWNER_CHOICE)))
    assert robot_voice_of(node, "minimax", MINIMAX_DEFAULT, VOICE_CHANGED, "Russian_ReliableMan") == "Russian_ReliableMan"
    assert robot_voice_of(node, "yandex", YANDEX_DEFAULT, VOICE_CHANGED, "alena") == "alena"
    assert robot_voice_of(node, "minimax", MINIMAX_DEFAULT, VOICE_CHANGED, "") == "English_Jovialman"


# -- tts_node: поле в сообщении ---------------------------------------------------------------------------------------


def test_startup_after_a_restart_tells_the_restored_choice_as_the_robot_voice():
    node = _node(OWNER_CHOICE)
    TTSNode._publish_provider_state(node, "startup", voice="English_Jovialman")
    sent = _published(node)
    assert (sent["provider"], sent["robot_voice"], sent["voice"]) == ("minimax", "English_Jovialman", "English_Jovialman")
    assert sent["default_voice"] == MINIMAX_DEFAULT and sent["reason"] == "startup"


def test_reply_of_a_tale_role_does_not_rename_the_robot_voice():
    """После реплики роли ``voice`` - её голос, ``robot_voice`` - по-прежнему выбор владельца."""
    node = _node(OWNER_CHOICE)
    TTSNode._publish_provider_state(node, "synthesis_ok", provider="minimax", voice="Russian_BrightHeroine")
    sent = _published(node)
    assert sent["voice"] == "Russian_BrightHeroine" and sent["robot_voice"] == "English_Jovialman"


def test_fallback_provider_tells_its_own_default_as_the_robot_voice():
    node = _node(OWNER_CHOICE, sounding="yandex")
    TTSNode._publish_provider_state(node, "provider_dead")
    sent = _published(node)
    assert (sent["provider"], sent["robot_voice"]) == ("yandex", YANDEX_DEFAULT)


def test_node_that_never_had_a_choice_tells_the_default():
    node = _node()
    TTSNode._publish_provider_state(node, "startup", voice=None)
    assert _published(node)["robot_voice"] == MINIMAX_DEFAULT


# -- владелец целиком: восстановление и смена ---------------------------------------------------------------------------


class _OwnerNode:
    """Минимум ``TTSNode``, который трогает владелец голоса; ``provider_state`` публикует настоящий метод узла."""

    def __init__(self) -> None:
        self.provider = "minimax"
        self.provider_state_pub = MagicMock()
        self._provider_dead_until: dict = {}
        self._persist_provider_state = MagicMock()
        self._publish_voices_catalog = MagicMock()
        self._voice_owner = None
        self.logger = MagicMock()

    def get_logger(self):
        return self.logger

    def _effective_provider(self):
        return self.provider

    def _on_set_provider(self, msg):
        self.provider = json.loads(msg.data)["provider"]

    @staticmethod
    def _param_for_set_voice_provider(provider):
        return f"{provider}_voice", provider

    def _apply_set_voice(self, param, display, provider, voice, source):
        pass

    def _publish_provider_state(self, reason, provider=None, voice=None):
        TTSNode._publish_provider_state(self, reason, provider=provider, voice=voice)

    def sent(self):
        return [json.loads(call.args[0].data) for call in self.provider_state_pub.publish.call_args_list]


def _owner(tmp_path, node):
    owner = VoiceOwner(node, str(tmp_path / "tts_voice_state.json"), lambda *args: None)
    node._voice_owner = owner
    return owner


def test_restore_after_a_restart_announces_the_saved_choice_as_the_robot_voice(tmp_path):
    voice_owner.write_state(str(tmp_path / "tts_voice_state.json"), OWNER_CHOICE)
    node = _OwnerNode()
    owner = _owner(tmp_path, node)

    owner.restore()
    node._publish_provider_state("startup", voice=owner.state.get("applied"))   # как в ``TTSNode.__init__``

    assert [(sent["reason"], sent["robot_voice"]) for sent in node.sent()] == [
        (VOICE_CHANGED, "English_Jovialman"), ("startup", "English_Jovialman"),
    ]


def test_change_of_voice_announces_the_new_one_and_later_replies_keep_it(tmp_path):
    node = _OwnerNode()
    owner = _owner(tmp_path, node)

    owner.on_request(SimpleNamespace(data=json.dumps({"request_id": "r1", "voice": "Russian_ReliableMan"})))
    node._publish_provider_state("synthesis_ok", provider="minimax", voice="Russian_BrightHeroine")

    assert [(sent["reason"], sent["voice"], sent["robot_voice"]) for sent in node.sent()] == [
        (VOICE_CHANGED, "Russian_ReliableMan", "Russian_ReliableMan"),
        ("synthesis_ok", "Russian_BrightHeroine", "Russian_ReliableMan"),
    ]



# -- голос ТАРС в provider_state (меню голоса шлема, voice_list.operator_voice) ---------------------------------------


def test_provider_state_tells_the_operator_voice_of_the_sounding_provider():
    node = _node(OWNER_CHOICE)
    node._voice_owner = VoiceOwner(MagicMock(), "", lambda *a: None)
    node._voice_owner.state = dict(OWNER_CHOICE)
    node._voice_owner.operator = {"provider": "minimax", "requested": "x", "applied": "Russian_ReliableMan"}
    TTSNode._publish_provider_state(node, voice_owner.OPERATOR_VOICE_CHANGED, provider="minimax")
    sent = _published(node)
    assert (sent["robot_voice"], sent["operator_voice"]) == ("English_Jovialman", "Russian_ReliableMan")


def test_provider_state_without_an_operator_choice_says_null():
    node = _node(OWNER_CHOICE)
    TTSNode._publish_provider_state(node, "startup", voice="English_Jovialman")
    assert _published(node)["operator_voice"] is None, "свой голос ТАРС не выбран - говорит голосом робота"


# -- голоса агентов и в защёлкнутой /voice/tts/voices (#5827) ---------------------------------------------------------


def _node_with_catalog(state=None):
    """``provider_state`` и защёлкнутый каталог публикуют настоящие методы узла."""
    node = _node(state)
    node.voices_catalog_pub = MagicMock()
    node._publish_voices_catalog = lambda *args: TTSNode._publish_voices_catalog(node, *args)
    return node


def _catalog(node) -> dict:
    return json.loads(node.voices_catalog_pub.publish.call_args.args[0].data)


def test_latched_catalog_tells_the_agent_voices_like_provider_state():
    """Консоль после перезапуска берёт голоса агентов из защёлкнутой темы: ``provider_state`` она не застала."""
    node = _node_with_catalog(OWNER_CHOICE)
    node._voice_owner = VoiceOwner(MagicMock(), "", lambda *a: None)
    node._voice_owner.state = dict(OWNER_CHOICE)
    node._voice_owner.operator = {"provider": "minimax", "requested": "x", "applied": "Russian_ReliableMan"}

    TTSNode._publish_provider_state(node, "synthesis_ok", provider="minimax", voice="Russian_BrightHeroine")

    catalog = _catalog(node)
    assert (catalog["robot_voice"], catalog["operator_voice"]) == ("English_Jovialman", "Russian_ReliableMan")
    assert catalog["voice"] == "Russian_BrightHeroine", "голос последней реплики - как прежде"
    assert catalog["voices"], "сам список голосов на месте"


def test_latched_catalog_without_an_operator_choice_says_null():
    node = _node_with_catalog(OWNER_CHOICE)
    TTSNode._publish_provider_state(node, "startup", voice="English_Jovialman")
    catalog = _catalog(node)
    assert catalog["robot_voice"] == "English_Jovialman"
    assert "operator_voice" in catalog and catalog["operator_voice"] is None, "ключ есть: свой голос ТАРС не выбран"


def test_latched_catalog_carries_the_announced_voice_of_a_change():
    """Объявление смены: в каталоге - новый голос робота, как и в ``provider_state``."""
    node = _node_with_catalog(OWNER_CHOICE)
    TTSNode._publish_provider_state(node, VOICE_CHANGED, provider="minimax", voice="Russian_ReliableMan")
    assert _catalog(node)["robot_voice"] == _published(node)["robot_voice"] == "Russian_ReliableMan"
