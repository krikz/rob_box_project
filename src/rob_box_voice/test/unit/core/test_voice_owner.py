"""VoiceOwner: единственный владелец выбранного голоса, событие voice_changed, персист (PR-4 ч.3, #3693)."""

from __future__ import annotations

import json
from types import SimpleNamespace

from rob_box_voice.core.voice_owner import (OPERATOR, OPERATOR_VOICE_CHANGED, VoiceOwner, agent_voice,
                                            operator_voice_of, read_state, write_state)


class _Node:
    """Минимум ``TTSNode``, который трогает владелец голоса."""

    def __init__(self, provider: str = "minimax") -> None:
        self.provider = provider
        self.voices = {}
        self.provider_switches = []
        self.published = []

    def get_logger(self):
        return SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)

    def _effective_provider(self):
        return self.provider

    def _on_set_provider(self, msg):
        payload = json.loads(msg.data)
        self.provider_switches.append(payload)
        self.provider = payload["provider"]

    @staticmethod
    def _param_for_set_voice_provider(provider):
        return f"{provider}_voice", provider

    def _apply_set_voice(self, param, display, provider, voice, source):
        self.voices[provider] = voice
        setattr(self, param, voice)  # живой атрибут голоса провайдера, как у TTSNode

    def _publish_provider_state(self, reason, provider=None, voice=None):
        self.published.append((reason, provider, voice))


def _request(owner, **payload):
    owner.on_request(SimpleNamespace(data=json.dumps(payload)))


def _owner(tmp_path, node=None):
    events = []
    node = node or _Node()
    owner = VoiceOwner(node, str(tmp_path / "tts_voice_state.json"), lambda *a: events.append(a))
    return owner, node, events


def test_known_voice_is_applied_and_event_says_so(tmp_path):
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r1", voice="female-shaonv")
    assert node.voices == {"minimax": "female-shaonv"}
    assert events == [("r1", "female-shaonv", "female-shaonv", "minimax", "")]
    assert node.published[-1] == ("voice_changed", "minimax", "female-shaonv")


def test_voice_of_another_provider_asked_without_provider_is_found_in_the_catalog(tmp_path):
    """#5492: «alena» при звучащем MiniMax - голос Яндекса, и он в каталоге один: владелец переключает провайдера, а не
    отвечает «голос недоступен» про голос, который есть (раньше провайдера обязана была назвать модель)."""
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r2", voice="alena")
    assert node.provider_switches and node.provider_switches[0]["provider"] == "yandex"
    assert node.voices == {"yandex": "alena"}
    assert events == [("r2", "alena", "alena", "yandex", "")]


def test_explicit_provider_is_not_overruled_by_the_catalog(tmp_path):
    """Провайдер назван - голос ищется только у него: «alena» у MiniMax нет, остаётся голос MiniMax по умолчанию."""
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r2", voice="alena", provider="minimax")
    assert node.voices == {"minimax": "male-qn-qingse"}
    assert events == [("r2", "alena", "male-qn-qingse", "minimax", "voice_unavailable")]


def test_cast_voice_asked_by_russian_name_is_applied_as_catalog_id(tmp_path):
    """#4086 «говори голосом Весельчак»: владелец применяет id каталога, событие несёт и просьбу, и применённое."""
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r7", voice="Весельчак")
    assert node.voices == {"minimax": "English_Jovialman"}
    assert events == [("r7", "Весельчак", "English_Jovialman", "minimax", "")]
    assert read_state(str(tmp_path / "tts_voice_state.json"))["applied"] == "English_Jovialman"  # переживёт рестарт


def test_cast_voice_asked_by_id_is_applied(tmp_path):
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r8", voice="English_Jovialman", provider="minimax")
    assert node.voices == {"minimax": "English_Jovialman"} and events[0][2:] == ("English_Jovialman", "minimax", "")


def test_unknown_name_is_not_guessed_event_reports_it(tmp_path):
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r9", voice="Терминатор")
    assert events == [("r9", "Терминатор", "male-qn-qingse", "minimax", "voice_unavailable")]


def test_cross_provider_switches_chain_and_applies_voice(tmp_path):
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r3", voice="zahar", provider="yandex")
    assert node.provider_switches and node.provider_switches[0]["provider"] == "yandex"
    assert node.voices == {"yandex": "zahar"}
    assert events[0][2:] == ("zahar", "yandex", "")


def test_empty_voice_means_default_of_provider(tmp_path):
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r4", voice="", provider="yandex")
    assert node.voices == {"yandex": "anton"} and events[0][4] == ""


def test_unknown_provider_is_rejected_without_changes(tmp_path):
    owner, node, events = _owner(tmp_path)
    _request(owner, request_id="r5", voice="x", provider="elevenlabs")
    assert node.voices == {} and events == [("r5", "x", "", "elevenlabs", "unknown_provider")]


def test_choice_survives_restart(tmp_path):
    owner, _, _ = _owner(tmp_path)
    _request(owner, request_id="r6", voice="Russian_ReliableMan")
    assert read_state(str(tmp_path / "tts_voice_state.json"))["applied"] == "Russian_ReliableMan"
    fresh_node = _Node()  # рестарт: параметры снова дефолтные
    fresh, _, _ = _owner(tmp_path, fresh_node)
    fresh.restore()
    assert fresh_node.voices == {"minimax": "Russian_ReliableMan"}
    assert fresh_node.published[-1] == ("voice_changed", "minimax", "Russian_ReliableMan")


def test_restore_without_file_or_with_garbage_changes_nothing(tmp_path):
    owner, node, _ = _owner(tmp_path)
    owner.restore()
    (tmp_path / "tts_voice_state.json").write_text("{not json", encoding="utf-8")
    owner.restore()
    write_state(str(tmp_path / "tts_voice_state.json"), {"provider": "elevenlabs", "applied": "x"})
    owner.restore()
    assert node.voices == {}


def test_bad_request_payload_is_rejected(tmp_path):
    owner, _, events = _owner(tmp_path)
    owner.on_request(SimpleNamespace(data="{broken"))
    assert events and events[0][4] in ("", "unknown_provider")


# --- голос ТАРС (голоса по агенту, слово владельца 15.12.2026) -------------------------------------------------------


def _robot_on(node, owner, voice="English_Jovialman"):
    """Робот говорит голосом ``voice`` у MiniMax; узел знает своего владельца голоса (как ``TTSNode._voice_owner``)."""
    node._voice_owner = owner
    _request(owner, request_id="robot", voice=voice)


def test_operator_voice_is_kept_apart_from_the_robot_voice(tmp_path):
    owner, node, events = _owner(tmp_path)
    _robot_on(node, owner)
    _request(owner, request_id="t1", voice="Russian_ReliableMan", agent="operator")
    assert node.voices == {"minimax": "English_Jovialman"}, "голос робота не трогаем"
    assert events[-1] == ("t1", "Russian_ReliableMan", "Russian_ReliableMan", "minimax", "", OPERATOR)
    assert operator_voice_of(node, "minimax") == "Russian_ReliableMan"
    assert node.published[-1] == (OPERATOR_VOICE_CHANGED, "minimax", "English_Jovialman"), \
        "в provider_state голос робота прежний - не голос провайдера по умолчанию"


def test_operator_lines_sound_with_its_voice_only_at_the_same_provider(tmp_path):
    owner, node, _ = _owner(tmp_path)
    _robot_on(node, owner)
    _request(owner, request_id="t1", voice="Весельчак", agent="operator")
    assert agent_voice(node, OPERATOR) == "English_Jovialman"
    assert agent_voice(node, "personality") == "", "реплики личности - голосом робота"
    node.provider = "yandex"  # робот переехал на Яндекс: голос MiniMax у ТАРС там не звучит
    assert agent_voice(node, OPERATOR) == ""


def test_unknown_operator_voice_changes_nothing_and_says_what_sounds(tmp_path):
    owner, node, events = _owner(tmp_path)
    _robot_on(node, owner)
    _request(owner, request_id="t2", voice="Терминатор", agent="operator")
    assert owner.operator == {} and node.voices == {"minimax": "English_Jovialman"}
    assert events[-1] == ("t2", "Терминатор", "English_Jovialman", "minimax", "voice_unavailable", OPERATOR)


def test_operator_voice_of_another_provider_is_not_taken(tmp_path):
    """Своей цепочки провайдеров у ТАРС нет: «Яндекс Антон» при звучащем MiniMax ТАРС взять не может."""
    owner, node, events = _owner(tmp_path)
    _robot_on(node, owner)
    _request(owner, request_id="t3", voice="anton", provider="yandex", agent="operator")
    assert owner.operator == {} and node.provider_switches == []
    assert events[-1][4:] == ("voice_unavailable", OPERATOR)


def test_empty_operator_voice_returns_tars_to_the_robot_voice(tmp_path):
    owner, node, events = _owner(tmp_path)
    _robot_on(node, owner)
    _request(owner, request_id="t1", voice="Russian_ReliableMan", agent="operator")
    _request(owner, request_id="t4", voice="", agent="operator")
    assert owner.operator == {} and agent_voice(node, OPERATOR) == ""
    assert events[-1] == ("t4", "", "English_Jovialman", "minimax", "", OPERATOR)


def test_both_choices_survive_restart_in_one_file(tmp_path):
    owner, node, _ = _owner(tmp_path)
    _robot_on(node, owner)
    _request(owner, request_id="t1", voice="Russian_ReliableMan", agent="operator")
    _request(owner, request_id="r2", voice="female-shaonv")  # смена голоса робота выбор ТАРС не стирает
    saved = read_state(str(tmp_path / "tts_voice_state.json"))
    assert saved["applied"] == "female-shaonv" and saved["operator"]["applied"] == "Russian_ReliableMan"
    fresh_node = _Node()
    fresh, _, _ = _owner(tmp_path, fresh_node)
    fresh.restore()
    assert fresh_node.voices == {"minimax": "female-shaonv"}
    assert fresh.operator_voice("minimax") == "Russian_ReliableMan"
    assert fresh.state == {"provider": "minimax", "requested": "female-shaonv", "applied": "female-shaonv"}


def test_old_state_file_without_operator_restores_as_before(tmp_path):
    write_state(str(tmp_path / "tts_voice_state.json"),
                {"provider": "minimax", "requested": "x", "applied": "Russian_ReliableMan"})
    node = _Node()
    owner, _, _ = _owner(tmp_path, node)
    owner.restore()
    assert node.voices == {"minimax": "Russian_ReliableMan"} and owner.operator == {}
