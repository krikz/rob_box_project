"""Голос зовут по имени из любого провайдера, Химеру - её именем без слова «голос» (rob_box_project#5492).

Слово Шифу 11.12: «химера также переключается как и другие голоса … я могу сказать говори химерой детским … или
химера - тогда включится химера мужской». Здесь - Tier-1 по НАСТОЯЩЕМУ каталогу (``tts_voice_registry``), а не по
списку из теста: правило читает те же записи, что ход на роботе.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.grammar import Tier1Command, match, own_voices, voice_ref
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.turn import tier1_actions
from rob_box_dialog_host import tts_voice_registry as registry

IDLE = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0)


def _voices(active):
    """Реестр имён хода, как его собирает хост: голоса звучащего провайдера, затем ссылки на голоса остальных."""
    return registry.named_voices_for(active) + registry.named_voices_elsewhere(active)


def _set_voice(voice, provider=""):
    return Tier1Command("set_voice", {"voice": voice, **({"provider": provider} if provider else {})})


CHIMERA_FROM_MINIMAX = [
    ("Робот, говори химерой", "chimera_male"),
    ("говори химерой", "chimera_male"),
    ("химера", "chimera_male"),
    ("включи химеру", "chimera_male"),
    ("говори голосом химеры", "chimera_male"),
    ("говори химерой мужской", "chimera_male"),
    ("говори химерой детским", "chimera_child"),
    ("Робот, говори детской химерой", "chimera_child"),
    ("химера детская", "chimera_child"),
    ("говори химерой женской", "chimera_female"),
    ("включи женскую химеру", "chimera_female"),
]


@pytest.mark.parametrize("text, voice", CHIMERA_FROM_MINIMAX)
def test_chimera_is_called_by_its_name_without_the_word_voice(text, voice):
    assert match(text, IDLE, _voices("minimax")) == _set_voice(voice, "chimera"), text


@pytest.mark.parametrize("text, voice", CHIMERA_FROM_MINIMAX)
def test_chimera_called_while_it_sounds_needs_no_provider(text, voice):
    """Химера уже звучит: её голоса - голоса звучащего провайдера, провайдера в команде нет."""
    assert match(text, IDLE, _voices("chimera")) == _set_voice(voice), text


ELSEWHERE = [
    ("minimax", "Робот, говори голосом Алёны", "alena", "yandex"),  # марафон n403: раньше решала модель и путала
    ("minimax", "переключись на голос Захара", "zahar", "yandex"),
    ("minimax", "включи голос Айдара", "aidar", "silero"),
    ("chimera", "говори голосом надёжного мужика", "Russian_ReliableMan", "minimax"),
    ("chimera", "включи голос яркой героини", "Russian_BrightHeroine", "minimax"),
    ("yandex", "включи голос весельчак", "English_Jovialman", "minimax"),
]


@pytest.mark.parametrize("active, text, voice, provider", ELSEWHERE)
def test_voice_of_another_provider_is_found_by_name_and_carries_the_provider(active, text, voice, provider):
    assert match(text, IDLE, _voices(active)) == _set_voice(voice, provider), text


OWN_FIRST = [
    # «муж» есть и у Silero («Айдар (мужской)»), «жен» - у Silero и Химеры: решает голос звучащего провайдера
    ("minimax", "включи голос надёжного мужика", "Russian_ReliableMan"),
    ("minimax", "смени голос на мужской", "Russian_ReliableMan"),
    ("minimax", "включи голос амбициозной женщины", "Russian_AmbitiousWoman"),
    ("yandex", "говори голосом Захара", "zahar"),
    ("chimera", "говори детским голосом", "chimera_child"),
    ("chimera", "включи голос химеры", "chimera_male"),
]


@pytest.mark.parametrize("active, text, voice", OWN_FIRST)
def test_a_voice_of_the_sounding_provider_wins_and_keeps_the_old_command(active, text, voice):
    assert match(text, IDLE, _voices(active)) == _set_voice(voice), text


def test_two_voices_of_the_sounding_provider_are_not_resolved_by_other_providers():
    """У звучащего провайдера нашлись двое - решает модель; второй круг (другие провайдеры) не читается."""
    assert match("включи голос парня", IDLE, _voices("minimax")) is None


NOT_A_VOICE = [
    "скажи химерой привет",  # разовая фраза Химерой: семья chimera, не смена голоса
    "спой химерой",
    "изобрази птицу химерой",
    "сыграй химерой колыбельную",
    "расскажи про химеру",
    "что такое химера",
    "химера это кто",
    "говори химерой алёной",  # двух голосов сразу не бывает: решает модель
    "включи голос",
    "какой у тебя голос",
]


@pytest.mark.parametrize("text", NOT_A_VOICE)
@pytest.mark.parametrize("active", ["minimax", "chimera"])
def test_other_words_about_chimera_are_not_a_voice_change(active, text):
    command = match(text, IDLE, _voices(active))
    assert command is None or command.kind != "set_voice", (text, command)


def test_default_voice_still_resolves_by_code_while_chimera_sounds():
    assert match("Робот, верни свой обычный голос", IDLE, _voices("chimera")) == _set_voice(kn.VOICE_DEFAULT_ARG)


def test_tier1_action_passes_the_provider_to_the_tool():
    command = match("говори химерой детским", IDLE, _voices("minimax"))
    (call,) = tier1_actions(command, IDLE)
    assert (call.tool, dict(call.args)) == ("set_voice", {"voice": "chimera_child", "provider": "chimera"})
    (own,) = tier1_actions(match("включи голос надёжного мужика", IDLE, _voices("minimax")), IDLE)
    assert dict(own.args) == {"voice": "Russian_ReliableMan"}


def test_the_reference_mark_is_one_for_dialog_and_registry():
    assert kn.VOICE_ELSEWHERE_SEP == registry.VOICE_REF_SEP
    assert voice_ref("chimera:chimera_child") == ("chimera", "chimera_child")
    assert voice_ref("Chinese (Mandarin)_Gentle_Senior") == ("", "Chinese (Mandarin)_Gentle_Senior")
    assert not any(kn.VOICE_ELSEWHERE_SEP in voice for voices in registry.PROVIDER_VOICES.values() for voice in voices)


def test_form_names_are_only_voices_of_the_sounding_provider():
    """Имя голоса другого провайдера («Антон» - и голос Яндекса, и человек) форму хода не открывает."""
    own = own_voices(_voices("minimax"))
    assert [entry[0] for entry in own] == registry.voices_for("minimax")
    assert all(not voice_ref(entry[0])[0] for entry in own)


def test_the_engine_stem_is_the_chimera_stem():
    assert kn.VOICE_ENGINE_STEMS == (kn.CHIMERA_STEM,)
