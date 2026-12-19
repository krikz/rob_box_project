"""Химера на слух (rob_box_project#5492): что STT делает из «говори химерой» и что с этим делает код.

Живой прогон через колонку и микрофон 12.12.2026 (``L: E2E Voice Test`` 48919978784, ядро 0.7.46):

* «Робот, говори химерой.» STT услышал как «робот с говори химера» - Tier-1 фразу не взял, модель позвала
  ``chimera_perform`` (щебет птицы), голос не сменился;
* «Робот, говори химерой детским.» - как «робот говорит химеры детским»: ``set_voice`` в срезе не было, модель ответила
  «Химера умеет только вызовы существ»; со второй попытки пришло «робот говори химеры детским» - Tier-1 сработал.

Реестр голосов - настоящий (``tts_voice_registry``), как в ходе на роботе.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.grammar import Tier1Command, match
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for, voice_asked
from rob_box_dialog_host import tts_voice_registry as registry

IDLE = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0)
DEFAULT = Tier1Command("set_voice", {"voice": kn.VOICE_DEFAULT_ARG})


def _voices(active):
    """Реестр имён хода, как его собирает хост: голоса звучащего провайдера, затем ссылки на голоса остальных."""
    return registry.named_voices_for(active) + registry.named_voices_elsewhere(active)


def _set_voice(voice, provider=""):
    return Tier1Command("set_voice", {"voice": voice, **({"provider": provider} if provider else {})})


HEARD = [
    ("робот с говори химера", "chimera_male"),  # так пришло «Робот, говори химерой.»
    ("робот говорит химеры детским", "chimera_child"),  # так пришло «Робот, говори химерой детским.»
    ("робот говори химеры детским", "chimera_child"),  # вторая попытка той же фразы
    ("говорить химерой", "chimera_male"),
    ("включить химеру", "chimera_male"),
    ("включил химеру женскую", "chimera_female"),
    ("переключить на химеру детскую", "chimera_child"),
    ("я хочу химеру детскую", "chimera_child"),
    ("а говори в химера", "chimera_male"),
]


@pytest.mark.parametrize("text, voice", HEARD)
def test_a_phrase_as_stt_heard_it_still_changes_the_voice(text, voice):
    assert match(text, IDLE, _voices("minimax")) == _set_voice(voice, "chimera"), text
    assert match(text, IDLE, _voices("chimera")) == _set_voice(voice), text


NOT_HEARD = [
    "не говори химерой",  # «не» - две буквы, служебным словом не считается
    "не включай химеру",
    "ты говоришь химерой",  # вопрос о голосе, не просьба: решает модель
    "зачем ты включил химеру",
    "говорит голосом Алёны кто-то за стеной",  # без имени движка глагол читается точным словом, как раньше
    "включи химерой щебет птицы",  # звук Химеры, не голос
    "говори химерой привет всем",
]


@pytest.mark.parametrize("text", NOT_HEARD)
@pytest.mark.parametrize("active", ["minimax", "chimera"])
def test_other_phrases_are_left_to_the_model(active, text):
    command = match(text, IDLE, _voices(active))
    assert command is None or command.kind != "set_voice", (text, command)


def test_verb_stems_count_only_next_to_the_engine_name():
    """«говорит голосом надёжного мужика» без имени движка - не Tier-1, как до правки: основа глагола служебным
    словом становится только рядом с «химер*»."""
    assert match("говорит голосом надёжного мужика", IDLE, _voices("minimax")) is None
    assert match("говори голосом надёжного мужика", IDLE, _voices("minimax")) == _set_voice("Russian_ReliableMan")


ENGINE_OFF = ["выключи химеру", "Робот, отключи химеру", "убери химеру", "выруби химеру", "выключить химеру"]


@pytest.mark.parametrize("text", ENGINE_OFF)
def test_switching_the_engine_off_while_it_sounds_is_the_default_voice(text):
    assert match(text, IDLE, _voices("chimera")) == DEFAULT, text


@pytest.mark.parametrize("text", ENGINE_OFF)
def test_switching_the_engine_off_while_another_voice_sounds_is_not_tier1(text):
    """Химера не звучит - выключать нечего: голос, который звучит, кодом не сбрасывается."""
    command = match(text, IDLE, _voices("minimax"))
    assert command is None or command.kind != "set_voice", (text, command)


def test_switching_off_a_named_timbre_is_not_the_default_voice():
    command = match("выключи химеру детскую и включи женскую", IDLE, _voices("chimera"))
    assert command is None or command.kind != "set_voice", command


# ── срез тулов: фразу, которую Tier-1 не взял, решает модель, и ей нужен set_voice ────────────────────────────────


OPENS_VOICE = [
    "ты говоришь химерой",
    "заговори как химера детская, пожалуйста, прямо сейчас",
    "переключись обратно с химеры",
    "выключи уже эту химеру",
    "смени химеру на что-нибудь человеческое",
]


@pytest.mark.parametrize("text", OPENS_VOICE)
def test_a_speech_verb_next_to_the_engine_name_opens_the_voice_tools(text):
    assert "voice" in groups_for(IDLE, text), text
    assert "set_voice" in [tool.name for tool in available_tools(IDLE, text=text)], text
    assert voice_asked(IDLE, text), text


KEEPS_VOICE_CLOSED = [
    "скажи химерой привет",  # разовая фраза Химерой: семья chimera
    "спой химерой",
    "изобрази птицу химерой",
    "сыграй химерой колыбельную",
    "включи химерой щебет птицы",  # «включи» общий со звуками Химеры
    "расскажи про химеру",
    "что такое химера",
]


@pytest.mark.parametrize("text", KEEPS_VOICE_CLOSED)
def test_other_words_about_chimera_do_not_open_the_voice_tools(text):
    assert "voice" not in groups_for(IDLE, text), text
    assert "set_voice" not in [tool.name for tool in available_tools(IDLE, text=text)], text


def test_a_sound_of_chimera_asked_with_a_common_verb_keeps_its_tool():
    """«включи химерой щебет птицы»: группу голоса глагол «включи» не открывает, и ``chimera_perform`` из среза
    (``TOOLS_VISIBLE_MAX``) не вытесняется."""
    names = [tool.name for tool in available_tools(IDLE, text="включи химерой щебет птицы")]
    assert "chimera_perform" in names and "set_voice" not in names, names


def test_tables_of_the_engine_verbs():
    assert kn.TOOL_GROUPS["voice"].verbs == kn.VOICE_ENGINE_VERB_STEMS
    assert kn.TOOL_GROUPS["voice"].objects == kn.VOICE_ENGINE_STEMS == (kn.CHIMERA_STEM,)
    # «включи» открывает и звуки Химеры: группу голоса по нему одному не открываем
    assert not any(stem.startswith("включ") for stem in kn.VOICE_ENGINE_VERB_STEMS)
    # основы Tier-1 - те же глаголы, что служебные слова фразы о голосе
    assert all(any(word.startswith(stem) for word in kn.VOICE_FILLER) for stem in kn.VOICE_ENGINE_FILLER_STEMS
               if stem != "разговарив")
