"""#3609, быстрый шаг из замера 11.12: слова движка («на синтезаторе», «на синте», «синтезатором», «на Ренардо») —
путь заказа, а не слова названия пьесы. В названии «синтезаторе» было непонятым словом: разбор слотов звал LLM и ждал её
до 1,5 с (живой замер 11.12: «сыграй к Элизе на синтезаторе» — LLM опоздала, до звука 4,7 с). Тесты — на настоящем
архиве RTTTL и фейковой LLM, как ``test_issue_3609_request_slots``.
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.engine.engine_tools import title_without_engine
from rob_box_voice.core.media_command_grammar import parse_media_command

from .test_issue_3609_request_slots import FakeLLM, _parser, _request

pytestmark = pytest.mark.unit


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    """Свой архив — без русских песен: слов «танец маленьких утят» он не знает."""
    return RtttlLibrary(str(tmp_path_factory.mktemp("engine_words") / "voice_memory.db"), str(_default_archive()))


def _slots(parser, phrase):
    """Как ``RequestMusicTool._stage_classic``: название от грамматики без слов движка → разбор слотов."""
    command = parse_media_command(phrase)
    return parser.parse(phrase, title_without_engine(command.name), command)


# ── название без слов движка ─────────────────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("title, expected", [
    ("к элизе на синтезаторе", "к элизе"),
    ("к элизе на синте", "к элизе"),
    ("к элизе синтезатором", "к элизе"),
    ("токкату баха на ренардо", "токкату баха"),
    ("на синтезаторе к элизе", "к элизе"),
    ("луна синтезатором", "луна"),  # «на» в конце слова — не предлог
])
def test_engine_words_and_their_preposition_leave_the_title(title, expected):
    assert title_without_engine(title) == expected


@pytest.mark.parametrize("title", [
    "к элизе не на синтезаторе",  # отрицание: движок не назван (``source.engine_words``)
    "на синтезаторе",  # кроме движка ничего нет — название как было
    "полёт шмеля",
])
def test_title_is_kept_when_no_engine_is_named_or_nothing_else_is_left(title):
    assert title_without_engine(title) == title


# ── разбор слотов: LLM не ждём из-за слова движка ───────────────────────────────────────────────────────────────

@pytest.mark.parametrize("phrase, query, instrument", [
    ("Робот, сыграй к Элизе на синтезаторе", "к элизе", ""),
    ("сыграй что-нибудь из Моцарта на синтезаторе", "из моцарта", ""),
    ("врубай токкату баха на органе на синтезаторе", "токкату баха", "organ"),
    ("сыграй к Элизе на синте", "к элизе", ""),
])
def test_named_synth_piece_is_parsed_by_code_without_llm(archive, phrase, query, instrument):
    llm = FakeLLM()
    parser, log = _parser(archive, llm)
    slots = _slots(parser, phrase)
    assert llm.calls == [] and slots.source == "code" and slots.unknown == ()
    assert slots.query == query and slots.instrument == instrument
    assert "непонятые=[]" in log.lines[-1]


def test_unknown_title_words_still_go_to_llm_but_not_the_engine_word(archive):
    llm = FakeLLM()
    parser, _log = _parser(archive, llm)
    slots = _slots(parser, "сыграй танец маленьких утят на синтезаторе")
    assert len(llm.calls) == 2  # ответ пустой — тот же вопрос второй раз, с рассуждением
    assert set(slots.unknown) == {"танец", "маленьких", "утят"}


def test_request_music_on_synth_searches_the_title_without_llm(archive):
    """Весь путь ``request_music``: «сыграй валькирии на синтезаторе» — разбор кодом, поиск по «валькирии»."""
    llm = FakeLLM()
    req, asked, log = _request(archive, llm, None)
    req.execute(intent="melody", text="сыграй валькирии на синтезаторе", engine="synth")
    line = next(x for x in log.lines if "[request-slots] «" in x)
    assert "[request-slots] «валькирии»" in line and "source=code" in line and "непонятые=[]" in line
    assert llm.calls == [] and asked == ["валькирии"]
