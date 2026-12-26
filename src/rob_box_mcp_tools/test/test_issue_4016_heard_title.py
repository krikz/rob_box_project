"""#4016 — английское название, записанное STT кириллицей, не урезается молча до одного понятого слова.

Живой прогон 24.10 (Sound Pi): «робот спой раннинг ап дэд хилл на балалайке и гуслях» → ``непонятые=['спой',
'раннинг','балалайке','гуслях'] → «хилл»`` (LLM-разбор опоздал: 3–8 с против окна 1.5 с) → «King Of The Hill». Теперь:
непонятых слов названия больше понятых — код ищет запись архива, чьё название звучит этими словами (транслит одной
функцией + звуковой ключ), пока LLM думает; LLM опоздала — играет находка; не нашлось и LLM не подтвердила — фраза
кода «не уверен, что это за песня — «…»?», а не пьеса по обрывку. Тесты — на настоящем архиве RTTTL.

Ревью PR #4124: переспрос не должен ломать заказы, которые на develop играли верно, — пояснение после названия
(«имперский марш дарта вейдера», «марио только быстрее») не делает название неясным; жанровое слово в начале названия
(«рок эраунд зе клок») звучит; двухсловное название не собирается из слов вразбивку («си … хэлл» — не «Say Hello»).

Ревью PR #4124, круг 2: слова-связки перед понятым именем («что-то похожее на марио», «без сета, просто Баха») не
переспрашиваются — понятое имя называет мелодию само; находка на слух — догадка, её сверяют кэш и LLM (назвали другое —
решают они); частичное слабое совпадение («уи вил рок ю» → «Rock With You») и исполнитель не целиком — не находка.

#4159 п.1 (ревью #4124, круг 3; PR влит с этим блокирующим): напев и повтор слога — не название. «сыграй там там там»
→ «Dam Dam», «та да да дам» → «Di Di Dam», «тико тико» → «Nokia Tune», «спой там там там» → платная песня у студии.
Теперь сила совпадения — по разным ключам, из одних коротких слов её нет, название одного звучания на слух не
находится — решает код поиска, а не ответ LLM. Как на develop до #4124 — ``not_found``.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.engine.gen.library import GeneratedMusicLibrary
from rob_box_mcp_tools.engine import heard_title as heard_title_module
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_mcp_tools.engine.request_slots import Catalog, RequestSlotParser, doubt_text
from rob_box_mcp_tools.engine.search import ThemeHits, find, names_itself, phonetic_key, terms
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, NOT_FOUND, RequestMusicTool, classic_outcome
from rob_box_music import knowledge as kn
from rob_box_music.request_slots import RequestSlots
from rob_box_voice.core.media_command_grammar import parse_media_command

from .test_adr0158_pr7_song import FakeStudio
from .test_engine_session import _rig
from .test_issue_3609_request_slots import FakeLLM, Log, NoScores
from .test_issue_3604_composer_filter import HITS, _both

pytestmark = pytest.mark.unit

LIVE_PHRASE = "спой раннинг ап дэд хилл на балалайке и гуслях"  # дословно из лога 24.10
GUESS = "сыграй анчайент мелоди"  # похоже на «Unchained Melody», но не настолько, чтобы не спросить модель
NOWHERE = "сыграй абырвалг шмабырвалг хилл"  # одно понятое слово из трёх, такого названия в архиве нет


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("heard") / "voice_memory.db"))


def heard_title(archive, text, said=""):
    """Название на слух с указателем имён архива, как его зовёт разбор заказа."""
    return Catalog(lambda: archive, NoScores()).heard(text, said)


def _parser(archive, llm=None):
    log = Log()
    parser = RequestSlotParser(lambda text: terms(archive, text), Catalog(lambda: archive, NoScores()), ask=llm,
                               spawn=lambda fn: fn(), log=lambda: log)
    return parser, log


def _parse(parser, text):
    command = parse_media_command(text)
    return parser.parse(text, command.name or text, command)


# ── звучание слова: одна функция транслита + звуковой ключ ─────────────────────────────────────────────────────

@pytest.mark.parametrize("heard, spelled", [("раннинг", "running"), ("ап", "up"), ("дэд", "that"), ("хилл", "hill"),
                                            ("стоунз", "stones"), ("блэк", "black"), ("пэинт", "paint"),
                                            ("джуд", "jude"), ("вонт", "want")])
def test_cyrillic_transcription_sounds_like_the_english_word(heard, spelled):
    assert phonetic_key(heard) == phonetic_key(spelled)


def test_different_words_do_not_sound_alike():
    assert phonetic_key("раннинг") != phonetic_key("run")
    assert phonetic_key("хилл") != phonetic_key("hills")
    assert phonetic_key("брейк") != phonetic_key("be")


# ── название на слух по архиву ─────────────────────────────────────────────────────────────────────────────────

def test_live_phrase_is_running_up_that_hill(archive):
    heard = heard_title(archive, LIVE_PHRASE)
    assert heard.words == ("раннинг", "ап", "дэд", "хилл")  # без «спой» и инструментов — слоты, не название
    assert (heard.known, heard.unknown) == (1, 3) and heard.unclear and heard.truncated
    assert heard.name == "Running Up That Hill" and heard.sure


@pytest.mark.parametrize("text, title", [
    ("раннинг ап зэт хилл", "Running Up That Hill"), ("пэинт ит блэк", "Paint It Black"),
    ("бэк ин блэк", "Back In Black"), ("хэй джуд", "Hey Jude"), ("лет ит би", "Let It Be"),
    ("уопс ай дид ит эгейн", "Oops! I Did It Again"), ("хайвэй ту хэлл", "Highway To Hell"),
    ("тайм ту сэй гудбай", "Time To Say Goodbye"), ("уи вил рок ю", "We Will Rock You"),
    ("кинг оф зе хилл", "King Of The Hill"), ("мани мани мани", "Money Money Money"),
])
def test_other_transcriptions_find_their_record(archive, text, title):
    heard = heard_title(archive, text)
    assert heard.sure and heard.name.lower() == title.lower()


def test_clear_phrases_are_not_searched_by_sound(archive):
    """Понятое слово само называет автора или мелодию — разбор как был: на слух не ищется, урезания нет."""
    for text in ("спой что-нибудь из моцарта на балалайке", "давай вагнера полет волкирий ебанем"):
        heard = heard_title(archive, text)
        assert not heard.truncated and heard.named and heard.found is None, text


def test_unknown_title_is_not_guessed_from_one_word(archive):
    """«хилл» — единственное понятое из трёх: уверенного выбора нет (не «King Of The Hill»)."""
    heard = heard_title(archive, NOWHERE)
    assert heard.found is None and heard.truncated and heard.words == ("абырвалг", "шмабырвалг", "хилл")
    assert not heard_title(archive, "ай вонт ту брейк фри").sure  # «I Want To Be Free» — уже другое название


# ── разбор заказа: на слух без LLM, иначе — честный переспрос ──────────────────────────────────────────────────

def test_live_phrase_does_not_wait_for_the_model(archive):
    """24.10 LLM отвечала 3–8 с при окне 1.5 с. Название звучит целиком — ждать её незачем."""
    llm = FakeLLM(outcome="late")
    parser, log = _parser(archive, llm)
    slots = _parse(parser, LIVE_PHRASE)
    assert llm.calls == [] and slots.source == "sound" and slots.work_confirmed and slots.doubt == ""
    assert slots.query == slots.work == "Running Up That Hill"
    assert find(archive, slots.query).record["name"] == "runningu"  # строка поиска ведёт к хуку runningu
    assert "source=sound" in log.lines[-1] and "«Running Up That Hill»" in log.lines[-1]


def test_a_guess_plays_when_the_model_is_late(archive):
    """Находка с правками — догадка кода, а не подтверждение (ревью #4124, круг 2): LLM спрошена, ``work_confirmed`` у
    догадки нет."""
    llm = FakeLLM(outcome="late")
    slots = _parse(_parser(archive, llm)[0], GUESS)
    assert llm.calls == [GUESS] and slots.source == "sound" and slots.by_sound and slots.doubt == ""
    assert slots.query == slots.work == "Unchained Melody" and not slots.work_confirmed


def test_unknown_title_gives_an_honest_question_not_a_truncated_query(archive):
    parser, log = _parser(archive, FakeLLM())  # LLM ответила, но произведения не подтвердила
    slots = _parse(parser, NOWHERE)
    assert slots.doubt == "абырвалг шмабырвалг хилл" and not slots.work_confirmed
    assert doubt_text(slots.doubt) == "Не уверен, что это за песня — «абырвалг шмабырвалг хилл»?"
    assert doubt_text(slots.doubt) == kn.REQUEST_SLOTS_DOUBT_TEXT.format(heard=slots.doubt)
    assert "не уверен: «абырвалг шмабырвалг хилл»" in log.lines[-1]
    late, _log = _parser(archive, FakeLLM(outcome="late"))  # LLM не успела — то же, а не «хилл»
    assert _parse(late, NOWHERE).doubt == "абырвалг шмабырвалг хилл"


def test_title_confirmed_by_llm_is_played_not_questioned(archive):
    llm = FakeLLM(answers={NOWHERE: {"work": "King Of The Hill"}})
    slots = _parse(_parser(archive, llm)[0], NOWHERE)
    assert slots.work_confirmed and slots.doubt == "" and slots.query == "King Of The Hill"


# ── заказ целиком: переспрос кода, ни пьесы, ни песни по обрывку ───────────────────────────────────────────────

def _request(tmp_path, archive, studio=None, llm=None):
    rig = _rig()
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: _both(HITS, False), seed=lambda: 1)
    parser = RequestSlotParser(lambda text: terms(archive, text), Catalog(lambda: archive, NoScores()), ask=llm,
                               spawn=lambda fn: fn())
    return RequestMusicTool(None, rig.owner, dj, melodies=lambda ids: {}, seed=lambda: 5, records=lambda ids: {},
                            words=lambda word: _both(HITS, False), slots=parser,
                            gen_library=lambda: GeneratedMusicLibrary(str(tmp_path / "lib")),
                            play_cached=lambda track_id: MCPToolResult(success=True, data={}), songs=studio), rig


def test_tool_asks_back_instead_of_playing_a_fragment(tmp_path, archive):
    req, rig = _request(tmp_path, archive)
    result = req.execute(intent="melody", text=NOWHERE, heard_text=f"Робот, {NOWHERE}")
    assert not result.success and result.data["reason"] == NOT_FOUND
    assert result.error == "Не уверен, что это за песня — «абырвалг шмабырвалг хилл»?"
    assert not rig.owner.is_playing()


def test_sing_request_with_an_unclear_title_does_not_start_a_song(tmp_path, archive):
    studio = FakeStudio()
    req, rig = _request(tmp_path, archive, studio)
    text = "спой абырвалг шмабырвалг хилл"
    result = req.execute(intent="melody", text=text, heard_text=f"Робот, {text}")
    assert not result.success and result.error == doubt_text("абырвалг шмабырвалг хилл")
    assert studio.requests == [] and not rig.owner.is_playing()


# ── ревью #4124: заказы, которые на develop играли верно, не переспрашиваются ─────────────────────────────────

@pytest.mark.parametrize("text, title, query", [
    ("имперский марш энакина скайуокера", "Имперский марш", "imperial march"),
    ("музыку как у марио только быстрее", "Марио", "mario"),
    ("марио только быстрее", "Марио", "mario"),
])
def test_known_piece_with_an_explanation_plays_and_is_not_asked_back(tmp_path, archive, text, title, query):
    """Пояснение после названия («энакина скайуокера», «только быстрее») — не название: непонятые слова после последнего
    понятого не делают его неясным. Заказ играет (как на develop) и с LLM, которая опоздала (24.10: late=4/4)."""
    heard = heard_title(archive, text)
    assert not heard.unclear and not heard.truncated
    req, _rig_ = _request(tmp_path, archive)
    result = req.execute(intent="melody", text=text, heard_text=f"Робот, {text}")
    assert result.success and result.data["title"] == title, result.error
    slots = _parse(_parser(archive, FakeLLM(outcome="late"))[0], text)
    assert slots.doubt == "" and slots.query == query and slots.source == "code"


def test_library_alias_is_understood_as_a_whole(archive):
    """«имперский марш» — алиас библиотеки (imperial march): поодиночке «имперский» архиву непонятно, целиком —
    понятно. Имя перед названием («энакина скайуокера имперский марш») заказ неясным не делает: два на два."""
    heard = heard_title(archive, "энакина скайуокера имперский марш")
    assert (heard.known, heard.unknown) == (2, 2) and not heard.unclear


@pytest.mark.parametrize("text", ["рок эраунд зе клок", "сыграй рок эраунд зе клок"])
def test_genre_word_starting_the_title_is_heard(tmp_path, archive, text):
    """«рок» — слот заказа (жанр) и первое слово «Rock Around The Clock»: в звучании оно есть, даже когда грамматика
    сняла его перед названием («сыграй рок …» → название «эраунд зе клок»). Целевой класс #4016 — английское название
    кириллицей — не уходит в переспрос."""
    slots = _parse(_parser(archive)[0], text)
    assert slots.source == "sound" and slots.query == "Rock Around The Clock" and slots.doubt == ""
    req, _rig_ = _request(tmp_path, archive)
    result = req.execute(intent="melody", text=text, heard_text=f"Робот, {text}")
    assert result.success and result.data["title"] == "Rock Around The Clock", result.error


def test_the_artist_before_the_title_is_heard_too(archive):
    """Ревью #4124: «эй ти ди си хайвэй ту хэлл» находило «Say Hello» («си» … «хэлл» через два чужих слова)."""
    heard = heard_title(archive, "эй ти ди си хайвэй ту хэлл")
    assert heard.sure and heard.found.title == "Highway To Hell" and heard.found.artist


def test_words_of_a_phrase_do_not_add_up_to_a_title(archive):
    """Ревью #4124: «ну эту как её там с хэллоу» — не «Out Of Time» («эту» … «там» через «её»)."""
    assert heard_title(archive, "ну эту как её там с хэллоу").found is None


# ── ревью #4124, круг 2: слова-связки перед названием или автором — не переспрос ────────────────────────────────

#: Заказы, которые на develop играли верно (зонд ревью: полный тул, настоящий архив): слова-связки перед понятым словом,
#: которое само называет мелодию (алиас реестра) или автора (``knowledge.COMPOSER_RU``), и строка поиска develop.
#: «сыграй без сета, просто Баха» — фраза живой проверки ROBOT_SIX (``test_adr0157_pr1_instrument_slot.py``). «Ещё
#: раз марио»: непонятых слов у ``terms`` нет (короткие отброшены) — строка поиска develop — фраза целиком.
FILLERS = [("сыграй что-то похожее на марио но медленнее", "mario"), ("сыграй что-нибудь похожее на марио", "mario"),
           ("сыграй что-то вроде марио", "mario"), ("давай ту самую штуку из марио", "mario"),
           ("сыграй мне ещё раз марио", "сыграй мне ещё раз марио"), ("сыграй что-то похожее на тетрис", "tetris"),
           ("сыграй тот самый тетрис", "tetris"), ("сыграй без сета, просто Баха", "баха"),
           ("сыграй просто какую-нибудь вещь баха", "баха"), ("без всяких сетов сыграй моцарта", "моцарта"),
           ("сыграй маленькую ночную серенаду моцарта", "моцарта"), ("сыграй времена года вивальди", "вивальди"),
           ("сыграй что-нибудь вроде вивальди", "вивальди"), ("сыграй на ре нардо космос", "космос")]


@pytest.mark.parametrize("text, query", FILLERS)
def test_filler_words_before_a_known_name_are_not_asked_back(archive, text, query):
    """Ревью #4124, круг 2: три непонятых слова-связки («что-то похожее на», «тот самый», «без сета, просто») перед
    понятым словом давали переспрос, хотя понятое само называет мелодию или автора. Решает код
    (``search.names_itself``), а не таблица слов-связок: разбор как на develop — и без LLM, и с опоздавшей LLM (бой
    24.10: late=4/4)."""
    heard = heard_title(archive, parse_media_command(text).name or text, text)
    assert heard.named and not heard.truncated and heard.found is None  # и на слух не ищется: название понятно
    for llm in (None, FakeLLM(outcome="late")):
        slots = _parse(_parser(archive, llm)[0], text)
        assert slots.doubt == "" and slots.query == query and slots.source == "code", (text, slots)


@pytest.mark.parametrize("text", ["сыграй без сета, просто Баха", "сыграй что-то похожее на марио но медленнее",
                                  "сыграй тот самый тетрис"])
def test_tool_plays_filler_phrases_instead_of_asking_back(tmp_path, archive, text):
    req, _rig_ = _request(tmp_path, archive)
    result = req.execute(intent="melody", text=text, heard_text=f"Робот, {text}")
    assert "doubt" not in (result.data or {}) and "Не уверен" not in str(result.error or ""), result


def test_names_itself_is_the_registry_or_a_composer_not_a_title_word(archive):
    """Алиас реестра (латиница: «марио» → mario), семя-понятие («космос»), фамилия композитора («баха» → bach) — имя;
    слово, которое архив знает только как слово названий («хилл» → hill), и цифра — нет."""
    def named(word):
        return [names_itself(t) for t in terms(archive, word)]

    assert named("марио") == [True] and named("космос") == [True] and named("баха") == [True]
    assert named("вивальди") == [True] and named("хилл") == [False] and named("4") == [False]


# ── ревью #4124, круг 2: находка на слух — догадка, её сверяют LLM и кэш; слабая или частичная — не находка ─────

def test_llm_in_time_confirms_the_work_itself(archive):
    """LLM вовремя подтвердила каталогом то же произведение — догадка подтверждена; строка поиска — название записи, а
    не «автор LLM + название» («Kate Bush» при кавере Within Temptation: develop с такой LLM отвечал «Пьес автора «Bush
    hill» у меня не нашлось»)."""
    llm = FakeLLM(answers={GUESS: {"composer": "Alex North", "work": "Unchained Melody"}})
    slots = _parse(_parser(archive, llm)[0], GUESS)
    assert llm.calls == [GUESS] and slots.source == "llm" and slots.work_confirmed
    assert slots.query == slots.work == "Unchained Melody"


@pytest.mark.parametrize("text, query, composer", [
    ("сыграй уи вил рок ю", "We Will Rock You", ""), ("включи с тейрвой ту хэвон", "Stairway To Heaven", ""),
    ("сыграй энтер сэндман металлика", "Metallica Enter Sandman", "Metallica"),
])
def test_a_title_heard_for_sure_does_not_wait_for_the_model(archive, text, query, composer):
    """26.12: уверенно узнанное название — это оно и есть: 1–5 с на вопрос модели не тратятся."""
    llm = FakeLLM()
    slots = _parse(_parser(archive, llm)[0], text)
    assert llm.calls == [] and slots.source == "sound" and slots.work_confirmed and slots.doubt == ""
    assert (slots.query.lower(), slots.composer) == (query.lower(), composer)


def test_an_artist_heard_for_sure_is_asked_for_any_piece(archive):
    """«Сыграй зе битлз»: назван исполнитель — ищется он, а какую песню, решает выбор пьесы."""
    llm = FakeLLM()
    slots = _parse(_parser(archive, llm)[0], "сыграй зе битлз")
    assert llm.calls == [] and slots.query == slots.composer == "The Beatles" and not slots.work_confirmed
    assert knows_order(_parser(archive)[0], None, "сыграй зе битлз")  # и ход не ждёт основную модель


def test_llm_title_longer_than_the_record_still_confirms_the_sound_find(archive):
    """LLM назвала полное название, каталог его не подтвердил, но запись находки в архиве есть и её слова — в названии
    LLM: догадка подтверждена, а не переспрос."""
    llm = FakeLLM(answers={GUESS: {"work": "Unchained Melody of the Prison Yard"}})
    slots = _parse(_parser(archive, llm)[0], GUESS)
    assert llm.calls == [GUESS] and slots.work_confirmed and slots.query == "Unchained Melody" and not slots.doubt


def test_unclear_title_asks_llm_before_asking_back(archive):
    """«ты ди си хэлл»: ``terms`` отбросил короткие «ты ди си» — непонятых для LLM не было, и заказ сразу шёл в
    переспрос. Переспрос — только после LLM: вовремя назвала «Highway To Hell» — играет оно."""
    text = "сыграй ты ди си хэлл"
    llm = FakeLLM(answers={text: {"composer": "AC/DC", "work": "Highway To Hell"}})
    slots = _parse(_parser(archive, llm)[0], text)
    assert llm.calls == [text] and slots.doubt == "" and slots.work_confirmed and slots.work == "Highway To Hell"
    assert _parse(_parser(archive)[0], text).doubt == "ты ди си хэлл"  # без LLM — честный переспрос


def test_llm_that_named_another_work_overrules_the_sound_guess(archive):
    """LLM вовремя назвала «Tico Tico no Fuba» — её в архиве нет (подумав — тоже): решает разбор LLM, а не догадка на
    слух, — переспрос словами человека (#3609). Находки на слух «Tick Tick» нет и без LLM (#4159): название одного
    звучания от повтора слова не отличить."""
    text = "сыграй тико тико"
    assert heard_title(archive, "тико тико").found is None
    llm = FakeLLM(answers={text: {"work": "Tico Tico no Fuba"}})
    slots = _parse(_parser(archive, llm)[0], text)
    assert llm.calls == [text, text] and slots.source == "llm" and not slots.by_sound
    assert slots.query == "тико тико" and not slots.work_confirmed and slots.rejected == ("work=Tico Tico no Fuba",)
    assert slots.doubt == "тико тико"


def test_silent_llm_leaves_the_sound_guess(archive):
    """LLM ответила, но ни произведения, ни автора не назвала — находке на слух не возражает: играет она, без
    подтверждения каталогом. Ложные находки по напеву отсекает сам поиск (#4159), а не молчание LLM."""
    llm = FakeLLM()  # ответ без слотов
    slots = _parse(_parser(archive, llm)[0], GUESS)
    assert llm.calls and slots.by_sound and slots.query == "Unchained Melody" and not slots.work_confirmed


@pytest.mark.parametrize("text, wrong", [("уи вил рок ю", "Rock With You"), ("ты ди си хэлл", "Say Hello"),
                                         ("вот эту ну там где та та та", "Out Of Time"),
                                         ("во поле берёза стояла", "Belle Perez")])
def test_weak_or_partial_sound_match_is_not_a_find(archive, text, wrong):
    """Ревью #4124, круг 2 (зонд: 5 неверных находок из 26): часть услышанных слов — ещё не название."""
    assert heard_title(archive, text).name != wrong


def test_sound_match_counts_as_named_for_a_sing_request():
    """Название узнано на слух (``RequestSlots.by_sound``) — пьесу назвал человек (``played["named"]``, #4015): «спой
    раннинг ап дэд хилл» — чужая песня по названию, хотя каталог её не подтвердил."""
    pick = SimpleNamespace(program="p", title="Running Up That Hill", melody_id="runningu", bpm=100, key="C",
                           history={}, track={}, work="Running Up That Hill")
    staged = classic_outcome(None, "Running Up That Hill", (pick, {"named": False}, [], 1), None, True)
    assert staged["played"]["named"] is True
    assert classic_outcome(None, "x", (pick, {"named": False}, [], 1), None)["played"]["named"] is False
    assert RequestSlots(source="sound").by_sound and not RequestSlots(source="llm").by_sound


def test_sound_index_is_warmed_at_start_not_in_the_first_order(archive):
    """Ревью #4124: указатель звучаний строился в первом заказе с непонятым названием. Прогрев ноды
    (``RequestMusicTool.warm`` → ``RequestSlotParser.warm``) строит его в фоне при старте."""
    heard_title_module._BUILT.clear()  # noqa: SLF001 — как после рестарта: указателя нет
    rig = _rig()
    parser, log = _parser(archive)
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), seed=lambda: 1)
    tool = RequestMusicTool(None, rig.owner, dj, melodies=lambda ids: {}, records=lambda ids: {},
                            words=lambda word: ThemeHits(), slots=parser)
    thread = tool.warm()
    thread.join(120)
    assert not thread.is_alive() and len(heard_title_module._BUILT[0][2]) > 10_000  # noqa: SLF001
    assert any("прогрев: указатель звучаний" in line for line in log.lines)


# ── #4159 п.1: напев и повтор слога — не название, что бы ни ответила LLM ─────────────────────────────────────

#: Ложные находки на слух ревью #4124, круг 3 (зонд полного тула: на develop до #4124 везде ``not_found``).
HUMS = [("там там там", "Dam Dam"), ("дум дум дум", "Dam Dam"), ("ту самую там где там там там", "Dam Dam"),
        ("та да да дам", "Di Di Dam"), ("ну ту самую та да да дам", "Di Di Dam"), ("тико тико", "Tick Tick"),
        ("бум бум бум", "Boom Boom Boom")]


@pytest.mark.parametrize("text, wrong", HUMS)
def test_hum_or_syllable_repeat_is_not_a_title_by_sound(archive, text, wrong):
    """Повтор слога — не довод: «там там там» звучит как «Dam Dam» только повтором одного ключа ``tm``."""
    heard = heard_title(archive, text)
    assert heard.found is None, (text, heard.name, wrong)


def _llm(kind):
    return {"none": None, "late": FakeLLM(outcome="late"), "empty": FakeLLM()}[kind]


@pytest.mark.parametrize("llm", ["none", "late", "empty"])
@pytest.mark.parametrize("text", ["сыграй там там там", "сыграй та да да дам", "спой там там там", "сыграй тико тико",
                                  "спой тико тико"])
def test_hum_is_parsed_as_before_4124_whatever_the_llm(archive, text, llm):
    """Без LLM, с опоздавшей и с ответившей вовремя пустыми слотами — разбор кода без находки на слух, как на develop до
    #4124. Понятых слов в напеве нет или мало, пьесу он не называет; переспрос — только словами человека (#3609)."""
    slots = _parse(_parser(archive, _llm(llm))[0], text)
    assert not slots.by_sound and not slots.work_confirmed, (text, llm, slots)
    assert slots.doubt in ("", text.split(" ", 1)[1]), (text, llm, slots)


@pytest.mark.parametrize("llm", ["none", "late"])
@pytest.mark.parametrize("text", ["сыграй там там там", "сыграй та да да дам", "спой там там там", "сыграй тико тико",
                                  "спой тико тико"])
def test_tool_says_not_found_to_a_hum_and_orders_no_song(tmp_path, archive, text, llm):
    """Полный заказ: ни чужой мелодии, ни песни у студии (платная генерация — «спой там там там» заказывал её с мостом
    «Dam Dam»), ни отказа с чужим названием («Спеть «Nokia Tune» не могу»): ``not_found``, как до #4124."""
    studio = FakeStudio()
    req, rig = _request(tmp_path, archive, studio, _llm(llm))
    result = req.execute(intent="melody", text=text, heard_text=f"Робот, {text}")
    assert not result.success and result.data["reason"] == NOT_FOUND, (text, llm, result)
    assert studio.requests == [] and not rig.owner.is_playing()
    assert not any(name in str(result.error) for name in ("Dam Dam", "Di Di Dam", "Nokia Tune", "Tick Tick"))
