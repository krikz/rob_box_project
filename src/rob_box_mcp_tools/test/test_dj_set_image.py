"""Образ сета у диджея (#3609): имена после распознавания речи, поиск в интернете, звук, теги заказа и мелодии.

Живой заход Шифу 23.12 10:20Z: «ты диджей пауля кинфольц … вечеринка меч рыба» — робот искал мелодии по словам «меч» и
«рыба», ничего не нашёл и заказал «festive, celebratory, party». Теперь имена восстанавливает модель, робот ищет диджея
и фильм в интернете и берёт из найденного темп, тональность и звук. Модели, сеть и музыкальный сервис здесь — свои,
потоки — на месте (``spawn``).
"""

from __future__ import annotations

import contextlib
from types import SimpleNamespace

import pytest

from rob_box_llm.provider import LLMResponse, ToolCall
from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.engine.engine_tools import DjSetTool
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.reasoner import HEAVY_MODEL
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_mcp_tools.engine.set_look import (BEAT_AT_S, SetLook, asked_set, beat_form, look_plan, named_dj,
                                               order_styles, refinable, set_profile, set_topic)
from rob_box_mcp_tools.engine.set_research import RESULTS, SetResearch, build_research, web_search
from rob_box_mcp_tools.engine.theme_choice import SetSlots
from rob_box_music import knowledge as kn
from rob_box_music.choice import DeterministicChooser
from rob_box_music.set_image import IMAGE_TOOL, NAMES_TOOL, Asked, Finding, SetNames, SetSound
from rob_box_music.set_plan import seeded_plan

from .test_adr0158_pr8_gen_set import Kie, Owner, _fake_audio_track, _lib
from .test_engine_session import Log

pytestmark = pytest.mark.unit

#: Реплика, как её услышало распознавание речи, и слоты, которые из неё взяла модель разговора.
SAID = "робот ты диджей пауля кинфольц погнали вечеринка меч рыба"
PERSONA = "Пауля Кинфольц"
THEME = "вечеринка меч рыба"
ASKED = Asked(SAID, PERSONA, THEME)
SPEECH = ("Добрый вечер. Сегодня за пультом робот, и музыка здесь решает всё. "
          "Держитесь ближе к колонкам, сейчас войдёт бит.")
#: Звук образа в заказе: имя артиста, попавшее в описание, ядро выбрасывает.
ORDER = "132 BPM, C# minor, big beat, acid bassline"


class Model:
    """Модель: на каждый тул — готовые поля ответа; полей нет — ответа нет."""

    def __init__(self, names=None, image=None):
        self._answers = {NAMES_TOOL: names, IMAGE_TOOL: image}
        self.asked = []

    def ask(self, _system, user, tool, _deadline_s, _max_tokens):
        name = tool["function"]["name"]
        self.asked.append((name, user))
        if self._answers[name] is None:
            return "late", None, "нет ответа"
        call = ToolCall("c1", name, self._answers[name])
        return "ok", LLMResponse(tool_calls=(call,), finish_reason="tool_calls"), ""

    def questions(self, tool):
        """Вопросы, заданные модели под тул ``tool``."""
        return [user for name, user in self.asked if name == tool]


def _names(artist="Paul Oakenfold", work="Swordfish", kind="film", **fields):
    return {"heard_work": THEME, "translated": work, "alike": [], "work": work, "work_kind": kind, "artist": artist,
            "searches": [f"{artist} {work} opening"], "styles": ["breaks", "club"], "bpm": 130, "key": "A minor",
            **fields}


def _image(**fields):
    return {"styles": ["breaks", "club"], "bpm": 132, "key": "C# minor",
            "sound": "big beat, acid bassline, Oakenfold style", "works": ["Ready Steady Go"], "speech": SPEECH,
            **fields}


def _page(query):
    return [Finding(query, "Заголовок", f"текст про {query}")]


def _research(quick, exact=None, web=_page):
    """``(исследование, запросы в интернет, лог)``: всё выполняется сразу, в вызове ``begin``."""
    queries, log = [], Log()

    def search(query):
        queries.append(query)
        return web(query)

    def spawn(fn):  # поток, упавший с исключением, спрашивающему не мешает — как настоящий
        with contextlib.suppress(OSError):
            fn()

    return SetResearch(quick.ask, (exact or quick).ask, search, logger=log, spawn=spawn), queries, log


def _look(names=None, image=None, topic="", intro=False):
    """Образ сета из ответов модели."""
    story = _research(Model(names or _names(), image))[0].begin(ASKED)
    return SetLook(story.draft(0.0), story, topic, intro)


# ── кто и что назвал человек: модель, интернет, образ ──────────────────────────────────────────────────────────────


def test_the_web_is_asked_about_the_dj_and_its_findings_make_the_image():
    model = Model(_names(), _image())
    research, queries, log = _research(model)
    story = research.begin(ASKED)
    assert story.draft(0.0).title == "Paul Oakenfold — Swordfish"
    image = story.image(0.0)
    assert queries == ["Paul Oakenfold Swordfish opening"]
    question, = model.questions(IMAGE_TOOL)
    assert "текст про Paul Oakenfold Swordfish opening" in question
    assert image.order_tags == ORDER and image.works == ("Ready Steady Go",) and image.speech == SPEECH
    assert not log.warnings()


def test_the_exact_model_corrects_the_quick_one_and_the_web_is_asked_again():
    """Быстрая модель перевела название дословно: сет начат с её именами, образ — по точным."""
    quick, exact = Model(_names(work="The Big Fish"), _image()), Model(_names())
    research, queries, _log = _research(quick, exact)
    story = research.begin(ASKED)
    assert story.image(0.0).names.work == "Swordfish" and story.draft(0.0).work == "The Big Fish"
    assert queries == ["Paul Oakenfold The Big Fish opening", "Paul Oakenfold Swordfish opening"]
    question, = quick.questions(IMAGE_TOOL)
    assert "текст про Paul Oakenfold Swordfish" in question and "текст про Paul Oakenfold The Big Fish" not in question


@pytest.mark.parametrize("names, warned", [(None, True), (_names("", "", "none"), False)])
def test_nobody_recognized_means_no_image_and_no_search(names, warned):
    research, queries, log = _research(Model(names, _image()))
    story = research.begin(ASKED)
    assert story.draft(0.0) is None and story.image(0.0) is None
    assert queries == [] and bool(log.warnings()) is warned


def test_an_unanswered_image_keeps_the_sound_of_the_names():
    research, _queries, log = _research(Model(_names()))
    image = research.begin(ASKED).image(0.0)
    assert (image.sound.bpm, image.sound.key, image.speech) == (130, "A minor", "")
    assert any("образ: ответа нет" in line for line in log.warnings())


def _offline(_query):
    raise OSError("нет сети")


@pytest.mark.parametrize("web", [_offline, lambda _query: []])
def test_without_the_web_the_model_answers_from_what_it_knows(web):
    model = Model(_names(), _image())
    image = _research(model, web=web)[0].begin(ASKED).image(0.0)
    question, = model.questions(IMAGE_TOOL)
    assert "В интернете ничего не нашлось." in question
    assert image.order_tags == ORDER


def test_web_search_takes_titles_and_texts_of_the_robots_tool():
    asked = []

    def execute(**kwargs):
        asked.append(kwargs)
        rows = [{"title": "Swordfish", "body": "саундтрек", "url": "https://x"}, {}]
        return MCPToolResult(success=kwargs["query"] == "есть", data={"results": rows})

    search = web_search(lambda: SimpleNamespace(execute=execute))
    assert search("есть") == [Finding("есть", "Swordfish", "саундтрек"), Finding("есть", "", "")]
    assert search("нет") == []
    assert [kwargs["max_results"] for kwargs in asked] == [RESULTS, RESULTS]


def test_a_robot_without_the_music_model_has_no_image():
    """``music_reasoner: false`` выключает и быстрые имена; точные спрашивает тяжёлая модель провайдера плана."""
    asked = []

    def ask(*_args, **kwargs):
        asked.append(kwargs)
        return "disabled", None, "выключен"

    research = build_research(SimpleNamespace(enabled=False, ask=ask), lambda: pytest.fail("поиск не нужен"), Log())
    story = research.begin(ASKED)
    assert story.image(5.0) is None and story.draft(0.0) is None
    assert asked == [{"model": HEAVY_MODEL, "extra": {"reasoning_effort": "low"}}]


# ── слоты сета ─────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("heard, persona, name", [
    (SAID, PERSONA, PERSONA),
    (SAID, None, "диджей пауля кинфольц"),
    ("включи сет в стиле карла кокса", "Карл Кокс", "Карл Кокс"),  # падеж: совпали первые буквы
    ("ты теперь диджей снуп дог", None, "диджей снуп дог"),
    ("ты диджей робобокс, давай сет про космос", "диджей Робобокс", ""),  # сам робот — не образ
    ("ты диджей робобокс, давай сет про космос", None, ""),
    ("давай сет", "диджей Пауль Кинфольц", ""),  # имя из прошлых реплик
    ("ты диджей", None, ""),
])
def test_the_dj_is_the_one_named_in_this_phrase(heard, persona, name):
    assert named_dj(heard, persona) == name


def _sound(**fields):
    return SetSound(**{"styles": ("breaks", "club"), "bpm": 130, "root": 9, **fields})


@pytest.mark.parametrize("artist, work, kind, slots, topic", [
    ("Paul Oakenfold", "Swordfish", "film", (THEME, PERSONA), ""),  # своих мелодий у фильма нет, «рыба» — не тема
    ("Tiësto", "The Matrix", "film", ("матрица", "Тиесто"), "The Matrix"),
    ("Anakin", "Star Wars", "film", ("звёздные войны", "диджей Анакин"), "звёздные войны"),  # вселенная из таблицы
    ("Mozart", "Turkish March", "track", ("турецкий марш", "Моцарт"), "турецкий марш"),
    ("Snoop Dogg", "", "none", ("космос", "Снуп Дог"), "космос"),
])
def test_melodies_come_from_the_exact_title_or_from_the_persons_theme(artist, work, kind, slots, topic):
    dj = SimpleNamespace(quick_find=lambda title: SimpleNamespace(exact=title == "The Matrix"))
    assert set_topic(dj, SetNames(artist, work, kind, (), _sound()), SetSlots(*slots, free=False, named=True)) == topic


def _tool(kie=None, lib=None, names=None, image=None):
    """Настоящий ``dj_set`` с пустым поиском мелодий, исследованием образа и (с ``kie``) генерацией в кэш ``lib``."""
    dj = DjSetTool(None, Owner(), melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), lines=False,
                   scores=SimpleNamespace(warm=lambda: None, titles=lambda ids: {}, state="test", search=lambda q: ()))
    dj.research, dj.queries, _log = _research(Model(names or _names(), image or _image()))
    if kie is not None:
        dj.gen_sets = gs.GenSetMaker(kie, lambda: lib, DeterministicChooser())
    return dj


def test_the_set_is_called_by_the_real_names_not_by_the_heard_words():
    slots, look = asked_set(_tool(), THEME, PERSONA, SAID)
    assert (slots.theme, slots.persona, slots.free) == ("Paul Oakenfold — Swordfish", "диджей Paul Oakenfold", False)
    assert slots.named and look.topic == "" and not look.intro
    assert (look.title, look.track_title) == ("Paul Oakenfold — Swordfish", "Swordfish")


def test_a_set_with_a_voice_begins_with_the_djs_speech():
    dj = _tool()
    dj._lines, dj.say, dj.adapter = True, lambda text: None, object()
    assert asked_set(dj, THEME, PERSONA, SAID)[1].intro


def test_a_dj_nobody_knows_leaves_the_set_as_it_was():
    plain = _tool()
    plain.research = None
    unknown = _tool(names=_names("", "", "none"))
    assert asked_set(unknown, THEME, PERSONA, SAID) == asked_set(plain, THEME, PERSONA, SAID)
    assert unknown.queries == []


def test_a_continued_set_keeps_the_image_without_a_new_search_and_speech():
    dj = _tool()
    dj._last_dj = ("Paul Oakenfold — Swordfish", "диджей Paul Oakenfold")
    dj._last_look = _look(image=_image(), intro=True)
    look = asked_set(dj, None, None, "продолжай сет")[1]
    assert dj.queries == [] and not look.intro
    assert (look.sound.bpm, look.sound.key) == (132, "C# minor")  # образ за прошлый сет уточнился


# ── звук: заказ генератору и синтез-сет ────────────────────────────────────────────────────────────────────────────


def test_the_order_carries_the_sound_and_the_names_are_the_theme_of_the_track():
    look, names = _look(image=_image()), "Paul Oakenfold — Swordfish"
    assert look.order("breaks") == look.order("club") == (ORDER, names)
    assert look.order("rock") == ("", names)  # человек назвал свой стиль: темп образа не для него


def test_an_order_before_the_image_is_ready_takes_the_draft_and_no_theme():
    look = _look()
    waiting = SetLook(look.draft, SimpleNamespace(image=lambda wait_s: None))
    assert waiting.order("breaks") == ("130 BPM, A minor", "")


def test_a_dj_without_a_work_adds_his_sound_to_the_persons_theme():
    look = _look(_names("Snoop Dogg", "", "none"), _image(sound="g-funk synth lead"), topic="космос")
    tags, theme = look.order("breaks")
    assert tags.startswith("132 BPM, C# minor, g-funk synth lead, ") and "cosmic" in tags and theme == "космос"
    assert look.title == look.track_title == "космос"


def test_a_style_named_by_the_person_wins_over_the_styles_of_the_image():
    look = _look()
    assert order_styles(look, "breaks", ("breaks",)) == ("auto", ("breaks", "club"))
    assert order_styles(look, "rock", ("rock",)) == ("rock", ("rock",)) == order_styles(None, "rock", ("rock",))
    assert not refinable(look) and refinable(None) and refinable(_look(topic="The Matrix"))


def _beat_section(plan):
    """Роли той части первого трека, что звучит на ``BEAT_AT_S``-й секунде."""
    bar, start = BEAT_AT_S * plan.bpm / 60 / 4, 0
    for _section, bars, _energy, roles in plan.table.forms[plan.track(1).template]:
        if start <= bar < start + bars:
            return roles
        start += bars
    raise AssertionError(f"форма короче {BEAT_AT_S} с")


@pytest.mark.parametrize("style", sorted(kn.STYLES))
def test_the_synth_set_takes_the_tempo_the_key_and_a_beat_by_the_end_of_the_speech(style):
    look = _look(_names(styles=[style], bpm=180, key="C# minor"), intro=True)
    plan = look_plan(seeded_plan(set_profile(_tool(), look.title, style, 7, look), seed=7), look)
    low, high = kn.STYLES[style].bpm
    assert low <= plan.bpm <= high and plan.bpm == min(180, high) and plan.profile.root == 1
    assert plan.profile.hook_ids == () and "kick" in _beat_section(plan)


def test_a_style_outside_the_image_keeps_its_own_tempo_and_key():
    look = _look()
    plan = seeded_plan(set_profile(_tool(), look.title, "jazz", 7, look), seed=7)
    assert look_plan(plan, look) == plan == look_plan(plan, None)


def test_a_form_without_a_late_enough_beat_falls_back_to_the_opening_one():
    table = kn.STYLES["club"]
    assert beat_form(table, 4000) == table.opening_form


# ── сет из генерации ───────────────────────────────────────────────────────────────────────────────────────────────


@pytest.fixture
def _gen_in_place(monkeypatch):
    """Заказы сета — в вызове, дорожки — без ffmpeg."""
    monkeypatch.setattr("rob_box_mcp_tools.engine.gen.gen_session.audio_track", _fake_audio_track)
    monkeypatch.setitem(gs.GenSet.__init__.__kwdefaults__, "spawn", lambda fn: fn())


def _play(dj, tracks=3):
    out = dj.execute(action="start", theme=THEME, persona=PERSONA, heard_text=SAID, tracks=tracks)
    assert out.success, out.error


@pytest.mark.usefixtures("_gen_in_place")
def test_the_generator_gets_the_sound_of_the_dj_not_the_words_of_the_phrase(tmp_path):
    kie = Kie()
    _play(_tool(kie, _lib(tmp_path)))
    assert kie.jobs
    for job in kie.jobs:
        sent = f"{job.title} {job.style_tags}".lower()
        assert "132 BPM, C# minor, big beat" in job.style_tags and job.title.startswith("Swordfish")
        assert not [word for word in ("oakenfold", "festive", "celebratory", "party", "рыба") if word in sent]
        assert job.theme == "Paul Oakenfold — Swordfish"


@pytest.mark.usefixtures("_gen_in_place")
def test_the_next_set_of_the_same_dj_plays_his_track_from_the_cache(tmp_path):
    kie = Kie()
    dj = _tool(kie, _lib(tmp_path))
    _play(dj, tracks=1)
    assert len(kie.jobs) == 1
    _play(dj, tracks=1)
    assert len(kie.jobs) == 1


@pytest.mark.usefixtures("_gen_in_place")
@pytest.mark.parametrize("theme, orders", [("Paul Oakenfold — Swordfish", 0), ("Tiësto — The Matrix", 1)])
def test_a_cached_track_is_known_by_the_theme_of_its_image(tmp_path, theme, orders):
    kie, lib = Kie(), _lib(tmp_path)
    lib.save_track(b"MP3:150", prompt="breakbeat", theme=theme, title="Club Night", is_instrumental=True,
                   kind="instrumental", style_key="breaks", genre="breaks", task_id="OLD", variant=0,
                   duration_ms=150000)
    _play(_tool(kie, lib), tracks=1)
    assert len(kie.jobs) == orders
