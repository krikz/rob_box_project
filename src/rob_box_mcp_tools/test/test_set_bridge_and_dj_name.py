"""Сеанс владельца 23.12 08:45Z: «робокс ты и диджей восьмибитный монстр у нас сегодня вечеринка любителей денди
погнали». Модель отдала ``dj_set {theme: денди, style: chiptune}`` без имени диджея.

Мост открыл чиптюн-сет клубным битом, фразу моста ждали от LLM до 4 с, а диджей остался безымянным: «ты и диджей»
грамматика не узнавала. Здесь — мост стилем самого сета, фраза моста сразу от кода, имя — из слов человека.

Без сети: фейковый KIE и кэш ``test_adr0158_pr8_gen_set``.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine import engine_tools
from rob_box_mcp_tools.engine.engine_tools import DjSetTool
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.search import ThemeHits
from rob_box_music.choice import DeterministicChooser

from .test_adr0158_pr8_gen_set import Kie, Owner, _dj, _lib

pytestmark = pytest.mark.unit

PHRASE = "робокс ты и диджей восьмибитный монстр у нас сегодня вечеринка любителей денди погнали"


@pytest.fixture
def bridges(monkeypatch):
    """Стили, которыми сет просил мост."""
    styles, real = [], engine_tools.bridge_source

    def spy(*args):
        bridge = real(*args)
        return lambda style: styles.append(style) or bridge(style)

    monkeypatch.setattr(engine_tools, "bridge_source", spy)
    return styles


@pytest.mark.parametrize("style, played", [
    ("chiptune", "chiptune"), ("synthwave", "synthwave"), ("rave", "rave"),  # синт играет сам
    ("rock", "breaks"), ("lofi", "synthwave"),  # не играет — ближайшим сильным стилем
])
def test_bridge_of_an_empty_cache_plays_the_style_of_the_set(tmp_path, bridges, style, played):
    out = _dj(_lib(tmp_path), Kie()).execute(action="start", style=style, tracks=3)
    assert out.success, out.error
    assert bridges == [played]
    assert out.data["source_message"] == gs.bridge_text(style, "V6_MINI")


def test_start_of_a_set_with_a_bridge_does_not_wait_for_the_model(tmp_path, bridges):
    """Окраска фразы моста ждала LLM до 4 с на каждом запуске сета, а диалог v2 её и не говорил."""
    def ask(*_args, **_kwargs):
        raise AssertionError("запуск сета спросил модель")

    dj = DjSetTool(None, Owner(), melodies=lambda ids: {}, lines=False, finder=lambda theme: ThemeHits(),
                   reasoner=SimpleNamespace(enabled=True, ask=ask, request=ask),
                   scores=SimpleNamespace(warm=lambda: None, titles=lambda ids: {}, state="test", search=lambda q: ()))
    lib = _lib(tmp_path)
    dj.gen_sets = gs.GenSetMaker(Kie(), lambda: lib, DeterministicChooser())
    out = dj.execute(action="start", style="chiptune", tracks=3)
    assert out.success and bridges == ["chiptune"], out.error


def test_what_the_set_will_not_play_reaches_the_dialog_as_a_note(tmp_path):
    """У сета диалог v2 говорит только ``source_note``: без неё «Стиль «полька» не знаю.» терялось."""
    out = _dj(_lib(tmp_path), Kie()).execute(action="start", style="club",
                                             heard_text="включи сет в стиле клуб и полька")
    assert out.success, out.error
    assert out.data["source_note"] == "Стиль «полька» не знаю."
    assert out.data["source_message"].endswith(" Стиль «полька» не знаю.")
    plain = _dj(_lib(tmp_path / "plain"), Kie()).execute(action="start", style="club", heard_text="включи клубный сет")
    assert plain.success and "source_note" not in plain.data


def test_dj_name_comes_from_the_words_of_the_human_when_the_model_lost_it(tmp_path, caplog):
    dj = _dj(_lib(tmp_path), Kie())
    with caplog.at_level("INFO"):
        out = dj.execute(action="start", theme="денди", style="chiptune", heard_text=PHRASE)
    assert out.success, out.error
    assert dj._last_dj == ("денди", "диджей восьмибитный монстр")  # noqa: SLF001
    assert out.data["style"] == "chiptune"
    assert not [r for r in caplog.records if "непонятые слова" in r.getMessage()]  # имя — не непонятое слово темы


def test_dj_name_of_the_model_stays(tmp_path):
    dj = _dj(_lib(tmp_path), Kie())
    assert dj.execute(action="start", theme="денди", persona="Пиксель", style="chiptune", heard_text=PHRASE).success
    assert dj._last_dj == ("денди", "диджей Пиксель")  # noqa: SLF001
