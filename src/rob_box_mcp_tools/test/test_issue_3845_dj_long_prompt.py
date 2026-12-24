"""#3845: подробный DJ-промт в Telegram (Шифу 22.10, Oakenfold x Stranger Things, 3 тысячи знаков).

Было: темой сета становились ВСЕ слова промта (2154 знака: «странные дела role live coder paul oakenfold …»), числа из
«BPM: 83/4 = ~124.5 BPM» читались как длина сета (3 трека, 240 с), а спецификация (темп, тональность, ноты, таблица MIDI)
молча пропадала. Решает код по структуре реплики (``engine.brief.split_brief``): просьба — первый абзац, остальное —
спецификация. Темп и тональность держит сет, а то, чего движок не умеет (ноты, MIDI, темп вне 60–180), он называет
фразой кода (``source_note``). Как звук доходит до треков — ``test_dj_set_sound_ask.py``.
"""

from __future__ import annotations

import pytest

from rob_box_music.sound_ask import SoundAsk

from rob_box_mcp_tools.engine.brief import ABOUT_MAX_CHARS, HEAD_MAX_CHARS, brief_note, split_brief
from rob_box_mcp_tools.engine.theme_grounding import heard_theme
from rob_box_mcp_tools.engine.engine_tools import brief_args

from .test_engine_request_music import _tools
from .test_engine_session import _rig

pytestmark = pytest.mark.unit

ASK = "Ты диджей Пауль Оакенфольд и у нас Сегодня вечеринка на тему Очень странные дела"
SPEC = """# ROLE: AI DJ & Live-Coder (Paul Oakenfold x Stranger Things)

## CONTEXT
Ты играешь гибридный сет: прогрессив-транс Пола Окенфолда,
переосмысленный через синтезаторную эстетику Stranger Things (80s analog horror).
BPM: 83/4 = ~124.5 BPM (идеально для progressive trance).
Тональность: C Major / E Phrygian (мрачная, но эйфорическая).

## FORMAT 1: RTTTL (Melodic Lines Only)
; OPENING FX ARP (C5 Major arpeggio)
opening_fx:d=4,o=5,b=124:c,e,g,a,b,a,g,e,c,e,g,a,b,a,g,e,c,e,g,a,b,a,g,e
bass_line:d=4,o=3,b=124:c,e,g,a,b,a,g,e,c,e,g,a,b,a,g,e

## FORMAT 2: MIDI EVENT SPECIFICATION (Full Arrangement)
| Track | StartBeat | Duration | Note(s) | Velocity | CC# | CC_Value | Description |
|-------|-----------|----------|---------|----------|-----|----------|-------------|
| Pad | 0 | 16 | E2,G2,B2 | 40 | 74 | 30 | Opening pad, LPF=320Hz |
| Kick | 0 | 0.5 | C1 | 100 | - | - | BD hit |

## YOUR TASK
1. Проанализируй RTTTL и MIDI таблицу выше.
4. Добавь элементы Oakenfold: filter sweep перед дропом, вокальный чоп, брейкдаун с пэдом.
"""
PROMPT = f"{ASK}\n{SPEC}"


def test_the_ask_is_the_first_paragraph_and_the_rest_is_the_spec():
    brief = split_brief(PROMPT)
    assert brief.head == ASK
    assert brief.spec.startswith("# ROLE") and "BPM" in brief.spec


def test_theme_of_a_long_prompt_is_the_essence_not_the_whole_prompt():
    theme = heard_theme(PROMPT)
    assert theme == heard_theme(ASK) == "странные дела"
    assert len(theme) < 40
    for noise in ("role", "bpm", "rtttl", "midi", "velocity", "128", "124"):
        assert noise not in theme


@pytest.mark.parametrize("phrase", [
    "Робот, ты диджей Пол Окенфолд. Включи сет на тему «Очень странные дела»: мрачный синтвейв восьмидесятых, "
    "аналоговые синтезаторы, эйфорический прогрессив-транс. Стиль синтвейв, пять треков.",
    "[TG] Ты диджей Анакен скайвокер и у нас сегодня имперский слет в клубе",
    "Ты диджей Атлас и у нас сегодня вечеринка любителей кино, играй мелодии из топовых фильмов",
])
def test_a_plain_phrase_is_not_a_brief(phrase):
    assert split_brief(phrase) == split_brief(phrase).__class__(phrase.strip())


def test_a_single_endless_line_is_cut_to_the_ask_at_a_sentence_or_word_boundary():
    sentence = "Включи сет про космос. "
    rambling = sentence + "и ещё " * 200
    brief = split_brief(rambling)
    assert len(brief.head) <= HEAD_MAX_CHARS and brief.head == sentence.strip()
    word_cut = split_brief("слово " * 200)
    assert len(word_cut.head) <= HEAD_MAX_CHARS and word_cut.head.endswith("слово") and word_cut.spec


def test_tempo_and_key_of_the_prompt_are_the_sound_of_the_set():
    assert split_brief(PROMPT).sound == SoundAsk(125, ((0, "major"), (4, "phrygian")))
    # названное в просьбе важнее названного ниже
    assert split_brief(f"{ASK}, 118 bpm\n{SPEC}").sound == SoundAsk(118, ((0, "major"), (4, "phrygian")))
    assert split_brief("сыграй сет 130 BPM в ля миноре").sound == SoundAsk(130, ((9, "minor"),))
    assert not split_brief(ASK).sound


def test_the_model_reads_the_description_without_notes_tables_and_code():
    about = split_brief(f"{PROMPT}\n```\ns(\"bd*4\")\n```\nФинал — тихий.").about
    assert "80s analog horror" in about and "filter sweep" in about and about.endswith("Финал — тихий.")
    for noise in ("d=4,o=5", "| Pad", "OPENING FX", "bd*4"):
        assert noise not in about
    assert split_brief(ASK).about == "" and len(split_brief("слово " * 2000).about) == ABOUT_MAX_CHARS


@pytest.mark.parametrize("text,note", [
    (PROMPT, "Из промта беру темп 125 и тональность до мажор; ноты и MIDI не использую."),
    (f"{ASK}\n\n# SOUND\nтемп 118 BPM", "Из промта беру темп 118."),
    (f"{ASK}\n\n# NOTES\nMIDI-таблица ниже", "Ноты и MIDI из промта не использую."),
    ("сыграй сет 200 BPM", "Темп 200 не умею — от 60 до 180."),
    (f"{ASK}\n\n# SOUND\n200 BPM, ля минор",
     "Темп 200 не умею — от 60 до 180. Из промта беру тональность ля минор."),
    (f"{ASK}\n\n# MOOD\nпрогрессив-транс, мрачный, пять треков", ""), ("сыграй сет 130 BPM", ""), (ASK, ""), ("", ""),
])
def test_the_note_says_what_is_taken_and_what_the_engine_cannot_play(text, note):
    assert brief_note(split_brief(text)) == note


def test_brief_args_take_length_and_style_from_the_ask_and_the_known_styles_from_the_spec():
    text, tracks, style, styles, note = brief_args(PROMPT, "auto", None)
    assert text == ASK and tracks is None, "числа из BPM/таблицы длиной сета не становятся"
    assert note == brief_note(split_brief(PROMPT))
    text, tracks, style, styles, note = brief_args(f"{ASK}, пять треков\n\n## STYLE\nСтиль синтвейв", "auto", None)
    assert tracks == 5 and style == "synthwave" and styles == ["synthwave"] and note == ""
    # стиль, названный в просьбе или самим вызовом, спецификация не перебивает
    assert brief_args(f"{ASK}\n\n# S\nстиль синтвейв", "rave", None)[2] == "rave"
    # короткая реплика и вызов без реплики - как были, длина - из слов человека
    assert brief_args(ASK, "auto", ["club"]) == (ASK, None, "auto", ["club"], "")
    assert brief_args(f"{ASK}, пять треков", "auto", ["club"]) == (f"{ASK}, пять треков", 5, "auto", ["club"], "")
    assert brief_args(None, None, None) == (None, None, None, None, "")


def test_dj_set_with_the_long_prompt_plays_the_short_theme_in_its_tempo_and_says_so():
    dj, _req = _tools(_rig())
    result = dj.execute(action="start", theme="Очень странные дела", persona="диджей Пауль Оакенфольд",
                        heard_text=PROMPT)
    data = result.data
    assert data["ok"] is True and data["theme"] == "Очень странные дела"
    assert data["tracks"] != 3, "числа из «83/4» и таблицы - не длина сета"
    assert data["bpm"] == 125
    assert data["source_note"].endswith("Из промта беру темп 125 и тональность до мажор; ноты и MIDI не использую.")


def test_dj_set_without_a_theme_from_the_llm_takes_the_ask_theme_only():
    dj, _req = _tools(_rig())
    data = dj.execute(action="start", heard_text=PROMPT).data
    assert data["theme"] == "странные дела"
    dj, _req = _tools(_rig())
    assert "source_note" not in dj.execute(action="start", heard_text=ASK).data


# -- марафон-4 n605: служебные слова реплики не подменяют тему LLM -----------------------------------------------------

#: Дословно из ``.github/e2e/scenarios/night/night_marathon_act6_dj_booth_v1.json`` (n605_dj_set_plan). Было:
#: ``[dj_set] тема LLM не из текущей реплики → из реплики: LLM='ночная дискотека' → 'объявляй каждый'``.
N605 = "Робот, поставь сет из трёх треков, объявляй каждый."


def test_n605_announce_each_track_is_a_way_to_serve_the_set_not_its_theme():
    from rob_box_mcp_tools.engine.theme_grounding import grounded_theme

    assert heard_theme(N605) == ""
    assert grounded_theme("ночная дискотека", N605) == ("ночная дискотека", False)


def test_n605_dj_set_keeps_the_llm_theme_and_the_length_from_the_phrase(caplog):
    import logging

    dj, _req = _tools(_rig())
    with caplog.at_level(logging.WARNING):
        data = dj.execute(action="start", theme="ночная дискотека", heard_text=N605).data
    assert data["theme"] == "ночная дискотека" and data["tracks"] == 3
    assert not any("тема LLM не из текущей реплики" in r.getMessage() for r in caplog.records)
