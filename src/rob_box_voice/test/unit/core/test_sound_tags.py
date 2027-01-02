"""Что звучит вокруг (``core/sound_tags.py``): кому из звуков верим и с какого раза."""

from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_nav_common.sound_words import WORDS

from rob_box_voice.core import sound_tags as st

LABELS = [label for kind in st.SOUNDS.values() for label in kind.labels] + ["Wind", 'Noise, "pink"']
SOUND = np.full(int(st.RATE * st.SECONDS), 0.05, np.float32)


class _Model:
    """Модель на столе: ``hears`` - имя звука и уверенность."""

    def __init__(self) -> None:
        self.hears, self.asked = {}, []

    def create_stream(self):
        return SimpleNamespace(
            accept_waveform=lambda rate, samples: self.asked.append((rate, samples.dtype, len(samples)))
        )

    def compute(self, _stream, top_k: int) -> list:
        assert top_k == len(LABELS)  # иначе тихий, но нужный звук не попал бы в ответ
        return [SimpleNamespace(index=LABELS.index(name), prob=sure) for name, sure in self.hears.items()]


@pytest.fixture
def ear(tmp_path):
    rows = "".join(
        f'{number},/m/{number},"{name.replace(chr(34), chr(34) * 2)}"\n' for number, name in enumerate(LABELS)
    )
    (tmp_path / st.LABELS).write_text("index,mid,display_name\n" + rows, encoding="utf-8")
    model = _Model()
    tags = st.SoundTags(tmp_path, open_model=lambda folder: model)

    def hear(sound=SOUND) -> list:
        return [(one.name, one.sure) for one in tags(sound)]

    return SimpleNamespace(model=model, tags=tags, hear=hear)


def test_quiet_room_is_quiet(ear):
    ear.model.hears = {"Wind": 0.9, "Bark": 0.05}
    assert ear.hear() == []
    assert ear.model.asked == [(16000, np.float32, 48000)]


def test_silence_is_not_listened_to_and_starts_the_count_anew(ear):
    """Чужого звука нет (``sound_clean`` отдал нули) - модель не зовём: в тишине ей слышится вода."""
    ear.model.hears = {"Pour": 0.9}
    assert ear.hear() == []
    assert ear.hear(0.0 * SOUND) == [] and len(ear.model.asked) == 1
    assert ear.hear() == [], "между двумя разами была тишина"
    assert ear.hear() == [("water", 0.9)]


def test_the_surest_comes_first(ear):
    ear.model.hears = {"Bark": 0.7, "Shatter": 0.8, "Screaming": 0.1}
    assert ear.hear() == [("glass", 0.8), ("bark", 0.7)]


def test_words_about_the_same_sound_add_up(ear):
    """Кран, журчит, жидкость - каждое вполголоса, а вместе это вода; одно такое слово - ещё нет."""
    ear.model.hears = {"Water tap, faucet": 0.3, "Gurgling": 0.2, "Liquid": 0.25}
    ear.hear()
    assert ear.hear() == [("water", 0.58)]
    ear.model.hears = {"Water tap, faucet": 0.3}
    assert ear.hear() == [] and ear.hear() == []


def test_pouring_water_is_not_broken_glass(ear):
    """Вода звенит, как стекло, и модель слышит оба: верим воде. Стихла - стекло снова стекло."""
    ear.model.hears = {"Glass": 0.4, "Pour": 0.6}
    assert ear.hear() == [] and ear.hear() == [("water", 0.6)]
    ear.model.hears = {"Glass": 0.4, "Pour": 0.1}
    assert ear.hear() == [("glass", 0.4)]


def test_a_beep_is_believed_when_it_goes_on(ear):
    """Микроволновка пискнула и замолчала, а датчик дыма пищит, пока не выключат."""
    ear.model.hears = {"Beep, bleep": 0.5}
    assert ear.hear() == []
    ear.model.hears = {}
    assert ear.hear() == []
    ear.model.hears = {"Smoke detector, smoke alarm": 0.3}
    assert ear.hear() == []
    ear.model.hears = {"Alarm": 0.2}
    assert ear.hear() == [("alarm", 0.2)] and ear.hear() == [("alarm", 0.2)]


def test_music_is_what_goes_on(ear):
    """Стук и каплю модель на миг тоже зовёт музыкой: верим с четвёртого раза подряд."""
    ear.model.hears = {"Music": 0.8}
    assert [ear.hear() for _ in range(5)] == [[], [], [], [("music", 0.8)], [("music", 0.8)]]


def test_a_glass_breaks_once(ear):
    ear.model.hears = {"Glass": 0.4}
    assert ear.hear() == [("glass", 0.4)]


def test_unknown_name_is_told_at_once(tmp_path):
    (tmp_path / st.LABELS).write_text("index,mid,display_name\n0,/m/0,Speech\n", encoding="utf-8")
    with pytest.raises(KeyError):
        st.SoundTags(tmp_path, open_model=lambda folder: _Model())


@pytest.mark.parametrize("name", [st.WEIGHTS, st.LABELS])
def test_without_files_it_says_which_one(tmp_path, name):
    for other in {st.WEIGHTS, st.LABELS} - {name}:
        (tmp_path / other).write_text("", encoding="utf-8")
    with pytest.raises(FileNotFoundError, match=name):
        st.SoundTags(tmp_path)


def test_the_table_makes_sense():
    for name, kind in st.SOUNDS.items():
        assert 0.05 <= kind.border <= 0.7 and kind.times in (1, 2, 4) and kind.unless in {"", *st.SOUNDS} - {name}, name
        assert name in WORDS, "робот его слышит, а назвать не может"
    assert len(set(LABELS)) == len(LABELS), "одно слово модели - один наш звук"
