"""Ухо: отрезок копится, сам робот не в счёт, а свой шум он узнаёт по тихим минутам и помнит после перезапуска."""

from __future__ import annotations

import math

import numpy as np
import pytest

from rob_box_nav_common.sound_words import WORDS

from rob_box_voice.core import ear as ear_module
from rob_box_voice.core import far_speech, sound_clean
from rob_box_voice.core import sound_direction as sd
from rob_box_voice.core.ear import CHANNELS, NEED_QUIET, REPEAT_S, SECONDS, URGENT, Ear, QuietBook
from rob_box_voice.core.sound_direction import RATE
from rob_box_voice.core.sound_tags import SOUNDS, Sound

CHUNK = 4096
START = 1000.0


def from_side(turn, samples, loud, seed):
    """Ровный шум издалека под углом ``turn`` к плате, без комнаты: ``[отсчёты, 4]``."""
    spectrum = np.fft.rfft(np.random.default_rng(seed).normal(0, 1, samples))
    freqs = np.fft.rfftfreq(samples, 1 / RATE)
    toward = np.array([math.cos(turn), math.sin(turn)])
    late = [-(toward @ np.array(place)) / sd.SOUND_M_S for place in sd.MICROPHONES]
    ears = np.array([np.fft.irfft(spectrum * np.exp(-2j * math.pi * freqs * delay), samples) for delay in late]).T
    return ears / ears.std() * loud


def pour(ear, sound, at=START, playing=0.0):
    """Отдать звук уху кусками темы; вернуть время конца."""
    samples = len(sound)
    whole = np.zeros((samples, CHANNELS), np.int16)
    whole[:, :4] = np.clip(sound * 32767, -32767, 32767)
    whole[:, 4] = playing * 32767 * np.sin(np.arange(samples))
    for begin in range(0, samples, CHUNK):
        ear.take(at + begin / RATE, whole[begin : begin + CHUNK].tobytes())
    return at + samples / RATE


def hiss(seconds, loud, seed):
    return np.random.default_rng(seed).normal(0, loud, (int(seconds * RATE), 4))


def test_a_clip_is_answered_once_and_only_when_it_is_whole():
    ear = Ear(QuietBook())
    pour(ear, hiss(2.0, 0.01, 1))
    assert ear.listen() is None
    ended = pour(ear, hiss(SECONDS, 0.01, 2), at=START + 2.0)
    status = ear.listen()
    assert status.ended == pytest.approx(ended, abs=1e-3)
    assert status.level_dba == pytest.approx(-41.0, abs=2.0)
    assert ear.listen() is None, "второй раз тот же отрезок не считаем"


def test_clips_follow_one_another_without_a_gap():
    """Спрашивают раз в секунду, куски приходят по четверти: писку раз в сорок секунд пропасть негде."""
    ear, at, ends = Ear(QuietBook()), START, []
    for second in range(24):
        at = pour(ear, hiss(4 * CHUNK / RATE, 0.01, second), at)
        status = ear.listen()
        ends += [] if status is None else [status.ended]
    assert len(ends) == 4 and np.diff(ends) == pytest.approx([SECONDS] * 3, abs=1e-3)


def test_after_its_own_voice_the_robot_listens_as_soon_as_it_can():
    ear = Ear(QuietBook())
    at = pour(ear, hiss(SECONDS, 0.01, 1))
    assert ear.listen() is not None
    at = pour(ear, hiss(2.0, 0.1, 2), at, playing=0.2)
    at = pour(ear, hiss(4.0, 0.01, 3), at)
    assert ear.listen() is None, "в отрезке ещё слышен он сам"
    at = pour(ear, hiss(1.0, 0.01, 4), at)
    assert ear.listen().ended == pytest.approx(at, abs=1e-3)


class Tags:
    """Узнаёт, что велели, и помнит, что ему дали послушать."""

    def __init__(self, *told):
        self.told = list(told)
        self.clips = []

    def __call__(self, samples):
        self.clips.append(samples)
        return [Sound(name, 0.8) for name in self.told.pop(0)]


def seconds_with(*told):
    """Ухо, которому каждую секунду есть что назвать, и что оно сказало сразу."""
    tags = Tags(*told)
    ear = Ear(QuietBook(), tags)
    at, news = pour(ear, hiss(SECONDS, 0.01, 1)), []
    for second in range(len(told)):
        news += [(second, event.name) for event in ear.name()]
        at = pour(ear, hiss(1.0, 0.01, 10 + second), at)
    return ear, at, tags, news


def test_names_gather_between_the_answers():
    """Имена спрашивают каждую секунду, ответ - раз в пять: стекло разбилось один раз и до ответа не потерялось."""
    ear, at, tags, _news = seconds_with([], ["glass"], ["bark"], ["bark"])
    assert ear.listen().sounds == ("bark", "glass")
    pour(ear, hiss(SECONDS, 0.01, 20), at)
    assert ear.listen().sounds == (), "названное один раз второй раз не повторяем"
    clip = tags.clips[0]
    assert clip.dtype == np.float32 and len(clip) == 3 * RATE and np.abs(clip).max() < 1.0


def test_glass_is_told_at_once_and_a_running_tap_not_every_second():
    told = [["water"]] * 33
    told[5] = ["water", "glass", "bark"]
    _ear, _at, _tags, news = seconds_with(*told)
    assert news == [(0, "water"), (5, "glass"), (int(REPEAT_S), "water")], "лай подождёт общего ответа"
    assert set(URGENT) <= set(SOUNDS)


def test_a_beep_every_half_a_minute_is_a_battery_running_out():
    """Узнаёт с четвёртого раза - и дальше каждый раз, а между писками молчит."""
    ear, at, heard = Ear(QuietBook()), START, []
    size = int(0.1 * RATE)
    beep = 0.1 * np.sin(2 * np.pi * 3100.0 * np.arange(size) / RATE) * np.hanning(size)
    for number in range(33):
        clip = hiss(SECONDS, 0.01, number)
        if number % 6 == 0:  # раз в полминуты
            clip[RATE : RATE + size] += beep[:, None]
        at = pour(ear, clip, at)
        heard.append(ear.listen().sounds)
    assert [number for number, sounds in enumerate(heard) if sounds] == [18, 24, 30]
    assert {*heard} == {(), ("chirp",)} and "chirp" in WORDS


@pytest.mark.parametrize("seconds, side", [(0.8, 120.0), (2.0, 210.0), (4.0, 300.0)])
def test_who_spoke_is_heard_as_soon_as_he_is_silent(seconds, side):
    """Слоги с одной стороны поверх лидара: угол - по самой фразе, не дожидаясь пяти секунд."""
    ear = Ear(QuietBook())
    before, size = int(1.5 * RATE), int(seconds * RATE)
    sound = from_side(0.0, before + size, 0.005, 1)
    syllables = np.clip(np.sin(2 * np.pi * 4.0 * np.arange(size) / RATE), 0.0, 1.0)[:, None]
    sound[before:] += from_side(math.radians(side), size, 0.03, 2) * syllables
    ended = pour(ear, sound)
    voice = ear.voice(ended - seconds, ended + 0.1)
    turn = voice.angles.index(max(voice.angles)) * 360.0 / len(voice.angles)
    assert turn == pytest.approx(side, abs=10.0) and voice.seconds == pytest.approx(seconds)
    assert voice.ended == pytest.approx(ended, abs=1e-3) and voice.sounds == ()


def test_a_click_and_the_robots_own_words_are_not_a_call():
    ear = Ear(QuietBook())
    ended = pour(ear, hiss(3.0, 0.01, 1))
    assert ear.voice(ended - 0.3, ended) is None
    ended = pour(ear, hiss(2.0, 0.1, 2), at=ended, playing=0.2)
    assert ear.voice(ended - 1.5, ended) is None


def test_the_robots_own_tale_has_no_names():
    ear = Ear(QuietBook(), Tags())
    pour(ear, hiss(SECONDS, 0.1, 1), playing=0.2)
    assert ear.name() == []  # у Tags нечего ответить: позови его ухо - тест упал бы


def test_a_lost_chunk_starts_the_clip_anew():
    ear = Ear(QuietBook())
    pour(ear, hiss(3.0, 0.01, 1))
    pour(ear, hiss(3.0, 0.01, 2), at=START + 5.0)
    assert ear.listen() is None


def test_the_robots_own_voice_is_not_a_sound_around():
    ear = Ear(QuietBook())
    pour(ear, hiss(SECONDS, 0.1, 1), playing=0.2)
    assert ear.listen() is None


def test_the_robot_learns_its_own_noise_and_then_hears_a_steady_sound(tmp_path):
    """Вентилятор справа и тише собственного лидара: пока себя не знает - молчит о нём, узнал - слышит."""
    side = math.radians(120.0)
    lidar = 0.01
    ear = Ear(QuietBook(tmp_path / "own.npz"))
    at = START
    samples = int(SECONDS * RATE)
    assert_heard = []
    for night in range(NEED_QUIET + 5):
        at = pour(ear, from_side(0.0, samples, lidar, night), at)
        assert_heard.append(ear.listen().own_known)
    assert assert_heard[:NEED_QUIET] == [False] * NEED_QUIET and assert_heard[-1]

    def fan(ear, at):
        both = from_side(0.0, samples, lidar, 99) + from_side(side, samples, lidar, 100)
        pour(ear, both, at)
        return ear.listen()

    heard = fan(ear, at)
    turn = heard.angles.index(max(heard.angles)) * 360.0 / len(heard.angles)
    assert turn == pytest.approx(120.0, abs=6.0)
    again = fan(Ear(QuietBook(tmp_path / "own.npz")), at)
    assert again.own_known, "после перезапуска себя помнит"


def test_names_are_asked_about_what_is_left_without_the_lidar():
    """Узнал себя - модели отдаёт чужое, и громко; чужого нет - нули. До этого - первый микрофон как есть."""
    tags = Tags(*[[]] * (NEED_QUIET + 2))
    ear, at, samples = Ear(QuietBook(), tags), START, int(SECONDS * RATE)
    for night in range(NEED_QUIET):
        at = pour(ear, from_side(0.0, samples, 0.01, night), at)
        ear.name()
        ear.listen()
    at = pour(ear, from_side(0.0, samples, 0.01, 98), at)
    ear.name()
    pour(ear, from_side(0.0, samples, 0.01, 99) + from_side(math.radians(120.0), samples, 0.01, 100), at)
    ear.name()
    loud = [float(np.sqrt(np.square(clip).mean())) for clip in tags.clips]
    assert loud[:NEED_QUIET] == pytest.approx([0.01] * NEED_QUIET, rel=0.1)
    assert loud[NEED_QUIET:] == pytest.approx([0.0, sound_clean.LOUD], rel=0.01)


def test_a_silent_room_is_quieter_than_the_robot_itself():
    """Мерка «тихо ли вокруг» - сам робот: его громкость идёт рядом, и в тишине вокруг тише неё."""
    ear, at, samples = Ear(QuietBook()), START, int(SECONDS * RATE)
    told = []
    for night in range(NEED_QUIET + 1):
        at = pour(ear, from_side(0.0, samples, 0.01, night), at)
        told.append(ear.listen())
    assert [status.own_dba for status in told[:NEED_QUIET]] == [None] * NEED_QUIET
    assert told[-1].own_dba == pytest.approx(-41.0, abs=2.0) and told[-1].level_dba < told[-1].own_dba - 3.0


def test_the_loudness_around_is_without_the_robot_itself():
    """Тихая комната - не громкость лидара, а тише него; пока себя не знает - слышит всё вместе."""
    book = QuietBook()
    assert book.around(-50.0) == -50.0
    for number in range(NEED_QUIET):
        clip = hiss(SECONDS, 0.003, number).astype(np.float32)
        book.add(clip, -50.0, START + number)
    assert book.around(-50.0) == pytest.approx(-56.0) and book.around(-52.0) == pytest.approx(-56.0)
    assert book.around(-47.0) == pytest.approx(-50.0, abs=0.1), "вдвое больше мощности - половина чужая"
    assert book.around(-30.0) == pytest.approx(-30.0, abs=0.1)


def test_a_loud_day_does_not_become_the_robots_own_noise():
    book = QuietBook()
    for number in range(12):
        clip = hiss(SECONDS, 0.001, number).astype(np.float32)
        book.add(clip, sd.heard(clip).level_dba, START + number)
    quiet = book.own().power.sum()
    loud = hiss(SECONDS, 0.1, 50).astype(np.float32)
    book.add(loud, sd.heard(loud).level_dba, START + 60.0)
    assert book.own().power.sum() == pytest.approx(quiet)


class Watch:
    """Вместо сторожа речи: помнит, с какого мига что слышал, и отдаёт фразы, которые велели."""

    def __init__(self, *phrases):
        self.phrases, self.until, self.speaking, self.gaps, self.loud = list(phrases), 0.0, False, [], []

    def forget(self, began):
        self.until = began
        self.gaps.append(began)

    def hear(self, sound):
        self.until += len(sound) / RATE
        self.loud.append(float(np.sqrt(np.square(sound).mean())))
        ready = [phrase for phrase in self.phrases if phrase[1] <= self.until]
        self.phrases = self.phrases[len(ready) :]
        before, after = far_speech.ROOM_S
        return [far_speech.Said(began, ended, began - before, ended + after) for began, ended in ready]


def acquainted(watch):
    """Ухо, которое уже знает свой шум, и миг, до которого оно слышало."""
    ear, at, samples = Ear(QuietBook(), None, watch), START, int(SECONDS * RATE)
    for night in range(NEED_QUIET):
        at = pour(ear, from_side(0.0, samples, 0.01, night), at)
        assert ear.listen() is not None
    return ear, at


def half_seconds(ear, sound, at, playing=0.0):
    """Звук приходит, а фразы спрашивают дважды в секунду; что сказано и когда узнали."""
    said = []
    for begin in range(0, len(sound), RATE // 2):
        at = pour(ear, sound[begin : begin + RATE // 2], at, playing)
        said += [(phrase, at) for phrase in ear.phrases()]
    return said, at


def test_a_quiet_phrase_is_cut_out_with_its_beginning_and_without_the_lidar():
    """Голос вровень с лидаром: фраза - целиком, с запасом перед ней: начинается она тише, чем её замечают."""
    watch = Watch()
    ear, at = acquainted(watch)
    voice = np.zeros((6 * RATE, 4))
    voice[2 * RATE : 4 * RATE] = from_side(math.radians(120.0), 2 * RATE, 0.01, 50)
    watch.phrases = [(at + 2.2, at + 4.0)]
    said, _ = half_seconds(ear, from_side(0.0, 6 * RATE, 0.01, 99) + voice, at)
    (phrase, told), = said
    room = far_speech.ROOM_S
    assert told == pytest.approx(at + 4.5) and phrase.first == pytest.approx(at + 2.2 - room[0], abs=1e-3)
    sound = np.frombuffer(phrase.sound, "<i2") / 32768.0
    assert len(sound) == pytest.approx((4.0 - 2.2 + sum(room)) * RATE, abs=2)
    before, spoken = sound[: int(1.0 * RATE)], sound[int(1.5 * RATE) : int(3.2 * RATE)]
    assert sound_clean.loudness(spoken) > 2.5 * sound_clean.loudness(before)
    assert sound_clean.loudness(spoken) == pytest.approx(far_speech.OWN_PCM, rel=0.3), "по звуку видно, насколько голос громче робота"


@pytest.mark.parametrize("began, cut_from", [(2.9, 2.5), (2.2, 2.2)])
def test_the_next_phrase_does_not_begin_with_the_previous_one(began, cut_from):
    """Но своё начало не теряет, даже если сказана встык."""
    watch = Watch()
    ear, at = acquainted(watch)
    watch.phrases = [(at + 1.0, at + 2.0), (at + began, at + 4.0)]
    said, _ = half_seconds(ear, from_side(0.0, 6 * RATE, 0.01, 99), at)
    assert said[1][0].first == pytest.approx(at + cut_from, abs=1e-3)


def test_the_watch_hears_everything_once_and_the_robot_not_at_all():
    """Кусок за куском без дыр и повторов; говорит сам робот - не слушает, а потом слушает с того мига, как стихла комната."""
    watch = Watch()
    ear, at = acquainted(watch)
    _, at = half_seconds(ear, from_side(0.0, 4 * RATE, 0.01, 60), at)
    assert len(watch.gaps) == 1 and watch.until == pytest.approx(at - ear_module.EDGE_S, abs=1e-3)
    _, silent = half_seconds(ear, hiss(2.0, 0.1, 61), at, playing=0.2)
    heard = len(watch.loud)
    _, now = half_seconds(ear, from_side(0.0, RATE, 0.01, 62), silent)
    assert len(watch.loud) == heard, "комната ещё звенит, и секунды тишины нет"
    half_seconds(ear, from_side(0.0, RATE, 0.01, 63), now)
    assert watch.gaps[1:] == [pytest.approx(silent + ear_module.RINGS_S, abs=0.02)]


def test_a_robot_that_does_not_know_itself_says_nothing_about_phrases():
    watch = Watch((START + 1.0, START + 2.0))
    ear = Ear(QuietBook(), None, watch)
    assert half_seconds(ear, hiss(5.0, 0.01, 1), START)[0] == [] and watch.loud == []
    assert Ear(QuietBook()).phrases() == [] and not Ear(QuietBook()).speaking()


def _old_book(path):
    """Книга до 02.01.2027: шума, снятого длинным кадром, в ней нет."""
    np.savez(path, level=[-60.0] * 8, at=[START] * 8, each=np.ones((8, 4, 129)), pairs=np.ones((8, 6, 129)))


@pytest.mark.parametrize("spoil", [lambda path: path.write_bytes(b"not a book"), _old_book])
def test_a_broken_or_an_old_book_is_learned_anew(tmp_path, spoil):
    path = tmp_path / "own.npz"
    spoil(path)
    said = []
    assert QuietBook(path, said.append).own() is None
    assert any("заново" in line for line in said)
