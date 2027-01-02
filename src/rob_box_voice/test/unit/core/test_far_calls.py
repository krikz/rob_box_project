"""Что услышало ухо: дальше платы микрофонов идёт только сказанное роботу, и один раз."""

from __future__ import annotations

import json
import sys
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from rob_box_voice.core import far_calls, far_speech
from rob_box_voice.core.far_calls import FarCalls
from rob_box_voice.core.own_stt import Heard
from rob_box_voice.core.utterance_id import compute_utterance_id

NAMES, RATE, START = ("робот",), 16000, 1000.0
#: Что говорит телевизор, пока робота не зовут.
NEWS = "новости к этому часу в нашей студии"


def spelled(words, began, ended):
    """Фраза по буквам: сказана от ``began`` до ``ended``, ровно."""
    return list(zip(words, np.linspace(began, ended, len(words)).tolist()))


class Own:
    """Своё распознавание: фразы (:func:`spelled`) - по очереди и сразу."""

    def __init__(self, *phrases):
        self.phrases = list(phrases)

    def hear(self, pcm, patient=True):
        letters, done = self.phrases.pop(0), Future()
        done.set_result(Heard("".join(letter for letter, _ in letters), 500, tuple(letters)))
        return done

    def after(self, work):
        work()


def voice(seconds, quieter_db=0.0, seed=0):
    """Фраза такой длины; ``seed`` - чтобы две не совпали."""
    sound = np.random.default_rng(seed).normal(size=int(seconds * RATE)) * 0.05 * 10 ** (-quieter_db / 20)
    return (sound * 32767).astype("<i2").tobytes()


class Room:
    """Робот, ухо и плата: :meth:`say` - фраза от уха, :meth:`board` - всплески голоса у платы и её кусок. ``sent`` - что ушло дальше."""

    def __init__(self, talking=False):
        self.now, self.sent, self.pieces, self.log, self.own, self.said = START, [], [], [], Own(), 0
        self.calls = FarCalls(self.own, lambda: NAMES, lambda: bool(talking), self.send, self.log.append, lambda: self.now)

    def send(self, piece, mark):
        self.sent.append((self.calls.words_of(piece.pcm) if piece.pcm else "", json.loads(mark)))
        self.pieces.append((piece.first - START, piece.last - START))

    def say(self, words, began, ended, quieter_db=0.0):
        """Ухо принесло фразу, речь в которой - от ``began`` до ``ended``."""
        self.mixed((words, began, ended, quieter_db))

    def mixed(self, *parts):
        """Одна фраза от уха, а говорят в ней по очереди разные: что, от какого мига, до какого и на сколько тише."""
        before, after = far_speech.ROOM_S
        first, last = parts[0][1] - before, parts[-1][2] + after
        self.hears(self.calls.by_ear, (parts[0][1] + 0.3, parts[-1][2] + 0.5))
        self.now, self.said = START + last + 0.7, self.said + 1
        letters, sound, done = [], b"", first
        for (words, began, ended, quieter_db), until in zip(parts, [*(part[1] for part in parts[1:]), last]):
            letters += [*([(" ", began - first)] if letters else []), *spelled(words, began - first, ended - first)]
            sound += voice(until - done, quieter_db, 100 * self.said + len(sound))
            done = until
        self.own.phrases.append(letters)
        self.calls.on_speech(sound, START + first)

    def hush(self):
        """Ухо сказало, что речь кончилась."""
        self.calls.on_speech(b"", self.now)

    def hears(self, talk, *spans):
        """Когда слышали речь ухо или плата: «говорят» - дважды в секунду, «замолчали» - однажды."""
        for began, ended in spans:
            for at in np.arange(began, ended, 0.5):
                self.now = START + at
                talk.on(True)
            self.now = START + ended
            talk.on(False)

    def board(self, began, until):
        """Плата отдала кусок. Взял ли его узел."""
        self.now = START + until
        return self.calls.from_board(until - began)

    @property
    def words(self):
        return [words for words, mark in self.sent if words]


def test_talk_that_is_not_for_the_robot_goes_nowhere():
    room = Room()
    room.say("а ты ему что", 0.0, 1.0)
    room.say("сломался наш робот вчера", 2.0, 3.5)
    room.hush()
    assert (room.sent, room.log) == ([], []), "ни облаку, ни журналу"


def test_a_call_goes_the_usual_way_with_marks_and_an_end():
    room = Room()
    room.say("робот", 0.0, 0.5)
    room.say("какая погода", 1.0, 2.0)
    room.hush()
    (first, one), (second, two), (_, end) = room.sent
    assert [first, second] == ["робот", "какая погода"] and len({one["id"], two["id"]}) == 2
    assert one == {"id": one["id"], "phrase": one["id"], "index": 0, "final": False, "pause": True}
    assert two == {"id": two["id"], "phrase": one["id"], "index": 1, "final": False, "pause": True}
    assert end == {"id": "", "phrase": one["id"], "index": 2, "final": True}
    assert len(room.log) == 1 and "погода" not in room.log[0]


def test_what_is_said_before_the_name_is_not_for_the_robot():
    room = Room()
    room.say("а мы вчера", 0.0, 1.0)
    room.say("робот", 1.5, 2.0)
    room.say("который час", 2.5, 3.5)
    assert room.words == ["робот", "который час"]


def test_the_name_may_come_last():
    room = Room()
    room.say("включи музыку робот", 0.0, 2.0)
    assert room.words == ["включи музыку робот"]


def test_the_next_speech_needs_the_name_again():
    room = Room()
    room.say("робот привет", 0.0, 1.0)
    room.hush()
    room.say("а мы пошли", 5.0, 6.0)
    assert room.words == ["робот привет"]


def test_in_a_talk_the_robot_listens_without_a_name():
    room = Room(talking=True)
    room.say("на кухню", 0.0, 1.0)
    assert room.words == ["на кухню"]


def test_a_noise_without_words_is_nothing():
    room = Room(talking=True)
    room.say("", 0.0, 1.0)
    assert room.sent == []


@pytest.mark.parametrize(
    "seconds_ago, heard",
    [
        (1.0, ["робот который час", "и какой сегодня день"]),
        (40.0, ["робот который час", "о погоде на завтра", "и какой сегодня день"]),
    ],
)
def test_who_was_talking_before_the_call_and_is_quieter_speaks_not_to_the_robot(seconds_ago, heard):
    """Человек зовёт с двух шагов, а в углу говорит телевизор. В тишине звавший один: продолжил тише - всё равно он."""
    room = Room()
    room.say(NEWS, -seconds_ago - 5.0, -seconds_ago, quieter_db=10.0)
    room.say("робот который час", 0.0, 1.5)
    room.say("о погоде на завтра", 2.0, 3.5, quieter_db=10.0)
    room.say("и какой сегодня день", 4.0, 5.5, quieter_db=3.0)
    assert room.words == heard


def test_what_was_said_before_the_call_may_come_after_it():
    """Ухо отдаёт громкую фразу первой, а то, что говорили до неё тише, - следом."""
    room = Room()
    room.say("робот который час", 3.0, 4.5)
    room.say(NEWS, 0.0, 2.8, quieter_db=3.0)
    room.say("и какой сегодня день", 5.0, 6.0)
    assert room.words == ["робот который час", "и какой сегодня день"]


def test_a_name_is_shouted_and_the_rest_is_just_said():
    room = Room()
    room.say(NEWS, -6.0, -1.0, quieter_db=14.0)
    room.say("робот", 0.0, 0.5)
    room.say("который час", 1.0, 2.0, quieter_db=8.0)
    assert room.words == ["робот", "который час"]


@pytest.mark.parametrize(
    "parts, heard, where",
    [
        # перед именем - конец чужой фразы; звук - тоже с имени
        ([("о погоде", -1.0, -0.1, 12.0), ("робот кто сегодня приходил", 0.0, 2.0, 0.0)], "робот кто сегодня приходил", (-0.2, 2.5)),
        # распознавание слило имя с чужим словом
        ([("о погодробот который час", 0.0, 2.0, 0.0)], "робот который час", None),
        # телевизор заговорил, как только человек замолчал
        ([("робот который час", 0.0, 1.5, 0.0), ("и о погоде на завтра", 2.0, 4.0, 12.0)], "робот который час", (-1.5, 1.7)),
        # конец просьбы сказан тихо, но вплотную: это всё ещё человек
        ([("робот сколько будет семь", 0.0, 1.8, 0.0), ("на три", 1.9, 2.3, 14.0)], "робот сколько будет семь на три", (-1.5, 2.8)),
    ],
)
def test_the_words_of_others_in_the_same_piece_are_cut_off(parts, heard, where):
    """Телевизор пауз не ждёт, и ухо приносит просьбу вместе с его словами."""
    room = Room()
    room.say(NEWS, -9.0, -5.0, quieter_db=12.0)
    room.mixed(*parts)
    assert room.words == [heard]
    assert where is None or room.pieces[-1] == pytest.approx(where, abs=0.05)


def test_one_loud_word_of_the_television_is_not_the_one_who_called():
    """Робот ответил и ждёт, не спросят ли ещё, а телевизор говорит своё. Пока отвечал, ухо молчало: тридцать секунд телевизор всё тот же."""
    talking = []
    room = Room(talking=talking)
    room.say(NEWS, -6.0, -1.0, quieter_db=14.0)
    room.say("робот который час", 0.0, 1.5)
    talking.append("робот отвечает")
    room.mixed(("о", 20.0, 20.1, 14.0), ("погоде", 20.2, 20.6, 6.0), ("на завтра и на неделю", 20.7, 22.5, 14.0))
    assert room.words == ["робот который час"]


def test_who_called_yesterday_is_not_a_measure():
    """Вчера робота звали криком, а сегодня он поздоровался сам, и ему отвечают вполголоса."""
    talking = []
    room = Room(talking=talking)
    room.say(NEWS, -6.0, -1.0, quieter_db=20.0)
    room.say("робот стой", 0.0, 1.0)
    room.hush()
    talking.append("робот сказал: привет!")
    room.say("привет", 3600.0, 3601.0, quieter_db=20.0)
    assert room.words == ["робот стой", "привет"]


def test_others_talk_on_and_the_speech_is_over_all_the_same():
    """Телевизор говорит без пауз, и конца речи ухо не слышит: три секунды никто не говорил с роботом - кончилась."""
    room = Room()
    room.say(NEWS, -6.0, -0.5, quieter_db=10.0)
    room.say("робот который час", 0.0, 1.5)
    room.say("и о погоде на завтра", 2.0, 4.0, quieter_db=10.0)
    room.say("пойдём обедать", 6.0, 7.0)
    assert room.words == ["робот который час"] and room.sent[-1][1]["final"]


STEADY, SCRAPS = [(0.1, 0.9), (1.1, 1.9)], [(0.9, 1.0), (1.7, 1.8)]


@pytest.mark.parametrize("ear_first", [True, False])
@pytest.mark.parametrize(
    "words, noticed, given, taken",
    [
        ("робот который час", STEADY, [], True),  # громкое - от платы, как всегда
        ("робот который час", SCRAPS, ["робот который час"], False),  # в её куске нет начала
        ("а мы вчера", SCRAPS, [], False),
    ],
)
def test_one_speech_is_given_once_whoever_comes_first(ear_first, words, noticed, given, taken):
    room = Room()
    room.hears(room.calls.by_board, *noticed)
    if ear_first:
        room.say(words, 0.0, 2.0)
        answer = room.board(-0.6, 4.0)
    else:
        room.hears(room.calls.by_ear, (0.3, 2.5))
        answer = room.board(-0.6, 2.9)
        room.say(words, 0.0, 2.0)
    assert (room.words, answer) == (given, taken)


@pytest.mark.parametrize("ear_first", [True, False])
def test_when_others_talk_even_a_loud_call_is_the_ears(ear_first):
    """Плата режет его вместе со словами телевизора: «и о погоде робот который час на завтра»."""
    room = Room()
    room.say(NEWS, -8.0, -1.0, quieter_db=15.0)
    room.hears(room.calls.by_board, *STEADY)
    if ear_first:
        room.say("робот который час", 0.0, 2.0)
        assert not room.board(-1.4, 4.0)
    else:
        room.hears(room.calls.by_ear, (0.3, 2.5))
        assert not room.board(-1.4, 2.9)
        room.say("робот который час", 0.0, 2.0)
    assert room.words == ["робот который час"]


def test_what_is_left_to_the_board_is_not_lost():
    """Громкую просьбу ухо оставило плате, а в её кусок попали ещё и слова телевизора: их ухо взяло себе. Просьбу отдаёт плата."""
    room = Room()
    room.hears(room.calls.by_board, (0.1, 1.5), (2.4, 2.5), (3.6, 3.7))
    room.say("робот который час", 0.0, 1.6)
    room.say("и о погоде", 2.3, 3.8, quieter_db=14.0)
    assert room.words == [] and room.board(-1.4, 6.8)


def test_who_took_the_beginning_takes_the_end():
    """Просьба с заминкой посреди: плата отдаёт её двумя кусками, и во втором голос горел урывками."""
    room = Room()
    room.hears(room.calls.by_board, *STEADY)
    room.hears(room.calls.by_ear, (0.3, 3.5))
    assert room.board(-1.4, 2.9)
    room.hears(room.calls.by_board, (3.1, 3.2))
    assert room.board(2.7, 4.1)
    room.say("робот напомни выключить чайник", 0.0, 3.3)
    assert room.words == []


def test_a_loud_talk_nearby_is_heard_as_before():
    """Двое громко говорят у робота, потом спрашивают: «робот, а ты что думаешь?» Громкое доходит до диалога и без имени, каждое - отдельно."""
    room = Room()
    room.say(NEWS, -8.0, -1.0, quieter_db=15.0)
    room.hears(room.calls.by_board, *STEADY)
    room.say("поехали на море", 0.0, 2.0)
    assert not room.board(-1.4, 3.9)
    room.say("и о погоде на завтра", 4.0, 6.0, quieter_db=15.0)
    (words, mark), = room.sent
    assert words == "поехали на море" and mark == {"id": mark["id"], "phrase": mark["id"], "index": 0, "final": True}


def test_what_the_ear_does_not_hear_is_the_boards():
    """Пока говорит сам робот, ухо молчит, а плата вычитает его голос: «Робот, стой» - от неё."""
    room = Room()
    room.hears(room.calls.by_board, (0.0, 0.1))
    assert room.board(-1.5, 1.0)


def test_a_fallen_ear_does_not_make_the_robot_deaf():
    """Узел уха упал на полуслове, и «замолчали» не придёт: с этого мига слушаем одну плату."""
    room = Room()
    room.calls.by_ear.on(True)
    room.hears(room.calls.by_board, (1.0, 1.1))
    assert not room.board(-0.5, 4.1)
    room.hears(room.calls.by_board, (6.0, 6.1))
    assert room.board(4.5, 9.1)


def test_just_risen_the_node_takes_what_the_board_gives():
    assert Room().board(0.0, 4.0)


@pytest.mark.parametrize("own, enabled", [(None, True), (MagicMock(), False)])
def test_without_its_own_recognition_or_switched_off_it_is_as_before(monkeypatch, own, enabled):
    monkeypatch.setitem(sys.modules, "audio_common_msgs.msg", MagicMock())
    node = SimpleNamespace(_own_stt=own, declare_parameter=MagicMock(), speech_audio_callback=MagicMock(), create_subscription=MagicMock())
    node.get_parameter = lambda name: SimpleNamespace(value=enabled)
    far_calls.watch(node, MagicMock(), MagicMock(), MagicMock(), 10)
    node.create_subscription.assert_not_called()
    message = SimpleNamespace(data=b"12")
    far_calls.on_speech_audio(node, message)
    node.speech_audio_callback.assert_called_once_with(message)


@pytest.fixture
def node(monkeypatch):
    """Узел с ухом: что и в каком порядке он получил и отправил - ``node.order``."""
    monkeypatch.setitem(sys.modules, "audio_common_msgs.msg", MagicMock())
    order = MagicMock()
    node = MagicMock(_own_stt=Own(spelled("робот привет", 0.1, 0.9)), wake_words=NAMES, order=order, topics={})
    node.get_parameter.return_value.value = True
    node._echo.quiet_s.return_value, node._echo.reply_open.return_value = 1000.0, False
    node._echo.on_far, node._speech_chunks.on_mark = order.on_far, order.on_mark
    node.create_publisher.side_effect = lambda kind, topic, qos: SimpleNamespace(
        publish=lambda message: getattr(order, topic.rsplit("/", 1)[1])(message.data)
    )
    node.create_subscription.side_effect = lambda kind, topic, callback, qos: node.topics.update({topic: callback})
    far_calls.watch(node, *[lambda data: SimpleNamespace(data=data)] * 2, MagicMock(), 10)
    return node


def test_the_node_gives_the_piece_to_everyone_who_hears_phrases(node):
    """Сначала метка и эхо-окно, потом звук: опоздай они, и кусок ушёл бы в диалог сам по себе. Конец речи - темой, за звуком."""
    stamp = SimpleNamespace(sec=100, nanosec=500_000_000)
    for pcm in (voice(1.0, quieter_db=20.0), b""):
        node.topics[far_speech.TOPIC](SimpleNamespace(header=SimpleNamespace(stamp=stamp), audio=SimpleNamespace(data=pcm)))
    assert [call[0] for call in node.order.mock_calls] == ["on_mark", "on_far", "speech_audio", "speech_chunk"]
    assert node.order.on_far.call_args.args == (100.5, 101.5)
    given = node.order.speech_audio.call_args.args[0]
    assert json.loads(node.order.on_mark.call_args.args[0])["id"] == compute_utterance_id(bytes(given))
    loud = np.frombuffer(bytes(given), "<i2") / 32768.0
    assert np.sqrt(np.square(loud).mean()) == pytest.approx(0.05, rel=0.02), "тихая фраза уходит громкой"
    far_calls.on_speech_audio(node, SimpleNamespace(data=given))
    node.speech_audio_callback.assert_called_once()  # свой кусок узел берёт всегда


def test_a_scrap_leaves_no_trace(node):
    """Обрывок не берём - и всплески платы, которые были от него, следующей фразе не достанутся."""
    for topic in (far_speech.SPEAKING_TOPIC, "/audio/vad"):
        node.topics[topic](SimpleNamespace(data=True))
    node._far_calls.by_board._spans[0][0] -= 0.1
    far_calls.on_speech_audio(node, SimpleNamespace(data=b"0" * 4 * 32000))
    node.speech_audio_callback.assert_not_called()
    node._echo.heard.assert_called_once()
