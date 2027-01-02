"""Своё распознавание (``core/own_stt.py``): фразу считает раз, облаку не мешает, замолчало оно - текст готов."""

from __future__ import annotations

import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from rob_box_voice.core import echo_window, own_stt  # noqa: E402
from rob_box_voice.core.interrupt_request import InterruptOffer  # noqa: E402
from rob_box_voice.core.own_stt import NAME, OwnStt, adapter, beside, start  # noqa: E402

CLOCK, WEATHER = b"\x05\x00" * 16000, b"\x07\x00" * 8000


class Model:
    """Вместо GigaAM: слова по длине звука; ``gate`` держит счёт, пока тест не отпустит."""

    def __init__(self, words=None):
        self.words = words or {16000: "робот который час", 8000: "какая погода"}
        self.counted, self.gate = [], threading.Event()
        self.gate.set()

    def create_stream(self):
        stream = SimpleNamespace(result=SimpleNamespace(text="", tokens=[], timestamps=[]))
        stream.accept_waveform = lambda rate, wave: setattr(stream, "wave", (rate, wave))
        return stream

    def decode_stream(self, stream):
        self.gate.wait(5)
        rate, wave = stream.wave
        self.counted.append((rate, len(wave), float(np.abs(wave).max())))
        stream.result.text = self.words[len(wave)] + " "
        stream.result.tokens = list(self.words[len(wave)])
        stream.result.timestamps = [number / 10 for number in range(len(self.words[len(wave)]))]


@pytest.fixture
def heard():
    made = []

    def make(model=None, open_model=None):
        own = OwnStt(MagicMock(), open_model or (lambda: model))
        made.append(own)
        return own

    yield make
    for own in made:
        own._pool.shutdown(wait=True)


def said(own):
    own._pool.submit(lambda: None).result(5)  # дождались не только декодера, но и его сравнения
    return [call.args[0] for call in own._log.info.call_args_list if "[own-pair]" in call.args[0]]


def node(own=None, on=True):
    robot = MagicMock(spec=["declare_parameter", "get_parameter", "get_logger"])
    robot.get_parameter.return_value = SimpleNamespace(value=on)
    robot._own_stt = own
    robot.wake_words = ["робот", "робокс"]
    return robot


def test_every_letter_has_its_time(heard):
    """По ним ``core/far_words.py`` узнаёт, чьё слово."""
    spelled = heard(Model({16000: "ой да"})).hear(CLOCK).result(5)
    assert spelled.text == "ой да" and spelled.ms >= 0
    assert spelled.letters == (("о", 0.0), ("й", 0.1), (" ", 0.2), ("д", 0.3), ("а", 0.4))


def test_a_phrase_is_counted_once_for_the_journal_and_for_the_chain(heard):
    model = Model()
    own = heard(model)
    beside(node(own), CLOCK)
    assert own.text(CLOCK) == own.text(CLOCK) == "робот который час"
    assert model.counted == [(16000, 16000, pytest.approx(5 / 32768))]


@pytest.mark.parametrize("own_first", [True, False])
def test_only_counts_reach_the_journal_and_the_cloud_does_not_wait(heard, own_first):
    model = Model()
    own = heard(model)
    robot = node(own)
    if not own_first:
        model.gate.clear()
    beside(robot, CLOCK)
    if own_first:
        assert own.text(CLOCK) == "робот который час"
    answer = SimpleNamespace(provider="yandex", reason="ok", text="Робот, который пас?")
    own_stt.compare(robot, True, own_stt.compute_utterance_id(CLOCK), [answer])
    if not own_first:
        assert not model.counted
        model.gate.set()
    [line] = said(own)
    assert line.startswith("👂 [own-pair] cloud_call=1 own_call=1 cloud_words=3 own_words=3 edits=1 ms=")
    assert line.split("ms=")[1].isdigit() and len(model.counted) == 1
    assert all(word not in str(own._log.mock_calls) for word in ("который", "пас", "час"))


@pytest.mark.parametrize("reason,cloud,counts", [
    ("empty", None, "cloud_words=0 own_words=3 edits=3"),
    ("low_confidence", "да", "cloud_words=1 own_words=3 edits=3"),
    ("ok", "роботики который час", "cloud_words=3 own_words=3 edits=1"),
])
def test_empty_and_short_answers_count_but_name_prefix_is_not_a_call(heard, reason, cloud, counts):
    own = heard(Model())
    robot = node(own)
    beside(robot, CLOCK)
    answer = SimpleNamespace(provider="yandex", reason=reason, text=cloud)
    own_stt.compare(robot, True, own_stt.compute_utterance_id(CLOCK), [answer])
    [line] = said(own)
    assert f"cloud_call=0 own_call=1 {counts}" in line


def test_no_fake_agreement_from_fallback_helmet_or_second_language_and_no_second_decode(heard):
    model = Model()
    own = heard(model)
    robot = node(own)
    beside(robot, CLOCK)
    key = own_stt.compute_utterance_id(CLOCK)
    good = SimpleNamespace(provider="yandex", reason="ok", text="робот")
    bad = SimpleNamespace(provider="yandex", reason="timeout", text=None)
    local = SimpleNamespace(provider=NAME, reason="ok", text="робот")
    for attempts in ([], [bad], [local], [bad, local], [good, good]):
        own_stt.compare(robot, True, key, attempts)
    own_stt.compare(robot, False, key, [good])
    own_stt.compare(robot, True, "not-started", [good])
    assert not said(own) and len(model.counted) == 1
    assert "который" not in str(own._log.mock_calls)


@pytest.mark.parametrize("left,right,apart", [
    ("робот стоп", "робот стоп", 0), ("робот включи свет", "робот свет", 1), ("", "робот", 1), ("а б в", "г д е", 3),
])
def test_distance_counts_words_to_fix(left, right, apart):
    assert own_stt.distance(left.split(), right.split()) == apart


def test_beside_the_cloud_nobody_waits_and_a_long_queue_is_skipped(heard):
    model = Model({16000: "а", 8000: "б", 4000: "в", 2000: "г"})
    model.gate.clear()
    own = heard(model)
    for phrase in (CLOCK, WEATHER, b"\x01\x00" * 4000):
        beside(node(own), phrase)
    waiting = own.hear(b"\x01\x00" * 2000)  # облако замолчало: эту фразу ждут, места в очереди хватит всегда
    model.gate.set()
    assert waiting.result(5)[0] == "г"
    assert [size for _rate, size, _peak in model.counted] == [16000, 8000, 2000]


def test_old_phrases_are_forgotten(heard):
    own = heard(Model({size: str(size) for size in range(1, 20)}))
    for size in range(1, 10):
        own.text(b"\x01\x00" * size)
    assert len(own._heard) == own_stt.KEEP


def test_empty_sound_is_no_words_and_not_a_crash(heard):
    model = Model()
    assert heard(model).text(b"") == "" and not model.counted


def test_a_broken_phrase_is_told_in_the_journal_and_the_next_one_is_heard(heard):
    own = heard(Model({8000: "какая погода"}))
    beside(node(own), CLOCK)
    assert own.text(WEATHER) == "какая погода"
    assert "не разобрал фразу: KeyError" in own._log.warning.call_args.args[0]


def test_no_model_is_a_warning_and_the_cloud_hears_alone(heard):
    own = heard(open_model=MagicMock(side_effect=FileNotFoundError("нет файла model.int8.onnx")))
    robot = node(own)
    assert not said(own) and not own.ready and own.broken
    assert own_stt.active_chain(robot, ["yandex", NAME, "vosk"]) == ["yandex", "vosk"]
    assert adapter(robot, MagicMock()) is None
    beside(robot, CLOCK)
    assert not own._heard and "FileNotFoundError" in own._log.warning.call_args.args[0]
    assert "model.int8.onnx" not in str(own._log.mock_calls)


def test_missing_files_are_named_before_the_package_is_asked(tmp_path):
    with pytest.raises(FileNotFoundError, match="model.int8.onnx"):
        own_stt._open(tmp_path)
    (tmp_path / own_stt.WEIGHTS).write_bytes(b"")
    with pytest.raises(FileNotFoundError, match="tokens.txt"):
        own_stt._open(tmp_path)


def test_the_chain_does_not_wait_for_the_model_outside_the_hang_guard(heard):
    own = heard(Model())
    make = MagicMock()
    assert adapter(node(own), make) is make.return_value
    make.assert_called_once_with(NAME, own.text)


def test_it_is_off_until_the_config_says_so_and_nodes_without_it_live():
    robot = node(on=False)
    assert start(robot) is None
    robot.declare_parameter.assert_called_once_with("own_stt", False)
    bare = SimpleNamespace()
    beside(bare, CLOCK)
    assert adapter(bare, MagicMock()) is None


def test_the_node_does_not_wait_for_the_model(monkeypatch):
    gate = threading.Event()
    monkeypatch.setattr(OwnStt.__init__, "__defaults__", (lambda: gate.wait(5) and Model(),))
    own = start(node())
    try:
        assert not own.broken and not own._model.done()
        assert own_stt.active_chain(node(own), [NAME, "vosk"]) == ["vosk"]
    finally:
        gate.set()
        own._pool.shutdown(wait=True)


# --- имя знакомого от своего распознавания (core/own_names.py) ---

#: Как в ролике владельца 28.12.2026: облако - «лейтенанта» на месте фамилии, GigaAM - фамилия (здесь выдуманная).
CLIP_OWN = "робот когда увидишь лотмана передай привет"
CLIP_CLOUD = "робот когда увидишь лейтенанта передай привет"
PEOPLE = '{"version": 1, "stamp": 0, "people": [{"name": "Лотман", "aliases": []}, {"name": "Дениска"}]}'


def _named(own, robot, text):
    answer = SimpleNamespace(provider="yandex", reason="ok", text=text)
    return own_stt.named(robot, True, own_stt.compute_utterance_id(CLOCK), [answer], text)


def _name_lines(robot):
    return [call.args[0] for call in robot.get_logger().info.call_args_list if "[own-name]" in call.args[0]]


def test_a_known_name_comes_from_the_own_recognizer_and_only_counts_reach_the_journal(heard):
    own = heard(Model({16000: CLIP_OWN}))
    own.people.feed(PEOPLE)
    robot = node(own)
    beside(robot, CLOCK)
    assert _named(own, robot, CLIP_CLOUD) == "робот когда увидишь Лотмана передай привет"
    [line] = _name_lines(robot)
    assert line.startswith("👂 [own-name] имён от своего распознавания: 1, ждал ") and line.endswith(" мс")
    assert all(word not in str(robot.get_logger().mock_calls) for word in ("лотман", "Лотман", "лейтенант"))


def test_the_own_recognizer_is_awaited_no_longer_than_the_limit(heard, monkeypatch):
    monkeypatch.setattr(own_stt, "NAME_WAIT_S", 0.05)
    model = Model({16000: CLIP_OWN})
    model.gate.clear()
    own = heard(model)
    own.people.feed(PEOPLE)
    robot = node(own)
    beside(robot, CLOCK)
    try:
        assert _named(own, robot, CLIP_CLOUD) == CLIP_CLOUD
        [line] = _name_lines(robot)
        assert line.startswith("👂 [own-name] слово похоже на имя знакомого, своё не успело: ждал ")
    finally:
        model.gate.set()


@pytest.mark.parametrize("cloud,people,provider,microphone", [
    ("робот сколько будет семью восемь", PEOPLE, "yandex", True),  # не о людях
    (CLIP_CLOUD, None, "yandex", True),                            # галерея лиц молчит - знакомых не знаем
    (CLIP_CLOUD, PEOPLE, "minimax", True),                         # ответ запасного провайдера
    (CLIP_CLOUD, PEOPLE, "yandex", False),                         # не микрофон
])
def test_others_phrases_are_not_awaited_and_stay_as_they_were(heard, cloud, people, provider, microphone):
    model = Model({16000: CLIP_OWN})
    model.gate.clear()  # разбор держим: ждать его тут некому
    own = heard(model)
    if people:
        own.people.feed(people)
    robot = node(own)
    beside(robot, CLOCK)
    answer = SimpleNamespace(provider=provider, reason="ok", text=cloud)
    try:
        assert own_stt.named(robot, microphone, own_stt.compute_utterance_id(CLOCK), [answer], cloud) == cloud
        assert not _name_lines(robot)
    finally:
        model.gate.set()


def test_the_names_of_known_people_come_from_the_face_gallery_topic(monkeypatch):
    monkeypatch.setattr(own_stt.registry_feeds, "latched_qos", lambda: "latched")
    monkeypatch.setattr(OwnStt.__init__, "__defaults__", (lambda: Model(),))
    robot = MagicMock(spec=["declare_parameter", "get_parameter", "get_logger", "create_subscription"])
    robot.get_parameter.return_value = SimpleNamespace(value=True)
    own = start(robot, "String")
    try:
        string_type, topic, feed, qos = robot.create_subscription.call_args.args
        assert (string_type, topic, qos) == ("String", "/perception/people/names", "latched")
        feed(SimpleNamespace(data=PEOPLE))
        assert own.people.names() == ("Лотман", "Дениска")
    finally:
        own._pool.shutdown(wait=True)


# --- ясный стоп - без облака ---


def _on_the_way(own, admission=None, phrase=CLOCK):
    """Узел, в котором фраза уже началась: её ключ, решение эхо-окна и запросы диалогу (``sent``)."""
    sent, robot = [], node(own)
    robot._active_utterance_id, robot._admission = own_stt.compute_utterance_id(phrase), admission or echo_window.OPEN
    robot._interrupts = InterruptOffer(
        sent.append, lambda: SimpleNamespace(stamp=SimpleNamespace()), lambda: robot.wake_words, lambda: None)
    return robot, sent


def _heard_out(own):
    own._pool.submit(lambda: None).result(5)


def test_a_clear_stop_does_not_wait_for_the_cloud_and_its_words_stay_out_of_the_journal(heard):
    own = heard(Model({16000: "робот стой"}))
    robot, sent = _on_the_way(own)
    beside(robot, CLOCK)
    _heard_out(own)
    assert [(one.text_partial, one.utterance_id) for one in sent] == [("робот стой", robot._active_utterance_id)]
    [line] = [call.args[0] for call in robot.get_logger().info.call_args_list]
    assert line.startswith("⚡ [own-stop] ") and "стой" not in line
    assert robot._interrupts.offer("Робот, стой.", robot._active_utterance_id)  # слова облака идут своим чередом


@pytest.mark.parametrize("words", ["робот который час", "стой", "робот спой песню про стоп", ""])
def test_only_a_clear_stop_with_the_name_goes_ahead_of_the_cloud(heard, words):
    own = heard(Model({16000: words}))
    robot, sent = _on_the_way(own)
    beside(robot, CLOCK)
    _heard_out(own)
    assert not sent


def test_a_stop_that_came_too_late_is_not_repeated(heard):
    """Облако успело раньше - или после «стой» уже сказали «поезжай на кухню»: второй стоп оборвал бы новую поездку."""
    model = Model({16000: "робот стой"})
    model.gate.clear()
    own = heard(model)
    robot, sent = _on_the_way(own)
    beside(robot, CLOCK)
    assert robot._interrupts.offer("Робот, стой.", robot._active_utterance_id)
    model.gate.set()
    _heard_out(own)
    assert len(sent) == 1
    model.gate.clear()
    own = heard(model)
    robot, sent = _on_the_way(own)
    beside(robot, CLOCK)
    robot._active_utterance_id = own_stt.compute_utterance_id(WEATHER)
    model.gate.set()
    _heard_out(own)
    assert not sent


def test_the_echo_window_decides_about_the_own_words_too(heard):
    dropped = SimpleNamespace(keeps=lambda text, wake_words: False)
    own = heard(Model({16000: "робот стой"}))
    robot, sent = _on_the_way(own, dropped)
    beside(robot, CLOCK)
    _heard_out(own)
    assert not sent


def test_a_phrase_that_was_not_made_out_stops_nothing(heard):
    own = heard(Model({}))
    robot, sent = _on_the_way(own)
    beside(robot, CLOCK)
    _heard_out(own)
    assert not sent and not robot.get_logger().info.called


# --- имя робота, которое потеряло облако ---


def _called(own, robot, cloud, provider="yandex", microphone=True):
    answer = SimpleNamespace(provider=provider, reason="ok", text=cloud)
    return own_stt.called(robot, microphone, own_stt.compute_utterance_id(CLOCK), [answer], cloud)


def _call_lines(robot):
    return [call.args[0] for call in robot.get_logger().info.call_args_list if "[own-call]" in call.args[0]]


@pytest.mark.parametrize("cloud, own_words", [  # так облако ослышалось на роботе 29.12.2026 и 1.01.2027
    ("рогат все хватит замолчи", "робот все хватит замолчи"),
    ("рыба тихо у нас сейчас", "робот тихо у нас сейчас"),
    ("ребутся глуши", "робот заглуши"),
    ("а вот сколько будет семью восемь", "робот сколько будет семью восемь"),
])
def test_the_robot_is_called_even_when_the_cloud_lost_its_name(heard, cloud, own_words):
    own = heard(Model({16000: own_words}))
    robot = node(own)
    beside(robot, CLOCK)
    assert _called(own, robot, cloud) == own_words
    [line] = _call_lines(robot)
    assert "робота зовут" in line and own_words not in str(robot.get_logger().mock_calls)


def test_talk_beside_the_robot_stays_as_the_cloud_heard_it(heard):
    """Имени не слышит никто - слова облака: своё распознавание его не поправляет."""
    own = heard(Model({16000: "и вот этот станок работает"}))
    robot = node(own)
    beside(robot, CLOCK)
    assert _called(own, robot, "и вот это станок работает") == "и вот это станок работает" and not _call_lines(robot)


@pytest.mark.parametrize("cloud, provider, microphone", [
    ("робот который час", "yandex", True),   # позвали - ответ не медлит
    ("рогат который час", "minimax", True),  # ответ запасного провайдера
    ("рогат который час", "yandex", False),  # не микрофон
    ("", "yandex", True),                    # облако не услышало слов вовсе: ADR-0124 §2.5
])
def test_nothing_else_waits_for_the_own_recognizer(heard, cloud, provider, microphone):
    model = Model()
    model.gate.clear()
    own = heard(model)
    robot = node(own)
    beside(robot, CLOCK)
    try:
        assert _called(own, robot, cloud, provider, microphone) == cloud and not _call_lines(robot)
    finally:
        model.gate.set()


def test_a_lost_name_is_awaited_no_longer_than_the_limit(heard, monkeypatch):
    monkeypatch.setattr(own_stt, "CALL_WAIT_S", 0.05)
    model = Model()
    model.gate.clear()
    own = heard(model)
    robot = node(own)
    beside(robot, CLOCK)
    try:
        assert _called(own, robot, "рогат который час") == "рогат который час"
    finally:
        model.gate.set()
    assert _called(SimpleNamespace(), SimpleNamespace(), "рогат который час") == "рогат который час"  # без модели


def test_it_gives_way_to_the_voice_before_the_model_is_loaded(heard, monkeypatch):
    """Потоки onnxruntime наследуют nice от того, кто создал модель: уступить - раньше, чем её загрузить."""
    done = []
    monkeypatch.setattr(own_stt.os, "PRIO_PROCESS", 0, raising=False)
    monkeypatch.setattr(own_stt.os, "setpriority", lambda *args: done.append(args), raising=False)
    own = heard(open_model=lambda: done.append(threading.get_native_id()) or Model())
    own._model.result(5)
    (_which, thread, nice), loaded_in = done
    assert thread == loaded_in != threading.get_native_id() and nice == own_stt.NICE > 0
