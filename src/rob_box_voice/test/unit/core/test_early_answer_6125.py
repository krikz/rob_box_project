"""Ранний ответ (#6125, шаг 4): понятная просьба уходит в диалог на паузе в секунду, а не через три.

Раньше любая фраза ждала ``speech_continuation`` = 3 с тишины: половина задержки ответа (25–26.12.2026 — 6,4–6,9 с от
конца фразы до первого звука). Здесь все три стороны: микрофон режет кусок на паузе (``core/speech_split.py``), узел
распознавания решает по словам (``core/phrase_end.py``, ``core/speech_chunks.py``), диалог разбирается с тем, кто
договорил позже (``core/early_answer.py``).
"""

from __future__ import annotations

import array
import json
from types import SimpleNamespace
from typing import List

import pytest

from rob_box_voice.core import early_answer, speech_chunks as sc, speech_split as ss
from rob_box_voice.core.phrase_end import call_in, for_dialog, is_finished, is_reply

WAKE = ["робот", "робокс", "роббокс"]
SR = 16000


# --- просьба сказана целиком ---------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "text",
    [
        "робот выключи музыку",
        "выключи музыку робокс",
        "робокс стоп",
        "робокс который сейчас час",
        "робот включи рок",
        "робот поставь следующую",
        "робот сколько будет дважды два",
        "робот расскажи анекдот про программистов",
        "робот запомни что я люблю зелёный чай без сахара",
        "ну ладно робот выключи музыку",
        "ну вот мы сидели и решили спросить робокс робокс сколько сейчас времени",
        "плюс подписки провоцируют людей и меня робот выключи музыку",
        "робот сколько будет семнадцать на три",
        "робот раздели двадцать на три",
    ],
)
def test_a_whole_request_is_finished(text):
    assert is_finished(text, WAKE)


@pytest.mark.parametrize(
    "text",
    [
        "робот",
        "робот слушай",
        "робот привет",
        "робот включи",
        "робот давай",
        "робот расскажи анекдот про",
        "робот поставь музыку и",
        "робот включи какую-нибудь",
        "робот включи весёлую",
        "робот поставь таймер на пять",
        "робот скажи пожалуйста сколько",
        "включи музыку",
        "они долго шли домой и тогда робот впервые испытал одиночество а потом все молчали и смотрели в окно",
        "и тогда робот впервые испытал одиночество",
        "планируйте обновление робот игры живут очень долго",
        "робот сколько будет семнадцать на",
    ],
)
def test_a_call_a_torn_request_and_talk_beside_the_robot_wait(text):
    assert not is_finished(text, WAKE)


#: Рядом говорили другие, и микрофон склеил их слова с просьбой.
GLUED = {
    "плюс подписки провоцируют людей и меня робот выключи музыку": "робот выключи музыку",
    "в школе уже давно стоит какая то тишина робот который сейчас час": "робот который сейчас час",
    "тробот который час": "робот который час",
    "робон сфотографируй меня": "робот сфотографируй меня",
}
ABOUT = [
    "по моему опыту хорошие игры пробивают этот барьер и робот сделает игру доступной по всему миру",
    "третье планируйте обновление робот игры живут очень долго",
    "новый робот компании уже в продаже",
    "наш робот который умеет танцевать вчера застрял",
    "твой робот опять играет музыку",
    "вчера рома включи свет",
    "ночью поезд рокот моря",
]


@pytest.mark.parametrize("text, call", GLUED.items())
def test_a_call_inside_someones_talk_is_found_by_the_request_after_it(text, call):
    assert call_in(text, WAKE) == call and is_finished(text, WAKE)


@pytest.mark.parametrize("text", ABOUT)
def test_talk_about_the_robot_is_not_a_call(text):
    assert call_in(text, WAKE) == "" and for_dialog(text, WAKE) == text


def test_the_dialog_gets_a_long_talk_from_the_name_and_a_short_one_as_it_is():
    """В длинной речи ход имени посреди неё не верит; в короткой узнаёт его сам, и слова перед ним - может быть, часть просьбы."""
    long = "когда у тебя из одного места доступны разные модели и всё это уже настроено робот который сейчас час"
    assert for_dialog(long, WAKE) == "робот который сейчас час"
    assert for_dialog("музыку робот выключи", WAKE) == "музыку робот выключи"


# --- «да» и «нет» на вопрос робота ---------------------------------------------------------------------------------

POWER = "Выключиться совсем? Потом меня включит только кнопка питания. Скажи «да» — выключусь."


@pytest.mark.parametrize("text", ["да", "нет", "нет не надо", "да давай", "робот да", "давай поехали", "конечно"])
def test_yes_and_no_to_the_robots_question_need_no_name(text):
    assert is_reply(text, POWER, WAKE)
    assert not is_reply(text, "Хорошо, остаюсь.", WAKE), "робот ни о чём не спрашивал"


@pytest.mark.parametrize("text", ["", "робот", "да но", "нет поезжай в холл", "это надо", "а что будет потом"])
def test_other_words_after_the_question_wait_for_the_end(text):
    assert not is_reply(text, POWER, WAKE)


# --- микрофон: кусок на паузе ---------------------------------------------------------------------------------------


def _pcm(seconds: float, level: int) -> bytes:
    return array.array("h", (level * (1 if i % 2 else -1) for i in range(int(SR * seconds)))).tobytes()


class _Pub:
    def __init__(self) -> None:
        self.sent: List = []

    def publish(self, msg) -> None:
        self.sent.append(msg)


class _Msg:
    def __init__(self) -> None:
        self.data = None


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)

    warning = info


def _mic(early_s: float = 1.0) -> SimpleNamespace:
    node = SimpleNamespace(
        speech_audio_buffer=b"", speech_prefetch_buffer=b"", sample_rate=SR, speech_max_duration=15.0,
        speech_min_duration=0.3, speech_continuation=3.0, early_answer_s=early_s, is_speeching=True, prev_vad=False,
        speech_audio_pub=_Pub(), log=_Log(), accepted=0, empty=[],
    )
    node.get_logger = lambda: node.log
    node._note_speech_accepted = lambda: setattr(node, "accepted", node.accepted + 1)
    node._note_empty_speech = node.empty.append
    ss.attach(node, _Pub(), _Msg, _Msg)
    return node


def _hear(node, *parts) -> None:
    for seconds, level in parts:
        ss.append_speech(node, _pcm(seconds, level))


def _marks(node) -> List[dict]:
    return [json.loads(msg.data) for msg in node._chunk_marks_pub.sent]


def _sent(node) -> List[bytes]:
    return [bytes(msg.data) for msg in node.speech_audio_pub.sent]


def test_speech_goes_to_recognition_on_a_second_of_silence_and_the_end_adds_no_sound():
    node = _mic()
    _hear(node, (1.5, 40), (1.4, 3000), (0.9, 40))
    assert ss.emit_pause_chunk(node, 0.9) is None, "рано"
    _hear(node, (0.1, 40))
    chunk = ss.emit_pause_chunk(node, 1.0)
    assert chunk is not None and _sent(node) == [chunk]
    assert ss.emit_pause_chunk(node, 1.1) is None, "на одну паузу - один кусок"
    _hear(node, (2.0, 40))
    ss.finish_phrase(node, 3.0)
    marks = _marks(node)
    assert [(m["index"], m["final"], m.get("pause", False)) for m in marks] == [(0, False, True), (1, True, False)]
    assert marks[1]["id"] == "" and marks[1]["phrase"] == marks[0]["phrase"] == marks[0]["id"]
    assert _sent(node) == [chunk], "тишину второй раз не распознаём"
    assert node.accepted == 1 and node.empty == [], "речь была: счётчик пустых фраз (#2701) не растёт"
    assert not node.is_speeching


def test_words_after_the_pause_are_the_next_chunk_of_the_same_speech():
    node = _mic()
    _hear(node, (1.4, 3000), (1.0, 40))
    first = ss.emit_pause_chunk(node, 1.0)
    _hear(node, (0.3, 40))
    ss.emit_running_chunk(node)  # голос вернулся: audio_node зовёт на каждом положительном VAD
    _hear(node, (0.8, 3000), (1.0, 40))
    second = ss.emit_pause_chunk(node, 1.0)
    assert first is not None and second is not None
    assert len(second) / (SR * 2) < 2.4, "во втором куске нет слов первого"
    ss.finish_phrase(node, 3.0)
    marks = _marks(node)
    assert [m["index"] for m in marks] == [0, 1, 2] and {m["phrase"] for m in marks} == {marks[0]["id"]}


@pytest.mark.parametrize("before", [1.5, 0.1])
def test_a_short_answer_does_not_wait_for_the_whole_pause(before):
    """«Да», «нет», «стой» звучат четверть секунды: по мере фразы (полсекунды голоса) паузы рядом с ними не было, и
    ответ на вопрос робота уходил в распознавание через три секунды (робот, 28.12.2026)."""
    node = _mic()
    _hear(node, (before, 40), (0.25, 3000), (1.0, 40))
    chunk = ss.emit_pause_chunk(node, 1.0)
    assert chunk is not None and _sent(node) == [chunk]
    _hear(node, (2.0, 40))
    ss.finish_phrase(node, 3.0)
    assert _sent(node) == [chunk] and [m["final"] for m in _marks(node)] == [False, True]


def test_a_knock_and_a_word_inside_someones_talk_cost_no_extra_recognition():
    knock = _mic()
    _hear(knock, (1.5, 40), (0.1, 9000), (1.0, 40))
    assert ss.emit_pause_chunk(knock, 1.0) is None, "стук короче слова"
    talk = _mic()
    _hear(talk, (1.4, 3000), (1.0, 40))
    assert ss.emit_pause_chunk(talk, 1.0) is not None
    ss.emit_running_chunk(talk)
    _hear(talk, (0.8, 40), (0.25, 3000), (1.0, 40))
    assert ss.emit_pause_chunk(talk, 1.0) is None, "короткое слово посреди рассказа ждёт его продолжения"


def test_a_flickering_vad_or_the_robot_talking_does_not_cut_a_word():
    loud = _mic()
    _hear(loud, (1.4, 3000), (1.0, 2000))
    assert ss.emit_pause_chunk(loud, 1.0) is None, "VAD молчит, а звук не стих"
    ss.finish_phrase(loud, 3.0)
    assert len(_sent(loud)) == 1 and _marks(loud) == [], "обычная фраза - как раньше"
    talking = _mic()
    _hear(talking, (1.4, 3000), (0.5, 40))
    ss.note_playback_start(talking)
    _hear(talking, (0.5, 40))
    assert ss.emit_pause_chunk(talking, 1.0) is None


def test_quiet_words_the_vad_missed_after_the_chunk_are_still_recognised():
    node = _mic()
    _hear(node, (1.4, 3000), (1.0, 40))
    assert ss.emit_pause_chunk(node, 1.0) is not None
    _hear(node, (2.0, 2000))
    ss.finish_phrase(node, 3.0)
    assert len(_sent(node)) == 2 and _marks(node)[-1]["final"] and _marks(node)[-1]["id"]


def test_a_long_talk_is_not_cut_on_every_pause():
    """Каждый кусок — платный запрос распознавания: чей-то рассказ режется на паузах не больше четырёх раз."""
    node, sent = _mic(), 0
    for _ in range(ss.PAUSE_CHUNKS_MAX + 3):
        _hear(node, (1.4, 3000), (1.0, 40))
        sent += ss.emit_pause_chunk(node, 1.0) is not None
        ss.emit_running_chunk(node)
    assert sent == ss.PAUSE_CHUNKS_MAX


def test_zero_switches_it_off():
    node = _mic(early_s=0.0)
    _hear(node, (1.4, 3000), (2.0, 40))
    assert ss.emit_pause_chunk(node, 2.0) is None
    ss.finish_phrase(node, 3.0)
    assert len(_sent(node)) == 1 and _marks(node) == []


# --- распознавание: отвечать сейчас или ждать -----------------------------------------------------------------------


class _Stt:
    def __init__(self) -> None:
        self.wake_words, self.log = WAKE, _Log()
        self.now, self.deg = 100.0, 40.0
        self._speech_chunks = sc.SpeechChunks(clock=lambda: self.now)
        self._phrase_window = (0.0, 0.0)
        self._doa = SimpleNamespace(during=lambda start, end: SimpleNamespace(usable_deg=self.deg))
        self._active_utterance_id, self._admission = "", None
        self.published: List[tuple] = []
        self.rejected: List[str] = []

    def get_logger(self) -> _Log:
        return self.log

    def publish_result(self, text, utterance_id="", duration_s=0.0, provider="") -> None:
        self.published.append((text, utterance_id, provider))

    def _handle_rejected_text(self, text, source, duration, admission) -> None:
        self.rejected.append(text)

    def chunk(self, chunk_id: str, index: int, text: str, *, pause: bool = True, final: bool = False) -> None:
        sc._on_mark(self, ss.mark_payload(chunk_id, "c0", index, final, pause))
        self._active_utterance_id = chunk_id
        if text:
            sc.publish(self, text, chunk_id, 2.0, "yandex")
        else:
            sc.rejected(self, "", "respeaker", 2.0, None)

    def end(self, index: int) -> None:
        sc._on_mark(self, ss.mark_payload("", "c0", index, True))


def test_a_whole_request_is_answered_on_the_pause_and_only_once():
    node = _Stt()
    node.chunk("c0", 0, "робокс выключи музыку")
    assert node.published == [("робокс выключи музыку", "c0", "yandex")]
    node.end(1)
    assert len(node.published) == 1 and node.rejected == []
    assert node._speech_chunks.pending() == 0


def test_a_call_waits_for_the_words_after_it():
    node = _Stt()
    node.chunk("c0", 0, "робокс")
    assert node.published == []
    assert any("просьбы пока нет" in line for line in node.log.lines)
    node.chunk("c1", 1, "включи рок")
    assert node.published == [("робокс включи рок", "c1", "yandex")]
    node.end(2)
    assert len(node.published) == 1


def _asked(node: "_Stt", *lines: str) -> "_Stt":
    node._echo = SimpleNamespace(journal=SimpleNamespace(sounded=lambda s: [SimpleNamespace(text=t) for t in lines]))
    return node


def test_the_answer_to_the_robots_question_goes_on_the_pause():
    """28.12.2026: «нет, не надо» на «Выключиться совсем?» ждало конца речи ещё 1,6 с."""
    node = _asked(_Stt(), "Выключаю музыку.", POWER)
    node.chunk("c0", 0, "нет не надо")
    assert node.published == [("нет не надо", "c0", "yandex")]
    node.end(1)
    assert len(node.published) == 1


def test_yes_in_someone_elses_talk_is_not_the_answer():
    node = _asked(_Stt(), POWER)
    node.chunk("c0", 0, "мы вчера ездили на дачу")
    node.chunk("c1", 1, "да")
    assert node.published == []
    node.end(2)
    assert [row[0] for row in node.published] == ["мы вчера ездили на дачу да"]
    silent = _asked(_Stt())
    silent.chunk("c0", 0, "да")
    assert silent.published == [], "робот молчал: ждём конца речи, как раньше"


def test_talk_beside_the_robot_comes_whole_at_the_end_with_its_voice():
    node = _Stt()
    node.chunk("c0", 0, "а завтра поедем на дачу")
    assert node.published == []
    node.end(1)
    assert node.published == [("а завтра поедем на дачу", "c0", "yandex")], "id куска - голос говорившего"


def test_words_added_after_the_answer_come_as_the_whole_speech():
    node = _Stt()
    node.chunk("c0", 0, "робокс включи музыку")
    node.now += 3.0
    node.chunk("c1", 1, "погромче")
    assert [row[0] for row in node.published] == ["робокс включи музыку", "робокс включи музыку погромче"]
    node.end(2)
    assert len(node.published) == 2


@pytest.mark.parametrize("why", ["другая сторона", "поздно", "длинно", "не следом"])
def test_talk_beside_the_robot_does_not_go_on_with_the_request(why):
    """Проба на роботе 26.12 17:15Z: рядом играл подкаст, и после ответа на «который сейчас час» каждый его кусок
    уходил роботу как добавка к просьбе — он отвечал подкасту."""
    node = _Stt()
    node.chunk("c0", 0, "робокс который сейчас час")
    node.now += 3.0 if why != "поздно" else sc.ADDED_WITHIN_S + 1
    node.deg = 200.0 if why == "другая сторона" else 50.0
    words = "и вот эта модель выходит на первое место по тестам" if why == "длинно" else "вот эта модель"
    if why == "не следом":
        node.chunk("c1", 1, "")
        node.chunk("c2", 2, words)
    else:
        node.chunk("c1", 1, words)
    assert [row[0] for row in node.published] == ["робокс который сейчас час"]
    told = [line for line in node.log.lines if "не добавка" in line]
    if why == "не следом":
        assert told == []
    else:
        assert len(told) == 1 and f"слов {len(words.split())}, через {node.now - 100.0:.1f} с" in told[0]
        assert f"40° → {node.deg:.0f}°" in told[0], "угол в журнале: по нему видно, та ли это сторона"
    node.end(3)
    assert [row[0] for row in node.published][1:] == [words], "остальное — само по себе, без зова"


def test_the_robot_is_called_in_the_middle_of_someone_elses_talk():
    """Раньше просьба посреди чужой речи без трёхсекундных пауз считалась упоминанием робота в рассказе."""
    node = _Stt()
    node.chunk("c0", 0, "и вот эта модель выходит на первое место по всем открытым тестам за последний год")
    node.chunk("c1", 1, "робокс выключи музыку")
    assert node.published == [("робокс выключи музыку", "c1", "yandex")]
    node.chunk("c2", 2, "а дальше поговорим о том сколько стоит её обучение и кто за это платит")
    node.end(3)
    rest = node.published[1][0]
    assert "робокс" not in rest and rest.startswith("и вот эта") and rest.endswith("кто за это платит")


def test_noise_after_the_answer_adds_nothing_and_silence_is_rejected_as_before():
    node = _Stt()
    node.chunk("c0", 0, "робокс выключи музыку")
    node.chunk("c1", 1, "", pause=False, final=True)
    assert len(node.published) == 1 and node.rejected == []
    empty = _Stt()
    empty.chunk("c0", 0, "")
    empty.end(1)
    assert empty.published == [] and empty.rejected == [""]


def test_an_answered_speech_without_its_end_mark_is_not_repeated_by_the_timeout():
    node = _Stt()
    node.chunk("c0", 0, "робокс выключи музыку")
    node.now += sc.PENDING_TIMEOUT_S + 1
    sc._flush_expired(node)
    assert len(node.published) == 1 and node._speech_chunks.pending() == 0


# --- диалог: человек договорил --------------------------------------------------------------------------------------


class _Dialog:
    def __init__(self, in_flight: int) -> None:
        self.log, self._wake, self.kept = _Log(), WAKE, []
        self._turns = SimpleNamespace(cancel=lambda keep_key: self.kept.append(keep_key) or in_flight)

    def get_logger(self) -> _Log:
        return self.log


def _said(text: str, uid: str = "u2", source: str = "respeaker") -> SimpleNamespace:
    return SimpleNamespace(text=text, utterance_id=uid, source=source, SOURCE_RESPEAKER="respeaker")


def test_added_before_the_answer_replaces_the_turn_and_after_it_is_a_new_request():
    early = _Dialog(in_flight=1)
    assert early_answer.continued(early, _said("робокс включи музыку", "u1"), 10.0) == "робокс включи музыку"
    whole = "Робокс, включи музыку погромче"
    assert early_answer.continued(early, _said(whole), 13.0) == whole
    assert early.kept == ["u2"], "свой ход не отменяем"
    late = _Dialog(in_flight=0)
    early_answer.continued(late, _said("робокс включи музыку", "u1"), 10.0)
    assert early_answer.continued(late, _said("робокс включи музыку погромче"), 13.0) == "робот, погромче"


@pytest.mark.parametrize(
    "second, at",
    [
        ("робокс выключи музыку", 13.0),
        ("робокс включи музыку", 13.0),
        ("робокс включи музыку погромче", 10.0 + early_answer.SAME_SPEECH_S + 1),
    ],
)
def test_another_request_and_a_later_one_are_not_a_continuation(second, at):
    node = _Dialog(in_flight=1)
    early_answer.continued(node, _said("робокс включи музыку", "u1"), 10.0)
    assert early_answer.continued(node, _said(second), at) == second
    assert node.kept == []


def test_typed_text_of_the_operator_is_left_alone():
    node = _Dialog(in_flight=1)
    early_answer.continued(node, _said("робот включи музыку", "", "operator"), 10.0)
    typed = "робот включи музыку погромче"
    assert early_answer.continued(node, _said(typed, "", "operator"), 11.0) == typed
    assert node.kept == []
