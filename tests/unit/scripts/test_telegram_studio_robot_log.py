"""Что робот делал, пока шла запись Шифу, — из журнала голоса робота (#6310, разбор 24.12).

Ролик о хоре вышел с подписью «Хор поёт» на каждом куске: whisper названий не разобрал, а где кончается музыка
ожидания и вступает хор, по громкости не видно. Строки журнала здесь — в том виде, в каком их пишет робот;
разговоры выдуманы.
"""

import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "telegram"))

import studio_file_look as look  # noqa: E402
import studio_robot_log as robot_log  # noqa: E402

DAY = 1_798_098_000.0  # полночь журнала, от неё все времена
BACH = "pdmx:QmU8gHHSRmFJ5C4x8W12pjEF85EUdPSQSpMFm6ecVWgjKR"
WAIT = "Подожди пару минут: распеваемся. А пока послушай вот это."


def line(at, node, text):
    return DAY + at, f"[{node}-3] [INFO] [{DAY + at:.9f}] [{node}]: {text}"


def heard(start, end, text, pause=3.0):
    """Фраза человека: робот понял, что она кончилась, через ``pause`` тишины, слова — ещё через 2,5 с."""
    seconds = end - start + pause + robot_log.PREROLL
    return [
        line(end + pause, "audio_node", f"✅ Речь распознана: {seconds:.2f}с"),
        line(end + pause, "audio_node", f"📊 [telemetry] silence_to_phrase_s={pause:.2f} (speech_continuation=3.0)"),
        line(end + pause + 2.5, "dialog_node", f"🎤 STT: {text}"),
    ]


def spoken(start, end, text, speech_id="9ca03bdf"):
    about = f"speech_id={speech_id} agent=personality epoch=3 text_len={len(text)}"
    return [
        line(start - 1, "tts_node", f"🔊 TTS: speech_id={speech_id}, dialogue_id=None, voice=default, text={text!r}"),
        line(start, "tts_node", f"🗣️ SpeechEvent started {about} duration_ms=0"),
        line(end, "tts_node", f"🗣️ SpeechEvent finished {about} spoken_chars={len(text)}"),
    ]


def music(start, track, end=None):
    rows = [line(start, "mcp_server", f"🎵 [music] started track_id={track} clock_beat=19596.039 bpm=72.0 deck=A")]
    return rows if end is None else [*rows, line(end, "mcp_server", f"🎵 [music] finished track_id={track}")]


def bach(at=0.0):
    """Живая запись 447: просьба, минута музыки, пока собирается хор, и хор поверх неё."""
    title = f"🎶 [choir] «Toccata and Fugue in D Minor» {BACH}: 59.2 с песни за 70 с (21 партий) → c4eddf4eb0174d17"
    return [
        *heard(at + 0.5, at + 3, "робот спой хором баха такату"),
        *music(at + 12, f"classic:{BACH}:A:d8769f17"),
        *spoken(at + 13, at + 17.7, WAIT),
        line(at + 82, "mcp_server", title),
        *music(at + 85, f"hold:classic:{BACH}:A:d8769f17:02:B", at + 145),
    ]


BACH_SPEECH = [[0.0, 3.0, "Побод спойхором баха токату."], [3.0, 15.1, "Подожди пару минут. Распиваемся."],
               [15.1, 17.1, "А пока послушаем вот это."]]  # fmt: skip
BACH_LOUD = [[0, 3], [12, 142]]
BACH_TOLD = [
    [0, 3, "говорят роботу «робот спой хором баха такату»"],
    [12, 85, "играет без голосов «Toccata and Fugue in D Minor»"],
    [13, 18, f"робот говорит «{WAIT}»"],
    [85, 142, "поёт хор «Toccata and Fugue in D Minor»"],
]


def video(speech, seconds=142.0, loud=(), at=DAY + 3600):
    about = {"what": "видео", "seconds": seconds, "size": [480, 852], "sound": True, "errors": [],
             "speech": speech, "loud": [list(span) for span in loud], "peak": [0, 10]}  # fmt: skip
    return {"at": at, "path": "447-file_26.mp4", "about": about}


class Loki:
    """Журнал робота: отдаёт строки запрошенного промежутка так, как это делает Loki."""

    def __init__(self, rows):
        self.rows, self.asked = rows, []

    def __call__(self, url):
        query = dict(pair.split("=", 1) for pair in url.split("?", 1)[1].split("&"))
        start, end = int(query["start"]) / 1e9, int(query["end"]) / 1e9
        self.asked.append((start, end))
        inside = [[str(int(at * 1e9)), text] for at, text in self.rows if start <= at < end]
        return [{"stream": {}, "values": inside}] if inside else []


@pytest.fixture(autouse=True)
def _journal_address(monkeypatch):
    monkeypatch.setenv("LOKI_URL", "http://loki.test")


def told(rows, *files):
    robot_log.attach(list(files), Loki(rows))
    return [item["about"].get("robot") for item in files]


# --------------------------------------------------------------------------- разговор и музыка по времени записи


def test_the_recording_gets_what_was_asked_said_and_sung():
    """whisper растянул ответ робота с 3-й секунды до 15-й; звук записи ставит его на место."""
    assert told(bach(), video(BACH_SPEECH, loud=BACH_LOUD)) == [BACH_TOLD]


def test_the_agent_reads_it_in_the_task():
    recording = video(BACH_SPEECH, loud=BACH_LOUD)
    told(bach(), recording)
    (row,) = [row for row in look.told(recording["about"]) if row.startswith("по журналу робота")]
    assert row.startswith("по журналу робота (слова и названия точные, время ±2 с): 0–3 с говорят роботу «робот спой")
    assert row.endswith("85–142 с поёт хор «Toccata and Fugue in D Minor»")


def test_a_song_the_choir_already_knows_starts_at_once():
    record = "a022ac768602460a89e81634901554a8"
    rows = [
        *heard(1, 4, "робот спой нирвану кам азьйюа хором"),
        line(9.5, "mcp_server", f"🎶 [choir] просьба: названия=['нирвану кам азьйюа'] готовый={record}"),
        *music(10, f"gen_{record[:8]}_1798097806", 80),
        *spoken(11, 14.5, "Пою хором «Come As You Are (Unplugged)»."),
    ]
    speech = [[0.0, 3.5, "Робот спой нервану Кам Азьюа Хором."]]
    (events,) = told(rows, video(speech, 78.0, [[0, 4], [10, 78]]))
    assert [10, 78, "поёт хор «Come As You Are (Unplugged)»"] in events


def test_music_without_a_choir_is_named_by_what_the_robot_said():
    rows = [
        *heard(0, 3, "робот сыграй калинку на синтезаторе"),
        *music(6, "ringtone:kalinka:A", 40),
        *spoken(5, 7, "Играю «Калинка»."),
    ]
    (events,) = told(rows, video([[0.0, 3.0, "робот сыграй калинку на синтезаторе"]], 30.0, [[0, 3], [5, 30]]))
    assert [6, 30, "играет без голосов «Калинка»"] in events


def test_music_nobody_named_has_no_title():
    rows = [*heard(0, 3, "робот поиграй что нибудь спокойное"), *music(6, "ambient_1", 40)]
    (events,) = told(rows, video([[0.0, 3.0, "Робот, поиграй что-нибудь спокойное"]], 30.0, [[0, 3], [6, 30]]))
    assert events[-1] == [6, 30, "играет без голосов"]


def test_talk_that_is_not_to_the_robot_is_marked():
    rows = [*heard(0, 3, "робот спой калинку хором"), *heard(9, 12, "а поставь ка чайник")]
    speech = [[0.0, 3.0, "Робот спой калинку хором"], [9.0, 12.0, "А поставь-ка чайник"]]
    (events,) = told(rows, video(speech, 20.0, [[0, 3], [9, 12]]))
    assert [event[2] for event in events] == [
        "говорят роботу «робот спой калинку хором»",
        "рядом говорят «а поставь ка чайник»",
    ]


def test_only_the_time_of_the_recording_is_told():
    """В мастерской говорят весь день: в задачу — только то, что попало в запись."""
    rows = [*heard(-60, -57, "это никому не рассказывай"), *bach(), *heard(200, 204, "и это тоже наше личное")]
    (events,) = told(rows, video(BACH_SPEECH, loud=BACH_LOUD))
    assert events == BACH_TOLD


# --------------------------------------------------------------------------- место записи в журнале


def test_the_right_take_is_found_among_two():
    """Песню просили дважды: место выдают остальные слова и звук записи."""
    empty = [
        *heard(-600, -597.5, "робот спой хором баха такату"),
        *spoken(-590, -586, "Микрофон занят, спою позже.", "0a"),
    ]
    assert told([*empty, *bach()], video(BACH_SPEECH, loud=BACH_LOUD)) == [BACH_TOLD]


def test_two_same_takes_are_not_guessed():
    """Ошибиться записью хуже, чем промолчать: в подпись попало бы чужое название."""
    rows = [*heard(0, 3, "робот спой калинку хором"), *heard(500, 503, "робот спой калинку хором")]
    assert told(rows, video([[0.0, 3.0, "робот спой калинку хором"]], 5.0, [[0, 3]])) == [None]


@pytest.mark.parametrize("speech", [[[0.0, 2.0, "Сегодня собираем новую руку манипулятора"]], [[0.0, 1.0, "ну да"]]])
def test_a_recording_without_the_robot_is_left_alone(speech):
    assert told(bach(), video(speech, 20.0, [[0, 2]])) == [None]


def test_a_couple_of_words_is_not_a_place():
    """«Ну да» в мастерской говорят каждый час, и одно совпадение ничего не значит."""
    assert told(heard(0, 1, "ну да"), video([[0.0, 1.0, "Ну да."]], 5.0, [[0, 1]])) == [None]


def test_a_recording_made_elsewhere_is_not_mistaken_for_a_talk_here():
    """Похожа одна фраза из трёх — это не тот разговор."""
    speech = [[0.0, 3.0, "Робот, спой хором Баха"], [4.0, 9.0, "Мы стоим на площади у большой новогодней ёлки"],
              [9.0, 14.0, "Сейчас подойдёт Дед Мороз и зажжёт огни"]]  # fmt: skip
    assert told(bach(), video(speech, 15.0, [[0, 14]])) == [None]


def test_each_recording_finds_its_own_place():
    rows = [
        *bach(),
        *heard(1000, 1003, "робот покажи глазами сердечко"),
        *spoken(1005, 1007, "Вот тебе сердечко.", "77"),
    ]
    speech = [[0.0, 3.0, "Робот, покажи глазами сердечко."], [5.0, 7.0, "Вот тебе сердечко."]]
    first, second = told(rows, video(BACH_SPEECH, loud=BACH_LOUD), video(speech, 9.0, [[0, 3], [5, 7]]))
    assert first == BACH_TOLD
    assert second == [
        [0, 3, "говорят роботу «робот покажи глазами сердечко»"],
        [5, 7, "робот говорит «Вот тебе сердечко.»"],
    ]


# --------------------------------------------------------------------------- журнал


def test_the_journal_is_read_in_pieces_for_three_days_before_the_message():
    """На широкие запросы Loki отвечает отказом."""
    loki = Loki(bach())
    robot_log.attach([video(BACH_SPEECH, loud=BACH_LOUD)], loki)
    assert len(loki.asked) == robot_log.LOOK_BACK // robot_log.WINDOW == 6
    assert loki.asked[0][0] == DAY + 3600 - robot_log.LOOK_BACK and loki.asked[-1][1] == DAY + 3600
    assert all(end - start <= robot_log.WINDOW for start, end in loki.asked)


def test_a_line_is_dated_by_the_robot_not_by_the_collector():
    """Loki ставит время, когда строку забрали: после обрыва связи это минуты спустя, и у каждой строки свои."""
    late = [(at + 300 if "[music]" in text else at, text) for at, text in bach()]
    assert told(late, video(BACH_SPEECH, loud=BACH_LOUD)) == [BACH_TOLD]


@pytest.mark.parametrize("trouble", [OSError("нет сети"), json.JSONDecodeError("не JSON", "", 0), KeyError("data")])
def test_without_the_journal_the_task_goes_as_before(trouble):
    def broken(_url):
        raise trouble

    recording = video(BACH_SPEECH)
    robot_log.attach([recording], broken)
    assert "robot" not in recording["about"]
    assert not [row for row in look.told(recording["about"]) if "журнал" in row]


def test_no_address_and_no_speech_mean_no_requests(monkeypatch):
    loki = Loki(bach())
    robot_log.attach([video([]), {"path": "scan.ply"}], loki)
    monkeypatch.setenv("LOKI_URL", "")
    robot_log.attach([video(BACH_SPEECH)], loki)
    assert loki.asked == []
