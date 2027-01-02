"""Разговор на стенде HIL (scripts/hil/talk/talk_stand.py): разбор журнала голоса и вердикт по позе модели.

Строки журнала - с робота, набор №33, 27.12.2026. Живой стенд здесь не нужен: проверяем, что он верно судит.
"""

from __future__ import annotations

import importlib.util
import math
import re
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "hil" / "talk" / "talk_stand.py"
spec = importlib.util.spec_from_file_location("talk_stand", SCRIPT)
talk = importlib.util.module_from_spec(spec)
sys.modules["talk_stand"] = talk
spec.loader.exec_module(talk)

JOURNAL = """\
2026-12-27T07:45:22.768285245Z [dialog_node-3] [INFO] [1798357522.767652950] [dialog_node]: 📨 [execute] событие \
request_music 3bf7eb2fd9ba/0 done - ход_ждёт=True запрос=True
2026-12-27T07:45:22.777060280Z [tts_node-4] [INFO] [1798357522.772431180] [tts_node]: 🔊 TTS: speech_id=a611d5f5, \
dialogue_id=None, batch=None None/None, voice=default, lang=default, text='Пою хором «Весна».'
2026-12-27T05:47:25.100000000Z [dialog_node-3] [INFO] [1798350445.1] [dialog_node]: 📨 [execute] событие \
navigate_to_waypoint fe0aef24fd1b/c1/0 rejected canceled ход_ждёт=True запрос=True
2026-12-27T07:45:41.000000000Z [stt_node-2] [INFO] [1798357541.0] [stt_node]: чужие слова с микрофона
"""
AT = 1_000.0


def path(*points, step_s=0.5):
    """Путь модели: точка на каждые полсекунды."""
    return [talk.Place(AT + number * step_s, x, y) for number, (x, y) in enumerate(points)]


def ride(start, end, seconds, then_s=0.0):
    """Ровно доехал из ``start`` в ``end`` за ``seconds`` и постоял ``then_s``."""
    steps = round(seconds * 2)
    way = [
        (start[0] + (end[0] - start[0]) * number / steps, start[1] + (end[1] - start[1]) * number / steps)
        for number in range(steps + 1)
    ]
    return path(*way, *[end] * round(then_s * 2))


def failed(checks):
    return [check.what for check in checks if not check.ok]


def test_journal_gives_the_words_of_the_robot_and_the_ends_of_tools():
    music, words, drive = talk.events_of(JOURNAL)
    assert (music.tool, music.status) == ("request_music", "done")
    assert words.said == "Пою хором «Весна»." and words.at - music.at == pytest.approx(0.0088, abs=1e-3)
    assert (drive.tool, drive.status) == ("navigate_to_waypoint", "rejected")


def test_stop_needs_a_robot_that_was_riding():
    """Робот, который и так стоял, послушания не доказывает."""
    stop = talk.Step("Робот, стоп", halts=True)
    rode = ride((0.0, 0.0), (4.0, 0.0), 10.0, then_s=12.0)
    assert failed(talk.judge_step(stop, [], rode, AT + 9.0)) == []
    assert failed(talk.judge_step(stop, [], path(*[(1.0, 0.0)] * 60), AT + 9.0))
    assert failed(talk.judge_step(stop, [], ride((0.0, 0.0), (9.0, 0.0), 30.0), AT + 9.0)), "не встал"


def test_a_question_before_the_trip_is_waited_out_standing():
    ask = talk.Step("Робот, поезжай в столовую", waits=True)
    assert failed(talk.judge_step(ask, [], path(*[talk.HALL] * 40), AT + 2.0)) == []
    assert failed(talk.judge_step(ask, [], ride(talk.HALL, talk.CANTEEN, 20.0), AT + 2.0)), "поехал, не дождавшись"


def test_words_and_tools_are_judged_after_the_phrase():
    step = talk.Step("Робот, что тут написано?", tool="read_text done", said="столов")
    good = [talk.Event(AT, tool="read_text", status="done"), talk.Event(AT, said="Справа «Столовая».")]
    assert failed(talk.judge_step(step, good, [], AT)) == []
    refused = [talk.Event(AT, tool="read_text", status="rejected"), talk.Event(AT, said="Камера молчит")]
    assert len(failed(talk.judge_step(step, refused, [], AT))) == 2


def test_the_robot_that_stopped_instead_of_going_to_the_hall_is_a_failure():
    """Стенд 27.12: на «поезжай лучше сразу в холл» робот встал у аудитории 101 и остался там."""
    scene = next(scene for scene in talk.SCENES if scene.name == "вместо")
    there_and_back = ride(talk.HALL, (4.8, 0.1), 20.0) + [
        talk.Place(place.at + 21.0, place.x, place.y) for place in ride((4.8, 0.1), talk.HALL, 20.0, then_s=6.0)
    ]
    assert failed(talk.judge_end(scene, there_and_back)) == []
    assert failed(talk.judge_end(scene, ride(talk.HALL, (5.61, 2.14), 20.0, then_s=30.0))) == [f"встал у {talk.HALL}"]


def test_a_robot_that_never_left_the_hall_did_not_return_to_it():
    scene = next(scene for scene in talk.SCENES if scene.name == "вместо")
    assert failed(talk.judge_end(scene, path(*[talk.HALL] * 40))) == ["уезжал из холла"]


def test_a_forbidden_place_and_a_missed_one_are_told_apart():
    scene = next(scene for scene in talk.SCENES if scene.name == "не надо туда")
    through_101 = ride(talk.HALL, talk.CANTEEN, 20.0) + ride(talk.CANTEEN, talk.ROOM_101, 20.0)
    through_101 = [talk.Place(AT + number * 0.5, place.x, place.y) for number, place in enumerate(through_101)]
    assert f"не заезжал в {talk.ROOM_101}" in failed(talk.judge_end(scene, through_101))
    assert f"заехал в {talk.CANTEEN}" in failed(talk.judge_end(scene, ride(talk.HALL, (3.0, 0.0), 10.0)))
    assert math.isinf(talk.closest([], talk.HALL)) and not talk.is_still([], AT, AT + 1.0)


def test_scenes_are_well_formed():
    names = [scene.name for scene in talk.SCENES]
    assert len(names) == len(set(names))
    for scene in talk.SCENES:
        for step in scene.steps:
            assert step.say.startswith("Робот, ") or step.say == "да", "без имени слышно только ответ на вопрос робота"
            for pattern in (step.said, step.after if isinstance(step.after, str) else ""):
                re.compile(pattern)
    by_name = {scene.name: scene for scene in talk.SCENES}
    assert re.search(by_name["не надо туда"].steps[1].after, "Доехал: столовая. Дальше: 101 аудитория.")
    asked = by_name["с подтверждением"].steps[1].said
    assert re.search(asked, "Поехать: столовая? Скажи «да» — поеду.") and not re.search(asked, "Еду в столовую.")


def test_the_scene_starts_after_the_last_words_of_the_previous_one(monkeypatch):
    """Стенд 27.12, набор №35: «Готово. Доехал: столовая…» прошлой сцены сошло за знак сказать «не надо туда ехать»."""
    scene = next(scene for scene in talk.SCENES if scene.name == "не надо туда")
    told = []

    class _Board:
        track = path(*[talk.HALL] * 40)
        busy_for = 3

        def busy(self, seconds):
            told.append("busy")
            self.busy_for -= 1
            return self.busy_for > 0

        def say(self, phrase):
            told.append(phrase)
            raise RuntimeError("дальше не нужно")

    monkeypatch.setattr(talk.time, "sleep", lambda seconds: None)
    with pytest.raises(RuntimeError):
        talk.play(_Board(), scene)
    assert told == ["busy", "busy", "busy", scene.steps[0].say]


def test_silence_is_counted_by_the_clock_of_the_board(monkeypatch):
    asked = []
    stand = talk.Stand("sound", "sandbox", "gazebo")
    monkeypatch.setattr(stand, "_ssh", lambda host, script, timeout_s: asked.append((host, script)) or "0\n")
    assert not stand.busy(6) and asked[0][0] == "sound" and "--since 6s" in asked[0][1]
    monkeypatch.setattr(stand, "_ssh", lambda host, script, timeout_s: "2\n")
    assert stand.busy(6)


def test_a_broken_run_does_not_look_like_a_success():
    """28.12.2026: связь оборвалась до первой проверки, а в verdict.txt стояло «Итог: FAIL — 0»."""
    lost = talk.total([], 0, "ros2@10.1.1.22 не отвечает по ssh")
    assert "Итог" not in lost and "вердикта нет" in lost and "не отвечает по ssh" in lost
    assert "вердикта нет" in talk.total([], 0, ""), "ни одной проверки - тоже не успех"
    assert "PASS 1, FAIL 1" in talk.total(["PASS", "FAIL"], 1, "связь")
    assert talk.total(["PASS", "FAIL"], 1, "") == "Итог: FAIL — 1, PASS — 1"


def test_a_run_cut_by_the_link_ends_with_code_two(monkeypatch, tmp_path):
    class Cut:
        track = [talk.Place(AT, 0.0, 0.0)]
        owner_mode = staticmethod(lambda: "")
        follow = close = staticmethod(lambda: None)
        give_back = staticmethod(lambda mode: None)

    def cut(stand, scene):
        raise RuntimeError("ros2@10.1.1.22 не отвечает по ssh")

    for name in ("HIL_SOUND_HOST", "HIL_SANDBOX_HOST", "HIL_SIM_PREFIX"):
        monkeypatch.setenv(name, "x")
    monkeypatch.setattr(talk, "Stand", lambda *_: Cut)
    monkeypatch.setattr(talk, "play", cut)
    monkeypatch.setattr(talk.time, "sleep", lambda _: None)
    assert talk.main(["--out", str(tmp_path), "--scene", "стоп"]) == 2
    assert "вердикта нет" in (tmp_path / "verdict.txt").read_text(encoding="utf-8")


def _board(monkeypatch, *answers):
    """Плата, которая отвечает по списку: (код ssh, вывод) или исключение; возвращает число заходов."""
    calls, left = [], list(answers)

    def run(command, **_):
        calls.append(command)
        answer = left.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return talk.subprocess.CompletedProcess(command, answer[0], answer[1], b"")

    monkeypatch.setattr(talk.subprocess, "run", run)
    monkeypatch.setattr(talk.time, "sleep", lambda _: None)
    return calls


def test_a_dropped_link_does_not_end_the_run(monkeypatch):
    """28.12.2026: «ros2@10.1.1.22 не отвечает по ssh» посреди поездки, а через две секунды плата отвечала."""
    late = talk.subprocess.TimeoutExpired("ssh", 40.0)
    calls = _board(monkeypatch, (255, b""), late, (0, b"100.5\nok\n"))
    assert talk.Stand("sound", "sandbox", "gz").say("Робот, стоп")[0] == 100.5
    assert len(calls) == 3


def test_a_phrase_that_may_have_reached_the_robot_is_not_said_twice(monkeypatch):
    calls = _board(monkeypatch, (255, b"100.5\n"))
    with pytest.raises(RuntimeError, match="не отвечает по ssh"):
        talk.Stand("sound", "sandbox", "gz").say("Робот, поезжай в столовую")
    assert len(calls) == 1


def test_a_silent_board_still_stops_the_run(monkeypatch):
    calls = _board(monkeypatch, *[(255, b"")] * talk.SSH_TRIES)
    with pytest.raises(RuntimeError, match="не отвечает по ssh"):
        talk.Stand("sound", "sandbox", "gz").busy(6)
    assert len(calls) == talk.SSH_TRIES


def test_the_mode_of_the_owner_is_given_back(monkeypatch):
    """Утром 27.12 проверка оставила роботу чужой голос: что сцена поменяла, она и возвращает."""
    sent = []
    stand = talk.Stand("sound", "sandbox", "gazebo")
    monkeypatch.setattr(stand, "_ssh", lambda host, script, timeout_s: sent.append((host, script)) or "")
    stand.give_back("")
    stand.give_back('{"confirm": "always"}')
    assert sent[0] == ("sound", f"docker exec voice-assistant bash -c 'rm -f {talk.OWNER_MODE}'\n")
    assert "base64 -d > /data/trip_confirm.json" in sent[1][1]
