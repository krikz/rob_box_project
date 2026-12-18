"""#6158 «понаблюдай»: ход наблюдения - шаги раз в секунду, пачки для модели, ранний выход, архив и отказы."""

import json
import time

import pytest

from rob_box_perception import observe as ob
from rob_box_perception import observe_runner as orun

np = pytest.importorskip("numpy")
pytest.importorskip("cv2")


class _Clock:
    """Часы наблюдения: ``sleep`` двигает время, кадры не ждут; ``ticks`` - что делать после шага времени."""

    def __init__(self):
        self.t = 0.0
        self.ticks = []

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.t += max(seconds, 0.001)
        for tick in self.ticks:
            tick()


def _at_once(work):
    """Модель отвечает мгновенно - в том же шаге, что и пачка."""
    work()


class _Thinking:
    """Модель думает ``latency`` секунд по часам наблюдения: ответ готов на шаге после этого срока."""

    def __init__(self, clock, latency):
        self.clock = clock
        self.latency = latency
        self.queue = []
        clock.ticks.append(self.tick)

    def spawn(self, work):
        self.queue.append((self.clock.t + self.latency, work))

    def tick(self):
        for item in [item for item in self.queue if item[0] <= self.clock.t + 1e-9]:
            self.queue.remove(item)
            item[1]()


class _Budget:
    def __init__(self, calls=100):
        self.calls = calls
        self.used = 0

    def try_acquire(self, now):
        if self.used >= self.calls:
            return False
        self.used += 1
        return True


def _frame():
    rgb = np.full((720, 1280, 3), 120, np.uint8)
    return rgb, (1280, 720), 1.0


def _person():
    return [{"class_name": "person", "bbox": (640.0, 360.0, 200.0, 500.0), "candidate_id": ""}]


def _runner(clock, answers, frame=_frame, budget=None, observations=None, spawn=_at_once):
    asked = []

    def describe(jpeg, prompt, schema):
        asked.append((len(jpeg), prompt))
        return answers[min(len(asked), len(answers)) - 1]

    runner = orun.ObserveRunner(
        frame=frame,
        observations=observations or (lambda stamp: _person()),
        describe=describe,
        budget=budget or _Budget(),
        clock=clock.now,
        sleep=clock.sleep,
        wall=lambda: 1_000.0,
        log=lambda line: None,
        spawn=spawn,
    )
    runner.asked = asked
    return runner


def _marks(prompt):
    """Метки плиток из подсказки модели - секунды, что ушли в пачку."""
    inside = prompt.split("секунда наблюдения (", 1)[1].split(")", 1)[0]
    return [int(mark) for mark in inside.split(", ")]


def _answer(answer, frame=-1, evidence=""):
    return json.dumps({"answer": answer, "frame": frame, "evidence": evidence})


@pytest.mark.unit
def test_yes_in_the_second_batch_ends_the_watch_early(tmp_path):
    clock = _Clock()
    runner = _runner(clock, [_answer("no", 5, "работает ключом"), _answer("yes", 17, "подносит сигарету ко рту")])
    archive = orun.Archive(str(tmp_path), "курит", 1_000.0)
    result = runner.run({"question": "Курит ли человек?", "seconds": 45}, archive)
    assert result["ok"] is True and result["answer"] == "yes" and result["at_s"] == 17.0
    assert result["evidence"] == "подносит сигарету ко рту" and result["batches"] == 2
    assert len(runner.asked) == 2 and clock.t < 30.0, "вторая пачка (≈24 с) - и конец, не 45 с"
    assert result["kinds"] == ["person"] and result["frames"] >= 20
    saved = json.loads((archive.dir / "result.json").read_text(encoding="utf-8"))
    assert saved["answer"] == "yes" and (archive.dir / "mosaic_0.jpg").exists() and result["best_jpeg"]
    assert result["id"] == archive.dir.name and result["decisive_batch"] == 1
    assert result["mosaic"].endswith("mosaic_1.jpg"), "решающая мозаика - пачка с «да»"


@pytest.mark.unit
def test_frames_keep_coming_while_the_model_thinks():
    """Стенд 17.12 21:35Z: модель думает 12 с - шаги всё это время идут, ни одна секунда окна не выпадает."""
    clock = _Clock()
    thinking = _Thinking(clock, latency=12.0)
    runner = _runner(clock, [_answer("no", -1, "держит гаечный ключ")], spawn=thinking.spawn)
    result = runner.run({"question": "Курит ли человек?", "seconds": 45}, None)
    assert result["ok"] is True and result["answer"] == "no"
    assert result["frames"] == 45, "вырезка каждую секунду, и пока модель думает"
    sent = sorted(mark for _, prompt in runner.asked for mark in _marks(prompt))
    assert sent == list(range(45)), "каждая секунда окна ушла модели ровно раз"
    assert result["batches"] == len(runner.asked) == 4
    assert clock.t <= 45 + orun.FINISH_SLACK_S


@pytest.mark.unit
def test_smoke_during_the_first_call_is_caught_by_the_second_batch():
    """Перекур на 14-20 с, пока модель думает над первой пачкой: раньше эти секунды выпадали - «нет» вместо «да»."""
    clock = _Clock()
    thinking = _Thinking(clock, latency=12.0)

    def describe(jpeg, prompt, schema):
        marks = _marks(prompt)
        smoking = [mark for mark in marks if 14 <= mark <= 20]
        if smoking:
            return _answer("yes", smoking[0], "подносит сигарету ко рту, дым")
        return _answer("no", marks[0], "держит гаечный ключ")

    runner = orun.ObserveRunner(
        frame=_frame, observations=lambda s: _person(), describe=describe, budget=_Budget(),
        clock=clock.now, sleep=clock.sleep, wall=lambda: 0.0, log=lambda line: None, spawn=thinking.spawn,
    )
    result = runner.run({"question": "Курит ли человек?", "seconds": 45}, None)
    assert result["answer"] == "yes" and result["at_s"] == 14.0 and result["batches"] == 2
    assert clock.t < 45.0, "«да» - конец наблюдения, окно не дожидаемся"


@pytest.mark.unit
def test_a_silent_model_is_dropped_and_the_tail_is_bounded():
    clock = _Clock()
    thinking = _Thinking(clock, latency=1_000.0)
    runner = _runner(clock, [_answer("yes", 3, "курит")], spawn=thinking.spawn)
    result = runner.run({"question": "курит?", "seconds": 45}, None)
    assert result["ok"] is True and result["answer"] == "unclear", "молчание модели - не «да»"
    assert result["batches"] >= 1 and runner.asked == [], "ответ после срока не считается"
    assert clock.t <= 45 + orun.FINISH_SLACK_S + 1.0, "тул MCP ждёт окно + 40 с"


@pytest.mark.unit
def test_answer_from_a_real_thread_is_picked_up():
    clock = _Clock()
    clock.ticks.append(lambda: time.sleep(0.002))
    runner = orun.ObserveRunner(
        frame=_frame, observations=lambda s: _person(),
        describe=lambda jpeg, prompt, schema: _answer("yes", 5, "курит"),
        budget=_Budget(), clock=clock.now, sleep=clock.sleep, wall=lambda: 0.0, log=lambda line: None,
    )
    result = runner.run({"question": "курит?", "seconds": 45}, None)
    assert result["answer"] == "yes" and result["at_s"] == 5.0 and result["batches"] == 1


@pytest.mark.unit
def test_result_carries_the_face_of_the_watched_person():
    clock = _Clock()

    def observations(stamp):
        return [
            {"class_name": "person", "bbox": (640.0, 360.0, 200.0, 500.0), "candidate_id": ""},
            {"class_name": "face", "bbox": (640.0, 200.0, 60.0, 70.0), "candidate_id": "bbbb2222ffff"},
        ]

    runner = _runner(clock, [_answer("yes", 3, "сигарета")], observations=observations)
    result = runner.run({"question": "Курит ли?", "seconds": 12}, None)
    assert result["answer"] == "yes" and result["face_id"] == "bbbb2222ffff" and result["face_samples"] >= 1


@pytest.mark.unit
def test_clip_gives_the_video_or_the_mosaic_by_id(tmp_path):
    clock = _Clock()
    runner = _runner(clock, [_answer("no", 3, "стоит")])
    archive = orun.Archive(str(tmp_path), "Марио", 1_000.0)
    result = runner.run({"question": "Курит ли?", "seconds": 12}, archive)
    ok, reason, data, payload = orun.clip_reply(str(tmp_path), result["id"], orun.CLIP_MOSAIC)
    assert ok and data["kind"] == "mosaic" and data["answer"] == "no" and payload[:2] == b"\xff\xd8"
    ok, reason, data, payload = orun.clip_reply(str(tmp_path), result["id"], orun.CLIP_VIDEO)
    assert ok and data["kind"] in ("video", "mosaic") and data["bytes"] == len(payload) > 0
    (archive.dir / "video.mp4").unlink(missing_ok=True)
    ok, reason, data, payload = orun.clip_reply(str(tmp_path), result["id"], orun.CLIP_VIDEO)
    assert ok and data["kind"] == "mosaic", "нет ролика - мозаика"


@pytest.mark.unit
@pytest.mark.parametrize("bad", ["", "../etc", "a/b", ".hidden", "нет_такого"])
def test_clip_refuses_bad_ids(tmp_path, bad):
    ok, reason, data, payload = orun.clip_reply(str(tmp_path), bad, orun.CLIP_VIDEO)
    assert ok is False and reason == orun.REASON_BAD_ID and payload == b""


@pytest.mark.unit
def test_no_answer_watches_the_whole_window(tmp_path):
    clock = _Clock()
    runner = _runner(clock, [_answer("no", 3, "стоит, руки опущены")])
    result = runner.run({"question": "Курит ли человек?", "seconds": 20}, orun.Archive(str(tmp_path), "x", 0.0))
    assert result["answer"] == "no" and result["ok"] is True
    assert clock.t >= 20.0 and len(runner.asked) == 2, "пачка на 12 с и остаток в конце окна"


@pytest.mark.unit
def test_refusals_before_watching():
    clock = _Clock()
    assert _runner(clock, [])._describe is not None
    no_question = _runner(clock, []).run({"question": "  "}, None)
    assert no_question == {"ok": False, "reason": orun.REASON_BAD_REQUEST}
    silent = _runner(clock, [], frame=lambda: None).run({"question": "курит?"}, None)
    assert silent == {"ok": False, "reason": orun.REASON_CAMERA_SILENT}
    model = orun.ObserveRunner(frame=_frame, observations=lambda s: [], describe=None, budget=_Budget())
    assert model.run({"question": "курит?"}, None) == {"ok": False, "reason": orun.REASON_NO_MODEL}


@pytest.mark.unit
def test_budget_out_stops_with_a_reason():
    clock = _Clock()
    runner = _runner(clock, [_answer("no")], budget=_Budget(calls=0))
    result = runner.run({"question": "курит?", "seconds": 30}, None)
    assert result["ok"] is False and result["reason"] == orun.REASON_BUDGET and result["answer"] == "unclear"


@pytest.mark.unit
def test_named_person_without_their_face_is_watched_as_the_whole_frame():
    clock = _Clock()
    seen = []

    def observations(stamp):
        seen.append(stamp)
        return [{"class_name": "face", "bbox": (500.0, 200.0, 60.0, 70.0), "candidate_id": "bbbb2222ffff"}]

    runner = _runner(clock, [_answer("unclear")], observations=observations)
    result = runner.run({"question": "курит?", "seconds": 12, "ids": ["aaaa1111"]}, None)
    assert result["kinds"] == [ob.KIND_FRAME] and seen


@pytest.mark.unit
def test_model_failure_is_an_unclear_batch_not_a_crash():
    clock = _Clock()

    def broken(jpeg, prompt, schema):
        raise TimeoutError("timed out")

    runner = orun.ObserveRunner(
        frame=_frame, observations=lambda s: _person(), describe=broken, budget=_Budget(),
        clock=clock.now, sleep=clock.sleep, wall=lambda: 0.0, log=lambda line: None, spawn=_at_once,
    )
    result = runner.run({"question": "курит?", "seconds": 12}, None)
    assert result["ok"] is True and result["answer"] == "unclear" and result["batches"] >= 1


@pytest.mark.unit
def test_archive_drops_week_old_runs_then_the_oldest_over_the_size_cap(tmp_path):
    import os

    now = 2_000_000_000.0
    for second in range(4):
        run = orun.Archive(str(tmp_path), f"r{second}", now + second)
        (run.dir / "video.mp4").write_bytes(b"x" * 400)
        os.utime(run.dir, (now - (8 * 86400 if second == 0 else 0), now - (8 * 86400 if second == 0 else 0)))
    names = sorted(p.name.split("_", 1)[1] for p in tmp_path.iterdir() if p.is_dir())
    assert names == ["r1", "r2", "r3"], "неделя - долой"
    orun.Archive(str(tmp_path), "r4", now + 10, keep_bytes=900)
    names = sorted(p.name.split("_", 1)[1] for p in tmp_path.iterdir() if p.is_dir())
    assert names == ["r2", "r3", "r4"], "больше 900 байт - самые старые долой, своё - нет"
    assert orun.observations_root({"OBSERVE_DIR": "/tmp/obs"}) == "/tmp/obs"
    assert orun.observations_root({}) == "/data/observations"
