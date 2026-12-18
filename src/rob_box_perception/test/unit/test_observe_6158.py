"""#6158 «понаблюдай»: вырезки по рамке с запасом, пачки для визуальной модели, итог с ранним выходом на «да».

Контракт ядра ``rob_box_perception.observe`` (без ROS):
  1. Вырезка человека - рамка +25 %; лица - ×2,5 вширь, вверх на высоту лица, вниз на две (рука у рта); в пределах кадра.
  2. Названный человек - только его лицо по ``candidate_id``; безымянный - самая высокая рамка человека; никого - кадр.
  3. Пачка модели - не больше 12 вырезок, не реже раза в 12 с; конец окна - последняя пачка.
  4. Итог: первый «да» - «да» (и ранний выход), иначе «нет», если была пачка «нет», иначе «не видно».
  5. Кривой ответ модели - «не видно» с причиной, а не падение; номер плитки - только из меток пачки.
"""

import json

import pytest

from rob_box_perception import observe as ob


def _sample(t, kind=ob.KIND_PERSON):
    return ob.Sample(t=float(t), jpeg=b"x", kind=kind)


# ---------------------------------------------------------------- вырезка


@pytest.mark.unit
def test_person_crop_adds_a_quarter_around_the_box():
    rect = ob.crop_rect(ob.Box(640.0, 360.0, 200.0, 400.0), (1280, 720), ob.KIND_PERSON)
    assert rect == (515, 110, 765, 610)


@pytest.mark.unit
def test_face_crop_goes_down_to_the_hand():
    rect = ob.crop_rect(ob.Box(640.0, 200.0, 60.0, 70.0), (1280, 720), ob.KIND_FACE)
    assert rect == (565, 130, 715, 340)


@pytest.mark.unit
def test_crop_is_clipped_to_the_frame_and_empty_is_none():
    assert ob.crop_rect(ob.Box(10.0, 10.0, 100.0, 100.0), (1280, 720), ob.KIND_PERSON) == (0, 0, 72, 72)
    assert ob.crop_rect(ob.Box(2000.0, 10.0, 10.0, 10.0), (1280, 720), ob.KIND_PERSON) is None


# ---------------------------------------------------------------- чья рамка


def _obs(class_name, bbox, candidate_id=""):
    return {"class_name": class_name, "bbox": bbox, "candidate_id": candidate_id}


@pytest.mark.unit
def test_named_person_is_their_face_only():
    items = [
        _obs("person", (300, 400, 200, 600)),
        _obs("face", (900, 200, 50, 60), "aaaa1111ffff"),
        _obs("face", (300, 150, 80, 90), "bbbb2222ffff"),
    ]
    assert ob.choose_target(items, ["aaaa1111"]) == (ob.KIND_FACE, ob.Box(900.0, 200.0, 50.0, 60.0))
    assert ob.choose_target(items, ["cccc3333"]) == (ob.KIND_FRAME, None)


@pytest.mark.unit
def test_anyone_is_the_tallest_person_then_a_face_then_the_frame():
    near = _obs("person", (300, 400, 200, 600))
    far = _obs("person", (900, 300, 80, 250))
    assert ob.choose_target([far, near]) == (ob.KIND_PERSON, ob.Box(300.0, 400.0, 200.0, 600.0))
    face = _obs("face", (500, 200, 50, 60), "x")
    assert ob.choose_target([face]) == (ob.KIND_FACE, ob.Box(500.0, 200.0, 50.0, 60.0))
    assert ob.choose_target([_obs("chair", (1, 1, 5, 5))]) == (ob.KIND_FRAME, None)


@pytest.mark.unit
def test_face_of_the_target_is_the_recognized_face_inside_its_box():
    """Стенд 18.12 04:15Z: «лицо есть в базе, но без имени» - итогу нужен id лица цели, чтобы назвать её."""
    body = _obs("person", (300, 400, 200, 600))
    own_face = _obs("face", (310, 160, 60, 70), "bbbb2222ffff")
    other_face = _obs("face", (900, 200, 50, 60), "aaaa1111ffff")
    unknown_face = _obs("face", (290, 150, 90, 100))
    kind, box = ob.choose_target([body, own_face, other_face, unknown_face])
    items = [body, own_face, other_face, unknown_face]
    assert kind == ob.KIND_PERSON and ob.face_of_target(items, box) == "bbbb2222ffff"
    named_kind, named_box = ob.choose_target([other_face], ["aaaa1111"])
    assert ob.face_of_target([other_face], named_box) == "aaaa1111ffff"
    assert ob.face_of_target([body], box) == "" and ob.face_of_target([own_face], None) == ""


@pytest.mark.unit
def test_result_names_the_most_frequent_face():
    run = ob.Observation("курит?", seconds=45.0)
    for t, face in enumerate(["bbbb2222ffff", "", "bbbb2222ffff", "aaaa1111ffff", "bbbb2222ffff"]):
        run.add(ob.Sample(t=float(t), jpeg=b"x", kind=ob.KIND_PERSON, face_id=face))
    result = run.result()
    assert result["face_id"] == "bbbb2222ffff" and result["face_samples"] == 3
    empty = ob.Observation("курит?", seconds=45.0)
    empty.add(ob.Sample(t=0.0, jpeg=b"x", kind=ob.KIND_FRAME))
    assert empty.result()["face_id"] is None and empty.result()["face_samples"] == 0


# ---------------------------------------------------------------- пачки и итог


@pytest.mark.unit
def test_batches_every_twelve_seconds_or_twelve_frames():
    run = ob.Observation("курит ли человек?", seconds=45.0)
    for t in range(0, 11):
        run.add(_sample(t))
    assert not run.batch_due(10.0)
    run.add(_sample(11))
    assert run.batch_due(11.0), "12 вырезок - мозаика полна"
    batch = run.take_batch(11.0)
    assert [s.t for s in batch] == [float(t) for t in range(12)] and run.pending() == []
    run.add(_sample(12))
    assert not run.batch_due(20.0) and run.batch_due(23.0)


@pytest.mark.unit
def test_backlog_over_a_mosaic_is_spread_over_time_not_cut_to_the_tail():
    """Модель думала 15 с: в пачке 12 из 15 вырезок - с первой по последнюю, без повторов (стенд 17.12 21:35Z)."""
    run = ob.Observation("курит?", seconds=45.0)
    for t in range(12, 27):
        run.add(_sample(t))
    batch = run.take_batch(27.0)
    times = [s.t for s in batch]
    assert len(times) == ob.BATCH_MAX and times[0] == 12.0 and times[-1] == 26.0
    assert times == sorted(set(times)) and max(b - a for a, b in zip(times, times[1:])) <= 2.0
    assert run.pending() == []


@pytest.mark.unit
def test_end_of_window_sends_the_rest_and_then_is_done():
    run = ob.Observation("курит?", seconds=20.0)
    for t in range(0, 15):
        run.add(_sample(t))
    run.take_batch(12.0)
    run.add(_sample(19))
    assert not run.done(20.0) and run.batch_due(20.0)
    run.take_batch(20.0)
    assert run.done(20.0)


@pytest.mark.unit
def test_first_yes_wins_and_ends_early():
    run = ob.Observation("курит?", seconds=45.0)
    run.record(ob.Verdict(ob.ANSWER_NO, None, "стоит с ключом", 0))
    assert not run.done(12.0)
    run.record(ob.Verdict(ob.ANSWER_YES, 17.0, "подносит сигарету ко рту", 1))
    assert run.done(24.0)
    result = run.result()
    assert result["answer"] == ob.ANSWER_YES and result["at_s"] == 17.0
    assert result["evidence"] == "подносит сигарету ко рту" and result["batches"] == 2


@pytest.mark.unit
def test_no_beats_unclear_and_unclear_is_the_default():
    run = ob.Observation("курит?")
    run.record(ob.Verdict(ob.ANSWER_UNCLEAR, None, "спиной", 0))
    run.record(ob.Verdict(ob.ANSWER_NO, 30.0, "работает ключом", 1))
    assert run.result()["answer"] == ob.ANSWER_NO and run.result()["at_s"] == 30.0
    empty = ob.Observation("курит?")
    assert empty.result()["answer"] == ob.ANSWER_UNCLEAR and empty.result()["at_s"] is None


# ---------------------------------------------------------------- модель


@pytest.mark.unit
def test_prompt_names_the_marks_and_the_question():
    text = ob.prompt("Курит ли человек?", [0, 1, 2])
    assert "Курит ли человек?" in text and "(0, 1, 2)" in text and "answer=yes" in text


@pytest.mark.unit
def test_verdict_is_parsed_and_frame_must_be_a_mark():
    good = ob.parse_verdict(json.dumps({"answer": "YES", "frame": 17, "evidence": "  дым  у рта "}), [12, 17], 1)
    assert (good.answer, good.frame_t, good.evidence, good.batch) == ("yes", 17.0, "дым у рта", 1)
    stray = ob.parse_verdict(json.dumps({"answer": "no", "frame": 99, "evidence": "нет"}), [12, 17], 0)
    assert stray.frame_t is None and stray.answer == "no"


@pytest.mark.unit
@pytest.mark.parametrize("text", ["не json", "[1, 2]", json.dumps({"answer": "может быть", "evidence": "?"})])
def test_broken_answers_are_unclear(text):
    assert ob.parse_verdict(text, [0], 0).answer == ob.ANSWER_UNCLEAR


@pytest.mark.unit
@pytest.mark.parametrize("given, used", [(None, 45.0), ("x", 45.0), (3, 10.0), (60, 60.0), (500, 90.0)])
def test_seconds_are_clamped(given, used):
    assert ob.clamp_seconds(given) == used


# ---------------------------------------------------------------- мозаика


@pytest.mark.unit
def test_mosaic_has_the_grid_size_and_marks():
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    frame = np.full((480, 640, 3), 200, np.uint8)
    crop = ob.encode_crop(frame, (100, 100, 300, 400))
    assert crop is not None
    batch = [ob.Sample(t=float(t), jpeg=crop, kind=ob.KIND_PERSON) for t in range(5)]
    mosaic = ob.build_mosaic(batch)
    image = cv2.imdecode(np.frombuffer(mosaic, np.uint8), cv2.IMREAD_COLOR)
    assert image.shape == (ob.MOSAIC_ROWS * ob.TILE_PX, ob.MOSAIC_COLS * ob.TILE_PX, 3)
    assert ob.build_mosaic([]) is None


@pytest.mark.unit
def test_crop_is_limited_in_size():
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    frame = np.zeros((720, 1280, 3), np.uint8)
    image = cv2.imdecode(np.frombuffer(ob.encode_crop(frame, None, max_side=640), np.uint8), cv2.IMREAD_COLOR)
    assert max(image.shape[:2]) == 640
