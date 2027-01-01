"""«Что тут написано?»: резкие кадры, два чтения, разбор ответа модели, отказы (#7302)."""

import json
import math
import threading

import pytest

from rob_box_perception import read_text
from rob_box_perception.observe_runner import REASON_BUDGET, REASON_CAMERA_SILENT, REASON_NO_MODEL, Archive

np = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")

SIGN = {"text": "Осторожно, ступенька", "place": "табличка на стене", "box": [313, 93, 499, 240]}


class _Clock:
    """Часы чтения: ``sleep`` двигает время."""

    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.t += seconds


class _Budget:
    def __init__(self, calls=read_text.READINGS):
        self.calls = calls

    def try_acquire(self, now):
        self.calls -= 1
        return self.calls >= 0


def _picture(blur=0):
    """Кадр с буквами; ``blur`` - смаз по горизонтали, пикселей."""
    rgb = np.full((720, 1280, 3), 200, np.uint8)
    cv2.putText(rgb, "EXIT 214", (300, 400), cv2.FONT_HERSHEY_SIMPLEX, 4.0, (10, 10, 10), 8)
    return cv2.blur(rgb, (blur, 1)) if blur else rgb


def _reader(answer, pictures, budget=None, model=True, own=None):
    """Чтение на заготовленных кадрах: каждый опрос камеры - следующий кадр, последний повторяется.

    ``answer`` - ответ модели на любой кадр; список - по ответу на вызов.
    """
    clock, asked, feed = _Clock(), [], list(pictures)
    replies, turn = answer if isinstance(answer, list) else [answer] * read_text.READINGS, threading.Lock()

    def view():
        if not feed:
            return None
        index = min(int(clock.t / 0.2), len(feed) - 1)
        return read_text.View(feed[index], float(index))

    def describe(jpeg, prompt, schema):
        with turn:
            reply = replies[len(asked)]
            asked.append((jpeg, prompt, schema))
        if isinstance(reply, Exception):
            raise reply
        return reply if isinstance(reply, str) else json.dumps(reply, ensure_ascii=False)

    reader = read_text.TextReader(
        view=view,
        describe=describe if model else None,
        budget=budget or _Budget(),
        own=own,
        clock=clock.now,
        sleep=clock.sleep,
        wall=lambda: 1_000.0,
        log=lambda line: None,
    )
    return reader, asked


@pytest.mark.unit
def test_signs_come_with_their_place_and_box(tmp_path):
    reader, asked = _reader({"texts": [SIGN]}, [_picture()])
    archive = Archive(str(tmp_path), "read", 1_000.0)
    result = reader.run({"what": "табличка на  стене"}, archive)
    assert result["ok"] is True and result["reason"] == ""
    assert result["texts"] == [
        {
            "text": "Осторожно, ступенька",
            "place": "табличка на стене",
            "box": [0.313, 0.093, 0.499, 0.24],
            "spot": {"trouble": "как стоит камера, неизвестно"},
        }
    ]
    _jpeg, prompt, schema = asked[0]
    assert "«табличка на стене»" in prompt and schema is read_text.SCHEMA
    saved = json.loads((archive.dir / "result.json").read_text(encoding="utf-8"))
    assert saved["texts"] == result["texts"] and saved["id"] == archive.dir.name
    assert (archive.dir / "frame.jpg").read_bytes()[:2] == b"\xff\xd8"


@pytest.mark.unit
def test_the_whole_frame_goes_to_the_model_enlarged():
    reader, asked = _reader({"texts": []}, [_picture()])
    reader.run({}, None)
    for jpeg, _prompt, _schema in asked:
        sent = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        assert sent.shape[:2] == (1440, 2560), "мелкую надпись модель читает на увеличенном кадре"


@pytest.mark.unit
def test_the_two_sharpest_frames_are_read():
    blurred, softer, sharp = _picture(blur=25), _picture(blur=3), _picture()
    reader, asked = _reader({"texts": []}, [blurred, softer, sharp, blurred])
    result = reader.run({}, None)
    assert result["stamp"] == 2.0 and result["frames"] == 4, "место надписи - по самому резкому"
    assert {jpeg for jpeg, _prompt, _schema in asked} == {read_text.enlarged(softer), read_text.enlarged(sharp)}


@pytest.mark.unit
def test_only_what_both_readings_saw_is_told():
    poster = {"text": "ЭКОЛОГИЯ ТЕПЛОГО ТАЗА", "place": "плакат", "box": [800, 0, 860, 20]}
    other = {**poster, "text": "Семинар по А?"}
    reader, asked = _reader([{"texts": [SIGN, poster]}, {"texts": [SIGN, other]}], [_picture()])
    result = reader.run({}, None)
    assert [row["text"] for row in result["texts"]] == ["Осторожно, ступенька"] and len(asked) == 2


@pytest.mark.unit
@pytest.mark.parametrize("failure", [TimeoutError("20 s"), "Надписей не вижу"])
def test_one_reading_is_better_than_none(failure):
    reader, _asked = _reader([failure, {"texts": [SIGN]}], [_picture()])
    result = reader.run({}, None)
    assert result["ok"] is True and [row["text"] for row in result["texts"]] == ["Осторожно, ступенька"]


@pytest.mark.unit
def test_the_last_paid_call_of_the_hour_still_reads():
    reader, asked = _reader({"texts": [SIGN]}, [_picture()], budget=_Budget(calls=1))
    assert reader.run({}, None)["ok"] is True and len(asked) == 1


@pytest.mark.unit
def test_no_signs_is_an_answer_and_not_a_failure():
    reader, _asked = _reader({"texts": []}, [_picture()])
    result = reader.run({}, None)
    assert result["ok"] is True and result["texts"] == []


@pytest.mark.unit
@pytest.mark.parametrize(
    ("answer", "reason"),
    [
        (TimeoutError("20 s"), read_text.REASON_MODEL_FAILED),
        ("Надписей не вижу", read_text.REASON_BAD_ANSWER),
        ({"answer": "yes"}, read_text.REASON_BAD_ANSWER),
    ],
)
def test_a_failed_model_is_not_an_empty_wall(answer, reason):
    reader, _asked = _reader(answer, [_picture()])
    result = reader.run({}, None)
    assert result["ok"] is False and result["reason"] == reason and "texts" not in result


@pytest.mark.unit
def test_refusals_before_the_model():
    silent, asked = _reader({"texts": [SIGN]}, [])
    assert silent.run({}, None)["reason"] == REASON_CAMERA_SILENT and asked == []
    spent, asked = _reader({"texts": [SIGN]}, [_picture()], budget=_Budget(calls=0))
    assert spent.run({}, None)["reason"] == REASON_BUDGET and asked == []
    keyless, _asked = _reader({"texts": [SIGN]}, [_picture()], model=False)
    assert keyless.run({}, None)["reason"] == REASON_NO_MODEL


OWN = {"text": "Осторожно, ступенька", "place": "", "box": [0.313, 0.093, 0.499, 0.24]}


@pytest.mark.unit
@pytest.mark.parametrize(
    "trouble",
    [
        {"answer": TimeoutError("20 s")},
        {"answer": {"texts": []}, "budget": _Budget(calls=0)},
        {"answer": {"texts": []}, "model": False},
    ],
)
def test_without_the_cloud_it_reads_by_itself(trouble):
    """Нет сети, потолок вызовов, режим приватности: два резких кадра читает своя читалка, надпись - с местом."""
    seen = []
    pictures = [_picture(blur=25), _picture(blur=3), _picture()]
    reader, _asked = _reader(pictures=pictures, own=lambda rgb: seen.append(rgb) or [dict(OWN)], **trouble)
    result = reader.run({}, None)
    assert result["ok"] is True and result["own"] is True and result["stamp"] == 2.0
    assert [(row["text"], row["spot"]) for row in result["texts"]] == [
        ("Осторожно, ступенька", {"trouble": "как стоит камера, неизвестно"})
    ]
    assert {id(rgb) for rgb in seen} == {id(pictures[1]), id(pictures[2])}


@pytest.mark.unit
def test_its_own_readings_are_compared_too():
    said = [[dict(OWN), {**OWN, "text": "Склад", "box": [0.7, 0.7, 0.8, 0.8]}], [dict(OWN)]]
    reader, _asked = _reader(TimeoutError("20 s"), [_picture(), _picture(blur=3)], own=lambda rgb: said.pop())
    assert [row["text"] for row in reader.run({}, None)["texts"]] == ["Осторожно, ступенька"]


@pytest.mark.unit
def test_the_answer_of_the_cloud_comes_first():
    reader, _asked = _reader({"texts": []}, [_picture()], own=lambda rgb: pytest.fail("облако ответило"))
    assert reader.run({}, None)["texts"] == []


def _broken(rgb):
    raise RuntimeError("модель не открылась")


@pytest.mark.unit
@pytest.mark.parametrize("own", [lambda rgb: None, _broken])
def test_a_broken_reader_leaves_the_refusal_of_the_cloud(own):
    reader, _asked = _reader(TimeoutError("20 s"), [_picture()], own=own)
    result = reader.run({}, None)
    assert result["ok"] is False and result["reason"] == read_text.REASON_MODEL_FAILED


@pytest.mark.unit
def test_answer_is_cleaned():
    listed = [
        SIGN,
        dict(SIGN),
        {"text": " Склад   №\n3 ", "place": "дверь", "box": [10, 10, 5, 20]},
        {"text": "???", "place": "лист", "box": [0, 0, 10, 10]},
        {"text": "", "place": "лист", "box": [0, 0, 10, 10]},
        {"text": "За краем", "place": "полка", "box": [900, 900, 1200, 1100]},
        "не надпись",
    ]
    texts = read_text.parse_texts(json.dumps({"texts": listed}))
    assert [row["text"] for row in texts] == ["Осторожно, ступенька", "Склад № 3", "За краем"]
    assert texts[1]["box"] is None, "рамка кривая - надпись остаётся, места у неё нет"
    assert texts[2]["box"] == [0.9, 0.9, 1.0, 1.0]


@pytest.mark.unit
def test_a_shop_window_is_cut_to_the_limit():
    many = [{"text": f"Цена {number}", "place": "ценник", "box": [0, 0, 10, 10]} for number in range(50)]
    assert len(read_text.parse_texts(json.dumps({"texts": many}))) == read_text.TEXTS_MAX


@pytest.mark.unit
def test_prompt_without_a_wish_asks_for_everything():
    assert "Человек спросил" not in read_text.prompt("  ")
    assert "ровно те буквы" in read_text.prompt(), "без этого модель читала «Аптечка» как «Аптека» (проба 26.12)"


FOCAL = 919.0
K = (FOCAL, FOCAL, 640.0, 360.0)
#: Табличка посередине кадра: 200 пикселей в ширину.
MIDDLE = [540 / 1280, 310 / 720, 740 / 1280, 410 / 720]


def _camera(tilt_deg=0.0):
    """Камера на роботе, задранная на ``tilt_deg``: кадр REP-103 в ``base_link``, как в URDF."""
    half = math.radians(-tilt_deg) / 2.0
    sin, cos = math.sin(half), math.cos(half)
    x, y, z, w = -0.5, 0.5, -0.5, 0.5
    turned = (cos * x + sin * z, cos * y + sin * w, cos * z - sin * x, cos * w - sin * y)  # поворот вокруг y робота
    return read_text.RigidTransform((-0.108, 0.0, 0.457), turned)


LEVEL, TILTED = _camera(), _camera(15.0)


def _wall(ahead_m, slope=0.0, noise_m=0.0, camera=LEVEL):
    """Глубина отвесной стены, мм: до неё ``ahead_m`` по полу, на метр вправо она дальше на ``slope`` метров."""
    rows, columns = np.mgrid[0:720, 0:1280].astype(np.float64)
    ray = np.stack([(columns - K[2]) / FOCAL, (rows - K[3]) / FOCAL, np.ones_like(rows)])
    ahead, right, _up = (np.tensordot(np.asarray(row), ray, axes=1) for row in read_text.level_of(camera))
    depth = ahead_m / (ahead - slope * right)
    if noise_m:
        depth = depth + np.random.default_rng(7).normal(0.0, noise_m, depth.shape)
    return (depth * 1000.0).astype(np.uint16)


def _view(depth_mm, status="ok"):
    return read_text.View(np.zeros((720, 1280, 3), np.uint8), 1.0, "optical", depth_mm, K, status)


@pytest.mark.unit
def test_the_spot_of_a_sign_comes_from_depth():
    spot = read_text.spot_of(_view(_wall(2.0)), [840 / 1280, 310 / 720, 1040 / 1280, 410 / 720], LEVEL)
    assert spot["ahead_m"] == pytest.approx(2.0, abs=0.01)
    assert spot["right_m"] == pytest.approx(300 * 2.0 / FOCAL, abs=0.01)
    assert spot["width_m"] == pytest.approx(200 * 2.0 / FOCAL, abs=0.01)
    assert (spot["up_m"], spot["slope"]) == (pytest.approx(0.0, abs=0.01), pytest.approx(0.0, abs=0.02))


@pytest.mark.unit
@pytest.mark.parametrize("ahead_m", [1.4, 2.0, 3.0])
def test_a_tilted_camera_does_not_move_a_high_sign(ahead_m):
    """Камера робота задрана на 15°: табличка в 0,9 м над ней остаётся на своей стене и высоте с любого места."""
    ahead, _right, up = read_text.level_of(TILTED)
    ray = next(
        (0.0, (row - K[3]) / FOCAL, 1.0)
        for row in range(720)
        if _dot(up, (0.0, (row - K[3]) / FOCAL, 1.0)) / _dot(ahead, (0.0, (row - K[3]) / FOCAL, 1.0)) <= 0.9 / ahead_m
    )
    middle = (ray[1] * FOCAL + K[3]) / 720
    box = [600 / 1280, middle - 0.02, 680 / 1280, middle + 0.02]
    spot = read_text.spot_of(_view(_wall(ahead_m, camera=TILTED)), box, TILTED)
    assert spot["ahead_m"] == pytest.approx(ahead_m, abs=0.02) and spot["up_m"] == pytest.approx(0.9, abs=0.03)


def _dot(one, other):
    return sum(left * right for left, right in zip(one, other))


@pytest.mark.unit
@pytest.mark.parametrize("camera", [LEVEL, TILTED], ids=["ровно", "задрана"])
@pytest.mark.parametrize("slope", [-1.0, -0.5, 0.36, 1.0])
def test_the_turn_of_a_sign_is_measured_through_stereo_noise(slope, camera):
    """Шум 2 см на каждом пикселе; ``slope=1`` - табличка повёрнута на 45°."""
    spot = read_text.spot_of(_view(_wall(1.5, slope, noise_m=0.02, camera=camera)), MIDDLE, camera)
    assert spot["slope"] == pytest.approx(slope, abs=0.06)


@pytest.mark.unit
def test_a_hand_in_front_of_the_wall_does_not_turn_the_sign():
    depth = _wall(1.5, 0.36, noise_m=0.01)
    depth[300:420, 690:760] = 1200
    spot = read_text.spot_of(_view(depth), MIDDLE, LEVEL)
    assert spot["slope"] == pytest.approx(0.36, abs=0.1)


@pytest.mark.unit
def test_a_far_small_label_has_a_spot_but_no_turn():
    spot = read_text.spot_of(_view(_wall(2.0)), [630 / 1280, 350 / 720, 660 / 1280, 370 / 720], LEVEL)
    assert spot["width_m"] < read_text.PLANE_MIN_WIDTH_M and spot["slope"] is None


@pytest.mark.unit
def test_without_depth_box_or_camera_the_reason_is_named():
    assert read_text.spot_of(_view(np.zeros((720, 1280), np.uint16)), MIDDLE, LEVEL) == {"trouble": "depth_invalid"}
    assert read_text.spot_of(_view(None, "depth_out_of_sync"), MIDDLE, LEVEL) == {"trouble": "depth_out_of_sync"}
    assert read_text.spot_of(_view(_wall(2.0)), None, LEVEL) == {"trouble": "нет рамки"}
    assert read_text.spot_of(_view(_wall(2.0)), MIDDLE, None) == {"trouble": "как стоит камера, неизвестно"}


@pytest.mark.unit
@pytest.mark.parametrize("box", [[0, 485, 147, 625], [870, 514, 1000, 593], [400, 0, 600, 60], [400, 930, 600, 1000]])
def test_a_sign_cut_by_the_frame_is_told_so_and_gets_no_spot(box):
    """Стенд 27.12: «УЧЕБНЫЙ КОРПУС» за краем кадра прочёлся как «БОКС Й КОРПУС» и лёг на карту."""
    cut = {"text": "БОКС Й КОРПУС", "place": "табличка на стене", "box": box}
    reader, _asked = _reader({"texts": [cut, SIGN]}, [_picture()])
    seen, whole = reader.run({}, None)["texts"]
    assert (seen["place"], seen["spot"]) == ("табличка на стене, видна не вся", {"trouble": "видна не вся"})
    assert whole["place"] == SIGN["place"]


@pytest.mark.unit
def test_depth_that_comes_after_its_frame_is_used():
    """Глубина может прийти позже кадра: последний ответ камеры о том же кадре - с ней."""
    rgb, polls = _picture(), []

    def view():
        polls.append(None)
        late = len(polls) >= 4
        return read_text.View(rgb, 5.0, "optical", _wall(2.0), K, "ok") if late else read_text.View(rgb, 5.0, "optical")

    clock = _Clock()
    reader = read_text.TextReader(
        view=view,
        describe=lambda jpeg, prompt, schema: json.dumps({"texts": [SIGN]}),
        budget=_Budget(),
        camera={"optical": LEVEL}.get,
        clock=clock.now,
        sleep=clock.sleep,
        wall=lambda: 1_000.0,
        log=lambda line: None,
    )
    result = reader.run({}, None)
    assert result["frames"] == 1 and result["texts"][0]["spot"]["ahead_m"] == pytest.approx(2.0, abs=0.01)
