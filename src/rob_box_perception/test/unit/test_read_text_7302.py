"""«Что тут написано?»: разбор ответа модели, самый резкий кадр, отказы (#7302)."""

import json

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
    def __init__(self, calls=1):
        self.calls = calls

    def try_acquire(self, now):
        self.calls -= 1
        return self.calls >= 0


def _picture(blur=0):
    """Кадр с буквами; ``blur`` - смаз по горизонтали, пикселей."""
    rgb = np.full((720, 1280, 3), 200, np.uint8)
    cv2.putText(rgb, "EXIT 214", (300, 400), cv2.FONT_HERSHEY_SIMPLEX, 4.0, (10, 10, 10), 8)
    return cv2.blur(rgb, (blur, 1)) if blur else rgb


def _reader(answer, pictures, budget=None, model=True):
    """Чтение на заготовленных кадрах: каждый опрос камеры - следующий кадр, последний повторяется."""
    clock, asked, feed = _Clock(), [], list(pictures)

    def frame():
        if not feed:
            return None
        index = min(int(clock.t / 0.2), len(feed) - 1)
        return feed[index], (1280, 720), float(index)

    def describe(jpeg, prompt, schema):
        asked.append((jpeg, prompt, schema))
        if isinstance(answer, Exception):
            raise answer
        return answer if isinstance(answer, str) else json.dumps(answer, ensure_ascii=False)

    reader = read_text.TextReader(
        frame=frame,
        describe=describe if model else None,
        budget=budget or _Budget(),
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
        {"text": "Осторожно, ступенька", "place": "табличка на стене", "box": [0.313, 0.093, 0.499, 0.24]}
    ]
    _jpeg, prompt, schema = asked[0]
    assert "«табличка на стене»" in prompt and schema is read_text.SCHEMA
    saved = json.loads((archive.dir / "result.json").read_text(encoding="utf-8"))
    assert saved["texts"] == result["texts"] and saved["id"] == archive.dir.name
    assert (archive.dir / "frame.jpg").read_bytes()[:2] == b"\xff\xd8"


@pytest.mark.unit
def test_the_whole_frame_goes_to_the_model():
    reader, asked = _reader({"texts": []}, [_picture()])
    reader.run({}, None)
    sent = cv2.imdecode(np.frombuffer(asked[0][0], np.uint8), cv2.IMREAD_COLOR)
    assert sent.shape[:2] == (720, 1280), "уменьшенный кадр теряет мелкие буквы"


@pytest.mark.unit
def test_the_sharpest_frame_is_read():
    blurred, sharp = _picture(blur=25), _picture()
    reader, _asked = _reader({"texts": []}, [blurred, blurred, sharp, blurred])
    result = reader.run({}, None)
    assert result["stamp"] == 2.0 and result["frames"] == 4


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
