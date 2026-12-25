"""Какой снимок Предмета показать облачной модели и что передать слою карты (ADR-0169 §3, #4369)."""

from __future__ import annotations

import json
import math
import time
from dataclasses import asdict, replace
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")

from rob_box_core import persona  # noqa: E402

from rob_box_nav_common import map_layer_status  # noqa: E402
from rob_box_perception import camera_frame, item_portrait  # noqa: E402
from rob_box_perception.gaze import Frame  # noqa: E402
from rob_box_perception.map_layer import CONFIRMED, GONE, MapItem, portraits  # noqa: E402
from rob_box_perception.map_layer.model import Portrait  # noqa: E402

W, H = 1280, 720
BLACK = np.zeros((H, W, 3), dtype=np.uint8)
HERE = (0.0, 0.0, 0.0)
#: Кадр детектора на роботе — раз в столько секунд.
STEP = 0.5
HOUR = 3600.0
SAID = '{"matches_class": "yes", "features": ["рыжая обивка"], "nickname": "Рыжик"}'

COUCH = MapItem("a1b2c3d4-e5", "couch", CONFIRMED, x=2.0, y=0.0, extent_m=0.8, hits=9, first_seen=1.0, last_seen=2.0)
CHAIR = replace(COUCH, item_id="b2c3d4e5-f6", class_name="chair", y=1.2)


def _seen(**fields):
    """Наблюдение детектора: диван в двух метрах, посередине кадра."""
    couch = {
        "class_name": "couch",
        "bbox_cx_px": 640.0,
        "bbox_cy_px": 360.0,
        "bbox_w_px": 400.0,
        "bbox_h_px": 320.0,
        "distance_m": 2.0,
        "position": (0.0, 0.0, 2.0),
        "position_map": (2.0, 0.0, 0.4),
    }
    return {**couch, **fields}


def _seen_chair(**fields):
    chair = {"class_name": "chair", "bbox_cx_px": 250.0, "bbox_w_px": 200.0, "position_map": (2.0, 1.2, 0.4)}
    return _seen(**{**chair, **fields})


def _person(center: float):
    """Человек, как его отдаёт детектор: в долях кадра, и неуверенный тоже."""
    return {"class_name": "person", "bbox_cx": center, "bbox_cy": 0.5, "bbox_w": 0.1, "bbox_h": 0.9, "confidence": 0.2}


def _face(stamp: float, **fields):
    """``Observation`` детектора лиц."""
    second = math.floor(stamp)
    header = SimpleNamespace(stamp=SimpleNamespace(sec=second, nanosec=round((stamp - second) * 1e9)))
    face = {
        "class_name": "face",
        "source": "oak_d",
        "bbox_cx_px": 640.0,
        "bbox_cy_px": 250.0,
        "bbox_w_px": 80.0,
        "bbox_h_px": 100.0,
    }
    return SimpleNamespace(header=header, **{**face, **fields})


def _frame(stamp: float, rgb=BLACK) -> Frame:
    return Frame(rgb, 1.0, 0, 0, W, H, "camera_color_optical_frame", stamp, "oak_d")


def _motley(contrast: int):
    """Пёстрый кадр: чем он контрастнее, тем хуже сжимается."""
    return np.random.default_rng(4369).integers(0, contrast, (H, W, 3), dtype=np.uint8)


def _size(jpeg: bytes) -> tuple:
    """Ширина и высота снимка."""
    height, width, _ = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR).shape
    return width, height


class Eye:
    """Узел детектора без ROS: его часы, детектор лиц, модель, которая говорит ``said``, и что услышал слой."""

    def __init__(self, said=SAID, per_hour: int = 10, start=lambda job: job(), picture=BLACK) -> None:
        self.now = 100.0
        self.said = said
        self.picture = picture
        self.stamps = []
        self.faces = []
        #: Снимок и вопрос о нём.
        self.asked = []
        self.answers = []
        self.journal = []
        self.portraits = item_portrait.ItemPortraits(
            self._describe,
            persona.CallBudget(per_hour),
            self._new_faces,
            lambda text: self.answers.append(portraits.parse(text)),
            self.journal.append,
            clock=lambda: self.now,
            start=start,
        )

    def _describe(self, jpeg, prompt, schema):
        assert schema is portraits.SCHEMA
        self.asked.append((jpeg, prompt))
        if isinstance(self.said, Exception):
            raise self.said
        return self.said

    def _new_faces(self):
        faces, self.faces = self.faces, []
        return faces

    def told(self, *items: MapItem, wanted=None) -> "Eye":
        """Слой рассказал о своих Предметах; не сказано, о каких спросить, — обо всех."""
        ids = [item.item_id for item in items] if wanted is None else [item.item_id for item in wanted]
        self.portraits.on_items(map_layer_status.payload(1.0, "home", True, "", map(asdict, items), ids))
        return self

    def look(self, *observations, camera=HERE, raw=(), step: float = STEP) -> None:
        """Очередной кадр. Его штамп — часы ROS, у камеры они точнее миллисекунды."""
        self.now += step
        self.stamps.append(1797957000.0001234 + self.now)
        self.portraits.look(_frame(self.stamps[-1], self.picture), observations, raw, camera)

    def stare(self, *observations, seconds: float = 3.0, **frame) -> "Eye":
        for _ in range(round(seconds / STEP)):
            self.look(*observations, **frame)
        return self


def test_wanted_couch_is_shown_to_the_model_and_the_layer_hears_the_answer():
    eye = Eye().told(COUCH).stare(_seen())

    ((jpeg, question),) = eye.asked
    assert _size(jpeg) == (500, 400), "рамка и запас по 12,5 % с каждой стороны"
    assert "детектор назвал «диван»" in question
    assert eye.journal == ["[предметы] показываю модели couch a1b2c3d4, снимок 500×400"]
    (answer,) = eye.answers
    said = (answer.item_id, answer.matches_class, answer.features, answer.nickname, answer.trouble)
    assert said == (COUCH.item_id, portraits.YES, ("рыжая обивка",), "Рыжик", "")


@pytest.mark.parametrize("contrast, size", [(1, (480, 384)), (80, (360, 288)), (255, (240, 192))])
def test_photo_for_the_layer_is_the_same_shot_but_smaller(contrast, size):
    """Не больше 50 КБ: пёстрый снимок сжимается хуже и потому берётся ещё мельче."""
    (answer,) = Eye(picture=_motley(contrast)).told(COUCH).stare(_seen()).answers
    assert _size(answer.photo) == size
    assert len(answer.photo) <= 50_000


def test_answer_goes_without_a_photo_that_is_too_heavy(monkeypatch):
    monkeypatch.setattr(item_portrait, "_PHOTO_MAX_BYTES", 100)
    (answer,) = Eye().told(COUCH).stare(_seen()).answers
    assert (answer.nickname, answer.photo) == ("Рыжик", b"")


@pytest.mark.parametrize("verdict", [portraits.NO, portraits.UNSURE])
def test_layer_gets_no_photo_of_a_thing_the_model_did_not_recognize(verdict):
    (answer,) = Eye(json.dumps({"matches_class": verdict})).told(COUCH).stare(_seen()).answers
    assert (answer.matches_class, answer.photo) == (verdict, b"")


def test_layer_recognizes_the_frame_by_the_stamp_of_the_answer():
    """Поза снимка подтверждается по кадру, а он узнаётся точным сравнением штампов двух тем."""
    eye = Eye().told(COUCH).stare(_seen())
    sharp_one = camera_frame.CameraFrame(eye.stamps[1], W, HERE, "ok")
    assert eye.answers[0].stamp == camera_frame.parse(camera_frame.payload(sharp_one)).stamp


def test_question_waits_for_the_face_detector():
    """Лицо на том же кадре детектор лиц найдёт не сразу: у него секунда."""
    eye = Eye().told(COUCH).stare(_seen(), seconds=1.5)
    assert eye.asked == []
    eye.look(_seen())
    assert len(eye.asked) == 1


@pytest.mark.parametrize(
    "fields",
    [
        {"bbox_h_px": 60.0},
        {"distance_m": 4.1},
        {"distance_m": 0.7},
        {"distance_m": -1.0},
        {"bbox_cx_px": 205.0},
        {"bbox_w_px": 1100.0},
        {"position_map": (4.0, 0.0, 0.4)},
        {"position_map": (math.nan, math.nan, math.nan)},
        {"class_name": "chair"},
    ],
    ids=[
        "мелкий",
        "далеко",
        "вплотную",
        "дальность неизвестна",
        "обрезан краем кадра",
        "во весь кадр",
        "другой диван",
        "место неизвестно",
        "другая вещь",
    ],
)
def test_unfit_view_is_not_shown(fields):
    eye = Eye().told(COUCH).stare(_seen(**fields))
    assert eye.asked == []


@pytest.mark.parametrize(
    "frames",
    [
        [{"camera": (0.0, 0.0, 0.3 * turn)} for turn in range(6)],
        [{"camera": None}] * 6,
        [{"step": 2.0}] * 6,
    ],
    ids=["робот поворачивается", "где камера, неизвестно", "кадры редкие"],
)
def test_frame_that_may_be_blurred_is_not_shown(frames):
    eye = Eye().told(COUCH)
    for frame in frames:
        eye.look(_seen(), **frame)
    assert eye.asked == []


def test_couch_waits_until_the_person_steps_aside():
    eye = Eye().told(COUCH).stare(_seen(), raw=[_person(0.5)])
    assert eye.asked == []
    eye.stare(_seen(), raw=[_person(0.9)])
    assert len(eye.asked) == 1


@pytest.mark.parametrize(
    "fields, later, asked",
    [
        ({}, 0.0, 0),
        ({}, 0.9, 0),
        ({"class_name": "person"}, 0.0, 0),
        ({}, 1.2, 1),
        ({"source": "ceiling_camera"}, 0.0, 1),
        ({"bbox_cx_px": 1100.0}, 0.0, 1),
        ({"class_name": "cat"}, 0.0, 1),
    ],
    ids=["лицо", "лицо секундой позже", "человек", "ушли", "другая камера", "лицо в стороне", "кошка"],
)
def test_shot_with_a_face_is_thrown_away(fields, later, asked):
    eye = Eye().told(COUCH).stare(_seen(), seconds=1.0)
    eye.faces = [_face(eye.stamps[-1] + later, **fields)]
    eye.stare(_seen(), seconds=1.0)
    assert len(eye.asked) == asked
    eye.stare(_seen())
    assert len(eye.asked) == 1, "лицо ушло — новый снимок"


def test_biggest_of_the_wanted_is_shown_first():
    eye = Eye().told(COUCH, CHAIR).stare(_seen(bbox_w_px=150.0), _seen_chair())
    assert ["«стул»" in question for _, question in eye.asked] == [True]


def test_view_belongs_to_the_nearest_of_two_couches():
    other = replace(COUCH, item_id="c3d4e5f6-a7", y=0.4)
    eye = Eye().told(other, COUCH).stare(_seen())
    assert eye.answers[0].item_id == COUCH.item_id
    assert Eye().told(other, COUCH, wanted=[other]).stare(_seen()).asked == []


def test_only_wanted_items_that_are_there_are_shown():
    assert Eye().told(COUCH, wanted=()).stare(_seen()).asked == []
    assert Eye().told(replace(COUCH, state=GONE)).stare(_seen()).asked == []


def test_same_couch_is_shown_once_an_hour():
    """Слой берёт ответ, когда робот подтвердит позу, и всё это время числит диван нужным."""
    eye = Eye().told(COUCH).stare(_seen(), seconds=60.0)
    assert len(eye.asked) == 1
    eye.now += HOUR
    eye.stare(_seen())
    assert len(eye.asked) == 2


def test_one_question_at_a_time():
    """Модель думает секунды; узел за это время не ждёт её и второго вопроса не задаёт."""
    jobs = []
    eye = Eye(start=jobs.append).told(COUCH, CHAIR).stare(_seen(), _seen_chair(), seconds=10.0)
    assert (len(jobs), eye.answers) == (1, [])
    jobs.pop()()
    eye.stare(_seen(), _seen_chair())
    assert (len(jobs), [answer.item_id for answer in eye.answers]) == (1, [COUCH.item_id])


def test_hourly_limit_is_told_once():
    eye = Eye(per_hour=1).told(COUCH, CHAIR).stare(_seen(), _seen_chair(), seconds=10.0)
    assert len(eye.asked) == 1
    assert eye.journal[1:] == ["[предметы] потолок 1 вызовов модели в час выбран: остальные позже"]
    eye.now += HOUR
    eye.told(COUCH, CHAIR, wanted=[CHAIR]).stare(_seen(), _seen_chair())
    assert ["«стул»" in question for _, question in eye.asked] == [False, True]


def test_model_is_told_which_nicknames_are_taken():
    """И прежние, и те, что она уже предлагала: слой мог их не взять."""
    named = replace(CHAIR, portrait=Portrait(nickname="Барсик", former=("Мурзик",)))
    eye = Eye().told(COUCH, named, wanted=[COUCH]).stare(_seen())
    eye.now += HOUR
    eye.stare(_seen())
    first, second = [question for _, question in eye.asked]
    assert "заняты: «Барсик», «Мурзик»." in first
    assert "заняты: «Барсик», «Мурзик», «Рыжик»." in second


@pytest.mark.parametrize(
    "said, trouble, quote",
    [
        (TimeoutError("read timed out"), "TimeoutError('read timed out')", ""),
        ("Это диван", "ValueError('в ответе нет JSON')", "; ответ: «Это диван»"),
    ],
    ids=["нет связи", "не по схеме"],
)
def test_layer_and_journal_learn_why_there_is_no_answer(said, trouble, quote):
    eye = Eye(said).told(COUCH).stare(_seen())
    (answer,) = eye.answers
    assert (answer.item_id, answer.trouble) == (COUCH.item_id, f"модель не ответила: {trouble}")
    assert (answer.matches_class, answer.nickname) == (portraits.UNSURE, "")
    assert eye.journal[-1] == f"[предметы] couch a1b2c3d4 не описан: {trouble}{quote}"


def test_layer_of_another_release_is_told_about():
    eye = Eye().told(COUCH)
    eye.portraits.on_items(map_layer_status.payload(1.0, "home", True, "", [{"item_id": "a1"}], ["a1"]))
    eye.portraits.on_items("не json")
    eye.stare(_seen())
    assert eye.asked == []
    (line,) = eye.journal
    assert "слой карты пишет не так, как я читаю" in line


@pytest.mark.parametrize(
    "env, why",
    [
        ({"MINIMAX_API_KEY": "k"}, "FACE_PRIVACY_MODE=(пусто), снимки облаку только при workshop"),
        ({"MINIMAX_API_KEY": "k", "FACE_PRIVACY_MODE": "home"}, "FACE_PRIVACY_MODE=home, снимки облаку только при"),
        ({"FACE_PRIVACY_MODE": "workshop"}, "нет ключа"),
    ],
)
def test_node_says_why_there_will_be_no_nicknames(env, why):
    journal = []
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(info=journal.append))
    assert item_portrait.attach(node, env) is None
    (line,) = journal
    assert line.startswith("[предметы] описаний и кличек не будет: ")
    assert why in line


def test_attached_to_a_live_node(monkeypatch):
    """Настоящие подписки: слой высказался до узла, лица едут очередью, ответ модели — темой."""
    messages = pytest.importorskip("rob_box_perception_msgs.msg")
    rclpy = pytest.importorskip("rclpy")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    asked = []

    def describe(jpeg, prompt, schema):
        asked.append(prompt)
        return SAID

    monkeypatch.setattr(item_portrait.vision_llm, "describer_from_env", lambda env, on_usage: (describe, "проба"))
    context = rclpy.Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    layer, detector = (rclpy.create_node(name, context=context) for name in ("portrait_layer", "portrait_detector"))
    try:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        items = layer.create_publisher(String, map_layer_status.TOPIC, latched)
        items.publish(String(data=map_layer_status.payload(1.0, "home", True, "", [asdict(COUCH)], [COUCH.item_id])))
        faces = layer.create_publisher(messages.Observation, item_portrait.OBSERVATIONS_TOPIC, 10)
        heard = []
        layer.create_subscription(String, portraits.TOPIC, heard.append, 10)
        attached = item_portrait.attach(detector, {"FACE_PRIVACY_MODE": "Workshop"})
        executor.add_node(layer)
        executor.add_node(detector)

        def watch(seconds: float, face: bool) -> None:
            """Смотреть на диван; может быть, на каждом кадре на его фоне лицо."""
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline and not heard:
                now = layer.get_clock().now()
                if face:
                    message = messages.Observation(class_name="face", source="oak_d")
                    message.header.stamp = now.to_msg()
                    message.bbox_cx_px, message.bbox_cy_px = 640.0, 250.0
                    message.bbox_w_px, message.bbox_h_px = 80.0, 100.0
                    faces.publish(message)
                attached.look(_frame(now.nanoseconds * 1e-9), [_seen()], [], HERE)
                executor.spin_once(timeout_sec=0.02)

        watch(3.0, face=True)
        assert asked == []
        watch(20.0, face=False)
        assert len(asked) == 1
        answer = portraits.parse(heard[0].data)
        assert (answer.item_id, answer.nickname) == (COUCH.item_id, "Рыжик")
    finally:
        for node in (layer, detector):
            node.destroy_node()
        rclpy.shutdown(context=context)
