"""Чтение на ходу: когда смотреть, чему верить и что уходит на карту (#7610, п. 4)."""

import math

import pytest

from rob_box_perception import read_text, road_reader, sign_watch
from rob_box_perception.sign_watch import Place, SignWatch

np = pytest.importorskip("numpy")

FOCAL, HEIGHT = 919.0, 720
START = Place(0.0, 0.0, 0.0)


def _sign(text, ahead_m=3.0, right_m=0.0, up_m=0.5, letter_m=0.05):
    """Строка чтения: буква высотой ``letter_m`` на таком расстоянии занимает свою долю кадра."""
    away = math.hypot(ahead_m, right_m, up_m)
    spot = {"ahead_m": ahead_m, "right_m": right_m, "up_m": up_m, "width_m": 0.4, "slope": 0.0}
    return {
        "text": text,
        "place": "",
        "box": [0.4, 0.4, 0.6, 0.5],
        "letter": letter_m * FOCAL / away / HEIGHT,
        "spot": spot,
    }


def _looks(watch, *looks):
    """Взгляды ``(место, надписи)`` один за другим; что на каждом сошлось."""
    return [
        [row["text"] for row in watch.looked(place, sign_watch.LOOK_EVERY_S * number, rows, FOCAL, HEIGHT)]
        for number, (place, rows) in enumerate(looks)
    ]


# --- когда смотреть ---


@pytest.mark.unit
def test_it_looks_while_the_robot_moves_and_rests_when_it_stands():
    watch, looked = SignWatch(), []
    for second in range(60):
        place = Place(0.3 * min(second, 20), 0.0, 0.0)  # двадцать секунд едет, дальше стоит
        if watch.wants(place, float(second)):
            watch.looked(place, float(second), [], FOCAL, HEIGHT)
            looked.append(second)
    assert looked[:6] == [0, 4, 8, 12, 16, 20], "раз в четыре секунды: за это время робот проезжает метр"
    assert looked[6:] == [24], "стоит - второй взгляд с того же места, и хватит"


@pytest.mark.unit
def test_it_does_not_look_while_the_robot_spins():
    watch = SignWatch()
    assert watch.wants(START, 0.0)
    assert not watch.wants(Place(0.0, 0.0, 0.4), 1.0), "кадр в развороте смазан"
    assert watch.wants(Place(0.0, 0.0, 0.45), 2.0)


@pytest.mark.unit
def test_a_turn_on_the_spot_is_a_new_view():
    watch = SignWatch()
    for second in (0.0, 3.0):
        watch.looked(START, second, [], FOCAL, HEIGHT)
    assert not watch.wants(START, 10.0)
    assert not watch.wants(Place(0.1, 0.0, 0.1), 11.0), "шум одометрии - не езда"
    assert watch.wants(Place(0.0, 0.0, math.pi / 2), 20.0)


# --- чему верить ---


@pytest.mark.unit
def test_two_looks_must_agree():
    watch = SignWatch()
    ahead = Place(0.9, 0.0, 0.0)
    assert _looks(watch, (START, [_sign("СКЛАД")]), (ahead, [_sign("СКЛАД", ahead_m=2.1)])) == [[], ["СКЛАД"]]


@pytest.mark.unit
@pytest.mark.parametrize(
    "second",
    [
        _sign("ВЫХОД", ahead_m=2.1),  # прочёл иначе: телевизор, отражение, догадка
        _sign("СКЛАД", ahead_m=2.1, right_m=1.0),  # то же слово на другом месте
        _sign("СКЛАД", ahead_m=3.0),  # едет вместе с роботом: надпись на самом роботе или стекле
        _sign("СКЛАД", ahead_m=2.1, up_m=1.2),
    ],
)
def test_what_does_not_agree_stays_off_the_map(second):
    assert _looks(SignWatch(), (START, [_sign("СКЛАД")]), (Place(0.9, 0.0, 0.0), [second])) == [[], []]


@pytest.mark.unit
def test_numbers_must_agree_to_the_digit():
    watch, ahead = SignWatch(), Place(0.9, 0.0, 0.0)
    looks = [(START, [_sign("201 АУДИТОРИЯ")]), (ahead, [_sign("207 АУДИТОРИЯ", ahead_m=2.1)])]
    assert _looks(watch, *looks) == [[], []], "одна буква - ошибка, одна цифра - другой кабинет"


@pytest.mark.unit
def test_from_afar_it_trusts_the_number_and_the_caption_later():
    watch = SignWatch()
    looks = [
        (START, [_sign("201", ahead_m=5.0)]),
        (Place(0.9, 0.0, 0.0), [_sign("201 АУДИТОРИЯ", ahead_m=4.1)]),
        (Place(1.8, 0.0, 0.0), [_sign("201 АУДИТОРИЯ", ahead_m=3.2)]),
        (Place(2.7, 0.0, 0.0), [_sign("201", ahead_m=2.3)]),
    ]
    assert _looks(watch, *looks) == [[], ["201"], ["201 АУДИТОРИЯ"], ["201"]]


@pytest.mark.unit
def test_a_torn_word_is_made_whole():
    """Косяк двери закрыл начало таблички, а издали робот видел её всю."""
    looks = [
        (START, [_sign("ДЕКАНАТ", ahead_m=5.0)]),
        (Place(0.9, 0.0, 0.0), [_sign("НАТ", ahead_m=4.1)]),
        (Place(1.8, 0.0, 0.0), [_sign("НАТ", ahead_m=3.2)]),
    ]
    assert _looks(SignWatch(), *looks) == [[], ["ДЕКАНАТ"], ["ДЕКАНАТ"]]


@pytest.mark.unit
def test_a_number_is_never_completed():
    """Стрелку у «201-212» раз прочли единицей: дальше два чистых взгляда - и на карте настоящий номер."""
    looks = [
        (START, [_sign("201-2121", ahead_m=5.0)]),
        (Place(0.9, 0.0, 0.0), [_sign("201-212", ahead_m=4.1)]),
        (Place(1.8, 0.0, 0.0), [_sign("201-212", ahead_m=3.2)]),
    ]
    assert _looks(SignWatch(), *looks) == [[], [], ["201-212"]]


@pytest.mark.unit
def test_a_letter_not_made_out_is_taken_from_the_other_look():
    looks = [(START, [_sign("СТОЛОВАЯ")]), (Place(0.9, 0.0, 0.0), [_sign("СТ?ЛОВАЯ", ahead_m=2.1)])]
    assert _looks(SignWatch(), *looks) == [[], ["СТОЛОВАЯ"]]


@pytest.mark.unit
def test_papers_and_screens_are_not_plates():
    """Письмо на столе и телефон в руках: буквы меньше двух сантиметров робот на карту не кладёт."""
    small = [
        (Place(0.9 * step, 0.0, 0.0), [_sign("Дорогая Маша", 3.0 - 0.9 * step, letter_m=0.008)]) for step in range(3)
    ]
    assert _looks(SignWatch(), *small) == [[], [], []]


@pytest.mark.unit
def test_a_sign_without_a_place_is_not_for_the_map():
    row = {**_sign("СКЛАД"), "spot": {"trouble": "видна не вся"}}
    assert _looks(SignWatch(), (START, [row]), (START, [dict(row)])) == [[], []]


@pytest.mark.unit
def test_a_sign_seen_edge_on_is_not_trusted():
    """Вдоль стены от «СТОЛОВАЯ» видно «ТОЛОВ», и так - с двух взглядов подряд."""
    rows = [_sign("ТОЛОВ"), _sign("ТОЛОВ", ahead_m=2.1)]
    for row in rows:
        row["spot"]["slope"] = None
    assert _looks(SignWatch(), (START, rows[:1]), (Place(0.9, 0.0, 0.0), rows[1:])) == [[], []]


@pytest.mark.unit
def test_an_old_look_does_not_confirm():
    watch = SignWatch()
    watch.looked(START, 0.0, [_sign("СКЛАД")], FOCAL, HEIGHT)
    assert watch.looked(START, sign_watch.REMEMBER_S + 1.0, [_sign("СКЛАД")], FOCAL, HEIGHT) == []


# --- шаг потока ---


class _Road:
    """Робот едет вдоль стены с табличкой в десяти метрах; камера, читалка и тема - заглушки."""

    def __init__(self, speed=0.3, stop_at=60.0):
        self.now, self.speed, self.stop_at = 0.0, speed, stop_at
        self.opened, self.closed, self.published, self.said, self.working = 0, 0, [], [], False
        self.reader = road_reader.RoadReader(
            place=self.place,
            open_eyes=self._open,
            camera=lambda frame_id: read_text.RigidTransform((0.0, 0.0, 0.5), (-0.5, 0.5, -0.5, 0.5)),
            read=self.read,
            publish=lambda request_id, body: self.published.append((request_id, body)),
            busy=lambda: self.working,
            log=self.said.append,
            clock=lambda: self.now,
        )

    def place(self):
        return Place(self.speed * min(self.now, self.stop_at), 0.0, 0.0)

    def _open(self):
        self.opened += 1
        return self

    def view(self):
        depth = np.full((HEIGHT, 1280), int((10.0 - self.place().x) * 1000), np.uint16)
        return read_text.View(
            np.zeros((HEIGHT, 1280, 3), np.uint8), self.now, "camera", depth, (FOCAL, FOCAL, 640.0, 360.0), "ok"
        )

    def close(self):
        self.closed += 1

    def read(self, rgb):
        away = 10.0 - self.place().x
        half = 0.3 * FOCAL / away / 1280
        return [
            {
                "text": "СКЛАД",
                "place": "",
                "box": [0.5 - half, 0.45, 0.5 + half, 0.55],
                "letter": 0.1 * FOCAL / away / HEIGHT,
            }
        ]

    def ride(self, seconds):
        for _ in range(int(seconds * 2)):
            self.reader.step()
            self.now += 0.5
        return self


@pytest.mark.unit
def test_what_it_reads_on_the_way_goes_to_the_topic_of_readings():
    road = _Road().ride(13)
    request_id, body = road.published[0]
    assert request_id.startswith("way-") and body["ok"] is True and body["own"] is True
    [row] = body["texts"]
    assert row["text"] == "СКЛАД" and row["spot"]["ahead_m"] == pytest.approx(10.0 - 0.3 * body["stamp"], abs=0.01)
    assert len(road.published) == 3 and road.said == ["чтение на ходу: «СКЛАД»"], "в журнал - один раз"


@pytest.mark.unit
def test_the_camera_is_let_go_when_the_robot_stands():
    road = _Road(stop_at=6.0).ride(40)
    assert (road.opened, road.closed) == (1, 1)
    road.speed, road.stop_at = 0.1, 100.0
    road.ride(10)
    assert road.opened == 2


@pytest.mark.unit
def test_it_waits_while_the_robot_answers():
    road = _Road()
    road.working = True
    road.ride(10)
    assert road.opened == 0 and road.published == []


@pytest.mark.unit
def test_without_odometry_it_does_not_look():
    road = _Road()
    road.reader._place = lambda: None
    assert road.ride(5).opened == 0
