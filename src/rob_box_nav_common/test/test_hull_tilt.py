"""Наклон корпуса по IMU (#6972): порог, стоянка на пороге, уход гироскопа, дыры в данных. ROS не нужен."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from rob_box_nav_common import hull_tilt as ht
from rob_box_nav_common.tf_lookup import NoTransform, RigidTransform

RATE_HZ = 100.0
G = 9.81
AHEAD, LEFT, BACK, RIGHT = np.radians([0.0, 90.0, 180.0, -90.0])
#: Стоя гироскоп робота даёт уход 0.14 °/с и шум 0.1 °/с на ось (замер 30.12.2026).
BIAS, NOISE = math.radians(0.14), math.radians(0.1)


class Ride:
    """Робот с IMU, оси которого совпадают с осями корпуса; углы задаёт проверка."""

    def __init__(self, axes=np.eye(3), bias=0.0, noise=0.0):
        self.tilt = ht.HullTilt(axes)
        self._to_imu = np.linalg.inv(axes)
        self._random = np.random.default_rng(0)
        self._bias, self._noise = bias, noise
        self.now, self.pitch, self.roll = 0.0, 0.0, 0.0

    def go(self, seconds, pitch_deg=None, roll_deg=None, shake_deg=0.0):
        """Ехать ``seconds``, за это время плавно прийти к новым углам; ``shake_deg`` - дрожь хода, °/с."""
        steps = max(1, round(seconds * RATE_HZ))
        goal = [
            now if new is None else math.radians(new) for now, new in ((self.pitch, pitch_deg), (self.roll, roll_deg))
        ]
        turn = (np.array(goal) - (self.pitch, self.roll)) / (steps / RATE_HZ)
        for step in range(steps):
            self.now += 1 / RATE_HZ
            self.pitch += turn[0] / RATE_HZ
            self.roll += turn[1] / RATE_HZ
            jolt = math.radians(shake_deg) * (-1) ** step
            rate = np.array([turn[1], turn[0] + jolt, 0.0]) + self._bias + self._random.normal(0.0, self._noise, 3)
            up = np.array([-math.sin(self.pitch), math.sin(self.roll), 1.0])
            force = up / np.linalg.norm(up) * G
            self.tilt.feed(self.now, self._to_imu @ rate, self._to_imu @ force)

    def lean_deg(self, *azimuths, seconds=0.0):
        """Уклон к каждому азимуту за последние ``seconds``, градусы."""
        return np.degrees(self.tilt.towards(np.array(azimuths), self.now - seconds - 1e-6))


def test_nose_down_lowers_the_front_and_lifts_the_rear():
    ride = Ride()
    ride.go(ht.START_S + 1.0)
    ride.go(0.3, pitch_deg=4.0)
    assert ride.lean_deg(AHEAD, BACK, LEFT, RIGHT) == pytest.approx([4.0, -4.0, 0.0, 0.0], abs=0.2)


def test_left_side_up_lowers_the_right():
    ride = Ride()
    ride.go(ht.START_S + 1.0)
    ride.go(0.3, roll_deg=3.0)
    assert ride.lean_deg(LEFT, RIGHT, AHEAD) == pytest.approx([-3.0, 3.0, 0.0], abs=0.2)


def test_axes_of_the_imu_may_differ_from_the_axes_of_the_hull():
    """Оси оптического кадра камеры на проставке 15° - как на роботе."""
    spacer = math.radians(15.0)
    camera = np.array([[math.cos(spacer), 0, -math.sin(spacer)], [0, 1, 0], [math.sin(spacer), 0, math.cos(spacer)]])
    optical = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    ride = Ride(axes=camera @ optical)
    ride.go(ht.START_S + 1.0)
    ride.go(0.3, pitch_deg=4.0, roll_deg=-2.0)
    assert ride.lean_deg(AHEAD, LEFT) == pytest.approx([4.0, 2.0], abs=0.2)


def test_answer_is_the_worst_lean_since_the_moment():
    """Кадр дальномера копится 0.2 с: клевок, который уже прошёл, в него попал."""
    ride = Ride()
    ride.go(ht.START_S + 1.0)
    ride.go(0.1, pitch_deg=4.0)
    ride.go(0.1, pitch_deg=0.0)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(0.0, abs=0.1)
    assert ride.lean_deg(AHEAD, seconds=0.15)[0] == pytest.approx(4.0, abs=0.2)


def test_a_mount_that_is_not_level_is_level_for_the_robot():
    """Камера стоит на градус косо, пол с уклоном: робот стоит как всегда, и пол под ним - прежний."""
    ride = Ride()
    ride.pitch = math.radians(1.5)
    ride.go(ht.START_S + 1.0)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(0.0, abs=0.01)
    ride.go(0.3, pitch_deg=5.5)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(4.0, abs=0.2)


def test_drift_of_the_gyro_is_not_a_lean():
    ride = Ride(bias=BIAS, noise=NOISE)
    ride.go(60.0)
    assert np.abs(ride.lean_deg(AHEAD, LEFT)).max() < 0.2


def test_a_wheel_parked_on_a_sill_stays_a_lean():
    ride = Ride(bias=BIAS, noise=NOISE)
    ride.go(20.0)
    ride.go(0.3, pitch_deg=4.0)
    ride.go(120.0)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(4.0, abs=0.4)


def test_a_minute_of_driving_makes_a_new_level():
    """Камеру поправили на ходу или пол пошёл под уклон: через несколько минут хода это и есть «ровно»."""
    ride = Ride(bias=BIAS, noise=NOISE)
    ride.go(20.0)
    ride.go(1.0, pitch_deg=2.0)
    ride.go(180.0, shake_deg=2.0)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(0.0, abs=0.2)


def test_a_fall_and_a_bump_are_not_plumb():
    """Сим роняет робота на пол с пяти сантиметров, живого ставят на пол рывком: отвес - только в спокойном отсчёте."""
    ride = Ride()
    for step in range(1, 11):
        ride.tilt.feed(step / RATE_HZ, (0.0, 0.0, 0.0), (0.3, -0.2, 0.05))  # падает
    assert ride.tilt.towards(np.zeros(1), 0.0) is None
    ride.now = 0.1
    ride.go(ht.START_S + 1.0)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(0.0, abs=0.01)
    for step in range(1, 11):
        ride.tilt.feed(ride.now + step / RATE_HZ, (0.0, 0.0, 0.0), (8.0, 0.0, 20.0))  # удар о порог
    ride.now += 0.1
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(0.0, abs=0.01)


def test_mixed_up_axes_of_the_imu_give_no_answer():
    """До 30.12.2026 в URDF у IMU вниз смотрела ось Z, а на деле - Y: робот стоял, а «кренился» на 9°."""
    truth = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    told = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    tilt = ht.HullTilt(told)
    for step in range(1, 2001):
        tilt.feed(step / RATE_HZ, (0.0, 0.0, 0.0), truth.T @ (0.0, 0.0, G))
    assert tilt.towards(np.zeros(1), 0.0) is None


def test_no_samples_means_no_answer():
    tilt = ht.HullTilt(np.eye(3))
    assert tilt.towards(np.zeros(1), 0.0) is None
    ride = Ride()
    ride.go(1.0)
    assert ride.tilt.towards(np.zeros(1), ride.now + 0.1) is None, "IMU отстал: старый наклон не ответ"


def test_after_a_gap_the_angle_comes_from_the_accelerometer():
    ride = Ride()
    ride.go(20.0)
    ride.now += 3.0
    ride.pitch = math.radians(4.0)
    ride.go(1 / RATE_HZ)
    assert ride.lean_deg(AHEAD)[0] == pytest.approx(4.0, abs=0.1)


def test_a_sample_from_the_past_is_dropped():
    ride = Ride()
    ride.go(1.0)
    before = ride.lean_deg(AHEAD)[0]
    ride.tilt.feed(ride.now - 0.5, (0.0, 100.0, 0.0), (0.0, 0.0, G))
    assert ride.lean_deg(AHEAD)[0] == before


# ── ImuTilt: сообщения ROS ──


def _sample(stamp, pitch=0.0):
    seconds = int(stamp)
    vector = SimpleNamespace
    return SimpleNamespace(
        header=SimpleNamespace(
            frame_id="camera_imu_frame", stamp=vector(sec=seconds, nanosec=round((stamp - seconds) * 1e9))
        ),
        angular_velocity=vector(x=0.0, y=0.0, z=0.0),
        linear_acceleration=vector(x=-G * math.sin(pitch), y=0.0, z=G * math.cos(pitch)),
    )


def test_imu_without_a_place_on_the_hull_says_nothing():
    answers = [NoTransform("нет цепочки"), RigidTransform((0.1, 0.0, 0.4), (0.0, 0.0, 0.0, 1.0))]

    def lookup(target, source, timeout):
        assert (target, source, timeout) == ("base_link", "camera_imu_frame", 0.0)
        answer = answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer

    tilt = ht.ImuTilt(lookup=lookup)
    tilt.hear(_sample(1.0))
    assert tilt.towards(np.zeros(1), 0.0) is None
    tilt.hear(_sample(1.01))
    tilt.hear(_sample(1.02))
    assert tilt.towards(np.zeros(1), 0.0) == pytest.approx([0.0])
    assert answers == [], "поза берётся один раз"


def test_place_on_the_hull_turns_the_axes():
    """IMU повёрнут на 90° влево: его ось X смотрит влево от робота."""
    half = math.sqrt(0.5)
    tilt = ht.ImuTilt(lookup=lambda *_: RigidTransform((0.0, 0.0, 0.0), (0.0, 0.0, half, half)))
    for step in range(100):
        tilt.hear(_sample(1.0 + step / RATE_HZ))
    tilt.hear(_sample(5.0, pitch=math.radians(3.0)))  # дыра: угол по акселерометру
    lean = np.degrees(tilt.towards(np.array([AHEAD, LEFT]), 4.9))
    assert lean == pytest.approx([0.0, 3.0], abs=0.05)
