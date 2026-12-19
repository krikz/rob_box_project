"""Проверка позы метки в заслонке меток: перевёрнутый кадр не поворачивает позу робота (#5729).

У позы плоской метки два решения, второе — примерно зеркало первого относительно луча зрения. На смазанном кадре
детектор иногда отдаёт второе, rtabmap берёт позу метки из TF как есть, и в localization поза робота поворачивается
вокруг метки. Живой робот 14.12.2026, стоит перед меткой 21 (1.42 м, 8.6° от оси камеры): кадр с наклоном +16.1°
вместо −1.0° — через 0.1 с скачок позы на 0.41 м и 17.2°, через секунду обратно. Ночью такие кадры даёт автофокус
(перенастройка раз в ~105 с).

``docker/main/scripts/rtabmap/tag_gate.py``: ``PoseCheck`` — расчёт, ``StaticFrames`` и ``YawTrack`` — его данные,
``Relay`` — обвязка в узле сторожа позы. ROS здесь не нужен: узел и сообщения — подставные. Образец с робота —
``fixtures/tag_pose_robot_2026-12-14.txt``.
"""

from __future__ import annotations

import importlib.util
import math
import re
import sys
import types
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
GATE_PATH = REPO_ROOT / "docker" / "main" / "scripts" / "rtabmap" / "tag_gate.py"
ROBOT_RECORD = Path(__file__).resolve().parent / "fixtures" / "tag_pose_robot_2026-12-14.txt"

_spec = importlib.util.spec_from_file_location("tag_gate_pose_check", GATE_PATH)
tag_gate = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = tag_gate
_spec.loader.exec_module(tag_gate)

TAG = "tag36h11:21"
#: Темп детектора на роботе: кадр раз в 0.2 с (замер 14.12.2026, 4741 кадр за 16 мин).
FRAME_S = 0.2
LIMIT = tag_gate.POSE_TURN_LIMIT_RAD
#: Переворот из замера на роботе: удвоенный угол между осью камеры и лучом на метку, 2 x 8.6°.
FLIP = math.radians(17.2)


def turn(axis: str, angle_rad: float):
    """Поворот вокруг одной оси кадра."""
    half = angle_rad / 2.0
    parts = {"x": (math.sin(half), 0.0, 0.0), "y": (0.0, math.sin(half), 0.0), "z": (0.0, 0.0, math.sin(half))}
    return (*parts[axis], math.cos(half))


def chain(*rotations):
    """Произведение поворотов слева направо."""
    result = (0.0, 0.0, 0.0, 1.0)
    for rotation in rotations:
        result = tag_gate.q_multiply(result, rotation)
    return result


#: Оптический кадр камеры, глядящей вперёд, в кадре корпуса: z вперёд, x вправо, y вниз (REP 103).
CAMERA_IN_BASE = chain(turn("z", -math.pi / 2.0), turn("x", -math.pi / 2.0))
#: Метка на стене перед роботом, в кадре одометрии: смотрит на робота, наклонена на градус — как на роботе.
TAG_IN_WORLD = chain(
    turn("z", math.pi / 2.0), turn("x", -math.pi / 2.0), turn("x", math.pi), turn("y", math.radians(-1.0))
)


def tag_in_camera(robot_yaw: float = 0.0, flip: float = 0.0, camera=CAMERA_IN_BASE):
    """Ориентация метки в кадре камеры при курсе робота ``robot_yaw``; ``flip`` — ложный наклон вокруг оси y кадра."""
    camera_in_world = tag_gate.q_multiply(tag_gate.q_yaw(robot_yaw), camera)
    seen = tag_gate.q_multiply(tag_gate.q_conjugate(camera_in_world), TAG_IN_WORLD)
    return tag_gate.q_multiply(turn("y", flip), seen)


def judge_all(check, frames, camera=None, key=TAG):
    """Кадры — (время, ориентация метки, курс робота). Возвращает решения по порядку."""
    return [check.judge(key, stamp, rotation, yaw, camera) for stamp, rotation, yaw in frames]


def standing(count: int, start: float = 0.0, flips=()):
    """Стоящий робот: ``count`` кадров, номера из ``flips`` — перевёрнутые."""
    return [
        (start + index * FRAME_S, tag_in_camera(flip=FLIP if index in flips else 0.0), 0.0) for index in range(count)
    ]


# ── Геометрия подставных данных ─────────────────────────────────────────────


def test_camera_axes_in_the_body_are_the_optical_ones() -> None:
    # Проверка самих подставных данных: ось z оптического кадра смотрит вперёд, x — вправо, y — вниз.
    def rotate(rotation, vector):
        pure = (*vector, 0.0)
        return tag_gate.q_multiply(tag_gate.q_multiply(rotation, pure), tag_gate.q_conjugate(rotation))[:3]

    assert rotate(CAMERA_IN_BASE, (0.0, 0.0, 1.0)) == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)
    assert rotate(CAMERA_IN_BASE, (1.0, 0.0, 0.0)) == pytest.approx((0.0, -1.0, 0.0), abs=1e-9)
    assert rotate(CAMERA_IN_BASE, (0.0, 1.0, 0.0)) == pytest.approx((0.0, 0.0, -1.0), abs=1e-9)


def test_flipped_frame_differs_from_the_true_one_by_the_flip_angle() -> None:
    relative = tag_gate.q_multiply(tag_in_camera(flip=FLIP), tag_gate.q_conjugate(tag_in_camera()))

    assert tag_gate.q_angle(relative) == pytest.approx(FLIP)


# ── Расчёт: стоящий робот ──────────────────────────────────────────────────


def test_steady_tag_is_trusted_from_the_second_agreeing_frame() -> None:
    check = tag_gate.PoseCheck()
    verdicts = judge_all(check, standing(50))

    assert [verdict.reason for verdict in verdicts[:3]] == ["first", "anchored", "ok"]
    assert all(verdict.accepted for verdict in verdicts[1:])
    assert check.take_counts() == (50, 0, 1)


def test_single_flipped_frame_is_held_back_and_the_next_good_one_passes() -> None:
    # Робот 14.12.2026, 23:39:20.9Z: один кадр с наклоном +18.6° среди нормальных — и скачок позы на 17.1°.
    check = tag_gate.PoseCheck()
    verdicts = judge_all(check, standing(30, flips={20}))

    assert not verdicts[20].accepted
    assert verdicts[20].reason == "turned"
    assert math.degrees(verdicts[20].extra_rad) == pytest.approx(17.2, abs=0.1)
    assert all(verdict.accepted for index, verdict in enumerate(verdicts) if index not in (0, 20))


def test_flipped_frames_in_a_row_are_all_held_back_until_they_last_a_second() -> None:
    # Подряд на роботе перевёрнутых кадров было не больше двух; четыре — с запасом.
    check = tag_gate.PoseCheck()
    verdicts = judge_all(check, standing(30, flips={10, 11, 12, 13}))

    assert [verdict.accepted for verdict in verdicts[10:14]] == [False] * 4
    assert all(verdict.accepted for verdict in verdicts[14:])
    assert check.turned == 4


def test_tag_that_really_turned_becomes_the_new_anchor_after_a_second_once_the_robot_turned() -> None:
    # Одометрия соврала на повороте (или метку перевесили, пока робот поворачивал): новая ориентация держится —
    # заслонка не должна закрыться навсегда.
    check = tag_gate.PoseCheck()
    yaw = math.radians(10.0)
    frames = standing(20) + [
        (4.0 + index * FRAME_S, tag_in_camera(yaw, flip=FLIP), yaw) for index in range(20)
    ]
    verdicts = judge_all(check, frames, camera=CAMERA_IN_BASE)

    held = [index for index, verdict in enumerate(verdicts) if not verdict.accepted and index >= 20]
    assert held == list(range(20, 20 + tag_gate.POSE_CONFIRM_FRAMES - 1))
    assert verdicts[20 + tag_gate.POSE_CONFIRM_FRAMES - 1].reason == "anchored"
    assert all(verdict.reason == "ok" for verdict in verdicts[20 + tag_gate.POSE_CONFIRM_FRAMES :])


def test_standing_robot_keeps_its_anchor_through_a_long_flipped_run() -> None:
    # Робот 18.12.2026 на кирпичах, метка 21 в 1.29 м: перевёрнутое решение на 65–82° в стороне шло сериями до 13 с,
    # и пять кадров подряд дважды сменили опору — rtabmap повернул позу вокруг метки на 1.7–1.8 м и 72–78°.
    # Стоящий робот видеть метку повернувшейся не может: серия не идёт в rtabmap вся, опора остаётся.
    check = tag_gate.PoseCheck()
    flip = math.radians(77.0)
    run = 13.0 / FRAME_S
    frames = standing(50) + [
        (10.0 + index * FRAME_S, tag_in_camera(flip=flip), 0.0) for index in range(int(run))
    ] + [(30.0 + index * FRAME_S, tag_in_camera(), 0.0) for index in range(20)]
    verdicts = judge_all(check, frames)

    flipped = verdicts[50 : 50 + int(run)]
    assert all(verdict.reason == "turned" for verdict in flipped)
    assert all(verdict.accepted and verdict.reason == "ok" for verdict in verdicts[50 + int(run) :])
    assert [verdict.reason for verdict in verdicts].count("anchored") == 1


def test_standing_robot_forgets_its_anchor_only_after_the_still_ceiling() -> None:
    # Робота переставили руками (одометрия не видела) или метку перевесили, пока он стоит: заслонка закрыта для
    # метки не навсегда — после POSE_STILL_AGE_S без принятых кадров новая ориентация становится опорой.
    check = tag_gate.PoseCheck()
    flip = math.radians(40.0)
    judge_all(check, standing(10))
    last_good = 9 * FRAME_S
    count = int((tag_gate.POSE_STILL_AGE_S + 5.0) / 1.0)
    frames = [(last_good + 1.0 + index * 1.0, tag_in_camera(flip=flip), 0.0) for index in range(count)]
    verdicts = judge_all(check, frames)

    before_ceiling = [verdict for (stamp, _r, _y), verdict in zip(frames, verdicts)
                      if stamp - last_good <= tag_gate.POSE_STILL_AGE_S]
    assert before_ceiling and all(not verdict.accepted for verdict in before_ceiling)
    after = verdicts[len(before_ceiling):]
    assert [verdict.reason for verdict in after[:2]] == ["first", "anchored"]
    assert all(verdict.reason == "ok" for verdict in after[2:])

def test_detector_noise_of_the_standing_robot_does_not_trip_the_check() -> None:
    # Замер 14–15.12.2026, тихие минуты: шаг ориентации между соседними кадрами — 99 % до 2.6°, расхождение
    # с опорой — до 2.9°. Здесь качание размахом те же 2.6° между соседними кадрами.
    check = tag_gate.PoseCheck()
    frames = []
    for index in range(600):
        wobble = chain(
            turn("x", math.radians(1.3) * math.sin(index * 1.3)), turn("y", math.radians(1.0) * math.cos(index * 0.7))
        )
        frames.append((index * FRAME_S, tag_gate.q_multiply(wobble, tag_in_camera()), 0.0))
    verdicts = judge_all(check, frames)

    assert all(verdict.accepted for verdict in verdicts[1:])
    assert max(verdict.extra_rad for verdict in verdicts) < LIMIT


def test_frame_at_the_edge_of_the_limit_does_not_drag_the_anchor_after_it() -> None:
    # Робот 14.12.2026, 23:28:24.9Z: за кадром, ушедшим на 5.8°, пришёл кадр на 8.5° от обычного — и с опорой
    # «последний принятый кадр» он проходил как сосед первого. Опора сглажена: шаг к краю — на четверть пути.
    check = tag_gate.PoseCheck()
    edge, beyond = math.radians(3.2), math.radians(6.4)
    frames = standing(10) + [
        (10 * FRAME_S, tag_in_camera(flip=edge), 0.0),
        (11 * FRAME_S, tag_in_camera(flip=beyond), 0.0),
        (12 * FRAME_S, tag_in_camera(), 0.0),
    ]
    verdicts = judge_all(check, frames)

    assert [verdict.reason for verdict in verdicts[-3:]] == ["ok", "turned", "ok"]
    assert math.degrees(verdicts[-2].extra_rad) == pytest.approx(6.4 - tag_gate.POSE_BLEND * 3.2, abs=0.05)


def test_flip_smaller_than_the_limit_passes() -> None:
    # Метка почти на оси камеры: переворот — удвоенные 1.5°, позу он сдвигает не больше шума. Это граница проверки.
    check = tag_gate.PoseCheck()
    frames = [
        (index * FRAME_S, tag_in_camera(flip=math.radians(3.0) if index == 10 else 0.0), 0.0) for index in range(20)
    ]

    assert all(verdict.accepted for verdict in judge_all(check, frames)[1:])


def test_first_frame_after_a_long_gap_is_judged_by_the_anchor_of_the_standing_robot() -> None:
    # Робот 14.12.2026, 23:22:50.6Z: первый же кадр после 40 с молчания камеры был перевёрнут и дал скачок. Робот
    # стоял — опора пережила пропуск: перевёрнутый кадр не идёт, следующие верные идут сразу.
    check = tag_gate.PoseCheck()
    judge_all(check, standing(10))
    after = tag_gate.POSE_ANCHOR_AGE_S + 30.0
    verdicts = judge_all(check, standing(6, start=after, flips={0}))

    assert [verdict.reason for verdict in verdicts[:3]] == ["turned", "ok", "ok"]
    assert all(verdict.accepted for verdict in verdicts[1:])


def test_first_frame_after_a_long_gap_must_be_confirmed_again_if_the_robot_turned() -> None:
    # За пропуск робот повернулся: опора старше POSE_ANCHOR_AGE_S забывается, как раньше.
    check = tag_gate.PoseCheck()
    judge_all(check, standing(10))
    after = tag_gate.POSE_ANCHOR_AGE_S + 30.0
    yaw = math.radians(30.0)
    frames = [
        (after + index * FRAME_S, tag_in_camera(yaw, flip=FLIP if index == 0 else 0.0), yaw) for index in range(6)
    ]
    verdicts = judge_all(check, frames, camera=CAMERA_IN_BASE)

    assert [verdict.reason for verdict in verdicts[:3]] == ["first", "first", "anchored"]
    assert all(verdict.accepted for verdict in verdicts[2:])

def test_short_gap_keeps_the_anchor() -> None:
    # Метка пропала на 4 с (перенастройка автофокуса) — первый кадр после неё сверяется с прежней опорой.
    check = tag_gate.PoseCheck()
    judge_all(check, standing(10))
    verdicts = judge_all(check, standing(3, start=10 * FRAME_S + 4.0, flips={0}))

    assert [verdict.reason for verdict in verdicts] == ["turned", "ok", "ok"]


def test_each_tag_has_its_own_anchor() -> None:
    check = tag_gate.PoseCheck()
    judge_all(check, standing(5), key="tag36h11:21")
    other = judge_all(check, standing(3, start=1.0, flips={0, 1, 2}), key="tag36h11:7")

    assert [verdict.reason for verdict in other] == ["first", "anchored", "ok"]
    assert check.judge("tag36h11:21", 2.0, tag_in_camera(), 0.0).reason == "ok"


def test_without_a_heading_every_frame_passes_and_the_anchor_is_forgotten() -> None:
    # Одометрии на момент снимка нет — проверить нечем: как до проверки. Прежняя опора о новом времени не говорит.
    check = tag_gate.PoseCheck()
    judge_all(check, standing(5))

    assert check.judge(TAG, 1.0, tag_in_camera(flip=FLIP), None).reason == "unknown"
    assert check.judge(TAG, 1.2, tag_in_camera(flip=FLIP), 0.0).reason == "first"


@pytest.mark.parametrize("rotation", [(0.0, 0.0, 0.0, 0.0), (float("nan"), 0.0, 0.0, 1.0), (0.0, 0.0, 1.0)])
def test_what_is_not_an_orientation_passes_as_unknown(rotation) -> None:
    check = tag_gate.PoseCheck()

    assert check.judge(TAG, 0.0, rotation, 0.0) == tag_gate.Verdict(True, "unknown")


def test_clock_going_backwards_forgets_the_anchor() -> None:
    # Перезапуск сима: время /clock начинается заново.
    check = tag_gate.PoseCheck()
    judge_all(check, standing(5, start=500.0))

    assert check.judge(TAG, 3.0, tag_in_camera(), 0.0).reason == "first"


def test_counts_are_handed_out_once() -> None:
    check = tag_gate.PoseCheck()
    judge_all(check, standing(12, flips={6}))

    assert check.take_counts() == (12, 1, 1)
    assert check.take_counts() == (0, 0, 0)


# ── Расчёт: робот поворачивается ───────────────────────────────────────────


def turning(count: int, rate_rad_s: float, flips=(), flip: float = FLIP):
    return [
        (
            index * FRAME_S,
            tag_in_camera(robot_yaw=rate_rad_s * index * FRAME_S, flip=flip if index in flips else 0.0),
            rate_rad_s * index * FRAME_S,
        )
        for index in range(count)
    ]


@pytest.mark.parametrize("rate", [1.0, -1.0, 0.3])
def test_robot_turning_in_place_does_not_trip_the_check_when_the_camera_mount_is_known(rate) -> None:
    # 1 рад/с — быстрее боевого разворота: между кадрами метка в кадре уходит на 11°, вдвое больше порога.
    check = tag_gate.PoseCheck()
    verdicts = judge_all(check, turning(30, rate), camera=CAMERA_IN_BASE)

    assert all(verdict.accepted for verdict in verdicts[1:])
    assert max(verdict.extra_rad for verdict in verdicts) < math.radians(0.01)


def test_turn_across_the_180_degree_seam_of_the_heading() -> None:
    check = tag_gate.PoseCheck()
    frames = []
    for index in range(20):
        yaw = math.radians(175.0) + 0.3 * index * FRAME_S
        wrapped = math.atan2(math.sin(yaw), math.cos(yaw))
        frames.append((index * FRAME_S, tag_in_camera(robot_yaw=yaw), wrapped))

    assert all(verdict.accepted for verdict in judge_all(check, frames, camera=CAMERA_IN_BASE)[1:])


def test_flipped_frame_of_a_turning_robot_is_held_back() -> None:
    check = tag_gate.PoseCheck()
    verdicts = judge_all(check, turning(30, 0.5, flips={15}), camera=CAMERA_IN_BASE)

    assert verdicts[15].reason == "turned"
    assert math.degrees(verdicts[15].extra_rad) == pytest.approx(17.2, abs=0.1)
    assert all(verdict.accepted for index, verdict in enumerate(verdicts) if index not in (0, 15))


def test_flip_hidden_by_the_turn_is_caught_only_with_the_camera_mount() -> None:
    # Робот довернул на 8.6° за кадр, а кадр перевёрнут на 17.2° в обратную сторону: по величине метка в кадре
    # повернулась на те же 8.6°, что и робот. Счёт по величине такой кадр пропускает — поэтому обвязка первым
    # делом добывает ориентацию камеры в корпусе, и счёт идёт со знаком.
    step = FLIP / 2.0
    frames = [(index * FRAME_S, tag_in_camera(robot_yaw=0.0), 0.0) for index in range(5)]
    hidden = (5 * FRAME_S, tag_in_camera(robot_yaw=step, flip=-FLIP), step)

    with_mount = tag_gate.PoseCheck()
    judge_all(with_mount, frames, camera=CAMERA_IN_BASE)
    by_size = tag_gate.PoseCheck()
    judge_all(by_size, frames)

    assert with_mount.judge(TAG, hidden[0], hidden[1], hidden[2], CAMERA_IN_BASE).reason == "turned"
    assert by_size.judge(TAG, hidden[0], hidden[1], hidden[2], None).accepted


def test_without_the_camera_mount_a_standing_robot_is_still_checked() -> None:
    check = tag_gate.PoseCheck()
    verdicts = judge_all(check, standing(20, flips={10}))

    assert verdicts[10].reason == "turned"


def test_tilted_camera_mount_is_followed_too() -> None:
    # Камера, наклонённая вниз на 15° (#5790): ось поворота робота в её кадре уже не совпадает с осью y.
    tilted = chain(turn("y", math.radians(15.0)), CAMERA_IN_BASE)
    check = tag_gate.PoseCheck()
    frames = [
        (index * FRAME_S, tag_in_camera(robot_yaw=0.8 * index * FRAME_S, camera=tilted), 0.8 * index * FRAME_S)
        for index in range(25)
    ]
    verdicts = judge_all(check, frames, camera=tilted)

    assert all(verdict.accepted for verdict in verdicts[1:])
    assert max(verdict.extra_rad for verdict in verdicts) < math.radians(0.01)


# ── Образец с робота ───────────────────────────────────────────────────────


def robot_record():
    rows = []
    for line in ROBOT_RECORD.read_text(encoding="utf-8").splitlines():
        if line.startswith("#") or not line.strip():
            continue
        stamp, x, y, z, w = (float(value) for value in line.split())
        rows.append((stamp, (x, y, z, w)))
    return rows


def off_the_usual(rows):
    """Отклонение каждого кадра от обычной ориентации метки в записи (покомпонентная медиана), рад."""
    usual = tag_gate.q_normalized(
        [sorted(rotation[axis] for _stamp, rotation in rows)[len(rows) // 2] for axis in range(4)]
    )
    return [tag_gate.q_angle(tag_gate.q_multiply(rotation, tag_gate.q_conjugate(usual))) for _stamp, rotation in rows]


def test_robot_record_is_the_night_it_claims_to_be() -> None:
    rows = robot_record()
    gaps = [later[0] - earlier[0] for earlier, later in zip(rows, rows[1:])]

    assert len(rows) == 2127
    assert max(gaps) == pytest.approx(40.1, abs=0.1)  # камера молчала 40 с: перезапуск драйвера
    assert sorted(gaps)[len(gaps) // 2] == pytest.approx(FRAME_S, abs=0.005)
    assert sum(1 for angle in off_the_usual(rows) if angle > math.radians(8.0)) == 3


def test_robot_record_loses_its_flipped_frames_and_almost_nothing_else() -> None:
    rows = robot_record()
    check = tag_gate.PoseCheck()
    verdicts = [check.judge(TAG, stamp, rotation, 0.0) for stamp, rotation in rows]
    deviations = off_the_usual(rows)

    flipped = [index for index, angle in enumerate(deviations) if angle > math.radians(8.0)]
    assert all(not verdicts[index].accepted for index in flipped)
    held_back = [index for index, verdict in enumerate(verdicts) if not verdict.accepted]
    # Три перевёрнутых (один — первый кадр после 40 с молчания камеры), три кадра посреди перенастройки автофокуса
    # (ушли от опоры на 3.6°) и первый кадр записи. Робот стоял — опора пережила пропуск, кадр за перевёрнутым идёт.
    assert len(held_back) == 7
    assert max(angle for angle, verdict in zip(deviations, verdicts) if verdict.accepted) < math.radians(5.0)
    assert check.take_counts() == (2127, 6, 1)


def test_robot_record_first_frame_after_the_camera_restart_is_the_flipped_one_and_is_held_back() -> None:
    # 23:22:50.6Z: наклон +16.1° вместо −1.0°, через 0.1 с — скачок позы на 0.41 м и 17.2° (#5729).
    rows = robot_record()
    after_gap = next(index for index in range(1, len(rows)) if rows[index][0] - rows[index - 1][0] > 30.0)
    check = tag_gate.PoseCheck()
    verdicts = [check.judge(TAG, stamp, rotation, 0.0) for stamp, rotation in rows]

    assert math.degrees(off_the_usual(rows)[after_gap]) == pytest.approx(17.0, abs=0.5)
    # Робот стоял — опора пережила 40 с молчания камеры: перевёрнутый кадр не идёт, следующий верный идёт сразу.
    assert [verdict.reason for verdict in verdicts[after_gap : after_gap + 3]] == ["turned", "ok", "ok"]


# ── Кватернионы, штампы, неподвижные кадры, курс ────────────────────────────


def test_rotation_angle_is_read_from_either_sign_of_the_quaternion() -> None:
    rotation = turn("y", math.radians(17.2))

    assert tag_gate.q_angle(rotation) == pytest.approx(math.radians(17.2))
    assert tag_gate.q_angle(tuple(-value for value in rotation)) == pytest.approx(math.radians(17.2))
    assert tag_gate.q_angle((0.0, 0.0, 0.0, 1.0)) == 0.0


def test_blend_lies_between_the_two_orientations_whatever_the_signs_of_their_quaternions() -> None:
    # q и −q — одна ориентация: детектор волен отдать любой знак, и смесь без выравнивания ушла бы в другую сторону.
    base = turn("x", 1.0)
    fresh = tag_gate.q_multiply(turn("y", math.radians(4.0)), base)
    for candidate in (fresh, tuple(-value for value in fresh)):
        blended = tag_gate.q_blend(base, candidate, 0.25)

        to_base = tag_gate.q_angle(tag_gate.q_multiply(blended, tag_gate.q_conjugate(base)))
        to_fresh = tag_gate.q_angle(tag_gate.q_multiply(blended, tag_gate.q_conjugate(fresh)))
        assert math.degrees(to_base) == pytest.approx(1.0, abs=0.01)
        assert math.degrees(to_fresh) == pytest.approx(3.0, abs=0.01)


def test_stamp_is_read_from_a_message_stamp_and_from_a_number() -> None:
    key, seconds = tag_gate.stamp_parts(types.SimpleNamespace(sec=1797290570, nanosec=466000000))

    assert key == (1797290570, 466000000)
    assert seconds == pytest.approx(1797290570.466)
    assert tag_gate.stamp_parts(12.5) == (12.5, 12.5)


def test_camera_mount_is_composed_along_the_static_chain() -> None:
    frames = tag_gate.StaticFrames()
    frames.add("base_footprint", "base_link", (0.0, 0.0, 0.0, 1.0))
    frames.add("base_link", "camera_link", turn("y", math.radians(15.0)))
    frames.add(
        "/camera_link", "/camera_color_optical_frame", chain(turn("z", -math.pi / 2.0), turn("x", -math.pi / 2.0))
    )

    mount = frames.in_base("camera_color_optical_frame")
    expected = chain(turn("y", math.radians(15.0)), CAMERA_IN_BASE)

    assert tag_gate.q_angle(tag_gate.q_multiply(mount, tag_gate.q_conjugate(expected))) == pytest.approx(0.0, abs=1e-9)
    assert frames.in_base("base_link") == (0.0, 0.0, 0.0, 1.0)


def test_camera_mount_is_unknown_until_the_chain_reaches_the_body() -> None:
    frames = tag_gate.StaticFrames()
    frames.add("camera_link", "camera_color_optical_frame", CAMERA_IN_BASE)
    assert frames.in_base("camera_color_optical_frame") is None

    frames.add("base_link", "camera_link", (0.0, 0.0, 0.0, 1.0))  # издатель неподвижных кадров пришёл позже
    assert frames.in_base("camera_color_optical_frame") is not None
    assert frames.in_base("никакого_такого_кадра") is None


def test_loop_in_the_static_frames_does_not_hang_the_node() -> None:
    frames = tag_gate.StaticFrames()
    frames.add("a", "b", (0.0, 0.0, 0.0, 1.0))
    frames.add("b", "a", (0.0, 0.0, 0.0, 1.0))

    assert frames.in_base("a") is None


def test_heading_at_the_frame_time_lies_between_the_odometry_messages() -> None:
    track = tag_gate.YawTrack()
    track.add(10.0, 0.10)
    track.add(10.1, 0.20)

    assert track.at(10.05) == pytest.approx(0.15)
    assert track.at(10.1) == pytest.approx(0.20)


def test_heading_a_little_after_the_last_odometry_message_is_carried_on_at_the_last_turn_rate() -> None:
    # Робот 14.12.2026: и одометрия, и кадр камеры приходят через 0.13 с после своего штампа — последнее сообщение
    # одометрии старше снимка на 0–0.1 с. Ждать следующего — держать каждое обнаружение лишний кадр.
    turning = tag_gate.YawTrack()
    turning.add(10.0, 0.10)
    turning.add(10.1, 0.20)  # 1 рад/с
    standing_still = tag_gate.YawTrack()
    standing_still.add(10.0, 0.30)
    standing_still.add(10.1, 0.30)
    single = tag_gate.YawTrack()
    single.add(10.1, 0.30)

    assert turning.at(10.18) == pytest.approx(0.28)
    assert standing_still.at(10.18) == pytest.approx(0.30)
    assert single.at(10.18) == pytest.approx(0.30)  # скорости взять неоткуда — курс последнего сообщения


def test_heading_is_carried_on_across_the_180_degree_seam() -> None:
    track = tag_gate.YawTrack()
    track.add(0.0, math.radians(179.0))
    track.add(0.1, math.radians(-179.0))  # +2° за 0.1 с через шов

    assert abs(tag_gate.angle_between(track.at(0.15), math.radians(-178.0))) == pytest.approx(0.0, abs=1e-9)


def test_heading_is_not_carried_on_across_a_gap_in_the_odometry() -> None:
    # Между двумя последними сообщениями — секунда тишины: «скорость поворота» по ним — не скорость.
    track = tag_gate.YawTrack()
    track.add(10.0, 0.0)
    track.add(11.0, 1.0)

    assert track.at(11.1) == pytest.approx(1.0)


def test_heading_is_interpolated_across_the_180_degree_seam() -> None:
    track = tag_gate.YawTrack()
    track.add(0.0, math.radians(179.0))
    track.add(0.1, math.radians(-179.0))

    assert abs(tag_gate.angle_between(track.at(0.05), math.pi)) == pytest.approx(0.0, abs=1e-9)


def test_heading_far_from_the_odometry_in_time_is_not_a_heading() -> None:
    track = tag_gate.YawTrack()
    assert track.at(1.0) is None
    track.add(10.0, 0.1)
    track.add(10.1, 0.1)

    assert track.at(10.09 + tag_gate.POSE_YAW_REACH_S) == pytest.approx(0.1)  # одометрия отстала от снимка
    assert track.at(10.11 + tag_gate.POSE_YAW_REACH_S) is None  # одометрия встала: курса на этот момент нет
    assert track.at(10.01 - tag_gate.POSE_YAW_REACH_S) == pytest.approx(0.1)
    assert track.at(9.99 - tag_gate.POSE_YAW_REACH_S) is None


def test_heading_history_is_short_and_restarts_when_the_clock_goes_back() -> None:
    track = tag_gate.YawTrack()
    for index in range(200):
        track.add(index * 0.1, 0.0)
    assert track.at(19.9 - tag_gate.POSE_YAW_KEEP_S - 1.0) is None

    track.add(19.85, 3.0)  # соседние сообщения поменялись местами — не новая история
    assert track.at(19.9) == pytest.approx(0.0)
    track.add(1.0, 1.5)  # перезапуск сима
    assert track.at(1.0) == pytest.approx(1.5)
    assert track.at(19.9) is None


# ── Обвязка в узле сторожа ─────────────────────────────────────────────────

CAMERA_FRAME = "camera_color_optical_frame"


class Array:
    def __init__(self, ids=(), stamp=0.0):
        self.header = types.SimpleNamespace(stamp=stamp, frame_id=CAMERA_FRAME)
        self.detections = [types.SimpleNamespace(id=tag_id, family="tag36h11") for tag_id in ids]


class Odometry:
    pass


class TfMessage:
    pass


class GetParameters:
    class Request:
        def __init__(self):
            self.names = []


class Future:
    def __init__(self, values):
        self._values = values

    def done(self):
        return True

    def result(self):
        return types.SimpleNamespace(
            values=[types.SimpleNamespace(type=4, string_value=value) for value in self._values]
        )


class Client:
    def __init__(self):
        self.answer = ("false", "0.1", "0.1")

    def service_is_ready(self):
        return True

    def call_async(self, _request):
        return Future(self.answer)

    def remove_pending_request(self, _future):
        pass


class Node:
    def __init__(self):
        self.published = []
        self.subscriptions = {}
        self.qos = {}
        self.destroyed = []
        self.client = Client()
        #: Отводы: открытые сейчас по теме и все, что когда-либо открывались.
        self.taps = {}
        self.tap_history = []

    def create_publisher(self, _type, topic, _depth):
        return types.SimpleNamespace(publish=lambda message: self.published.append((topic, message)))

    def create_subscription(self, _type, topic, callback, qos):
        self.subscriptions[topic] = callback
        self.qos[topic] = qos
        return topic

    def destroy_subscription(self, subscription):
        self.destroyed.append(subscription)
        self.subscriptions.pop(subscription, None)

    def create_client(self, _type, _name):
        return self.client


class Tap:
    """Подставной отвод темы: очередь, из которой обвязка забирает сообщения сама."""

    def __init__(self, node, message_type, topic, depth, raw):
        self.made = (message_type, topic, depth, raw)
        self.queue = []
        self.closed = False
        self._node = node
        node.taps[topic] = self
        node.tap_history.append(self)

    def take(self):
        return self.queue.pop(0) if self.queue else None

    def close(self):
        self.closed = True
        self._node.taps.pop(self.made[1], None)


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


STATIC_QOS = object()


def transform(parent, child, rotation, stamp=0.0):
    x, y, z, w = rotation
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id=parent, stamp=stamp),
        child_frame_id=child,
        transform=types.SimpleNamespace(rotation=types.SimpleNamespace(x=x, y=y, z=z, w=w)),
    )


def tf_message(*transforms):
    return types.SimpleNamespace(transforms=list(transforms))


def odom_message(stamp, yaw=0.0, x=0.0):
    orientation = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=stamp),
        pose=types.SimpleNamespace(
            pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=0.0, z=0.0), orientation=orientation)
        ),
    )


def make_rig(tag_in_view: bool = True, tap=Tap):
    """Обвязка с проверкой позы. ``tag_in_view`` — метка уже в кадре: отводы открыты, их первый кадр позади."""
    node, clock, lines, decoded, naps, late = Node(), Clock(), [], [], [], []

    def decode(data):
        decoded.append(data)
        if isinstance(data, bytes):
            return tf_message()  # сырые байты в тестах — только про то, дошло ли дело до разбора
        return data

    def nap(seconds):
        # За время паузы приходит то, что детектор послал следом за обнаружениями: TF того же кадра.
        naps.append(seconds)
        if "/tf" in node.taps:
            node.taps["/tf"].queue.extend(late)
        late.clear()

    relay = tag_gate.Relay(
        node,
        "/detections",
        "/rtabmap/apriltag/detections",
        "/odom",
        "/rtabmap/rtabmap",
        lines.append,
        types=(Array, Odometry, GetParameters),
        clock=clock,
        tf=(TfMessage, decode, STATIC_QOS, tap),
        nap=nap,
    )
    relay.tick()
    rig = types.SimpleNamespace(
        node=node, clock=clock, lines=lines, relay=relay, decoded=decoded, naps=naps, late=late, taps=node.taps
    )
    if tag_in_view:
        node.subscriptions["/detections"](Array([21], stamp=1.0))
        clock.now += tag_gate.TAP_WARMUP_S + 0.01
        relay.poses.take_counts()
        naps.clear()
    return rig


@pytest.fixture()
def rig():
    return make_rig()


def tag_tf(stamp, rotation=None, tag_id=21):
    return tf_message(transform(CAMERA_FRAME, f"tag36h11:{tag_id}", rotation or tag_in_camera(), stamp))


def frame(rig, stamp, rotation=None, yaw=0.0, tag_id=21, odometry=True, pose=True, x=0.0):
    """Один кадр, как на роботе: одометрия не старше снимка уже пришла, обнаружение, следом за ним — его TF."""
    message = Array([tag_id], stamp=stamp)
    if odometry and "/odom" in rig.taps:
        rig.taps["/odom"].queue.append(odom_message(stamp + 0.01, yaw, x))
    if pose:
        rig.late.append(tag_tf(stamp, rotation or tag_in_camera(yaw), tag_id))
    rig.node.subscriptions["/detections"](message)
    rig.late.clear()
    rig.clock.now += FRAME_S
    rig.relay.tick()
    return message


def sent(rig):
    return [message for _topic, message in rig.node.published]


def test_relay_with_the_check_opens_its_taps_only_when_a_tag_comes_into_view() -> None:
    # Приём /tf стоит процессора и без разбора (стенд 15.12.2026: 3 % ядра на 150 сообщений в секунду), а меток
    # в кадре большую часть пути нет: пока их нет — нет и подписок.
    rig = make_rig(tag_in_view=False)
    assert rig.relay.poses is not None
    assert rig.taps == {}
    assert set(rig.node.subscriptions) == {"/detections", "/tf_static"}
    assert rig.node.qos["/tf_static"] is STATIC_QOS

    first = frame(rig, 10.0)

    # Отводы, а не подписки: цикл узла на /tf и одометрию не просыпается (23 % ядра на обход исполнителя).
    assert rig.taps["/tf"].made == (TfMessage, "/tf", tag_gate.TF_TAP_DEPTH, True)
    assert rig.taps["/odom"].made == (Odometry, "/odom", tag_gate.ODOM_TAP_DEPTH, False)
    assert set(rig.node.subscriptions) == {"/detections", "/tf_static"}
    # Кадр, с которого отводы открылись, проверить нечем: его позу детектор издал до подписки.
    assert first not in sent(rig)
    assert rig.relay.poses.held == 1


def test_relay_lets_the_tag_through_from_the_third_frame_of_a_new_sighting() -> None:
    rig = make_rig(tag_in_view=False)
    messages = [frame(rig, 10.0 + index * FRAME_S) for index in range(5)]

    # Первый открыл отводы, второй — без опоры, третий с ним согласен.
    assert sent(rig) == messages[2:]


def test_relay_closes_its_taps_when_the_tag_is_gone_and_opens_them_at_the_next_sighting(rig) -> None:
    for index in range(5):
        frame(rig, 10.0 + index * FRAME_S)
    tf_tap, odom_tap = rig.taps["/tf"], rig.taps["/odom"]

    rig.clock.now += tag_gate.TAP_IDLE_S
    rig.relay.tick()
    assert tf_tap.closed and odom_tap.closed and rig.taps == {}

    again = [frame(rig, 30.0 + index * FRAME_S) for index in range(4)]
    assert rig.taps["/tf"] is not tf_tap and not rig.taps["/tf"].closed
    assert sent(rig)[-2:] == again[2:]  # пропуск дольше срока опоры: метке верим заново с третьего кадра


def test_relay_keeps_its_taps_while_the_tag_stays_in_view(rig) -> None:
    for index in range(int(4 * tag_gate.TAP_IDLE_S / FRAME_S)):
        frame(rig, 10.0 + index * FRAME_S)

    assert len(rig.node.tap_history) == 2  # /tf и одометрия, по одному разу


def test_relay_waits_a_moment_for_the_tf_that_follows_the_detection_and_sends_it_in_the_same_callback(rig) -> None:
    frame(rig, 10.0)  # первый кадр — опоры ещё нет
    rig.naps.clear()
    message = Array([21], stamp=10.2)
    rig.taps["/odom"].queue.append(odom_message(10.21))
    rig.late.append(tag_tf(10.2))
    rig.node.subscriptions["/detections"](message)

    assert rig.naps == [tag_gate.POSE_NAP_S]
    assert sent(rig) == [message]


def test_relay_does_not_pause_when_the_pose_is_already_there(rig) -> None:
    frame(rig, 10.0)
    rig.naps.clear()
    rig.taps["/odom"].queue.append(odom_message(10.21))
    rig.taps["/tf"].queue.append(tag_tf(10.2))  # TF обогнал обнаружения
    message = Array([21], stamp=10.2)
    rig.node.subscriptions["/detections"](message)

    assert rig.naps == []
    assert sent(rig) == [message]


def test_relay_holds_a_detection_until_its_tag_pose_arrives(rig) -> None:
    frame(rig, 10.0)
    message = Array([21], stamp=10.2)
    rig.taps["/odom"].queue.append(odom_message(10.1))  # одометрия старше снимка на период — как на роботе
    rig.node.subscriptions["/detections"](message)
    assert sent(rig) == []

    rig.taps["/tf"].queue.append(tag_tf(10.2))
    rig.relay.tick()
    assert sent(rig) == [message]


def test_relay_holds_a_detection_until_the_odometry_comes_near_its_time(rig) -> None:
    frame(rig, 10.0)
    message = Array([21], stamp=10.0 + tag_gate.POSE_YAW_REACH_S + 0.1)  # одометрия отстала дальше, чем можно продлить
    rig.taps["/tf"].queue.append(tag_tf(message.header.stamp))
    rig.node.subscriptions["/detections"](message)
    assert sent(rig) == []

    rig.taps["/odom"].queue.append(odom_message(10.2))
    rig.relay.tick()
    assert sent(rig) == [message]


def test_relay_passes_good_frames_untouched_and_holds_back_the_flipped_one(rig) -> None:
    messages = [frame(rig, 10.0 + index * FRAME_S) for index in range(5)]
    flipped = frame(rig, 11.0, rotation=tag_in_camera(flip=FLIP))
    after = frame(rig, 11.2)

    assert sent(rig) == messages[1:] + [after]
    assert flipped not in sent(rig)
    (line,) = [line for line in rig.lines if "не пущен" in line]
    assert "tag36h11:21" in line and "17.2°" in line


def test_relay_says_when_a_tag_holds_a_new_orientation_long_enough_to_be_believed(rig) -> None:
    # Одометрия соврала на повороте (или метку перевесили): секунду её кадры не идут, потом заслонка верит новой
    # ориентации — и пишет об этом строку: по ней видно, что опора сменилась, а не «проверка молчит».
    for index in range(5):
        frame(rig, 10.0 + index * FRAME_S)
    yaw = math.radians(10.0)
    moved = [
        frame(rig, 11.0 + index * FRAME_S, rotation=tag_in_camera(yaw, flip=FLIP), yaw=yaw) for index in range(8)
    ]

    assert sent(rig)[-4:] == moved[tag_gate.POSE_CONFIRM_FRAMES - 1 :]
    (line,) = [line for line in rig.lines if "верю ей" in line]
    assert "tag36h11:21" in line and "17.2°" in line and f"{tag_gate.POSE_CONFIRM_FRAMES} кадров" in line


def test_relay_of_a_standing_robot_does_not_believe_a_flipped_run(rig) -> None:
    # Робот 18.12.2026, 16:17:37Z: стоял, а пять перевёрнутых кадров подряд сменили опору — ложная поза в rtabmap.
    for index in range(5):
        frame(rig, 10.0 + index * FRAME_S)
    before = len(sent(rig))
    for index in range(20):
        frame(rig, 11.0 + index * FRAME_S, rotation=tag_in_camera(flip=math.radians(77.0)))

    assert len(sent(rig)) == before
    assert not [line for line in rig.lines if "верю ей" in line]

def test_relay_does_not_announce_the_first_sighting_as_a_new_orientation(rig) -> None:
    for index in range(5):
        frame(rig, 10.0 + index * FRAME_S)

    assert not [line for line in rig.lines if "верю ей" in line]


def test_hold_time_is_not_shorter_than_the_wait_of_the_rtabmap_node_for_the_same_tag_pose() -> None:
    # Узел rtabmap ждёт позу метки в TF до wait_for_transform (0.5 с в команде сервиса). Отпусти заслонка кадр без
    # проверки раньше — узел мог бы ещё дождаться его позы и взять её перевёрнутой.
    import yaml

    compose = yaml.safe_load((REPO_ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8"))
    (wait,) = [
        float(argument.split(":=")[1])
        for argument in compose["services"]["rtabmap"]["command"]
        if argument.startswith("wait_for_transform:=")
    ]

    assert tag_gate.POSE_HOLD_S > wait


def test_relay_says_no_more_than_one_line_about_a_burst_of_flipped_frames(rig) -> None:
    for index in range(5):
        frame(rig, 10.0 + index * FRAME_S)
    for index in range(3):
        frame(rig, 11.0 + index * FRAME_S, rotation=tag_in_camera(flip=FLIP))
    for index in range(12):
        frame(rig, 11.6 + index * FRAME_S)
    frame(rig, 14.0, rotation=tag_in_camera(flip=FLIP))

    lines = [line for line in rig.lines if "не пущен" in line]
    assert len(lines) == 2
    assert "таких кадров 3" in lines[1]  # два из первой пачки остались несказанными, третий — этот


def test_relay_passes_a_detection_whose_pose_never_came_once_the_hold_time_is_over(rig) -> None:
    # TF потерялся — rtabmap сам не найдёт позу этой метки; заслонка ведёт себя, как до проверки.
    message = frame(rig, 10.0, pose=False)
    assert sent(rig) == []

    rig.clock.now += tag_gate.POSE_HOLD_S
    rig.relay.tick()
    assert sent(rig) == [message]


def test_relay_without_odometry_passes_everything_after_the_hold_time(rig) -> None:
    messages = [frame(rig, 10.0 + index * FRAME_S, odometry=False) for index in range(4)]
    flipped = frame(rig, 11.0, rotation=tag_in_camera(flip=FLIP), odometry=False)
    rig.clock.now += tag_gate.POSE_HOLD_S
    rig.relay.tick()

    assert sent(rig) == messages + [flipped]
    assert rig.relay.poses.take_counts() == (5, 0, 0)


def test_relay_keeps_the_order_of_the_detector_messages(rig) -> None:
    frame(rig, 10.0)
    first = Array([21], stamp=10.2)
    second = Array([21], stamp=10.4)
    rig.node.subscriptions["/detections"](first)
    rig.taps["/tf"].queue.append(tag_tf(10.4))
    rig.taps["/odom"].queue.append(odom_message(10.5))
    rig.node.subscriptions["/detections"](second)
    assert sent(rig) == []  # второе готово, но первое ещё ждёт свою позу

    rig.taps["/tf"].queue.append(tag_tf(10.2))
    rig.relay.tick()
    assert sent(rig) == [first, second]


def test_relay_matches_the_pose_to_the_detection_by_the_frame_stamp(rig) -> None:
    for index in range(5):
        frame(rig, 10.0 + index * FRAME_S)
    message = Array([21], stamp=11.0)
    # Поза другого снимка — пусть и перевёрнутая — к этому сообщению не относится.
    rig.taps["/tf"].queue.append(tag_tf(10.9, tag_in_camera(flip=FLIP)))
    rig.taps["/tf"].queue.append(tag_tf(11.0))
    rig.taps["/odom"].queue.append(odom_message(11.05))
    rig.node.subscriptions["/detections"](message)

    assert sent(rig)[-1] is message


def test_relay_drops_only_the_flipped_tag_from_a_message_with_two(rig) -> None:
    def both(stamp, flip=0.0):
        message = Array([21, 7], stamp=stamp)
        rig.taps["/tf"].queue.append(
            tf_message(
                transform(CAMERA_FRAME, "tag36h11:21", tag_in_camera(flip=flip), stamp),
                transform(CAMERA_FRAME, "tag36h11:7", tag_in_camera(), stamp),
            )
        )
        rig.taps["/odom"].queue.append(odom_message(stamp + 0.01))
        rig.node.subscriptions["/detections"](message)
        return message

    for index in range(4):
        both(10.0 + index * FRAME_S)
    rig.node.published.clear()
    message = both(11.0, flip=FLIP)

    (partial,) = sent(rig)
    assert [detection.id for detection in partial.detections] == [7]
    assert partial.header is message.header
    assert [detection.id for detection in message.detections] == [21, 7]  # сообщение детектора не тронуто


def test_relay_decodes_only_the_tf_messages_that_name_a_tag(rig) -> None:
    # На роботе в /tf 110 сообщений в секунду (замер 15.12.2026), с метками из них — пять: остальные идут мимо
    # разбора.
    rig.taps["/tf"].queue.extend([b"\x00\x01base_link\x00left_wheel\x00"] * 200)
    rig.relay.tick()
    assert rig.decoded == []
    assert rig.taps["/tf"].queue == []

    rig.taps["/tf"].queue.append(b"camera_color_optical_frame\x00tag36h11:21\x00")
    rig.relay.tick()
    assert len(rig.decoded) == 1
    wheel = tf_message(transform("base_link", "left_wheel", (0.0, 0.0, 0.0, 1.0)))
    rig.taps["/tf"].queue.append(wheel)  # уже разобранное сообщение (тесты) смотрим всегда
    rig.relay.tick()
    assert rig.decoded[-1] is wheel


def test_relay_takes_a_flood_of_tf_in_bounded_batches(rig) -> None:
    rig.taps["/tf"].queue.extend([b"\x00wheel\x00"] * (tag_gate.TAP_BATCH + 50))
    rig.relay.tick()

    assert len(rig.taps["/tf"].queue) == 50  # остаток — на следующий шаг цикла: одна тема цикл не держит


def test_relay_learns_the_camera_mount_from_static_frames_and_checks_a_turning_robot_with_the_sign(rig) -> None:
    rig.node.subscriptions["/tf_static"](
        tf_message(
            transform("base_footprint", "base_link", (0.0, 0.0, 0.0, 1.0)),
            transform("base_link", "camera_link", (0.0, 0.0, 0.0, 1.0)),
            transform("camera_link", CAMERA_FRAME, CAMERA_IN_BASE),
        )
    )
    step = FLIP / 2.0
    messages = [frame(rig, 10.0 + index * FRAME_S) for index in range(5)]
    hidden = frame(rig, 11.0, rotation=tag_in_camera(robot_yaw=step, flip=-FLIP), yaw=step)
    turned = frame(rig, 11.2, yaw=2.0 * step)

    assert sent(rig) == messages[1:] + [turned]
    assert hidden not in sent(rig)
    assert any("ориентация кадра camera_color_optical_frame в корпусе известна" in line for line in rig.lines)


def test_relay_with_the_check_needs_no_odometry_subscription_of_its_own_in_a_survey(rig) -> None:
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.clock.now += tag_gate.MODE_POLL_S
    rig.relay.tick()
    rig.relay.tick()
    assert rig.relay.gate.mapping is True
    assert "/odom" not in rig.node.subscriptions  # одометрию даёт отвод

    rig.node.client.answer = ("false", "0.1", "0.1")
    rig.clock.now += tag_gate.MODE_POLL_S
    rig.relay.tick()
    rig.relay.tick()

    assert rig.relay.gate.mapping is False
    assert rig.node.destroyed == []


def test_relay_in_a_survey_opens_the_window_on_a_checked_frame() -> None:
    # Съёмка: первый кадр открывает отводы, второй придержан проверкой, окно заслонки открывает третий — в карту
    # идёт проверенный. Стоянку заслонка видит по одометрии из отвода: окно одно (#5404).
    rig = make_rig(tag_in_view=False)
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.clock.now += tag_gate.MODE_POLL_S
    rig.relay.tick()
    rig.relay.tick()
    messages = [frame(rig, 10.0 + index * FRAME_S) for index in range(100)]  # 20 с стоянки у метки

    assert sent(rig)[0] is messages[2]
    assert 1 <= len(sent(rig)) <= 4
    assert rig.relay.gate.windows == 1


def test_relay_in_a_survey_does_not_spend_the_window_on_frames_the_check_holds_back(rig) -> None:
    # Робот переехал на новое место (порог узла 0.1 м), и первые кадры метки там перевёрнуты дольше окна заслонки
    # (0.5 с). Окно обязан открыть первый проверенный кадр: открой его перевёрнутый — оно истекло бы до хороших,
    # и узел карты на новом месте остался бы без метки.
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.clock.now += tag_gate.MODE_POLL_S
    rig.relay.tick()
    rig.relay.tick()
    for index in range(10):
        frame(rig, 10.0 + index * FRAME_S)
    rig.node.published.clear()

    for index in range(3):
        frame(rig, 12.0 + index * FRAME_S, rotation=tag_in_camera(flip=FLIP), x=0.5)
    good = [frame(rig, 12.6 + index * FRAME_S, x=0.5) for index in range(5)]

    assert sent(rig) and sent(rig)[0] is good[0]
    assert rig.relay.gate.windows == 2


def test_relay_keeps_the_poses_of_tags_only(rig) -> None:
    rig.taps["/tf"].queue.append(
        tf_message(
            transform(CAMERA_FRAME, "tag36h11:21", tag_in_camera(), 10.0),
            transform("base_link", "left_wheel", (0.0, 0.0, 0.0, 1.0), 10.0),
        )
    )
    rig.relay.tick()

    assert set(rig.relay._tag_poses) == {("tag36h11:21", 10.0)}


def test_relay_counts_the_tf_traffic_per_report_not_since_the_start(rig) -> None:
    rig.taps["/tf"].queue.extend([b"\x00base_link\x00left_wheel\x00"] * 500)
    for index in range(int(2.2 * tag_gate.REPORT_S / FRAME_S)):
        frame(rig, 10.0 + index * FRAME_S, rotation=tag_in_camera(flip=FLIP) if index % 200 == 6 else None)

    first, second = [line for line in rig.lines if "проверено кадров меток" in line]
    taken = [int(re.search(r"из /tf забрано сообщений (\d+)", line).group(1)) for line in (first, second)]
    assert taken[0] >= 500
    assert taken[1] <= tag_gate.REPORT_S / FRAME_S  # вторая минута: только кадры меток этой минуты


def test_relay_reports_the_held_back_frames_once_a_minute_and_stays_silent_about_a_clean_one(rig) -> None:
    # Две минуты метка в кадре без перерыва; перевёрнутый кадр один, в первую минуту.
    rig.taps["/tf"].queue.extend([b"\x00base_link\x00left_wheel\x00"] * 90)
    for index in range(int(2.2 * tag_gate.REPORT_S / FRAME_S)):
        frame(rig, 10.0 + index * FRAME_S, rotation=tag_in_camera(flip=FLIP) if index == 6 else None)

    (report,) = [line for line in rig.lines if "проверено кадров меток" in line]
    numbers = re.search(
        r"проверено кадров меток (\d+), не пущено с перевёрнутой позой 1, придержано первых после пропуска 1; "
        r"из /tf забрано сообщений (\d+), с метками (\d+)",
        report,
    )
    assert numbers, report
    judged, taken, with_tags = (int(value) for value in numbers.groups())
    assert judged == with_tags and taken == with_tags + 90
    assert 0.9 * tag_gate.REPORT_S / FRAME_S <= judged <= tag_gate.REPORT_S / FRAME_S


def plain_relay(lines, **options):
    node = Node()
    relay = tag_gate.Relay(
        node,
        "/detections",
        "/rtabmap/apriltag/detections",
        "/odom",
        "/rtabmap/rtabmap",
        lines.append,
        types=(Array, Odometry, GetParameters),
        clock=Clock(),
        **options,
    )
    return node, relay


def test_relay_with_the_check_switched_off_forwards_at_once_and_does_not_touch_tf() -> None:
    node, relay = plain_relay([], pose_check=False)
    message = Array([21], stamp=1.0)
    node.subscriptions["/detections"](message)

    assert relay.poses is None
    assert [sent_message for _topic, sent_message in node.published] == [message]
    assert set(node.subscriptions) == {"/detections"} and node.taps == {}


def test_relay_works_without_the_check_when_the_image_lacks_what_the_check_needs(monkeypatch) -> None:
    # Метки важнее проверки: нет tf2_msgs или rclpy.serialization — заслонка работает, как до #5729.
    def missing():
        raise ImportError("No module named 'tf2_msgs'")

    monkeypatch.setattr(tag_gate, "ros_tf", missing)
    lines = []
    node, relay = plain_relay(lines)
    message = Array([21], stamp=1.0)
    node.subscriptions["/detections"](message)

    assert relay.poses is None
    assert [sent_message for _topic, sent_message in node.published] == [message]
    assert any("проверка позы метки не запустится" in line and "tf2_msgs" in line for line in lines)


def broken_tap(node, message_type, topic, depth, raw):
    raise TypeError("create_subscription() got an unexpected keyword argument 'raw'")


def test_relay_works_without_the_check_when_this_rclpy_cannot_make_a_tap() -> None:
    # Другая сборка rclpy: у подписки нет нужного ключа. Узнаём это на первой метке: заслонка остаётся, проверка —
    # нет, и сам этот кадр идёт дальше, как до #5729.
    rig = make_rig(tag_in_view=False, tap=broken_tap)
    messages = [frame(rig, 10.0 + index * FRAME_S, rotation=tag_in_camera(flip=FLIP)) for index in range(3)]

    assert rig.relay.poses is None
    assert sent(rig) == messages
    (line,) = [line for line in rig.lines if "проверка позы метки не запустится" in line]
    assert "raw" in line
    assert set(rig.node.subscriptions) == {"/detections", "/tf_static"}


def test_relay_losing_the_check_in_the_middle_of_a_survey_listens_to_odometry_itself() -> None:
    # Съёмка уже идёт: без одометрии стоянка у метки снова плодила бы узлы карты (#5404).
    rig = make_rig(tag_in_view=False, tap=broken_tap)
    rig.node.client.answer = ("true", "0.1", "0.1")
    rig.clock.now += tag_gate.MODE_POLL_S
    rig.relay.tick()
    rig.relay.tick()
    assert rig.relay.gate.mapping is True and "/odom" not in rig.node.subscriptions

    frame(rig, 10.0)

    assert rig.relay.poses is None
    assert "/odom" in rig.node.subscriptions
