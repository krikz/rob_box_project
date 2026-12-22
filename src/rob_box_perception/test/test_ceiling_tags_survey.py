"""Съёмка раскладки меток потолка самим роботом (#6760): метка в карте, отбор кадров, итог, файл и издатель."""

import json
import math
import random
import sqlite3
from contextlib import closing
from types import SimpleNamespace

import pytest

from rob_box_perception.active_map import MAP_STAMP_KEY, MapId, active_map
from rob_box_perception.ceiling_relocalization import CeilingTag, parse_layout, robot_pose_from_tag
from rob_box_perception.ceiling_tags_layout_node import layout_message, load_message, require_same_map
from rob_box_perception.ceiling_tags_survey import (
    KEPT,
    MOVING,
    OFF_AXIS,
    TURNING,
    CeilingTagSurvey,
    SurveyConfig,
    off_axis_deg,
    tag_in_map,
)
from rob_box_perception.ceiling_tags_survey_node import (
    NO_POSE,
    SurveyRunner,
    next_step,
    surveyed_map,
    write_atomically,
)
from rob_box_perception.tag_relocalization import Transform, _quat_from_matrix


def frame(x, y, z, ex, ey, ez):
    """Кадр по началу и осям (в родителе)."""
    return Transform(x, y, z, _quat_from_matrix([[ex[i], ey[i], ez[i]] for i in range(3)]))


#: Потолочная камера по URDF (``docs/guides/ceiling-camera-calibration.md`` §5): оптика вверх, верх кадра — вперёд,
#: правый край — влево. Положение — условное: съёмка его не знает и знать не должна, оно приходит из TF.
CAMERA = frame(0.12, -0.03, 0.55, (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
#: Та же камера, повёрнутая на 90° вокруг оптики, — URDF с неверным ``optical_rpy``.
CAMERA_TURNED = frame(0.12, -0.03, 0.55, (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))

TAG_A = CeilingTag(1.50, 0.20, 2.15, 0.0)
TAG_B = CeilingTag(3.00, -0.10, 2.15, math.radians(30.0))


def tag_frame(tag):
    """Кадр метки потолка в ``map``: ось x — курс верха плюс π/2 (смотрим снизу), z — вверх, в метку от камеры."""
    a = tag.yaw + math.pi / 2
    return frame(tag.x, tag.y, tag.z, (math.cos(a), math.sin(a), 0.0), (-math.sin(a), math.cos(a), 0.0), (0, 0, 1.0))


def base_frame(pose):
    return Transform(pose[0], pose[1], 0.0, (0.0, 0.0, math.sin(pose[2] / 2), math.cos(pose[2] / 2)))


def in_base(robot, tag):
    return base_frame(robot).inverse().compose(tag_frame(tag))


def detection(robot, tag, camera=CAMERA):
    """Метка в оптическом кадре камеры — то, что даёт apriltag_node."""
    return camera.inverse().compose(in_base(robot, tag))


def stamp(t):
    return SimpleNamespace(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


#: Поле потолочной камеры (калибровка 11.12): 26,6° × 20,2°; метка 0,119 м на 1,6 м — ещё ~2° от центра до края.
HALF_FOV_X_DEG, HALF_FOV_Y_DEG, TAG_HALF_DEG = 13.3, 10.1, 2.1


def in_frame(seen):
    """Метка целиком в кадре настоящей камеры — иначе детектор её не найдёт."""
    if seen.z <= 0.0:
        return False
    across = abs(math.degrees(math.atan2(seen.x, seen.z)))
    along = abs(math.degrees(math.atan2(seen.y, seen.z)))
    return across <= HALF_FOV_X_DEG - TAG_HALF_DEG and along <= HALF_FOV_Y_DEG - TAG_HALF_DEG


# -- метка в карте ------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("robot", [(0.0, 0.0, 0.0), (1.2, 0.4, 0.7), (1.6, 0.1, -2.9), (2.9, -0.2, math.pi)])
@pytest.mark.parametrize("tag", [TAG_A, TAG_B])
def test_tag_in_map_is_the_inverse_of_the_relocalization_pose(robot, tag):
    """Съёмка и перелокализация (#5896) — одна геометрия в две стороны: метка по позе робота и поза по метке."""
    seen = in_base(robot, tag)
    got = tag_in_map(robot, seen)
    assert (got.x, got.y, got.z) == pytest.approx((tag.x, tag.y, tag.z), abs=1e-9)
    assert math.cos(got.yaw - tag.yaw) == pytest.approx(1.0, abs=1e-12)
    assert robot_pose_from_tag(got, seen) == pytest.approx(robot, abs=1e-9)


def test_off_axis_angle_from_the_optical_axis():
    assert off_axis_deg(Transform(0.0, 0.0, 1.6)) == pytest.approx(0.0)
    assert off_axis_deg(Transform(1.6, 0.0, 1.6)) == pytest.approx(45.0)
    assert off_axis_deg(Transform(0.0, 0.3, -1.0)) == 180.0


# -- проезд под метками -------------------------------------------------------------------------------------------


def drive(survey, path, tags, camera=CAMERA, pose_noise=(0.0, 0.0), seed=7):
    """Проезд по ``path`` (t, x, y, курс): каждая метка над камерой даёт кадр; поза rtabmap — с шумом."""
    rng = random.Random(seed)
    verdicts = []
    for t, x, y, yaw in path:
        noisy = (x + rng.gauss(0, pose_noise[0]), y + rng.gauss(0, pose_noise[0]), yaw + rng.gauss(0, pose_noise[1]))
        for tag_id, tag in tags.items():
            seen = detection((x, y, yaw), tag)
            if in_frame(seen):
                verdicts.append(survey.observe(t, tag_id, seen, camera, noisy))
    return verdicts


def straight(x0, x1, y, yaw=0.0, speed=0.1, rate_hz=5.0):
    steps = int(round(abs(x1 - x0) / speed * rate_hz))
    return [(i / rate_hz, x0 + (x1 - x0) * i / steps, y, yaw) for i in range(steps + 1)]


def test_slow_pass_under_two_tags_recovers_the_layout_to_a_centimetre():
    """Проезд 0,1 м/с, 5 кадров/с, поза rtabmap с шумом 1 см и 0,5°: обе метки в раскладке ближе 1 см и 1°."""
    survey = CeilingTagSurvey()
    verdicts = drive(survey, straight(0.0, 4.0, 0.0), {107: TAG_A, 108: TAG_B}, pose_noise=(0.01, math.radians(0.5)))
    assert verdicts.count(KEPT) >= 30
    assert verdicts.count(OFF_AXIS) > 0  # въезд и выезд — края кадра
    layout = survey.layout(size=0.119, map_name="place-test")
    assert set(layout["tags"]) == {"107", "108"}
    for tag_id, truth in ((107, TAG_A), (108, TAG_B)):
        got = layout["tags"][str(tag_id)]
        assert math.hypot(got["x"] - truth.x, got["y"] - truth.y) < 0.01
        assert got["z"] == pytest.approx(truth.z, abs=0.01)
        assert abs(math.degrees(math.remainder(got["yaw"] - truth.yaw, 2 * math.pi))) < 1.0
        assert got["frames"] >= survey.config.min_frames
    assert layout["frame"] == "map" and layout["source"] == "survey" and layout["size"] == 0.119


def test_frames_on_a_fast_turn_or_a_fast_pass_are_not_taken():
    """Штамп кадра против позы rtabmap: на развороте 0,6 рад/с и на ходу 0,3 м/с ошибка времени уводит метку."""
    spin = [(i / 5.0, 1.5, 0.2, 0.6 * i / 5.0) for i in range(10)]
    survey = CeilingTagSurvey()
    verdicts = drive(survey, spin, {107: TAG_A})
    assert verdicts[0] == KEPT  # первый кадр скорости ещё не знает
    assert set(verdicts[1:]) == {TURNING}
    fast = CeilingTagSurvey()
    assert set(drive(fast, straight(1.3, 1.7, 0.2, speed=0.3), {107: TAG_A})[1:]) == {MOVING}


def test_a_pause_between_frames_does_not_count_as_motion():
    survey = CeilingTagSurvey()
    seen = detection((1.5, 0.2, 0.0), TAG_A)
    assert survey.observe(0.0, 107, seen, CAMERA, (1.5, 0.2, 0.0)) == KEPT
    # 5 с без меток: робот проехал 1 м и повернул — это не скорость между кадрами
    seen = detection((1.5, 0.2, 1.0), TAG_A)
    assert survey.observe(5.0, 107, seen, CAMERA, (1.5, 0.2, 1.0)) == KEPT


def test_a_wrongly_turned_camera_in_urdf_spreads_the_tag_and_it_is_not_taken():
    """URDF с оптикой, повёрнутой на 90°: метка, снятая с разных курсов робота, расползается кругом.
    Разброс съёмки — заодно проверка §5 руководства по потолочной камере."""
    survey = CeilingTagSurvey()
    path = []
    for k, yaw in enumerate((0.0, math.pi / 2, math.pi, -math.pi / 2)):
        path += [
            (100.0 * k + t, x - 0.3 * math.cos(yaw), y - 0.3 * math.sin(yaw), yaw)
            for t, x, y, _ in straight(1.45, 1.55, 0.2)
        ]
    rng = random.Random(3)
    for t, x, y, yaw in path:
        survey.observe(t, 107, detection((x, y, yaw), TAG_A), CAMERA_TURNED, (x, y, yaw + rng.gauss(0, 0.001)))
    (estimate,) = survey.estimates()
    assert estimate.spread_m > survey.config.max_spread_m
    assert survey.layout()["tags"] == {}
    assert any("НЕ взята" in line for line in survey.report())


def test_a_tag_seen_a_few_times_is_reported_but_not_laid_out():
    survey = CeilingTagSurvey()
    for i in range(3):
        survey.observe(i * 0.2, 107, detection((1.5, 0.2, 0.0), TAG_A), CAMERA, (1.5, 0.2, 0.0))
    assert survey.layout()["tags"] == {}
    assert survey.report()[0].startswith("метка 107: ")


def test_config_rejects_nonsense():
    for bad in (
        {"max_off_axis_deg": 0.0},
        {"max_off_axis_deg": 95.0},
        {"max_turn_rate": 0.0},
        {"max_spread_m": -0.1},
        {"min_frames": 0},
    ):
        with pytest.raises(ValueError):
            SurveyConfig(**bad)


# -- нода без ROS: TF, файл, сводка -------------------------------------------------------------------------------

MAP = MapId("/maps/place-test.db", 1797851594.4619715)


def _runner(written, logged, lookup=lambda parent, child, when: None, map_now=lambda: MAP, **options):
    return SurveyRunner(
        CeilingTagSurvey(),
        {"map": "map", "base": "base_footprint"},
        lookup,
        written.append,
        lambda level, line: logged.append((level, line)),
        MAP,
        map_now,
        **options,
    )


def test_runner_takes_the_pose_at_the_frame_stamp_and_writes_the_layout():
    path = straight(0.0, 3.0, 0.0)
    poses = {round(t, 3): (x, y, yaw) for t, x, y, yaw in path}
    asked = []

    def lookup(parent, child, when):
        asked.append((parent, child, when is None))
        if child == "ceiling_camera_optical_frame":
            return CAMERA, None
        t = round(when.sec + when.nanosec * 1e-9, 3)
        if 14.0 < t < 14.6:  # rtabmap на миг не издал map
            return None
        pose = poses[t]
        return base_frame(pose), when

    written, logged = [], []
    runner = _runner(written, logged, lookup, size=0.119)
    for t, x, y, yaw in path:
        seen = detection((x, y, yaw), TAG_A)
        if in_frame(seen):
            runner.on_tags(
                [
                    ("tag36h11:107", "ceiling_camera_optical_frame", stamp(t), seen),
                    ("not-a-tag", "ceiling_camera_optical_frame", stamp(t), seen),
                ]
            )
    assert runner.flush() == 1
    layout = json.loads(written[-1])
    assert asked.count(("base_footprint", "ceiling_camera_optical_frame", True)) == 1  # камера из URDF — один раз
    assert set(layout["tags"]) == {"107"}
    assert layout["map"] == "place-test" and layout[MAP_STAMP_KEY] == MAP.first_node  # чья раскладка
    assert logged[-1][0] == "info" and "1 меток взято" in logged[-1][1]
    assert runner.survey.rejected.get(NO_POSE, 0) > 0


@pytest.mark.parametrize("other", [MapId(MAP.db, MAP.first_node + 60.0), MapId("/maps/place-b.db", MAP.first_node)])
def test_a_map_changed_during_the_survey_leaves_the_file_alone(other):
    """Карту пересняли или сменили: дальше метки легли бы в другом кадре ``map``. Файл — от прежней и больше не наш."""
    written, logged = [], []
    now = [MAP]
    runner = _runner(written, logged, map_now=lambda: now[0])
    runner.flush()
    assert len(written) == 1
    now[0] = other
    assert runner.flush() == 0
    assert len(written) == 1 and logged[-1][0] == "warning" and "карта уже не та" in logged[-1][1]
    now[0] = MAP  # вернули прежнюю — снятое посередине всё равно из другого кадра
    assert runner.flush() == 0 and len(written) == 1


def test_a_database_caught_in_the_middle_of_a_write_only_delays_the_file():
    written, logged = [], []
    answers = [sqlite3.DatabaseError("базу /maps/place-test.db не прочесть (malformed)"), MAP]

    def map_now():
        answer = answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer

    runner = _runner(written, logged, map_now=map_now)
    assert runner.flush() == 0
    assert written == [] and logged[-1][0] == "warning" and "не прочесть" in logged[-1][1]
    runner.flush()
    assert len(written) == 1 and logged[-1][0] == "info"


def test_survey_needs_a_map_with_at_least_one_node():
    assert surveyed_map(lambda: MAP) == MAP
    with pytest.raises(ValueError, match="ни одного узла"):
        surveyed_map(lambda: MapId(MAP.db, None))


def test_the_surveyed_file_is_taken_for_its_own_map_only(tmp_path):
    """Съёмка и издатель сходятся: файл с робота принимается по своей базе и не принимается по снятой заново."""
    db = tmp_path / "place-test.db"

    def shoot(stamp):
        db.unlink(missing_ok=True)
        with closing(sqlite3.connect(db)) as connection:
            connection.execute("CREATE TABLE Node (id INTEGER PRIMARY KEY, stamp FLOAT)")
            connection.execute("INSERT INTO Node VALUES (1, ?)", (stamp,))
            connection.commit()

    shoot(MAP.first_node)
    surveyed = surveyed_map(lambda: active_map(str(tmp_path / ".active_db"), str(db)))
    survey = CeilingTagSurvey()
    drive(survey, straight(0.0, 3.0, 0.0), {107: TAG_A})
    out = tmp_path / "ceiling_tags" / "place-test.tags.json"
    runner = SurveyRunner(survey, {}, None, lambda text: write_atomically(out, text), print, surveyed, lambda: surveyed)
    assert runner.flush() == 1
    require_same_map(load_message(out), str(db))
    shoot(MAP.first_node + 3600.0)
    with pytest.raises(ValueError, match="снята по другой карте"):
        require_same_map(load_message(out), str(db))


def test_next_step_is_a_ready_command():
    assert next_step("/dev/shm/ceiling_tags/place-a/rtabmap.tags.json", "/maps/place-a/rtabmap.db").endswith(
        ": docker cp /dev/shm/ceiling_tags/place-a/rtabmap.tags.json rtabmap:/maps/place-a/rtabmap.tags.json"
    )
    assert "docker cp" not in next_step("/tmp/bench.tags.json", MAP.db)  # этот файл виден только в контейнере


def test_write_atomically_leaves_no_half_file(tmp_path):
    target = tmp_path / "ceiling_tags" / "place-test.tags.json"
    write_atomically(target, "{}\n")
    write_atomically(target, '{"tags": {}}\n')
    assert target.read_text(encoding="utf-8") == '{"tags": {}}\n'
    assert [p.name for p in target.parent.iterdir()] == ["place-test.tags.json"]


# -- издатель раскладки -------------------------------------------------------------------------------------------


def test_surveyed_layout_goes_out_in_the_topic_format_the_relocalization_reads(tmp_path):
    survey = CeilingTagSurvey()
    drive(survey, straight(0.0, 4.0, 0.0), {108: TAG_B, 107: TAG_A})
    path = tmp_path / "place-test.tags.json"
    path.write_text(json.dumps(survey.layout(size=0.119)), encoding="utf-8")
    message = load_message(path)
    assert " " not in message
    assert list(json.loads(message)["tags"]) == ["107", "108"]
    tags, frame_id = parse_layout(message)
    assert frame_id == "map" and set(tags) == {107, 108}
    assert tags[107].x == pytest.approx(TAG_A.x, abs=0.01)


@pytest.mark.parametrize(
    "layout",
    [
        {"frame": "world", "tags": {"1": {"x": 0, "y": 0}}},
        {"frame": "map", "tags": {}},
        {"frame": "map"},
        {"frame": "map", "tags": {"1": {"x": 0}}},
    ],
)
def test_layout_that_consumers_would_drop_is_refused(layout):
    with pytest.raises(ValueError):
        layout_message(layout)
