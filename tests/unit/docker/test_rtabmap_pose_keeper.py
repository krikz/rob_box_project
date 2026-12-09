"""Сторож позы rtabmap: поза робота переживает обрыв питания (#5323).

Узел rtabmap пишет последнюю позу в базу только при своём закрытии. После обрыва питания он ставит робота туда,
где его в последний раз остановили штатно, и по одному лидару себя не находит (HIL 09.12.2026: 0 из 3).
``docker/main/scripts/rtabmap/pose_keeper.py`` пишет позу в файл рядом с картой и на старте отдаёт её узлу —
но только когда файл базы с момента записи не менялся: тогда узел при закрытии в неё ничего не дописал.

Здесь без ROS и без робота проверяется:

* решение на старте (:func:`decide`) — таблица случаев, включая границы порогов;
* когда поза пишется (``Recorder``): сдвиг, остановка, дрожание стоящего робота;
* файл сторожа: две ячейки, запись поверх более старой; оборванная запись оставляет прошлую позу;
* сценарии целиком (``Keeper``) на настоящих файлах: обрыв, штатная остановка, двойной обрыв, перезапуск
  самого сторожа, узел не принял позу, робот поехал раньше подтверждения;
* обвязка ``supervise``: перезапуск с растущей паузой, остановка по SIGTERM;
* ``start_rtabmap.sh``: сторож запускается рядом с узлом и не входит в обязательные процессы.

Чего здесь нет: узел ROS (``run``) и приём позы самим rtabmap — это проверяется на стенде HIL, вывод — в PR.
"""

from __future__ import annotations

import importlib.util
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
KEEPER_PATH = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "pose_keeper.py"
START_SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "start_rtabmap.sh"

_spec = importlib.util.spec_from_file_location("pose_keeper", KEEPER_PATH)
pose_keeper = importlib.util.module_from_spec(_spec)
sys.modules["pose_keeper"] = pose_keeper  # dataclass ищет модуль класса по имени
_spec.loader.exec_module(pose_keeper)

Pose = pose_keeper.Pose
State = pose_keeper.State

linux_only = pytest.mark.skipif(sys.platform != "linux", reason="сигналы POSIX")

#: Дрожание оценки стоящего робота, замер 09.12.2026 (37 обновлений): размах 0.035 м и 1.33°, σ 7 мм и 0.33°.
MEASURED_JITTER_RANGE_M = 0.035
MEASURED_JITTER_RANGE_DEG = 1.33
MEASURED_JITTER_SIGMA_M = 0.007
MEASURED_JITTER_SIGMA_DEG = 0.33


# ── Пороги ───────────────────────────────────────────────────────────────────


def test_thresholds_sit_above_the_measured_jitter_and_in_order() -> None:
    # Порог записи выше размаха дрожания: стоящий робот на диск не пишет.
    assert pose_keeper.RECORD_MOVE_M > MEASURED_JITTER_RANGE_M
    assert pose_keeper.RECORD_TURN_DEG > MEASURED_JITTER_RANGE_DEG
    # Полоса «встал» шире дрожания, но уже порога записи.
    assert MEASURED_JITTER_RANGE_M < pose_keeper.STILL_MOVE_M < pose_keeper.RECORD_MOVE_M
    assert MEASURED_JITTER_RANGE_DEG < pose_keeper.STILL_TURN_DEG < pose_keeper.RECORD_TURN_DEG
    # Вмешательство — только при расхождении заметнее порога записи с дрожанием: иначе сторож «возвращал» бы
    # позу, которая отличается от записанной лишь тем, что запись делается не на каждое обновление.
    assert pose_keeper.RESTORE_MOVE_M >= pose_keeper.RECORD_MOVE_M + MEASURED_JITTER_RANGE_M
    assert pose_keeper.RESTORE_TURN_DEG >= pose_keeper.RECORD_TURN_DEG + MEASURED_JITTER_RANGE_DEG
    assert pose_keeper.RESTORE_REPEAT_UPDATES < pose_keeper.RESTORE_CONFIRM_UPDATES


def test_heading_difference_wraps_around_180_degrees() -> None:
    moved, turned = Pose(1.0, 2.0, 179.0).distance_to(Pose(4.0, 6.0, -179.0))
    assert moved == pytest.approx(5.0)
    assert turned == pytest.approx(2.0)


# ── Поза из статистики узла ──────────────────────────────────────────────────


def test_pose_is_read_from_the_three_statistics_keys() -> None:
    keys = ["Loop/Id", pose_keeper.STAT_YAW, pose_keeper.STAT_X, "Memory/Working_memory_size", pose_keeper.STAT_Y]
    values = [0.0, -12.5, 1.857, 412.0, 0.323]
    assert pose_keeper.pose_from_stats(keys, values) == Pose(1.857, 0.323, -12.5)


@pytest.mark.parametrize(
    "keys,values",
    [
        ([], []),
        ([pose_keeper.STAT_X, pose_keeper.STAT_Y], [1.0, 2.0]),  # курса нет
        ([pose_keeper.STAT_X, pose_keeper.STAT_Y, pose_keeper.STAT_YAW], [1.0, float("nan"), 3.0]),
        ([pose_keeper.STAT_X, pose_keeper.STAT_Y, pose_keeper.STAT_YAW], [1.0, 2.0, float("inf")]),
    ],
)
def test_update_without_a_complete_finite_pose_is_skipped(keys, values) -> None:
    assert pose_keeper.pose_from_stats(keys, values) is None


# ── Решение на старте ────────────────────────────────────────────────────────

DB = "/maps/rtabmap.db"
STAMP = "3367937:14073856:1796845211973699675"
RECORDED = Pose(4.0, -2.0, 90.0)
NODE_ELSEWHERE = Pose(0.5, 0.1, 3.0)


def recorded_state(**changes) -> State:
    values = dict(
        boot="previous", pose_x=RECORDED.x, pose_y=RECORDED.y, pose_yaw_deg=RECORDED.yaw_deg, db=DB, db_stamp=STAMP
    )
    values.update(changes)
    return State(**values)


def test_interrupted_session_gives_the_recorded_pose_back() -> None:
    restore, reason = pose_keeper.decide(recorded_state(), "localization", DB, STAMP, NODE_ELSEWHERE)
    assert restore
    assert "не менялся" in reason and "оборван" in reason


@pytest.mark.parametrize(
    "state,start_mode,database,stamp,node_pose,why",
    [
        (None, "localization", DB, STAMP, NODE_ELSEWHERE, "файла с позой нет"),
        (recorded_state(pose_x=None), "localization", DB, STAMP, NODE_ELSEWHERE, "в файле нет позы"),
        # Старт в mapping: узел начинает новую карту, чужая поза ему не нужна.
        (recorded_state(), "mapping", DB, STAMP, NODE_ELSEWHERE, "старт в режиме mapping"),
        # Запись сделана на другой карте.
        (recorded_state(), "localization", "/maps/sklad.db", STAMP, NODE_ELSEWHERE, "для другой базы"),
        (recorded_state(), "localization", DB, None, NODE_ELSEWHERE, "не читается"),
        # Штатная остановка: узел дописал базу, время изменения другое.
        (recorded_state(), "localization", DB, "3367937:14073856:1796845999000000000", NODE_ELSEWHERE, "менялся"),
        # Файл базы подменили: другой inode.
        (recorded_state(), "localization", DB, "42:14073856:1796845211973699675", NODE_ELSEWHERE, "менялся"),
        # Робот после обрыва там же, где его остановили штатно: трогать нечего.
        (recorded_state(), "localization", DB, STAMP, Pose(4.03, -2.02, 91.0), "совпадает"),
    ],
)
def test_recorded_pose_is_not_given_back(state, start_mode, database, stamp, node_pose, why) -> None:
    restore, reason = pose_keeper.decide(state, start_mode, database, stamp, node_pose)
    assert not restore
    assert why in reason


@pytest.mark.parametrize(
    "node_pose,expected",
    [
        (Pose(RECORDED.x + 0.10, RECORDED.y, RECORDED.yaw_deg), False),  # ровно порог — ещё «совпадает»
        (Pose(RECORDED.x + 0.11, RECORDED.y, RECORDED.yaw_deg), True),
        (Pose(RECORDED.x, RECORDED.y, RECORDED.yaw_deg + 5.0), False),
        (Pose(RECORDED.x, RECORDED.y, RECORDED.yaw_deg + 5.1), True),
        (Pose(RECORDED.x, RECORDED.y, RECORDED.yaw_deg - 180.0), True),
    ],
)
def test_restore_threshold_edges(node_pose, expected) -> None:
    restore, _reason = pose_keeper.decide(recorded_state(), "localization", DB, STAMP, node_pose)
    assert restore is expected


# ── Поза до запуска узла ─────────────────────────────────────────────────────
# Основной путь: start_rtabmap.sh спрашивает start-pose и передаёт позу узлу аргументом launch initial_pose.
# Через тему поза приходит после первого обновления узла, и Nav2 успевает нарисовать препятствия не там.


def test_untouched_database_makes_the_record_trusted_without_asking_the_node() -> None:
    pose, reason = pose_keeper.trusted_record(recorded_state(), "localization", DB, STAMP)
    assert pose == RECORDED
    assert "не менялся" in reason and "оборван" in reason


@pytest.mark.parametrize(
    "state,start_mode,database,stamp,why",
    [
        (None, "localization", DB, STAMP, "файла с позой нет"),
        (recorded_state(pose_yaw_deg=None), "localization", DB, STAMP, "в файле нет позы"),
        (recorded_state(), "mapping", DB, STAMP, "старт в режиме mapping"),
        (recorded_state(), "localization", "/maps/sklad.db", STAMP, "для другой базы"),
        (recorded_state(), "localization", DB, None, "не читается"),
        (recorded_state(), "localization", DB, "3367937:14073856:1796845999000000000", "менялся"),
    ],
)
def test_record_is_not_trusted(state, start_mode, database, stamp, why) -> None:
    pose, reason = pose_keeper.trusted_record(state, start_mode, database, stamp)
    assert pose is None
    assert why in reason


def test_launch_pose_is_six_numbers_with_the_heading_in_radians() -> None:
    assert pose_keeper.launch_pose(Pose(-3.5, 2.25, -90.0)) == "-3.500000 2.250000 0.000000 0.000000 0.000000 -1.570796"
    text = pose_keeper.launch_pose(Pose(4.3990445, 3.5129771, 99.24324))
    x, y, z, roll, pitch, yaw = (float(value) for value in text.split(" "))
    assert (z, roll, pitch) == (0.0, 0.0, 0.0)
    # Шесть знаков после запятой: микрон и доля угловой секунды — точнее записанной позы.
    assert x == pytest.approx(4.3990445, abs=1e-6) and y == pytest.approx(3.5129771, abs=1e-6)
    assert yaw == pytest.approx(math.radians(99.24324), abs=1e-6)
    assert all(len(value.split(".")[1]) == 6 for value in text.split(" "))


def test_start_pose_command_prints_the_pose_only_for_a_trusted_record(
    tmp_path: Path, capsys: pytest.CaptureFixture
) -> None:
    database = tmp_path / "rtabmap.db"
    database.write_bytes(b"map")
    state = tmp_path / ".last_pose.json"
    arguments = ["--state", str(state), "--active-db-state", str(tmp_path / ".active_db"), "--default-db", str(database)]

    assert pose_keeper.main(["start-pose", *arguments]) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and "файла с позой нет" in captured.err

    recorded = recorded_state(db=str(database), db_stamp=pose_keeper.db_stamp(str(database)))
    pose_keeper.save_state(str(state), recorded)
    assert pose_keeper.main(["start-pose", *arguments]) == 0
    captured = capsys.readouterr()
    assert captured.out == pose_keeper.launch_pose(RECORDED) + "\n"  # на stdout — только поза: её читает скрипт
    assert "начальная поза узлу" in captured.err

    assert pose_keeper.main(["start-pose", *arguments, "--start-mode", "mapping"]) == 0
    assert capsys.readouterr().out == ""

    with open(database, "ab") as handle:  # узел закрылся штатно и дописал базу
        handle.write(b"last pose")
    assert pose_keeper.main(["start-pose", *arguments]) == 0
    captured = capsys.readouterr()
    assert captured.out == "" and "менялся" in captured.err


# ── Когда поза пишется ───────────────────────────────────────────────────────


def test_first_pose_is_written_at_once() -> None:
    recorder = pose_keeper.Recorder()
    assert recorder.feed(Pose(1.0, 1.0, 0.0)) == Pose(1.0, 1.0, 0.0)


def test_standing_robot_writes_the_median_once_and_then_nothing() -> None:
    recorder = pose_keeper.Recorder()
    generator = random.Random(5323)
    written = []
    for _ in range(600):  # десять минут стоя
        pose = Pose(
            1.857 + generator.gauss(0.0, MEASURED_JITTER_SIGMA_M),
            0.323 + generator.gauss(0.0, MEASURED_JITTER_SIGMA_M),
            -12.2 + generator.gauss(0.0, MEASURED_JITTER_SIGMA_DEG),
        )
        result = recorder.feed(pose)
        if result is not None:
            written.append(result)
    # Первая поза и медиана пяти обновлений — всё: дрожание оценки на диск не пишется.
    assert len(written) == 2
    moved, turned = written[1].distance_to(Pose(1.857, 0.323, -12.2))
    assert moved < 0.02 and turned < 1.0


def test_moving_robot_is_never_further_than_the_threshold_from_the_record() -> None:
    recorder = pose_keeper.Recorder()
    writes = 0
    for step in range(200):  # 2 см на обновление по дуге
        pose = Pose(0.02 * step, 0.001 * step * step / 10.0, 0.4 * step)
        if recorder.feed(pose) is not None:
            writes += 1
        moved, turned = pose.distance_to(recorder.recorded)
        assert moved < pose_keeper.RECORD_MOVE_M and turned < pose_keeper.RECORD_TURN_DEG
    assert writes > 50


def test_turn_in_place_is_written() -> None:
    recorder = pose_keeper.Recorder()
    recorder.start_from(Pose(1.0, 1.0, 0.0))
    assert recorder.feed(Pose(1.0, 1.0, 1.9)) is None
    assert recorder.feed(Pose(1.0, 1.0, 2.0)) == Pose(1.0, 1.0, 2.0)


def test_robot_that_stopped_again_gets_a_fresh_median() -> None:
    recorder = pose_keeper.Recorder()
    recorder.start_from(Pose(0.0, 0.0, 0.0))
    assert recorder.feed(Pose(1.0, 0.0, 0.0)) == Pose(1.0, 0.0, 0.0)  # поехал
    results = [recorder.feed(Pose(1.0 + 0.004 * index, 0.0, 0.1 * index)) for index in range(5)]
    # В окно из пяти обновлений входит последнее обновление хода: медиана пишется на четвёртом обновлении стоя.
    assert results[:3] == [None, None, None]
    settled = [result for result in results if result is not None]
    assert len(settled) == 1
    assert settled[0].x == pytest.approx(1.004, abs=0.004)
    assert recorder.feed(Pose(1.01, 0.0, 0.2)) is None  # стоит дальше — больше не пишем


def test_median_heading_survives_the_180_degree_seam() -> None:
    middle = pose_keeper.median_pose([Pose(0, 0, 179.0), Pose(0, 0, -179.5), Pose(0, 0, 179.8)])
    assert abs(abs(middle.yaw_deg) - 179.8) < 1e-6


# ── Файл сторожа ─────────────────────────────────────────────────────────────


def slot_with(body: str) -> bytes:
    """Ячейка с верной контрольной суммой и произвольным содержимым — как её записал бы другой писатель."""
    raw = body.encode("utf-8")
    line = b"%08x " % zlib.crc32(raw) + raw
    return line + b" " * (pose_keeper.SLOT_BYTES - len(line) - 1) + b"\n"


EMPTY_SLOT = b" " * (pose_keeper.SLOT_BYTES - 1) + b"\n"
GOOD_RECORD = '{"version": 1, "seq": 7, "pose_x": 1, "pose_y": 2, "pose_yaw_deg": 3}'


def test_state_survives_a_round_trip_and_leaves_no_temporary_file(tmp_path: Path) -> None:
    path = tmp_path / ".last_pose.json"
    state = recorded_state(ref_id=3380, written_at="2026-12-09T20:27:29Z")
    assert pose_keeper.save_state(str(path), state)
    assert pose_keeper.load_state(str(path)) == state
    assert sorted(entry.name for entry in tmp_path.iterdir()) == [".last_pose.json"]
    # Две ячейки по блоку; файл читается глазами: строка на ячейку, в первой — запись.
    raw = path.read_bytes()
    assert len(raw) == pose_keeper.SLOTS * pose_keeper.SLOT_BYTES
    first, second = raw.decode("utf-8").splitlines()
    assert json.loads(first.split(" ", 1)[1])["pose_x"] == RECORDED.x
    assert second.strip() == ""


def test_each_write_goes_over_the_older_slot_and_the_file_never_grows(tmp_path: Path) -> None:
    path = tmp_path / ".last_pose.json"
    for index in range(1, 8):
        assert pose_keeper.save_state(str(path), recorded_state(pose_x=float(index)))
        assert pose_keeper.load_state(str(path)).pose_x == float(index)
        assert path.stat().st_size == pose_keeper.SLOTS * pose_keeper.SLOT_BYTES
        slots = pose_keeper.read_slots(str(path))
        if index > 1:
            # В файле всегда две последние записи: новая легла поверх более старой.
            assert sorted(slot[1].pose_x for slot in slots) == [float(index - 1), float(index)]
            assert sorted(slot[0] for slot in slots) == [index - 1, index]
    assert sorted(entry.name for entry in tmp_path.iterdir()) == [".last_pose.json"]


@pytest.mark.parametrize("torn", ["zeros", "half", "flipped_bit"])
def test_write_cut_by_power_loss_leaves_the_previous_pose(tmp_path: Path, torn: str) -> None:
    path = tmp_path / ".last_pose.json"
    for index in (1, 2, 3):
        pose_keeper.save_state(str(path), recorded_state(pose_x=float(index)))
    raw = bytearray(path.read_bytes())
    slots = pose_keeper.read_slots(str(path))
    newest = 0 if slots[0][0] > slots[1][0] else 1
    begin = newest * pose_keeper.SLOT_BYTES
    if torn == "zeros":
        raw[begin : begin + pose_keeper.SLOT_BYTES] = bytes(pose_keeper.SLOT_BYTES)
    elif torn == "half":  # половина ячейки — от записи, которую оборвали
        raw[begin + 60 : begin + pose_keeper.SLOT_BYTES] = bytes(pose_keeper.SLOT_BYTES - 60)
    else:
        raw[begin + 40] ^= 0x01
    path.write_bytes(bytes(raw))
    assert pose_keeper.load_state(str(path)).pose_x == 2.0
    # Следующая запись ложится в испорченную ячейку, целая остаётся.
    assert pose_keeper.save_state(str(path), recorded_state(pose_x=4.0))
    assert sorted(slot[1].pose_x for slot in pose_keeper.read_slots(str(path))) == [2.0, 4.0]


BROKEN_FILES = {
    "пустой файл": b"",
    "обрывок": b"{",
    "один JSON, не две ячейки": b'{"version": 1, "pose_x": 1, "pose_y": 2, "pose_yaw_deg": 3}\n',
    "две пустые ячейки": EMPTY_SLOT + EMPTY_SLOT,
    "нули": bytes(2 * 4096),
    "не объект": slot_with("[]") + EMPTY_SLOT,
    "чужая версия": slot_with(GOOD_RECORD.replace('"version": 1', '"version": 99')) + EMPTY_SLOT,
    "номер строкой": slot_with(GOOD_RECORD.replace('"seq": 7', '"seq": "7"')) + EMPTY_SLOT,
    "NaN в позе": slot_with(GOOD_RECORD.replace('"pose_x": 1', '"pose_x": NaN')) + EMPTY_SLOT,
    "поза строкой": slot_with(GOOD_RECORD.replace('"pose_x": 1', '"pose_x": "1.0"')) + EMPTY_SLOT,
    "поза булева": slot_with(GOOD_RECORD.replace('"pose_x": 1', '"pose_x": true')) + EMPTY_SLOT,
    "база числом": slot_with(GOOD_RECORD[:-1] + ', "db": 7}') + EMPTY_SLOT,
    "сумма не та": b"00000000 " + slot_with(GOOD_RECORD)[9:] + EMPTY_SLOT,
}


@pytest.mark.parametrize("content", list(BROKEN_FILES.values()), ids=list(BROKEN_FILES))
def test_broken_state_file_is_no_record(tmp_path: Path, content: bytes) -> None:
    path = tmp_path / ".last_pose.json"
    path.write_bytes(content)
    assert pose_keeper.load_state(str(path)) is None
    # И такой файл не мешает писать дальше: чужой формат заменяется, пустые ячейки заполняются.
    assert pose_keeper.save_state(str(path), recorded_state())
    assert pose_keeper.load_state(str(path)).pose == RECORDED
    assert path.stat().st_size == pose_keeper.SLOTS * pose_keeper.SLOT_BYTES


def test_missing_state_file_is_no_record(tmp_path: Path) -> None:
    assert pose_keeper.load_state(str(tmp_path / "нет.json")) is None


def test_unknown_fields_of_a_newer_writer_are_ignored(tmp_path: Path) -> None:
    path = tmp_path / ".last_pose.json"
    path.write_bytes(slot_with(GOOD_RECORD[:-1] + ', "later": "x"}') + EMPTY_SLOT)
    assert pose_keeper.load_state(str(path)).pose == Pose(1, 2, 3)


def test_failed_write_is_reported_not_raised(tmp_path: Path) -> None:
    assert pose_keeper.save_state(str(tmp_path / "нет_каталога" / ".last_pose.json"), State()) is False


def test_record_fits_the_slot_with_room_to_spare() -> None:
    longest = recorded_state(
        boot="f" * 32,
        pose_x=-123.45678901234567,
        pose_y=-123.45678901234567,
        pose_yaw_deg=-179.99999999999997,
        db="/maps/" + "очень-длинное-имя-места-" * 8 + ".db",
        db_stamp="18446744073709551615:9223372036854775807:1796851875137499365",
        ref_id=2**31,
        written_at="2026-12-09T21:40:48Z",
    )
    line = pose_keeper.encode_slot(longest, 2**40).rstrip(b" \n")
    assert len(line) < pose_keeper.SLOT_BYTES // 2
    assert len(pose_keeper.encode_slot(longest, 1)) == pose_keeper.SLOT_BYTES


def test_database_stamp_follows_every_change_of_the_file(tmp_path: Path) -> None:
    database = tmp_path / "rtabmap.db"
    assert pose_keeper.db_stamp(str(database)) is None
    database.write_bytes(b"map")
    first = pose_keeper.db_stamp(str(database))
    assert first == pose_keeper.db_stamp(str(database))  # чтение отпечаток не меняет

    with open(database, "ab") as handle:  # узел дописал базу
        handle.write(b"pose")
    grown = pose_keeper.db_stamp(str(database))
    assert grown != first

    status = database.stat()  # запись того же размера: меняется только время
    os.utime(database, ns=(status.st_atime_ns, status.st_mtime_ns + 1_000_000))
    touched = pose_keeper.db_stamp(str(database))
    assert touched != grown

    (tmp_path / "other.db").write_bytes(b"another map")  # файл базы подменили другой картой
    os.replace(tmp_path / "other.db", database)
    assert pose_keeper.db_stamp(str(database)) != touched


def test_active_database_is_the_recorded_one_or_the_service_default(tmp_path: Path) -> None:
    record = tmp_path / ".active_db"
    assert pose_keeper.active_db(str(record), DB) == DB
    record.write_text("\n", encoding="utf-8")
    assert pose_keeper.active_db(str(record), DB) == DB
    record.write_text("/maps/sklad.db\n", encoding="utf-8")
    assert pose_keeper.active_db(str(record), DB) == "/maps/sklad.db"


# ── Сценарии целиком ─────────────────────────────────────────────────────────


class Robot:
    """Каталог карт с базой и «узел rtabmap»: помнит отданные ему позы."""

    def __init__(self, directory: Path) -> None:
        self.directory = directory
        self.database = directory / "rtabmap.db"
        self.database.write_bytes(b"map")
        self.state = directory / ".last_pose.json"
        self.received: list = []
        self.boots = 0

    def boot(self, start_mode: str = "localization", boot: str | None = None):
        """Новый запуск контейнера: свежий сторож со своей меткой."""
        self.boots += 1
        return pose_keeper.Keeper(
            str(self.state),
            boot or f"boot-{self.boots}",
            start_mode,
            str(self.directory / ".active_db"),
            str(self.database),
            self.received.append,
        )

    def close_gracefully(self) -> None:
        """Штатное закрытие узла: он дописывает базу."""
        with open(self.database, "ab") as handle:
            handle.write(b"last pose")

    def recorded(self) -> State:
        return pose_keeper.load_state(str(self.state))


@pytest.fixture
def robot(tmp_path: Path) -> Robot:
    return Robot(tmp_path)


HOME = Pose(0.0, 0.0, 0.0)  # где робота в последний раз остановили штатно
PARKED = Pose(6.2, -1.4, 135.0)  # куда он уехал и где встал


def drive(keeper, start: Pose, end: Pose, updates: int = 30) -> None:
    """Проехать от ``start`` до ``end`` и постоять: по обновлению в секунду."""
    for index in range(1, updates + 1):
        share = index / updates
        keeper.on_update(
            Pose(
                start.x + (end.x - start.x) * share,
                start.y + (end.y - start.y) * share,
                start.yaw_deg + (end.yaw_deg - start.yaw_deg) * share,
            ),
            ref_id=index,
        )
    for index in range(pose_keeper.STILL_SAMPLES + 1):
        keeper.on_update(end, ref_id=updates + index)


def test_first_start_only_records(robot: Robot) -> None:
    keeper = robot.boot()
    keeper.on_update(HOME, ref_id=1)
    assert robot.received == []
    state = robot.recorded()
    assert state.pose == HOME and state.boot == "boot-1"
    assert state.db == str(robot.database) and state.db_stamp == pose_keeper.db_stamp(str(robot.database))


def test_power_cut_gives_the_parked_pose_back(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    assert robot.recorded().pose == PARKED
    # Обрыв питания: узел базу не дописал. После включения он поднимается там, где его остановили штатно.
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]
    assert robot.recorded().boot == "boot-1"  # пока узел позу не подтвердил, запись прошлого запуска цела
    # Узел принял позу: дальше он сообщает её с обычным дрожанием.
    second.on_update(Pose(PARKED.x + 0.01, PARKED.y - 0.01, PARKED.yaw_deg + 0.3), ref_id=2)
    assert robot.received == [PARKED]
    assert robot.recorded().boot == "boot-2"
    assert "поза восстановлена" in capsys.readouterr().err


def test_node_that_got_the_pose_at_start_is_left_alone(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    # Обрыв. Стартовый скрипт спросил start-pose и передал позу узлу до запуска: узел поднялся уже в ней.
    database, stamp = str(robot.database), pose_keeper.db_stamp(str(robot.database))
    given, _reason = pose_keeper.trusted_record(robot.recorded(), "localization", database, stamp)
    assert given == PARKED
    second = robot.boot()
    second.on_update(Pose(PARKED.x + 0.004, PARKED.y - 0.003, PARKED.yaw_deg + 0.2), ref_id=1)
    assert robot.received == []  # через тему отдавать нечего
    assert "совпадает с записанной" in capsys.readouterr().err
    assert robot.recorded().boot == "boot-2"


def test_graceful_stop_leaves_the_node_pose_alone(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.close_gracefully()
    # Узел поднялся со своей позой из базы; даже если она не та, что в записи, сторож её не трогает.
    second = robot.boot()
    second.on_update(Pose(PARKED.x + 0.5, PARKED.y, PARKED.yaw_deg), ref_id=1)
    assert robot.received == []
    assert "файл базы менялся после записи позы" in capsys.readouterr().err
    assert robot.recorded().pose == Pose(PARKED.x + 0.5, PARKED.y, PARKED.yaw_deg)


def test_power_cut_where_the_robot_was_stopped_gracefully_changes_nothing(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    second = robot.boot()
    second.on_update(Pose(0.02, -0.01, 0.4), ref_id=1)
    assert robot.received == []


def test_second_power_cut_before_the_keeper_decided_still_restores(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.boot()  # включили и выключили раньше, чем узел дал первое обновление
    third = robot.boot()
    third.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]


def test_power_cut_in_the_middle_of_a_restore_restores_again(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot()
    second.on_update(HOME, ref_id=1)  # позу отдал, подтверждения не дождался — снова обрыв
    third = robot.boot()
    third.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED, PARKED]


def test_every_power_cut_in_a_row_restores_the_same_pose(robot: Robot) -> None:
    # Робота выключают тумблером каждый раз: узел базу не дописывает никогда.
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    for _ in range(3):
        keeper = robot.boot()
        keeper.on_update(HOME, ref_id=1)
        keeper.on_update(PARKED, ref_id=2)
        drive(keeper, PARKED, PARKED, updates=3)
    assert robot.received == [PARKED, PARKED, PARKED]


def test_mapping_start_never_gets_a_pose(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot(start_mode="mapping")
    second.on_update(HOME, ref_id=1)
    assert robot.received == []


def test_pose_of_another_map_is_not_used(robot: Robot) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    other = robot.directory / "sklad.db"
    other.write_bytes(b"another map")
    (robot.directory / ".active_db").write_text(str(other) + "\n", encoding="utf-8")
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == []
    assert robot.recorded().db == str(other)


def test_node_that_ignores_the_pose_is_asked_again_and_then_reported(
    robot: Robot, capsys: pytest.CaptureFixture
) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot()
    for index in range(pose_keeper.RESTORE_CONFIRM_UPDATES + 1):
        second.on_update(HOME, ref_id=index)
    repeats = (pose_keeper.RESTORE_CONFIRM_UPDATES - 1) // pose_keeper.RESTORE_REPEAT_UPDATES
    assert robot.received == [PARKED] * (1 + repeats)
    assert "ОШИБКА: узел позу не принял" in capsys.readouterr().err
    # Дальше пишется то, что сообщает узел, и позу ему больше не отдают.
    assert robot.recorded().pose == HOME
    drive(second, HOME, Pose(1.0, 0.0, 0.0), updates=10)
    assert robot.received == [PARKED] * (1 + repeats)


def test_restore_is_dropped_when_the_robot_already_moves(robot: Robot, capsys: pytest.CaptureFixture) -> None:
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    # Узел позу принял, но робот уже едет: следующее обновление — в 0.3 м от записанной. Повтор отбросил бы его.
    moving = Pose(PARKED.x + 0.3, PARKED.y, PARKED.yaw_deg)
    for index in range(pose_keeper.RESTORE_CONFIRM_UPDATES + 2):
        second.on_update(Pose(moving.x + 0.3 * index, moving.y, moving.yaw_deg), ref_id=2 + index)
    assert robot.received == [PARKED]
    assert "позу больше не отдаю" in capsys.readouterr().err


def test_keeper_restarted_within_one_container_start_never_restores(
    robot: Robot, capsys: pytest.CaptureFixture
) -> None:
    first = robot.boot(boot="same-container")
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    # Узел сторожа упал и поднят обвязкой, робот за это время уехал на два метра. Узел rtabmap не перезапускался:
    # вернуть ему записанную позу значило бы отбросить локализацию назад.
    away = Pose(PARKED.x - 2.0, PARKED.y, PARKED.yaw_deg)
    again = robot.boot(boot="same-container")
    again.on_update(away, ref_id=50)
    assert robot.received == []
    assert robot.recorded().pose == away
    assert "перезапущен в том же запуске" in capsys.readouterr().err


def test_standing_robot_follows_a_database_that_is_being_written(robot: Robot) -> None:
    # Съёмка карты: узел пишет базу, робот стоит. Запись позы обязана нести нынешний отпечаток —
    # иначе после обрыва ей не поверили бы.
    first = robot.boot()
    first.on_update(HOME, ref_id=1)
    drive(first, HOME, PARKED)
    robot.close_gracefully()  # база изменилась при живом узле
    assert robot.recorded().db_stamp != pose_keeper.db_stamp(str(robot.database))
    first.on_update(PARKED, ref_id=99)
    assert robot.recorded().db_stamp == pose_keeper.db_stamp(str(robot.database))
    assert robot.recorded().pose == PARKED
    second = robot.boot()
    second.on_update(HOME, ref_id=1)
    assert robot.received == [PARKED]


def test_unwritable_state_is_reported_once_and_recovers(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    database = tmp_path / "rtabmap.db"
    database.write_bytes(b"map")
    missing = tmp_path / "later"
    keeper = pose_keeper.Keeper(
        str(missing / ".last_pose.json"), "boot-1", "localization", str(tmp_path / ".active_db"), str(database), print
    )
    for index in range(5):
        keeper.on_update(Pose(0.1 * index, 0.0, 0.0), ref_id=index)
    errors = capsys.readouterr().err
    assert errors.count("ОШИБКА: не могу записать") == 1
    missing.mkdir()
    keeper.on_update(Pose(0.4, 0.0, 0.0), ref_id=6)  # стоит на месте: пишется из-за неудачи прошлой записи
    assert pose_keeper.load_state(str(missing / ".last_pose.json")).pose is not None
    assert "снова идёт" in capsys.readouterr().err


# ── Обвязка ──────────────────────────────────────────────────────────────────


class FakeChild:
    """Подставной узел: ``poll`` отдаёт код выхода после заданного числа опросов."""

    def __init__(self, polls: int, code: int) -> None:
        self.polls = polls
        self.code = code
        self.returncode = None
        self.terminated = 0
        self.killed = 0

    def poll(self):
        if self.polls > 0:
            self.polls -= 1
            return None
        self.returncode = self.code
        return self.code

    def terminate(self) -> None:
        self.terminated += 1

    def kill(self) -> None:
        self.killed += 1
        self.polls = 0


def run_supervise(lifetimes: list, **options):
    """Прогнать ``supervise`` на подставных узлах: каждый живёт заданное число опросов. Вернуть паузы и журнал."""
    now = [0.0]
    naps: list = []
    lines: list = []
    children = [FakeChild(polls, 1) for polls in lifetimes]
    feed = iter(children)

    def sleep(seconds: float) -> None:
        now[0] += seconds
        naps.append(seconds)

    handlers = {number: signal.getsignal(number) for number in (signal.SIGTERM, signal.SIGINT)}
    try:
        code = pose_keeper.supervise(
            ["node"],
            rounds=len(lifetimes),
            popen=lambda command: next(feed),
            clock=lambda: now[0],
            sleep=sleep,
            log=lines.append,
            **options,
        )
    finally:
        for number, handler in handlers.items():
            signal.signal(number, handler)
    return code, lines, children


def pauses(lines: list) -> list:
    return [int(line.rsplit("через ", 1)[1].split()[0]) for line in lines]


def test_supervisor_restarts_a_node_that_exits() -> None:
    code, lines, _children = run_supervise([0, 0, 0])
    assert code == 0
    assert len(lines) == 3
    assert all("узел сторожа вышел с кодом 1" in line for line in lines)


def test_pause_doubles_for_a_node_that_dies_at_once_up_to_the_ceiling() -> None:
    _code, lines, _children = run_supervise([0] * 9)
    assert pauses(lines) == [10, 20, 40, 80, 160, 320, 600, 600, 600]


def test_node_that_lived_long_starts_again_from_the_first_pause() -> None:
    long_life = int(pose_keeper.RESPAWN_HEALTHY_S / pose_keeper.SUPERVISE_POLL_S) + 1
    _code, lines, _children = run_supervise([0, 0, long_life, 0])
    assert pauses(lines) == [10, 20, 10, 20]


def test_supervise_command_hands_the_node_one_boot_mark_and_the_same_arguments(monkeypatch) -> None:
    seen = {}

    def fake_supervise(command):
        seen["command"] = list(command)
        return 0

    monkeypatch.setattr(pose_keeper, "supervise", fake_supervise)
    arguments = ["--state", "/maps/.last_pose.json", "--start-mode", "localization"]
    arguments += ["--active-db-state", "/maps/.active_db", "--default-db", "/maps/rtabmap.db"]
    ros_arguments = ["--ros-args", "-p", "use_sim_time:=true"]
    assert pose_keeper.main(["supervise", *arguments, *ros_arguments]) == 0
    command = seen["command"]
    assert command[0] == sys.executable
    assert Path(command[1]) == KEEPER_PATH
    assert command[2:4] == ["run", "--boot"]
    assert len(command[4]) == 32 and int(command[4], 16) >= 0
    assert command[5:] == arguments + ros_arguments


def test_selftest_and_show_need_no_ros(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    assert pose_keeper.main(["selftest"]) == 0
    assert pose_keeper.main(["show", "--state", str(tmp_path / "нет.json")]) == 0
    assert capsys.readouterr().out.strip() == "{}"
    path = tmp_path / ".last_pose.json"
    pose_keeper.save_state(str(path), recorded_state())
    assert pose_keeper.main(["show", "--state", str(path)]) == 0
    assert json.loads(capsys.readouterr().out)["pose_x"] == RECORDED.x


#: Настоящая обвязка на настоящих процессах. «Узел» пишет свой PID и живёт; по флагу — не слышит SIGTERM.
SUPERVISE_DRIVER = r"""
import importlib.util, sys
spec = importlib.util.spec_from_file_location("pose_keeper", sys.argv[1])
module = importlib.util.module_from_spec(spec)
sys.modules["pose_keeper"] = module
spec.loader.exec_module(module)
module.STOP_WAIT_S = 1.0
node = (
    "import os, signal, sys, time\n"
    "if sys.argv[2] == 'deaf': signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
    "open(sys.argv[1], 'w').write(str(os.getpid()))\n"
    "time.sleep(300)\n"
)
sys.exit(module.supervise([sys.executable, "-c", node, sys.argv[2], sys.argv[3]]))
"""


def process_is_gone(pid: int, timeout_s: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        # Зомби до wait родителя ещё «жив» для kill -0: смотрим состояние процесса.
        try:
            if Path(f"/proc/{pid}/stat").read_text(encoding="utf-8").rsplit(")", 1)[1].split()[0] == "Z":
                return True
        except OSError:
            return True
        time.sleep(0.05)
    return False


@linux_only
@pytest.mark.parametrize("hearing", ["hears", "deaf"])
def test_sigterm_stops_the_supervisor_and_its_node(tmp_path: Path, hearing: str) -> None:
    pid_file = tmp_path / "node.pid"
    supervisor = subprocess.Popen(
        [sys.executable, "-c", SUPERVISE_DRIVER, str(KEEPER_PATH), str(pid_file), hearing],
        stderr=subprocess.PIPE,
        encoding="utf-8",
    )
    node_pid = None
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not (pid_file.exists() and pid_file.read_text().strip()):
            time.sleep(0.05)
        node_pid = int(pid_file.read_text())
        time.sleep(0.3)  # глухой «узел» должен успеть снять обработчик
        asked = time.monotonic()
        supervisor.send_signal(signal.SIGTERM)
        assert supervisor.wait(timeout=10) == 0
        took = time.monotonic() - asked
        assert process_is_gone(node_pid), "узел сторожа пережил обвязку"
        # Слышащий узел гасится сразу; глухого обвязка убивает через STOP_WAIT_S (здесь 1 с).
        assert took < (1.5 if hearing == "hears" else 3.5), f"остановка заняла {took:.1f} с"
        assert "новый запуск" not in supervisor.stderr.read()
    finally:
        if supervisor.poll() is None:
            supervisor.kill()
            supervisor.wait(timeout=10)
        if node_pid is not None:
            try:
                os.kill(node_pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


# ── Стартовый скрипт ─────────────────────────────────────────────────────────


def start_script_code() -> str:
    script = START_SCRIPT.read_text(encoding="utf-8")
    return "\n".join(line for line in script.splitlines() if not line.lstrip().startswith("#"))


def test_start_script_runs_the_keeper_beside_the_node() -> None:
    code = start_script_code()
    started = '/ros_scripts/ros_with_namespace.sh python3 /scripts/pose_keeper.py supervise "${POSE_KEEPER_ARGS[@]}" &'
    assert started in code
    # После launch и сторожа процессов: их $! не должен достаться сторожу позы.
    assert code.index("GUARD_PID=$!") < code.index(started) < code.index("POSE_KEEPER_PID=$!")
    # Сторож позы — не обязательный процесс: его падение не перезапускает rtabmap.
    assert 'python3 /ros_scripts/process_guard.py run "${REQUIRED_PROCESSES[@]}" &' in code
    assert not any("REQUIRED_PROCESSES" in line and "pose_keeper" in line for line in code.splitlines())
    assert 'wait -n "$LAUNCH_PID" "$GUARD_PID"' in code
    # Скрипт не запускается (старый чекаут, ошибка в файле) — rtabmap стартует без сторожа, с предупреждением.
    assert "if python3 /scripts/pose_keeper.py selftest >/dev/null 2>&1; then" in code
    assert "pose_keeper.py не запускается" in code


def test_keeper_node_gets_its_own_small_zenoh_session() -> None:
    # Пул приёма zenoh — на каждый линк (#4307): с конфигом контейнера rtabmap (16 МБ) узел сторожа держал бы
    # около 130 МБ ради одного сообщения в секунду. Свой файл конфига — чтобы не переписать конфиг узлов rtabmap.
    code = start_script_code()
    session = "ZENOH_RX_BUFFER_SIZE=65535 ZENOH_SESSION_CONFIG_OUT=/tmp/zenoh_session_config_pose_keeper.json5"
    assert session in code
    wrapper = (ROOT / "docker/common/scripts/ros_with_namespace.sh").read_text(encoding="utf-8")
    assert 'GENERATED_CONFIG="${ZENOH_SESSION_CONFIG_OUT:-/tmp/zenoh_session_config.json5}"' in wrapper
    assert 'ZENOH_RX_BUFFER_SIZE="${ZENOH_RX_BUFFER_SIZE:-16777216}"' in wrapper
    assert 'export ZENOH_SESSION_CONFIG_URI="$GENERATED_CONFIG"' in wrapper
    assert wrapper.rstrip().endswith('exec "$@"')  # $! в стартовом скрипте остаётся PID обвязки


def test_start_script_stops_the_keeper_with_the_node() -> None:
    code = start_script_code()
    stop = code[code.index("stop_launch() {") : code.index("trap ")]
    assert 'kill -TERM "$POSE_KEEPER_PID"' in stop
    assert stop.index('kill -TERM "$POSE_KEEPER_PID"') < stop.index('kill -INT "$LAUNCH_PID"')


def test_start_script_gives_the_keeper_the_database_mode_and_state_of_this_start() -> None:
    code = start_script_code()
    assert 'POSE_STATE="${RTABMAP_POSE_STATE:-/maps/.last_pose.json}"' in code
    assert (
        'POSE_KEEPER_ARGS=(--state "$POSE_STATE" --start-mode "$RTABMAP_START_MODE" '
        '--active-db-state "$ACTIVE_DB_STATE")'
    ) in code
    # База — та, что ушла в команду узла после подстановки базы прошлого запуска (#4346).
    assert code.index('LAUNCH_ARGS[index]="database_path:=$active_db"') < code.index("POSE_KEEPER_ARGS+=(--default-db")
    assert 'POSE_KEEPER_ARGS+=(--ros-args "${SIM_TIME_ROS_ARGS[@]}")' in code


def test_start_script_hands_the_trusted_pose_to_the_node_before_it_starts() -> None:
    code = start_script_code()
    asked = 'start_pose="$(python3 /scripts/pose_keeper.py start-pose "${POSE_KEEPER_ARGS[@]}")"'
    given = 'LAUNCH_ARGS+=("initial_pose:=$start_pose")'
    assert asked in code and given in code
    # Только в localization, только шесть чисел, и до того, как команда launch собрана.
    block = code[code.index('POSE_STATE="${RTABMAP_POSE_STATE') : code.index('echo "[start_rtabmap.sh] Launching with')]
    assert 'if [ "$RTABMAP_START_MODE" = "localization" ]; then' in block
    assert "start_pose_format='^-?[0-9]+\\.[0-9]+( -?[0-9]+\\.[0-9]+){5}$'" in block
    assert 'if [[ "$start_pose" =~ $start_pose_format ]]; then' in block
    assert block.index(asked) < block.index(given)
    assert code.index(given) < code.index("LAUNCH_COMMAND=(")
    # База у start-pose — та, что уйдёт узлу после подстановки базы прошлого запуска (#4346).
    assert code.index('LAUNCH_ARGS[index]="database_path:=$active_db"') < code.index(asked)


def test_keeper_state_lives_on_the_writable_maps_volume() -> None:
    yaml = pytest.importorskip("yaml")
    compose = yaml.safe_load((ROOT / "docker/main/docker-compose.yaml").read_text(encoding="utf-8"))
    volumes = compose["services"]["rtabmap"]["volumes"]
    assert "./scripts/rtabmap:/scripts:ro" in volumes
    assert "./maps:/maps" in volumes
    assert pose_keeper.DEFAULT_STATE.startswith("/maps/")
    assert pose_keeper.DEFAULT_ACTIVE_DB_STATE == "/maps/.active_db"
