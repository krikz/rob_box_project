#!/usr/bin/env python3
"""pose_keeper — поза робота переживает обрыв питания (#5323).

Узел rtabmap пишет последнюю позу в базу только при своём закрытии (#5312). Штатная остановка контейнера её
сохраняет, обрыв питания — нет: после включения rtabmap ставит робота туда, где его в последний раз остановили
штатно, и по одному лидару себя не находит (HIL 09.12.2026: 0 из 3).

Сторож живёт в контейнере rtabmap рядом с узлом:

* пока узел работает, читает позу ``map → base`` из статистики ``/rtabmap/info`` (раз в обновление, 1 Гц —
  слушатель TF в Python стоил бы долей ядра) и пишет её в файл рядом с картой, когда робот сдвинулся или
  встал. Вместе с позой — отпечаток файла базы на этот момент: inode, размер, время изменения. Файл — две
  ячейки по блоку: новая запись ложится поверх более старой, оборванная запись оставляет прошлую;
* на старте контейнера записанная поза возвращается узлу, если файл базы с момента записи не менялся —
  значит, узел при закрытии в неё ничего не дописал и поза в базе старше записанной. Основной путь — до запуска
  узла: ``start_rtabmap.sh`` спрашивает ``start-pose`` и передаёт позу аргументом launch ``initial_pose``, узел с
  первого обновления стоит где надо. Запасной — после запуска: узел сторожа сравнивает позу, с которой поднялся
  rtabmap, с записанной и, если они разошлись, отдаёт записанную через ``/rtabmap/initialpose``.

Почему основной путь — до запуска. Через тему поза приходит после первого обновления узла: стенд HIL 10.12.2026 —
около секунды rtabmap публиковал ``map → odom`` со старой позой, Nav2 за это время нарисовал в глобальной карте
стоимости стены не там, и следующая цель шла в объезд (93 с вместо 40).

Почему свидетель — файл базы, а не пометка «остановлен штатно». В localization узел не трогает файл ни при
открытии, ни в работе, а при штатном закрытии дописывает всегда (робот, 09.12.2026: контейнер запущен в
19:40:30, время изменения базы — 19:40:11, запись закрытия прошлого контейнера; через 34 минуты работы оно то
же; стенд HIL 10.12.2026 — то же за проход маршрута). Отпечаток не зависит от того, каким кодом и как узел
остановили: любая запись в базу после записи позы — и сторож позу не трогает. Позу, сохранённую в базе позже
своей записи, он не перебьёт никогда; худшее, что он может сделать, — не вернуть позу, которую мог бы.

Второе дело того же узла — скачок позы (#5339). Когда робот на карте разом оказывается не там, куда мог доехать,
сканы до скачка лежат в глобальной карте стоимости Nav2 не на месте, и лучи очистки достают эти клетки только в
трёх метрах от робота: стенд HIL 10.12.2026 — 113 клеток-призраков поперёк коридора, цель шла в объезд, 90.6 с
вместо 38. На скачке узел зовёт ``clear_entirely_global_costmap``: карта стоимости собирается заново из карты
помещения и свежих сканов. Локальная карта стоимости живёт в кадре одометрии, скачок её не двигает.
Сам rtabmap о скачке не сообщает, и поправку ``map → odom`` отдаёт в статистике только в обновлениях с привязкой:
после позы, заданной через тему, её нет вовсе (тот же стенд). Поэтому признаков три — см. :class:`JumpGuard`.

Третье дело — заметить, что робот потерялся (#5379). Ошибку позы больше 15° или 0.2 м rtabmap по одному лидару
не исправляет вовсе, и привязок к карте при ней нет ни одной: стенд HIL 10.12.2026, курс неверен на 24° — 0
обновлений с привязкой из 55, на исправном маршруте — привязка не реже чем через полметра пути. Узел считает
путь без привязки и пишет в журнал, когда он вырос сверх порога, — см. :class:`LostGuard`. Пока только журнал:
порог для живого робота ещё не снят, тревогу владельцу по нему решать после.

Четвёртое дело — заслонка меток (#5404): в режиме съёмки метка, на которую смотрит стоящий робот, заставляла
rtabmap оставлять в карте узел каждую секунду. Обнаружения меток идут в rtabmap через этот узел; расчёт и
обвязка — в ``tag_gate.py`` рядом, здесь только их подключение (ключи ``--tags-in`` и ``--tags-out``). Без
ключей узел меток не касается, и rtabmap слушает детектор сам. Там же — проверка позы метки (#5729): кадр, где
детектор отдал метку перевёрнутой, в rtabmap не идёт (ключ ``--tags-pose-check off`` её выключает).

Исключение из «файл менялся — записи не верим» одно: починка базы на старте (#5397).
``repair_unclosed_db.py`` достраивает базу, которую узел не успел закрыть, до запуска узла и этим меняет её файл.
Позу в базе починка не трогает, запись сторожа остаётся верной — но её отпечаток уже не тот, и на следующем
старте ей бы не поверили: второй обрыв питания раньше первого обновления узла (робот, 10.12.2026 — 16 с от
починки до первой записи сторожа) вернул бы робота в позу из базы. Поэтому ``start_rtabmap.sh`` берёт отпечаток
прямо перед починкой (``stamp``) и сразу после неё переносит запись на новый (``restamp``) — только если запись
держала именно тот отпечаток, то есть между записью и починкой в базу никто не писал.

Чего сторож не делает: не открывает базу и не лечит перенос выключенного робота — это метки (#4346).

Использование::

    pose_keeper.py start-pose --state /maps/.last_pose.json --start-mode localization \
                              --active-db-state /maps/.active_db --default-db /maps/rtabmap.db
    pose_keeper.py supervise  ...те же ключи... [--ros-args ...]
    pose_keeper.py run --boot <метка запуска> ...те же ключи...
    pose_keeper.py stamp /maps/rtabmap.db
    pose_keeper.py restamp --state /maps/.last_pose.json --db /maps/rtabmap.db --was <отпечаток до починки>
    pose_keeper.py show --state /maps/.last_pose.json
    pose_keeper.py selftest [--tag-gate]

``start-pose``, ``stamp``, ``restamp`` и ``supervise`` зовёт ``start_rtabmap.sh``. Первая печатает позу для
``initial_pose`` (или ничего), вторая и третья переносят запись через починку базы, последняя держит узел
``run`` живым и выдаёт ему метку запуска контейнера.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import time
import uuid
import zlib
from collections import deque
from dataclasses import asdict, dataclass, fields
from pathlib import Path
from typing import Callable, Deque, Dict, List, Optional, Sequence, Tuple

DEFAULT_STATE = "/maps/.last_pose.json"
DEFAULT_ACTIVE_DB_STATE = "/maps/.active_db"
STATE_VERSION = 1
#: Файл сторожа — SLOTS ячеек по SLOT_BYTES: каждая лежит в своём блоке файловой системы (ext4, 4 КиБ).
#: Запись идёт на место, в более старую ячейку: размер файла не меняется, журнал файловой системы не нужен.
#: Замер на карте памяти Main Pi 10.12.2026: запись через временный файл и rename стоила устройству
#: 70–100 КиБ (два сброса журнала), час езды с записью раз в секунду — 244–354 МиБ при фоне 99–132 МиБ.
#: Запись на место — не больше 6.7 КиБ вместе с фоном; при записи раз в секунду её вклад от фона не отличить.
SLOT_BYTES = 4096
SLOTS = 2

#: Ключи позы ``map → base`` в статистике ``/rtabmap/info`` (RTAB-Map 0.25.2, замер на роботе 09.12.2026).
STAT_X = "Loop/MapToBase_x/m"
STAT_Y = "Loop/MapToBase_y/m"
STAT_YAW = "Loop/MapToBase_yaw/deg"

#: Сдвиг от записанной позы, после которого пишется новая. Выше дрожания оценки стоящего робота: живой робот,
#: 09.12.2026, 37 обновлений — размах 0.035 м и 1.33° (σ 7 мм и 0.33°). Меньший порог писал бы на диск стоя.
RECORD_MOVE_M = 0.05
RECORD_TURN_DEG = 2.0
#: Робот «встал»: столько обновлений подряд оценка держится в полосе дрожания. Тогда один раз пишется медиана —
#: поза покоя точнее порога записи. Пять обновлений — пять секунд.
STILL_SAMPLES = 5
STILL_MOVE_M = 0.04
STILL_TURN_DEG = 1.5
#: Расхождение позы узла с записанной, с которого запись отдаётся узлу: порог записи плюс дрожание.
RESTORE_MOVE_M = 0.10
RESTORE_TURN_DEG = 5.0
#: Сколько обновлений ждать, что узел принял позу, и через сколько повторять её.
RESTORE_CONFIRM_UPDATES = 12
RESTORE_REPEAT_UPDATES = 4
#: Сколько обновлений ждать подписку узла на начальную позу, прежде чем решать без неё: запись позы важнее.
SUBSCRIBER_WAIT_UPDATES = 10
#: Через сколько секунд без единого обновления сказать об этом в журнале (один раз).
SILENCE_WARNING_S = 60.0

#: Скачок позы (#5339) — из той же статистики. Путь, насчитанный одометрией, есть в каждом обновлении; поправка
#: ``map → odom`` — только в обновлениях с привязкой (стенд HIL 10.12.2026: на ходу — в 75 из 170, стоя — ни в
#: одном из 56).
STAT_ODOMETRY_PATH = "Odometry/Distance/m"
STAT_ODOM_X = "Loop/MapToOdom_x/m"
STAT_ODOM_Y = "Loop/MapToOdom_y/m"
STAT_ODOM_YAW = "Loop/MapToOdom_yaw/deg"
#: Скачок — робот на карте сдвинулся на столько сверх того, что проехал, или привязка разом повернула его на
#: столько. Порог сдвига — у допуска доезда до цели (0.25 м); поворот на 5° сдвигает отметку скана на дальности
#: слоя препятствий 2.5 м на 0.22 м. Обычная езда (тот же стенд, 215 обновлений): сдвиг сверх пути — до 0.0006 м,
#: привязка сдвигает робота до 0.0019 м и 0.10°.
JUMP_MOVE_M = 0.25
JUMP_TURN_DEG = 5.0
#: Сколько обновлений после сообщения в теме начальной позы любой сдвиг позы от порога считается скачком, без
#: скидки на езду: поворот на месте по пути не отличить, а узел применяет заданную позу на ближайшем обновлении.
POSE_SET_UPDATES = 3
#: Через сколько обновлений после скачка очистить карту стоимости второй раз: её цикл (1 Гц) с обновлениями
#: rtabmap не связан, и последний скан «до скачка» она может нанести уже после первой очистки. Чаще не надо:
#: после очистки карта до следующего цикла целиком «неизвестна» (стенд: пуста через 0.8 с, на месте через 1.1 с).
JUMP_SECOND_CLEAR_UPDATES = 2
#: Сколько обновлений подряд повторять вторую очистку, если Nav2 её не принял: узел сторожа только что запущен и
#: сервис ещё не нашёл, либо Nav2 сам поднимается. Дальше — только строка в журнале.
JUMP_CLEAR_RETRIES = 30
DEFAULT_CLEAR_COSTMAP_SERVICE = "/global_costmap/clear_entirely_global_costmap"

#: Потерялся (#5379) — путь без единой привязки к карте. Привязка — обновление, в котором узел отдал поправку
#: ``map → odom`` (стенд, 1670 обновлений: совпадает с ``proximity_detection_id`` без единого расхождения).
#: Исправный маршрут этажа (стенд HIL 10.12.2026, карта с шагом узлов 0.3 м, 24 цели, 688 привязок): между
#: привязками проходит самое большее 0.45 м пути, медиана 0.29 м. С неверной позой (курс +20°, +24°; сдвиг 0.3,
#: 0.4 м) привязок нет все 9–10 м опыта и все 36 м сорванного маршрута. Порог — в одиннадцать раз выше
#: исправного: живой робот со своим шумом лидара и людьми в кадре ещё не мерян.
LOST_PATH_M = 5.0
#: Шаг, которым считается путь: поза должна уйти от прошлой отметки на столько. Выше дрожания оценки стоящего
#: робота (живой робот, 09.12.2026: размах 0.035 м) — стоянка любой длины пути не прибавляет.
LOST_STEP_M = 0.10
#: Промежуток между привязками, с которого он идёт в журнал как новый наибольший за запуск, и шаг, на который
#: должен вырасти следующий. Выше наибольшего исправного на стенде: строки появятся только там, где порог
#: придётся пересматривать, и их будет считаное число.
LOST_NOTE_FROM_M = 1.0
LOST_NOTE_STEP_M = 0.5

#: Обвязка: пауза перед новым запуском упавшего узла. Каждый новый узел оставляет в роутерах zenoh около
#: 100 КиБ (замеры — docker/main/scripts/nav2/healthcheck_budget.py), поэтому у узла, который падает сразу,
#: пауза удваивается до потолка: десять минут — шесть узлов в час.
RESPAWN_PAUSE_S = 10.0
RESPAWN_PAUSE_MAX_S = 600.0
#: Узел прожил столько — прошлые падения не в счёт, пауза снова начальная.
RESPAWN_HEALTHY_S = 60.0
#: Сколько обвязка ждёт выхода узла после SIGTERM, прежде чем убить его.
STOP_WAIT_S = 5.0
SUPERVISE_POLL_S = 0.5
#: Шаг ожидания узла: через столько он замечает сигнал остановки.
SPIN_STEP_S = 1.0
#: То же с заслонкой меток (#5404): пропущенное пробуждение цикла задерживает обнаружения метки на весь шаг
#: ожидания (песочница, 11.12.2026: дважды за 100 с). С заслонкой шаг короче — метка опаздывает в rtabmap
#: не больше чем на него.
TAGS_SPIN_STEP_S = 0.2

MODE_LOCALIZATION = "localization"


@dataclass(frozen=True)
class Pose:
    """Поза ``map → base``: метры и градусы."""

    x: float
    y: float
    yaw_deg: float

    def distance_to(self, other: "Pose") -> Tuple[float, float]:
        """Расстояние, м, и модуль разницы курса, °."""
        turn = (self.yaw_deg - other.yaw_deg + 180.0) % 360.0 - 180.0
        return math.hypot(self.x - other.x, self.y - other.y), abs(turn)

    def text(self) -> str:
        return f"({self.x:.3f}, {self.y:.3f}, {self.yaw_deg:.1f}°)"


def close_enough(pose: Pose, other: Pose) -> bool:
    """Две позы — одно место: расхождение в пределах порога, с которого сторож вмешивается."""
    moved, turned = pose.distance_to(other)
    return moved <= RESTORE_MOVE_M and turned <= RESTORE_TURN_DEG


@dataclass
class State:
    """Файл сторожа: последняя записанная поза и файл базы, каким он был в момент записи."""

    version: int = STATE_VERSION
    #: Запуск контейнера, сделавший запись. Запись своего запуска узел на старте не применяет: перезапуск
    #: самого сторожа — не обрыв питания.
    boot: Optional[str] = None
    pose_x: Optional[float] = None
    pose_y: Optional[float] = None
    pose_yaw_deg: Optional[float] = None
    db: Optional[str] = None
    db_stamp: Optional[str] = None
    ref_id: Optional[int] = None
    written_at: Optional[str] = None

    @property
    def pose(self) -> Optional[Pose]:
        if self.pose_x is None or self.pose_y is None or self.pose_yaw_deg is None:
            return None
        return Pose(self.pose_x, self.pose_y, self.pose_yaw_deg)


def encode_slot(state: State, sequence: int) -> bytes:
    """Ячейка файла: контрольная сумма, JSON записи с номером и пробелы до размера блока. Читается глазами."""
    payload = dict(asdict(state), seq=sequence)
    body = json.dumps(payload, ensure_ascii=False, sort_keys=True).encode("utf-8")
    line = b"%08x " % zlib.crc32(body) + body
    if len(line) >= SLOT_BYTES:
        raise ValueError(f"запись {len(line)} байт не помещается в ячейку {SLOT_BYTES}")
    return line + b" " * (SLOT_BYTES - len(line) - 1) + b"\n"


def decode_slot(raw: bytes) -> Optional[Tuple[int, State]]:
    """Номер и запись из ячейки. ``None`` — ячейка пуста, оборвана или не наша: такой записи не верим."""
    checksum, separator, body = raw.strip(b" \n\x00").partition(b" ")
    if not separator or len(checksum) != 8:
        return None
    try:
        if int(checksum, 16) != zlib.crc32(body):
            return None
        record = json.loads(body.decode("utf-8"))
    except ValueError:
        return None
    if not isinstance(record, dict) or record.get("version") != STATE_VERSION:
        return None
    sequence = record.get("seq")
    if isinstance(sequence, bool) or not isinstance(sequence, int):
        return None
    known = {field.name for field in fields(State)}
    state = State(**{key: value for key, value in record.items() if key in known})
    for name in ("pose_x", "pose_y", "pose_yaw_deg"):
        value = getattr(state, name)
        if value is None:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
    for name in ("boot", "db", "db_stamp"):
        value = getattr(state, name)
        if value is not None and not isinstance(value, str):
            return None
    return sequence, state


def read_slots(path: str) -> Optional[List[Optional[Tuple[int, State]]]]:
    """Ячейки файла сторожа. ``None`` — файла нет или он не того размера (не наш формат)."""
    try:
        raw = Path(path).read_bytes()
    except OSError:
        return None
    if len(raw) != SLOTS * SLOT_BYTES:
        return None
    return [decode_slot(raw[index * SLOT_BYTES : (index + 1) * SLOT_BYTES]) for index in range(SLOTS)]


def load_state(path: str) -> Optional[State]:
    """Самая свежая целая запись файла сторожа. ``None`` — файла нет или в нём нет ни одной целой записи."""
    whole = [slot for slot in read_slots(path) or [] if slot is not None]
    if not whole:
        return None
    return max(whole, key=lambda slot: slot[0])[1]


def flush_to_disk(descriptor: int) -> None:
    """Довести данные файла до накопителя; ``fdatasync`` не трогает журнал, когда размер файла не менялся."""
    if hasattr(os, "fdatasync"):
        os.fdatasync(descriptor)
    else:
        os.fsync(descriptor)


def create_state_file(target: Path, state: State) -> None:
    """Новый файл сторожа: первая ячейка — запись, вторая пуста. Через временный файл, ``fsync`` и ``rename``."""
    temporary = target.with_name(target.name + ".tmp")
    with open(temporary, "wb") as handle:
        handle.write(encode_slot(state, 1) + b" " * (SLOT_BYTES * (SLOTS - 1) - 1) + b"\n")
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, target)
    if hasattr(os, "O_DIRECTORY"):
        directory = os.open(str(target.parent), os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)


def save_state(path: str, state: State) -> bool:
    """Записать позу в более старую ячейку файла и довести до накопителя. ``False`` — записать не удалось.

    Обрыв питания посреди записи портит только ту ячейку, в которую шла запись: в другой цела прошлая поза.
    Файла нет или он другого формата — создаётся заново.
    """
    target = Path(path)
    try:
        slots = read_slots(path)
        if slots is None:
            create_state_file(target, state)
            return True
        sequences = [slot[0] if slot is not None else -1 for slot in slots]
        oldest = sequences.index(min(sequences))
        descriptor = os.open(path, os.O_WRONLY | getattr(os, "O_BINARY", 0))
        try:
            os.lseek(descriptor, oldest * SLOT_BYTES, os.SEEK_SET)
            os.write(descriptor, encode_slot(state, max(sequences) + 1))
            flush_to_disk(descriptor)
        finally:
            os.close(descriptor)
    except (OSError, ValueError):
        return False
    return True


def db_stamp(path: str) -> Optional[str]:
    """Отпечаток файла базы: inode, размер и время изменения, нс. ``None`` — файла нет.

    Меняется при любой записи в базу и когда файл подменили. Базу не открываем: узел держит её открытой.
    """
    try:
        status = os.stat(path)
    except OSError:
        return None
    return f"{status.st_ino}:{status.st_size}:{status.st_mtime_ns}"


def active_db(active_db_state: str, default_db: str) -> str:
    """База, загруженная в узел: её путь ведёт ``active_db.py record``. Нет записи — база из команды сервиса."""
    try:
        recorded = Path(active_db_state).read_text(encoding="utf-8").strip()
    except OSError:
        return default_db
    return recorded or default_db


def trusted_record(
    state: Optional[State],
    start_mode: str,
    database: str,
    stamp: Optional[str],
) -> Tuple[Optional[Pose], str]:
    """Записанная поза, если ей можно верить на этом старте, и причина одной фразой.

    Можно — когда всё сразу: старт в localization, запись сделана для этой же базы и файл базы с тех пор
    не менялся. Тогда поза в базе старше записанной.
    """
    if state is None:
        return None, "файла с позой нет"
    recorded = state.pose
    if recorded is None:
        return None, "в файле нет позы"
    if start_mode != MODE_LOCALIZATION:
        return None, f"старт в режиме {start_mode}"
    if state.db != database:
        return None, f"запись сделана для другой базы: {state.db}"
    if stamp is None:
        return None, f"файл базы {database} не читается"
    if state.db_stamp != stamp:
        return None, "файл базы менялся после записи позы: поза в базе не старше записанной"
    return recorded, "файл базы после записи позы не менялся — узел оборван"


def carry_record(
    state_path: str,
    database: str,
    was: str,
    stamp: Callable[[str], Optional[str]] = db_stamp,
) -> Tuple[bool, str]:
    """Перенести запись позы на нынешний отпечаток базы после её починки на старте (#5397).

    ``was`` — отпечаток файла прямо перед починкой. Запись переносится, только если она сделана для этой базы и
    держит именно его: тогда между записью и починкой в базу никто не писал, и поза в базе по-прежнему старше
    записанной. Меняется один отпечаток; поза, запуск и время записи остаются. Возвращает (перенесена ли, причина
    одной фразой).
    """
    state = load_state(state_path)
    if state is None or state.pose is None:
        return False, "записи позы нет"
    if state.db != database:
        return False, f"запись сделана для другой базы: {state.db}"
    if not was or state.db_stamp != was:
        return False, "файл базы перед починкой уже не совпадал с записью позы"
    now = stamp(database)
    if now is None:
        return False, f"файл базы {database} не читается"
    if now == was:
        return False, "файл базы не менялся"
    state.db_stamp = now
    if not save_state(state_path, state):
        return False, f"не могу записать {state_path}"
    return True, f"запись позы {state.pose.text()} перенесена на файл базы после починки"


def decide(
    state: Optional[State],
    start_mode: str,
    database: str,
    stamp: Optional[str],
    node_pose: Pose,
) -> Tuple[bool, str]:
    """Отдавать ли работающему узлу записанную позу. Возвращает (да/нет, причина одной фразой).

    Да — когда записи можно верить (:func:`trusted_record`), а поза узла расходится с ней заметнее дрожания.
    """
    recorded, reason = trusted_record(state, start_mode, database, stamp)
    if recorded is None:
        return False, reason
    moved, turned = node_pose.distance_to(recorded)
    if close_enough(node_pose, recorded):
        return False, f"поза узла совпадает с записанной ({moved:.2f} м, {turned:.1f}°)"
    return True, f"{reason}; расхождение {moved:.2f} м и {turned:.1f}°"


def launch_pose(pose: Pose) -> str:
    """Поза в формате аргумента ``initial_pose`` rtabmap.launch.py: ``x y z roll pitch yaw``, углы в радианах."""
    return f"{pose.x:.6f} {pose.y:.6f} 0.000000 0.000000 0.000000 {math.radians(pose.yaw_deg):.6f}"


def median_pose(poses: Sequence[Pose]) -> Pose:
    """Медиана по каждой координате; курс — вокруг первой позы, чтобы ±180° не рвал ряд."""
    base = poses[0].yaw_deg
    turns = [(pose.yaw_deg - base + 180.0) % 360.0 - 180.0 for pose in poses]
    yaw = (base + statistics.median(turns) + 180.0) % 360.0 - 180.0
    return Pose(statistics.median(pose.x for pose in poses), statistics.median(pose.y for pose in poses), yaw)


def outside_still_band(sample: Pose, middle: Pose) -> bool:
    """Обновление вышло из полосы дрожания вокруг медианы — робот ещё не стоит."""
    moved, turned = sample.distance_to(middle)
    return moved > STILL_MOVE_M or turned > STILL_TURN_DEG


class Recorder:
    """Когда писать позу: сдвинулся дальше порога — сразу; встал — один раз медиану последних обновлений."""

    def __init__(self) -> None:
        self.recorded: Optional[Pose] = None
        self.recent: Deque[Pose] = deque(maxlen=STILL_SAMPLES)
        self.settled = False

    def start_from(self, pose: Pose) -> None:
        """Поза уже записана (решение на старте, перезапуск сторожа): отсчёт сдвига идёт от неё."""
        self.recorded = pose
        self.recent.clear()
        self.settled = False

    def feed(self, pose: Pose) -> Optional[Pose]:
        """Принять позу обновления. Возвращает позу, которую пора записать, или ``None``."""
        self.recent.append(pose)
        if self.recorded is None:
            self.recorded = pose
            return pose
        moved, turned = pose.distance_to(self.recorded)
        if moved >= RECORD_MOVE_M or turned >= RECORD_TURN_DEG:
            self.recorded = pose
            self.settled = False
            return pose
        if self.settled or len(self.recent) < STILL_SAMPLES:
            return None
        middle = median_pose(list(self.recent))
        if any(outside_still_band(sample, middle) for sample in self.recent):
            return None
        self.settled = True
        self.recorded = middle
        return middle


def pose_from_stats(
    keys: Sequence[str], values: Sequence[float], names: Tuple[str, str, str] = (STAT_X, STAT_Y, STAT_YAW)
) -> Optional[Pose]:
    """Поза из статистики обновления: по умолчанию ``map → base``. ``None`` — узел её в этом обновлении не дал."""
    found: Dict[str, float] = {}
    for key, value in zip(keys, values):
        if key in names:
            found[key] = float(value)
    if len(found) != 3 or not all(math.isfinite(value) for value in found.values()):
        return None
    return Pose(found[names[0]], found[names[1]], found[names[2]])


def stat_from_stats(keys: Sequence[str], values: Sequence[float], name: str) -> Optional[float]:
    """Одно число из статистики обновления. ``None`` — узел его не дал."""
    for key, value in zip(keys, values):
        if key == name:
            return float(value) if math.isfinite(value) else None
    return None


def compose(outer: Pose, inner: Pose) -> Pose:
    """Преобразование ``outer ∘ inner`` на плоскости: ``inner`` задан в кадре ``outer``."""
    angle = math.radians(outer.yaw_deg)
    return Pose(
        outer.x + math.cos(angle) * inner.x - math.sin(angle) * inner.y,
        outer.y + math.sin(angle) * inner.x + math.cos(angle) * inner.y,
        outer.yaw_deg + inner.yaw_deg,
    )


def inverse(pose: Pose) -> Pose:
    angle = math.radians(pose.yaw_deg)
    return Pose(
        -math.cos(angle) * pose.x - math.sin(angle) * pose.y,
        math.sin(angle) * pose.x - math.cos(angle) * pose.y,
        -pose.yaw_deg,
    )


def jump_of(previous_correction: Pose, correction: Pose, base: Pose) -> Tuple[float, float]:
    """Насколько смена поправки ``map → odom`` сдвинула робота в кадре карты: метры и градусы.

    Сравнивается, где робот стоит по новой поправке (``base``) и где стоял бы при той же одометрии по прежней.
    Сама поправка для этого не годится: её поворот идёт вокруг начала кадра одометрии, а не вокруг робота.
    """
    in_odometry = compose(inverse(correction), base)
    return base.distance_to(compose(previous_correction, in_odometry))


class JumpGuard:
    """Скачок позы локализации → очистить глобальную карту стоимости Nav2 (#5339). Без ROS: проверяет pytest.

    Скачок — робот на карте разом оказался не там, куда мог доехать. Признаки, от частного к общему:

    * узлу только что задали позу (сообщение в теме начальной позы), и поза ``map → base`` сдвинулась от порога —
      без скидки на езду: поворот на месте иначе не увидеть;
    * поза сдвинулась дальше, чем одометрия насчитала пути за то же обновление, — что бы её ни сдвинуло;
    * привязка сдвинула поправку ``map → odom`` — сюда попадает и поворот без сдвига.
    """

    def __init__(self, clear: Callable[[], bool]) -> None:
        #: Отправить запрос очистки; ``False`` — сервис Nav2 сейчас не слушает.
        self.clear = clear
        self.base: Optional[Pose] = None
        self.odometry_path: Optional[float] = None
        self.correction: Optional[Pose] = None
        #: Сколько ближайших обновлений сдвиг позы сравнивается без скидки на езду; 0 — позу не задавали.
        self.pose_set_updates = 0
        #: Через сколько обновлений вторая очистка; 0 — не ждём.
        self.clear_again_in = 0
        self.retries_left = 0
        self.deaf_reported = False
        self.blind_reported = False

    def pose_was_set(self) -> None:
        """Узлу задали позу: в теме начальной позы прошло сообщение — своё или чужое."""
        self.pose_set_updates = POSE_SET_UPDATES

    def on_update(self, base: Pose, correction: Optional[Pose] = None, odometry_path: Optional[float] = None) -> None:
        """Одно обновление rtabmap: поза ``map → base``, поправка ``map → odom`` и путь одометрии, если они есть."""
        if self.clear_again_in > 0:
            self.clear_again_in -= 1
            if self.clear_again_in == 0 and not self._clear() and self.retries_left > 0:
                self.retries_left -= 1
                self.clear_again_in = 1
        if odometry_path is None and not self.blind_reported:
            self.blind_reported = True
            say(f"в статистике узла нет {STAT_ODOMETRY_PATH}: скачок позы увижу только по заданной позе и по привязке")
        jump = self._jump(base, correction, odometry_path)
        self.base, self.odometry_path = base, odometry_path
        self.pose_set_updates = max(0, self.pose_set_updates - 1)
        if jump is not None:
            # Скачок сменил поправку, и не обязательно в обновлении с привязкой: прежняя для сравнения не годится.
            self.correction = None
        if correction is not None:
            self.correction = correction
        if jump is None:
            return
        moved, turned, why = jump
        say(f"скачок позы на {moved:.2f} м и {turned:.1f}° ({why}): очищаю глобальную карту стоимости Nav2")
        self._clear()
        self.clear_again_in = JUMP_SECOND_CLEAR_UPDATES
        self.retries_left = JUMP_CLEAR_RETRIES

    def _jump(
        self, base: Pose, correction: Optional[Pose], odometry_path: Optional[float]
    ) -> Optional[Tuple[float, float, str]]:
        if self.base is None:
            return None
        moved, turned = base.distance_to(self.base)
        if self.pose_set_updates > 0 and (moved >= JUMP_MOVE_M or turned >= JUMP_TURN_DEG):
            return moved, turned, "узлу задали позу"
        if odometry_path is not None and self.odometry_path is not None:
            # Путь одометрии не убывает; убыл — одометрию перезапустили, и про этот шаг она ничего не говорит.
            driven = max(0.0, odometry_path - self.odometry_path)
            if moved - driven >= JUMP_MOVE_M:
                return moved, turned, f"по одометрии робот проехал {driven:.2f} м"
        if correction is not None and self.correction is not None:
            moved, turned = jump_of(self.correction, correction, base)
            if moved >= JUMP_MOVE_M or turned >= JUMP_TURN_DEG:
                return moved, turned, "привязка сдвинула поправку map → odom"
        return None

    def _clear(self) -> bool:
        cleared = self.clear()
        if cleared and self.deaf_reported:
            say("Nav2 принял очистку карты стоимости")
        elif not cleared and not self.deaf_reported:
            say("Nav2 очистку карты стоимости не слушает — после скачка в ней могут остаться препятствия не там")
        self.deaf_reported = not cleared
        return cleared


class LostGuard:
    """Сколько робот проехал без единой привязки к карте (#5379). Без ROS: проверяет pytest.

    Путь считается по самой позе ``map → base`` шагами от LOST_STEP_M, а не по пути одометрии: стоящему роботу
    одометрия насчитывает дрожание (стенд — 0.011–0.023 м за обновление, это 5 м за пять минут), а привязок
    стоя нет ни одной — он «терялся» бы на каждой стоянке. Поворот на месте пути тоже не прибавляет.
    Привязка счёт обнуляет; заданная узлу поза — тоже: с неё узел ищет привязку заново.
    """

    def __init__(self) -> None:
        #: Поза, от которой отсчитывается следующий шаг пути; ``None`` — первое обновление её задаст.
        self.anchor: Optional[Pose] = None
        #: Путь без привязки с последней привязки, заданной позы или старта узла.
        self.unlinked_m = 0.0
        #: При каком пути без привязки сказано в последний раз; 0 — не сказано.
        self.reported_m = 0.0
        #: Наибольший промежуток между привязками, уже попавший в журнал.
        self.noted_m = 0.0

    def pose_was_set(self) -> None:
        """Узлу задали позу: прежний путь без привязки к новой позе не относится."""
        self.anchor = None
        self.unlinked_m = 0.0
        self.reported_m = 0.0

    def on_update(self, base: Pose, linked: bool) -> None:
        """Одно обновление rtabmap: поза ``map → base`` и была ли в нём привязка к карте."""
        if self.anchor is not None:
            moved, _turned = base.distance_to(self.anchor)
            if moved >= LOST_STEP_M:
                self.unlinked_m += moved
                self.anchor = base
        if linked:
            if self.reported_m > 0.0:
                say(f"привязка к карте вернулась: без неё пройдено {self.unlinked_m:.1f} м")
            elif self.unlinked_m >= max(LOST_NOTE_FROM_M, self.noted_m + LOST_NOTE_STEP_M):
                self.noted_m = self.unlinked_m
                say(f"наибольший путь между привязками к карте за запуск: {self.unlinked_m:.1f} м")
            self.unlinked_m = 0.0
            self.reported_m = 0.0
        elif self.unlinked_m >= self.reported_m + LOST_PATH_M:
            self.reported_m = self.unlinked_m
            say(
                f"{self.unlinked_m:.1f} м пути без единой привязки к карте: rtabmap место не узнаёт, "
                "поза может быть неверной"
            )
        if linked or self.anchor is None:
            self.anchor = base


def node_listens(subscribers: Sequence[Tuple[str, str]], own: Tuple[str, str]) -> bool:
    """На тему начальной позы подписан кто-то, кроме самого сторожа.

    Сторож подписан на неё сам — ради чужих сообщений (:meth:`JumpGuard.pose_was_set`), — и счётчик подписчиков
    издателя эту подписку тоже считает (rmw_zenoh, стенд HIL 10.12.2026). Узлу rtabmap она позу не передаст.
    """
    return any(subscriber != own for subscriber in subscribers)


def utc_now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def say(text: str) -> None:
    print(f"[pose_keeper] {text}", file=sys.stderr, flush=True)


class Keeper:
    """Логика сторожа без ROS: её зовёт узел на каждое обновление rtabmap и проверяет pytest."""

    def __init__(
        self,
        state_path: str,
        boot: str,
        start_mode: str,
        active_db_state: str,
        default_db: str,
        publish_pose: Callable[[Pose], None],
        stamp: Callable[[str], Optional[str]] = db_stamp,
    ) -> None:
        self.state_path = state_path
        self.boot = boot
        self.start_mode = start_mode
        self.active_db_state = active_db_state
        self.default_db = default_db
        self.publish_pose = publish_pose
        self.stamp = stamp
        self.recorder = Recorder()
        self.decided = False
        #: Идёт возврат позы: куда и откуда (поза узла в момент решения).
        self.restoring: Optional[Pose] = None
        self.restore_from: Optional[Pose] = None
        self.restore_updates = 0
        #: База и её отпечаток в последней удачной записи.
        self.written: Optional[Tuple[Optional[str], Optional[str]]] = None
        self.write_failed = False

    def database(self) -> Tuple[str, Optional[str]]:
        """Загруженная база и её отпечаток сейчас."""
        path = active_db(self.active_db_state, self.default_db)
        return path, self.stamp(path)

    def on_update(self, pose: Pose, ref_id: int) -> None:
        """Одно обновление rtabmap с позой ``map → base``."""
        if not self.decided:
            self._decide(pose, ref_id)
            return
        if self.restoring is not None:
            self._confirm_restore(pose, ref_id)
            return
        to_record = self.recorder.feed(pose)
        if to_record is None and self.recorder.recorded is not None and self.database() != self.written:
            # Робот стоит, а база изменилась (идёт съёмка, сменили карту) или прошлая запись не удалась:
            # та же поза пишется с нынешним отпечатком, иначе после обрыва ей не поверили бы.
            to_record = self.recorder.recorded
        if to_record is not None:
            self._record(to_record, ref_id)

    def _decide(self, pose: Pose, ref_id: int) -> None:
        self.decided = True
        state = load_state(self.state_path)
        if state is not None and state.boot == self.boot and state.pose is not None:
            say(f"сторож перезапущен в том же запуске контейнера: записано {state.pose.text()}, продолжаю")
            self.recorder.start_from(state.pose)
            self.written = (state.db, state.db_stamp)
            self.on_update(pose, ref_id)
            return
        database, stamp = self.database()
        restore, reason = decide(state, self.start_mode, database, stamp, pose)
        if not restore or state is None or state.pose is None:
            say(f"поза узла {pose.text()} остаётся: {reason}")
            self._settle(pose, ref_id)
            return
        say(f"узел поднялся в {pose.text()}, записано {state.pose.text()}: {reason}. Отдаю записанную")
        self.restoring = state.pose
        self.restore_from = pose
        self.restore_updates = 0
        self.publish_pose(state.pose)

    def _confirm_restore(self, pose: Pose, ref_id: int) -> None:
        target, start = self.restoring, self.restore_from
        assert target is not None and start is not None
        self.restore_updates += 1
        moved, turned = pose.distance_to(target)
        if close_enough(pose, target):
            say(f"поза восстановлена: узел сообщает {pose.text()}, до записанной {moved:.2f} м и {turned:.1f}°")
            self._settle(pose, ref_id)
            return
        if not close_enough(pose, start):
            # Узел ушёл со стартовой позы, но не в записанную: робот уже едет или узел нашёл себя сам.
            # Повторять запись нельзя — она отбросила бы его назад.
            say(
                f"узел сообщает {pose.text()} — не стартовая {start.text()} и не записанная {target.text()}: "
                "позу больше не отдаю"
            )
            self._settle(pose, ref_id)
            return
        if self.restore_updates >= RESTORE_CONFIRM_UPDATES:
            say(
                f"ОШИБКА: узел позу не принял за {self.restore_updates} обновлений: сообщает {pose.text()}, "
                f"записано {target.text()}. Дальше пишу то, что сообщает узел"
            )
            self._settle(pose, ref_id)
            return
        if self.restore_updates % RESTORE_REPEAT_UPDATES == 0:
            self.publish_pose(target)

    def _settle(self, pose: Pose, ref_id: int) -> None:
        """Решение на старте принято: с этого обновления идёт обычная запись."""
        self.restoring = None
        self.restore_from = None
        self._record(pose, ref_id)
        self.recorder.start_from(pose)

    def _record(self, pose: Pose, ref_id: int) -> None:
        database, stamp = self.database()
        state = State(
            boot=self.boot,
            pose_x=pose.x,
            pose_y=pose.y,
            pose_yaw_deg=pose.yaw_deg,
            db=database,
            db_stamp=stamp,
            ref_id=int(ref_id),
            written_at=utc_now(),
        )
        if save_state(self.state_path, state):
            self.written = (database, stamp)
            if self.write_failed:
                self.write_failed = False
                say(f"запись в {self.state_path} снова идёт")
        elif not self.write_failed:
            self.write_failed = True
            say(f"ОШИБКА: не могу записать {self.state_path} — после обрыва питания поза не восстановится")


def run_node(arguments: argparse.Namespace, ros_arguments: Sequence[str]) -> int:
    """Узел ROS: подписка на ``/rtabmap/info`` и на тему начальной позы, публикация в неё же."""
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rtabmap_msgs.msg import Info

    # Сигналы ловим сами. С rmw_zenoh обработчик rclpy закрывает сессию, а spin из ожидания не выходит: робот,
    # 09.12.2026 — через 6 с после SIGTERM процесс жив, стек стоит в executors._wait_for_ready_callbacks.
    # Поэтому ожидание идёт шагами по SPIN_STEP_S, а флаг остановки проверяется между ними.
    stopping: List[int] = []
    rclpy.init(args=list(ros_arguments), signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stopping.append(signum))
    node = Node("pose_keeper")
    publisher = node.create_publisher(PoseWithCovarianceStamped, arguments.initialpose_topic, 1)

    # Очистка карты стоимости Nav2 после скачка позы (#5339). Типа сервиса в образе нет или имя пустое —
    # сторож позы работает как раньше, очистки нет.
    clear_client = None
    if arguments.clear_costmap_service:
        try:
            from nav2_msgs.srv import ClearEntireCostmap

            clear_client = node.create_client(ClearEntireCostmap, arguments.clear_costmap_service)
        except ImportError:
            say("в образе нет nav2_msgs — карту стоимости после скачка позы не очищаю")

    def clear_costmap() -> bool:
        if clear_client is None or not clear_client.service_is_ready():
            return False
        clear_client.call_async(ClearEntireCostmap.Request())
        return True

    guard = JumpGuard(clear_costmap)
    # «Потерялся» — понятие режима localization: при съёмке карты привязок по соседству может не быть вовсе.
    lost = LostGuard() if arguments.start_mode == MODE_LOCALIZATION else None

    def pose_was_set() -> None:
        guard.pose_was_set()
        if lost is not None:
            lost.pose_was_set()

    # Позу узлу задаёт не только сторож: привязка по метке (#4346), тул, человек из RViz. Тема одна.
    node.create_subscription(PoseWithCovarianceStamped, arguments.initialpose_topic, lambda _message: pose_was_set(), 5)

    def publish_pose(pose: Pose) -> None:
        message = PoseWithCovarianceStamped()
        message.header.frame_id = arguments.map_frame
        message.header.stamp = node.get_clock().now().to_msg()
        message.pose.pose.position.x = pose.x
        message.pose.pose.position.y = pose.y
        half = math.radians(pose.yaw_deg) / 2.0
        message.pose.pose.orientation.z = math.sin(half)
        message.pose.pose.orientation.w = math.cos(half)
        publisher.publish(message)
        pose_was_set()  # своё сообщение из темы может и не вернуться — говорим сторожам сами

    keeper = Keeper(
        arguments.state,
        arguments.boot,
        arguments.start_mode,
        arguments.active_db_state,
        arguments.default_db,
        publish_pose,
    )
    heard = {"updates": 0, "waiting": 0}
    own = (node.get_namespace(), node.get_name())

    def rtabmap_listens() -> bool:
        subscribers = node.get_subscriptions_info_by_topic(arguments.initialpose_topic)
        return node_listens([(info.node_namespace, info.node_name) for info in subscribers], own)

    def on_info(message: Info) -> None:
        pose = pose_from_stats(message.stats_keys, message.stats_values)
        if pose is None:
            return
        heard["updates"] += 1
        correction = pose_from_stats(
            message.stats_keys, message.stats_values, (STAT_ODOM_X, STAT_ODOM_Y, STAT_ODOM_YAW)
        )
        odometry_path = stat_from_stats(message.stats_keys, message.stats_values, STAT_ODOMETRY_PATH)
        guard.on_update(pose, correction, odometry_path)
        if lost is not None:
            lost.on_update(pose, correction is not None)
        # Позу узлу отдаём, только когда он подписан: сообщение раньше подписки пропало бы молча. Подписки
        # нет и через SUBSCRIBER_WAIT_UPDATES обновлений — решаем без неё: запись позы от неё не зависит.
        if not keeper.decided and not rtabmap_listens():
            heard["waiting"] += 1
            if heard["waiting"] <= SUBSCRIBER_WAIT_UPDATES:
                return
            say(f"у {arguments.initialpose_topic} нет подписчика — узел позу принять не сможет")
        keeper.on_update(pose, message.ref_id)

    node.create_subscription(Info, arguments.info_topic, on_info, 5)
    say(
        f"слушаю {arguments.info_topic}, файл {arguments.state}, запуск {arguments.boot}, "
        f"старт в режиме {arguments.start_mode}"
    )
    # Заслонка меток (#5404). start_rtabmap.sh даёт ключи, только когда узел rtabmap подписан на её выход:
    # не поднимется она — rtabmap останется без меток. Поэтому ошибку здесь не глотаем: узел падает, обвязка
    # пишет это в журнал и поднимает его снова.
    tags = None
    if arguments.tags_in and arguments.tags_out:
        import tag_gate

        tags = tag_gate.Relay(
            node,
            arguments.tags_in,
            arguments.tags_out,
            arguments.tags_odom,
            arguments.tags_node,
            say,
            pose_check=arguments.tags_pose_check == "on",
        )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    # Тишину меряем монотонными часами процесса: таймер ROS в симе срабатывает сразу, когда часы узла
    # прыгают с нуля на время /clock (стенд HIL 10.12.2026).
    silent_until: Optional[float] = time.monotonic() + SILENCE_WARNING_S
    try:
        spin_step_s = SPIN_STEP_S if tags is None else TAGS_SPIN_STEP_S
        while not stopping:
            executor.spin_once(timeout_sec=spin_step_s)
            if tags is not None:
                tags.tick()
            if silent_until is not None and (heard["updates"] or time.monotonic() >= silent_until):
                if not heard["updates"]:
                    say(
                        f"за {SILENCE_WARNING_S:.0f} с из {arguments.info_topic} не пришло ни одной позы — "
                        "запись не идёт"
                    )
                silent_until = None
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()
    return 0


def supervise(
    command: Sequence[str],
    pause_s: float = RESPAWN_PAUSE_S,
    max_pause_s: float = RESPAWN_PAUSE_MAX_S,
    healthy_s: float = RESPAWN_HEALTHY_S,
    rounds: Optional[int] = None,
    popen: Callable[[List[str]], "subprocess.Popen"] = subprocess.Popen,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    log: Callable[[str], None] = say,
) -> int:
    """Держать узел сторожа живым: вышел — поднять снова после паузы. SIGTERM гасит узел и обвязку.

    Узел сам не завершается: любой его выход — сбой. ``rounds`` ограничивает число запусков только в тесте.
    """
    stopping: List[int] = []

    def on_signal(signum: int, _frame: object) -> None:
        # Только флаг: узел гасит цикл ниже, один раз.
        stopping.append(signum)

    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, on_signal)

    started = 0
    next_pause = pause_s
    while not stopping and (rounds is None or started < rounds):
        began = clock()
        child = popen(list(command))
        started += 1
        kill_at: Optional[float] = None
        while child.poll() is None:
            if stopping:
                if kill_at is None:
                    child.terminate()
                    kill_at = clock() + STOP_WAIT_S
                elif clock() >= kill_at:
                    child.kill()
            sleep(SUPERVISE_POLL_S)
        if stopping:
            break
        lived = clock() - began
        pause = pause_s if lived >= healthy_s else next_pause
        next_pause = min(max_pause_s, pause * 2)
        log(f"узел сторожа вышел с кодом {child.returncode} через {lived:.0f} с, новый запуск через {pause:.0f} с")
        waited = 0.0
        while not stopping and waited < pause:
            sleep(min(SUPERVISE_POLL_S, pause - waited))
            waited += SUPERVISE_POLL_S
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    raw = list(sys.argv[1:] if argv is None else argv)
    ros_arguments: List[str] = []
    if "--ros-args" in raw:
        split = raw.index("--ros-args")
        raw, ros_arguments = raw[:split], raw[split:]

    parser = argparse.ArgumentParser(description="Поза робота переживает обрыв питания (#5323)")
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text in (
        ("start-pose", "до запуска узла: напечатать позу для initial_pose, если записи можно верить"),
        ("supervise", "обвязка: держать узел run живым, выдать ему метку запуска контейнера"),
        ("run", "узел: писать позу и один раз на старте решить, отдавать ли её rtabmap"),
        ("show", "напечатать файл сторожа"),
    ):
        command = commands.add_parser(name, help=text)
        command.add_argument("--state", default=DEFAULT_STATE)
        if name == "show":
            continue
        if name == "run":
            command.add_argument("--boot", required=True, help="метка запуска контейнера")
        command.add_argument("--start-mode", default=MODE_LOCALIZATION)
        command.add_argument("--active-db-state", default=DEFAULT_ACTIVE_DB_STATE)
        command.add_argument("--default-db", default="", help="база из команды сервиса")
        if name == "start-pose":
            continue
        command.add_argument("--info-topic", default="/rtabmap/info")
        command.add_argument("--initialpose-topic", default="/rtabmap/initialpose")
        command.add_argument("--map-frame", default="map")
        command.add_argument(
            "--clear-costmap-service",
            default=DEFAULT_CLEAR_COSTMAP_SERVICE,
            help="сервис очистки глобальной карты стоимости Nav2 после скачка позы; пусто — не очищать",
        )
        command.add_argument("--tags-in", default="", help="тема детектора меток; пусто — заслонки меток нет")
        command.add_argument("--tags-out", default="", help="тема, на которую подписан узел rtabmap")
        command.add_argument("--tags-odom", default="/odom", help="одометрия, по которой узел меряет сдвиг")
        command.add_argument("--tags-node", default="/rtabmap/rtabmap", help="узел rtabmap: его режим и пороги")
        command.add_argument(
            "--tags-pose-check",
            choices=("on", "off"),
            default="on",
            help="не пускать в rtabmap кадр, где поза метки перевернулась (#5729)",
        )
    stamp_command = commands.add_parser("stamp", help="напечатать отпечаток файла базы (пусто — файла нет)")
    stamp_command.add_argument("database")
    restamp_command = commands.add_parser(
        "restamp", help="после починки базы на старте: перенести запись позы на новый отпечаток файла"
    )
    restamp_command.add_argument("--state", default=DEFAULT_STATE)
    restamp_command.add_argument("--db", required=True, help="база, которую чинили")
    restamp_command.add_argument("--was", required=True, help="отпечаток файла базы прямо перед починкой")
    selftest_command = commands.add_parser("selftest", help="код 0, если скрипт запускается")
    selftest_command.add_argument(
        "--tag-gate", action="store_true", help="и заслонка меток: её модуль и типы сообщений есть в образе"
    )
    arguments = parser.parse_args(raw)

    if arguments.command == "selftest":
        if arguments.tag_gate:
            try:
                import tag_gate

                tag_gate.ros_types()
            except ImportError as error:
                say(f"заслонка меток не запустится: {error}")
                return 1
        return 0
    if arguments.command == "stamp":
        print(db_stamp(arguments.database) or "")
        return 0
    if arguments.command == "restamp":
        carried, reason = carry_record(arguments.state, arguments.db, arguments.was)
        if carried:
            say(f"базу достроили на старте: {reason}")
            return 0
        if reason.startswith("не могу записать"):
            say(f"ОШИБКА: {reason} — после второго обрыва питания подряд поза не восстановится")
            return 1
        return 0
    if arguments.command == "show":
        state = load_state(arguments.state)
        print(json.dumps(asdict(state), ensure_ascii=False, sort_keys=True) if state else "{}")
        return 0
    if arguments.command == "start-pose":
        database = active_db(arguments.active_db_state, arguments.default_db)
        recorded, reason = trusted_record(
            load_state(arguments.state), arguments.start_mode, database, db_stamp(database)
        )
        if recorded is None:
            say(f"начальную позу узлу не задаю: {reason}")
            return 0
        say(f"начальная поза узлу — записанная {recorded.text()}: {reason}")
        print(launch_pose(recorded))
        return 0
    if arguments.command == "supervise":
        node_command = [
            sys.executable,
            os.path.abspath(__file__),
            "run",
            "--boot",
            uuid.uuid4().hex,
            *raw[1:],
            *ros_arguments,
        ]
        return supervise(node_command)
    return run_node(arguments, ros_arguments)


if __name__ == "__main__":
    sys.exit(main())
