#!/usr/bin/env python3
"""tag_gate — метка в кадре не плодит узлы карты, пока робот стоит (#5404).

В режиме съёмки rtabmap выбрасывает узел, если робот с прошлого узла сдвинулся меньше порога
(``RGBD/LinearUpdate``, ``RGBD/AngularUpdate``), — но только когда в кадре не было метки: узел с меткой остаётся
всегда (``corelib/src/Rtabmap.cpp``, условие ``landmarksDetected.empty()``; параметра на это нет). Робот, стоящий
в виду метки AprilTag, добавлял в карту узел каждую секунду. Живой робот 10.12.2026: 223 узла за 243 с, шаг между
соседними 2 мм; боевая карта от 04.11 — 773 узла из одной точки. Карта пухнет от стоянок (19 КБ на узел), а
оптимизация графа дорожает.

Заслонка стоит между детектором меток и rtabmap. В режиме съёмки она пропускает обнаружения метки окнами: окно
открывается, когда метку видно впервые за съёмку и когда робот ушёл от места прошлого окна на порог узла. Стоящий
робот получает одно окно — один-два узла с меткой, — дальше rtabmap выбрасывает узлы стоянки сам. На ходу окна
идут подряд, и метка ложится в узлы так же часто, как сами узлы.

В localization заслонка пропускает всё: узлы в базу там не пишутся, а метка правит позу и стоя.

Чего заслонка не знает — пропускает, как до неё: режим узла неизвестен, одометрия не приходит. Без одометрии
узел rtabmap кадры не обрабатывает вовсе, так что узлов от этого не прибавится.

Почему окно, а не одно сообщение. rtabmap держит последнее обнаружение каждой метки до ближайшего обновления
(``CoreWrapper::apriltagAsyncCallback``), одного сообщения хватило бы. Но для каждого он ищет кадр метки в TF на
момент снимка, и одно сообщение с неудачным поиском оставило бы узел без метки. Окно короче периода обновления
узла (1 с): за стоянку — один узел с меткой, редко два.

``TagGate`` — расчёт без ROS, его проверяет pytest. ``Relay`` — обвязка в узле сторожа позы
(``pose_keeper.py``, контейнер rtabmap): своего узла и своей сессии zenoh заслонке не нужно (#5301, #5242).
Режим и пороги узла rtabmap она спрашивает у него самого раз в две секунды (``get_parameters``): сервис
``set_mode_mapping`` выставляет ``Mem/IncrementalMemory``, и другого признака съёмки снаружи нет. Без проверки
позы одометрию слушает только во время съёмки — в localization подписки нет вовсе.

Проверка позы метки (#5729)
---------------------------
У позы плоской метки два решения; второе — примерно зеркало первого относительно луча зрения. На чётком кадре
детектор отдаёт верное, на смазанном — иногда второе: метка «переворачивается» на удвоенный угол между её
нормалью и лучом зрения. rtabmap берёт позу метки из TF как есть, и в localization такой кадр поворачивает позу
робота вокруг метки. Живой робот 14.12.2026, стоит перед меткой 21 (1.42 м, 8.6° от оси камеры): кадр с наклоном
+16.1° вместо −1.0° — и через 0.1 с скачок позы на 0.41 м и 17.2°, через секунду обратно. Ночью такие кадры
даёт автофокус камеры (перенастройка раз в ~105 с), на ходу — смаз.

``PoseCheck`` сравнивает ориентацию метки в кадре с опорной — сглаженной ориентацией принятых кадров, довёрнутой
на поворот робота по одометрии. Кадр, разошедшийся с опорой больше порога (3.5°), в rtabmap не идёт: это и
перевёрнутые кадры, и кадры посреди перенастройки автофокуса, где ориентация метки гуляет на 3.5–5°. Опоры нет (первый
показ метки, пропуск дольше ``POSE_ANCHOR_AGE_S``) — нужны два согласных кадра подряд. ``POSE_CONFIRM_FRAMES``
согласных между собой кадров, несогласных с опорой, меняют опору: метку перевесили или соврала одометрия. Но только
у робота, который с последнего принятого кадра повернулся: у стоящего (``POSE_STILL_RAD``) опора не меняется и не
стареет до ``POSE_STILL_AGE_S`` — метка в кадре неподвижной камеры повернуться не может, а перевёрнутое решение
держится сериями до 13 с (робот 18.12.2026, метка 21 в 1.29 м: дважды за день ложная опора и ложная поза).

Позу метки обвязка берёт там же, где rtabmap: в ``/tf``, по кадру ``семейство:номер`` и штампу снимка. Детектор
шлёт обнаружения раньше TF того же кадра, поэтому сообщение ждёт свою позу и курс робота на момент снимка — не
дольше ``POSE_HOLD_S``; не дождалось — идёт дальше без проверки, как до неё. Курс берётся из одометрии: между
её сообщениями — по ним, чуть позже последнего — продлением с последней скоростью поворота. ``/tf`` и одометрия читаются
отводом (``ros_tf``): цикл узла на их сообщения не просыпается, обвязка забирает накопленное сама — с приходом
обнаружения и на каждом шаге цикла. ``/tf`` при этом сырой: разбирается только сообщение, в байтах которого есть
имя кадра метки, остальные (на роботе 110 сообщений в секунду, замер 15.12.2026) отбрасываются без разбора.
Отводы открыты, только пока в кадре есть метки: приём ``/tf`` стоит процессора и без разбора. Кадр, с которого
отводы открылись, в rtabmap не идёт — его позу детектор издал раньше подписки. Ориентацию камеры в корпусе
обвязка складывает из ``/tf_static``; пока её нет, поворот робота учитывается только по величине — на стоянке
этого хватает.
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import Callable, Deque, Dict, Hashable, List, NamedTuple, Optional, Sequence, Tuple

#: Какие метки — ориентиры графа rtabmap (#6760): стены — 0–99 (их видит OAK-D), потолок — 100 и дальше
#: (их видит потолочная камера, позу по ним даёт ``ceiling_relocalization``; в мире сима — так же). OAK-D
#: (0,57 м, наклон 15°, верх кадра 36° над горизонтом) ловит потолочную метку с ~2,2 м под углом 54–68° к её
#: нормали, сжатой в 2–3 раза: поза такой метки шумная по курсу и глубине, ориентиром в графе она скорее
#: навредит (Сокол, доска KEK 00:31Z 22.12.2026). Метка вне набора в rtabmap не идёт ни в каком режиме.
#: Запись: «0-99», «0-99,150»; «all» — все. На роботе меняется без правки файла: ``RTABMAP_TAG_IDS``.
LANDMARK_TAG_IDS = "0-99"
#: Сколько секунд после открытия окна обнаружения метки идут в rtabmap. Меньше периода обновления узла
#: (``Rtabmap/DetectionRate`` = 1 Гц): окно почти всегда попадает в одно обновление. На роботе детектор даёт
#: 4.5 сообщения в секунду (замер 11.12.2026) — в окне два-три.
WINDOW_S = 0.5
#: Одометрия старше этого — её нет, и заслонка пропускает всё: без одометрии узел rtabmap кадры не обрабатывает,
#: узлов от этого не прибавится. Узел одометрии шлёт позу 10 раз в секунду, но срок — не «чуть больше периода»:
#: цикл узла сторожа изредка пропускает пробуждение и стоит до конца шага ожидания, а после него обнаружение
#: метки обрабатывается раньше накопившейся одометрии. Со сроком в одну секунду такое обнаружение уходило в
#: rtabmap и давало лишний узел (песочница, 11.12.2026: два узла за 100 с стоянки).
POSE_FRESH_S = 5.0
#: Пороги узла, пока сам узел их не назвал: умолчания rtabmap для RGBD/LinearUpdate и RGBD/AngularUpdate.
DEFAULT_LINEAR_M = 0.1
DEFAULT_ANGULAR_RAD = 0.1

#: Параметры узла rtabmap, которые читает обвязка: режим и два порога узла.
MODE_PARAMETER = "Mem/IncrementalMemory"
LINEAR_PARAMETER = "RGBD/LinearUpdate"
ANGULAR_PARAMETER = "RGBD/AngularUpdate"
#: Как часто спрашивать узел о режиме. Пока ответ не пришёл, после включения съёмки метки идут как раньше:
#: две секунды — один-два лишних узла на всю съёмку.
MODE_POLL_S = 2.0
#: Сколько ждать ответа узла, прежде чем считать режим неизвестным.
MODE_ANSWER_S = 5.0
#: Раз в столько секунд съёмки — строка в журнал: сколько обнаружений пришло и сколько ушло в rtabmap.
REPORT_S = 60.0

#: На сколько ориентация метки в кадре может разойтись с опорной сверх поворота самого робота. Живой робот
#: 14–15.12.2026, стоит, четыре записи (15 тысяч кадров): в тихие минуты расхождение с опорой — до 2.9°; кадры,
#: снятые во время перенастройки автофокуса, расходятся на 3.5–5°, перевёрнутые — на 8–19°. С порогом 5° кадры
#: перенастройки проходили, соседние принятые расходились между собой до 7.8°, и при 9999 это давало скачок позы
#: на 5.2° (робот, 15.12 01:44:52Z); с 3.5° соседние принятые расходятся не больше чем на 4.7°. Переворот меньше
#: порога проходит: это метка почти на оси камеры, и позу он сдвигает не больше обычного шума.
POSE_TURN_LIMIT_RAD = math.radians(3.5)
#: Доля нового кадра в опорной ориентации: один принятый кадр на краю порога опору почти не сдвигает.
POSE_BLEND = 0.25
#: Сколько согласных кадров подряд нужно, чтобы поверить метке без опоры (первый показ, долгий пропуск).
#: Первый кадр после перезапуска камеры 14.12.2026 был перевёрнут — он и дал скачок.
POSE_FIRST_FRAMES = 2
#: Сколько согласных между собой кадров подряд, несогласных с опорой, меняют опору. Секунда при пяти кадрах
#: в секунду: одно обновление узла rtabmap без метки. Только у робота, который с последнего принятого кадра
#: повернулся (``POSE_STILL_RAD``): у стоящего перевёрнутое решение держится и по 13 с подряд (робот 18.12.2026).
POSE_CONFIRM_FRAMES = 5
#: Опора старше этого забывается.
POSE_ANCHOR_AGE_S = 10.0
#: Робот по одометрии с последнего принятого кадра метки повернулся не больше чем на столько — стоит: метка в кадре
#: камеры повернуться не могла (её ориентацию в кадре меняет только поворот камеры, сдвиг — нет). Тогда опора не
#: меняется по серии несогласных кадров и не стареет за ``POSE_ANCHOR_AGE_S``. Живой робот 18.12.2026, на кирпичах,
#: метка 21 в 1.29 м: перевёрнутое решение (на 65–82° в стороне) приходило сериями до 13 с, дважды за день пять
#: кадров подряд сменили опору (10:03:28Z и 16:17:37Z) — rtabmap повернул позу вокруг метки на 1.7–1.8 м и 72–78°
#: и в ложной позе отвергал привязку раз в секунду (связь «метка — узел» расходилась на 13 см при σ 1 см).
POSE_STILL_RAD = math.radians(2.0)
#: Потолок для стоящего робота: столько секунд без единого принятого кадра — и опора всё же забывается (робота
#: переставили руками, метку перевесили). Перевёрнутое решение на роботе дольше 13 с подряд не держалось.
POSE_STILL_AGE_S = 120.0
#: Сколько сообщение детектора ждёт позу метки из /tf и курс робота на момент снимка. Не меньше срока, который
#: узел rtabmap сам ждёт эту позу (``wait_for_transform:=0.5`` в команде сервиса): кадр, отпущенный без проверки
#: раньше, узел ещё мог бы дождаться в TF — и взять перевёрнутым.
POSE_HOLD_S = 0.6
#: Пауза в приёме обнаружения, если позы его меток ещё нет в очереди отвода /tf.
POSE_NAP_S = 0.002
#: Снимок моложе последнего сообщения одометрии (или старше всей её истории) не больше чем на столько — иначе
#: курса на его момент нет, и кадр идёт без проверки. На роботе одометрия старше снимка на 0–0.1 с; три её
#: периода — запас на пропавшее сообщение.
POSE_YAW_REACH_S = 0.3
#: Сколько секунд одометрии держать для курса на момент снимка.
POSE_YAW_KEEP_S = 5.0
#: Строка о непущенном кадре — не чаще чем раз в столько секунд; остальные попадают в счёт следующей строки.
POSE_LINE_GAP_S = 2.0
#: Очередь отвода /tf: цикл узла забирает её не реже пяти раз в секунду, запас — на три сотни сообщений в секунду
#: и пропущенное пробуждение цикла. Переполнилась — теряются старые сообщения, кадр идёт без проверки.
TF_TAP_DEPTH = 500
#: Очередь отвода одометрии: две секунды при десяти сообщениях в секунду.
ODOM_TAP_DEPTH = 20
#: Сколько сообщений забирать из отвода за один заход: цикл узла не должен застрять на одной теме.
TAP_BATCH = 2000
#: Сколько секунд без меток в кадре отводы ещё держатся. Нет меток — нет и подписок: сто с лишним сообщений /tf
#: в секунду стоят процессора на приёме, даже если их никто не разбирает (стенд 15.12.2026: 3 % ядра на 150).
TAP_IDLE_S = 5.0
#: Обнаружения, пришедшие в первые столько секунд после открытия отводов, в rtabmap не идут: позу такого кадра
#: детектор издал раньше, чем подписка заработала, и проверить его нечем. Это один кадр на каждый новый показ.
TAP_WARMUP_S = 0.15
#: Кадры корпуса, от которых считается ориентация камеры: ось z у обоих вертикальна, поворот робота — вокруг неё.
BASE_FRAMES = ("base_footprint", "base_link")
#: С этого начинается имя кадра любой метки AprilTag (tag36h11:21, tagStandard41h12:3 …).
TAG_FRAME_PREFIX = "tag"

Pose = Tuple[float, float, float]
#: Ориентация кватернионом: x, y, z, w.
Quaternion = Tuple[float, float, float, float]


def mode_from_parameter(text: Optional[str]) -> Optional[bool]:
    """``Mem/IncrementalMemory`` узла rtabmap: ``true`` — съёмка. Что-то иное — режим неизвестен."""
    value = (text or "").strip().lower()
    if value == "true":
        return True
    if value == "false":
        return False
    return None


def step_from_parameter(text: Optional[str], default: float) -> float:
    """Порог узла из параметра-строки. Не число или меньше нуля — умолчание rtabmap.

    Ноль — законное значение: узел тогда не выбрасывает ничего, и заслонка пропускает всё.
    """
    try:
        value = float((text or "").strip())
    except ValueError:
        return default
    if not math.isfinite(value) or value < 0.0:
        return default
    return value


def turn_between(first_rad: float, second_rad: float) -> float:
    """Кратчайший угол между курсами, рад, без знака."""
    delta = second_rad - first_rad
    return abs(math.atan2(math.sin(delta), math.cos(delta)))


class TagIds:
    """Номера меток-ориентиров: диапазоны «от–до» включительно; пустой набор — все номера."""

    def __init__(self, ranges: Tuple[Tuple[int, int], ...] = ()) -> None:
        self.ranges = ranges

    def __contains__(self, tag_id: int) -> bool:
        return not self.ranges or any(low <= tag_id <= high for low, high in self.ranges)

    def __str__(self) -> str:
        if not self.ranges:
            return "все"
        return ",".join(str(low) if low == high else f"{low}–{high}" for low, high in self.ranges)


def parse_tag_ids(text: Optional[str]) -> TagIds:
    """«0-99», «0-99,150» → набор номеров; пусто или «all» — все. Ошибка записи — ``ValueError``: узел не должен
    молча пустить в граф не те метки."""
    value = (text or "").strip().lower()
    if value in ("", "all"):
        return TagIds()
    ranges: List[Tuple[int, int]] = []
    for part in value.split(","):
        part = part.strip()
        low_text, separator, high_text = part.partition("-")
        try:
            low = int(low_text)
            high = int(high_text) if separator else low
        except ValueError:
            raise ValueError(f"номера меток «{text}»: «{part}» — не число и не диапазон «от-до»") from None
        if low < 0 or high < low:
            raise ValueError(f"номера меток «{text}»: «{part}» — нужно 0 ≤ от ≤ до")
        ranges.append((low, high))
    return TagIds(tuple(ranges))


class TagGate:
    """Пускать ли обнаружение метки в rtabmap. Один объект на узел сторожа."""

    def __init__(self, window_s: float = WINDOW_S, pose_fresh_s: float = POSE_FRESH_S) -> None:
        self._window_s = window_s
        self._pose_fresh_s = pose_fresh_s
        self._mapping: Optional[bool] = None
        self._linear_m = DEFAULT_LINEAR_M
        self._angular_rad = DEFAULT_ANGULAR_RAD
        self._pose: Optional[Pose] = None
        self._pose_at = 0.0
        #: Метка → где и когда открылось её последнее окно.
        self._opened: Dict[int, Tuple[Pose, float]] = {}
        #: Счётчики для журнала: обнаружений пришло, пропущено, окон открыто.
        self.seen = 0
        self.passed = 0
        self.windows = 0

    @property
    def mapping(self) -> Optional[bool]:
        return self._mapping

    def set_mode(self, mapping: Optional[bool]) -> bool:
        """Режим узла rtabmap. ``True`` — узел его сменил: об этом стоит сказать в журнале.

        Вне съёмки окна забываются: следующая съёмка начинается с чистого листа, и метка, у которой робот
        простоял прошлую, снова даст узел.
        """
        changed = mapping is not self._mapping
        self._mapping = mapping
        if mapping is not True:
            self._opened.clear()
        return changed

    @property
    def linear_m(self) -> float:
        return self._linear_m

    @property
    def angular_rad(self) -> float:
        return self._angular_rad

    def set_steps(self, linear_m: float, angular_rad: float) -> None:
        """Пороги узла: насколько робот должен уйти или повернуться, чтобы rtabmap оставил новый узел."""
        self._linear_m = linear_m
        self._angular_rad = angular_rad

    def on_pose(self, x: float, y: float, yaw_rad: float, now: float) -> None:
        """Поза робота по одометрии — той же, по которой узел меряет сдвиг между узлами карты."""
        if not all(math.isfinite(value) for value in (x, y, yaw_rad)):
            return
        self._pose = (x, y, yaw_rad)
        self._pose_at = now

    def forget_pose(self) -> None:
        """Одометрию перестали слушать: прежняя поза ничего не говорит о нынешней."""
        self._pose = None

    def _moved(self, spot: Pose, pose: Pose) -> bool:
        return (
            math.hypot(pose[0] - spot[0], pose[1] - spot[1]) >= self._linear_m
            or turn_between(spot[2], pose[2]) >= self._angular_rad
        )

    def allow(self, tag_id: int, now: float) -> bool:
        """Пропустить ли это обнаружение метки ``tag_id`` в rtabmap."""
        self.seen += 1
        if self._decide(tag_id, now):
            self.passed += 1
            return True
        return False

    def _decide(self, tag_id: int, now: float) -> bool:
        if self._mapping is not True:
            return True
        if self._pose is None or now - self._pose_at > self._pose_fresh_s:
            return True
        opened = self._opened.get(tag_id)
        if opened is None or self._moved(opened[0], self._pose):
            self._opened[tag_id] = (self._pose, now)
            self.windows += 1
            return True
        return now - opened[1] <= self._window_s

    def take_counts(self) -> Tuple[int, int, int]:
        """Счётчики с прошлого вызова: (пришло, пропущено, окон) — и обнулить."""
        counts = (self.seen, self.passed, self.windows)
        self.seen = self.passed = self.windows = 0
        return counts


# ── Проверка позы метки (#5729): расчёт ────────────────────────────────────


def q_multiply(first: Quaternion, second: Quaternion) -> Quaternion:
    """Произведение кватернионов: сначала поворот ``second``, потом ``first``."""
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def q_conjugate(rotation: Quaternion) -> Quaternion:
    """Обратный поворот единичного кватерниона."""
    return (-rotation[0], -rotation[1], -rotation[2], rotation[3])


def q_angle(rotation: Quaternion) -> float:
    """Угол поворота, рад, от 0 до π."""
    return 2.0 * math.atan2(math.sqrt(rotation[0] ** 2 + rotation[1] ** 2 + rotation[2] ** 2), abs(rotation[3]))


def q_yaw(angle_rad: float) -> Quaternion:
    """Поворот вокруг вертикали корпуса."""
    return (0.0, 0.0, math.sin(angle_rad / 2.0), math.cos(angle_rad / 2.0))


def q_normalized(rotation: Sequence[float]) -> Optional[Quaternion]:
    """Единичный кватернион или ``None``, если это не ориентация (нули, NaN)."""
    values = tuple(float(value) for value in rotation)
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        return None
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 1e-9:
        return None
    return (values[0] / norm, values[1] / norm, values[2] / norm, values[3] / norm)


def q_blend(base: Quaternion, fresh: Quaternion, share: float) -> Quaternion:
    """Ориентация между двумя близкими: доля ``share`` от ``fresh``."""
    sign = -1.0 if sum(a * b for a, b in zip(base, fresh)) < 0.0 else 1.0
    mixed = q_normalized([(1.0 - share) * a + share * sign * b for a, b in zip(base, fresh)])
    return mixed if mixed is not None else fresh


def angle_between(first_rad: float, second_rad: float) -> float:
    """Поворот от первого курса ко второму кратчайшим путём, рад, со знаком."""
    delta = second_rad - first_rad
    return math.atan2(math.sin(delta), math.cos(delta))


def stamp_parts(stamp: object) -> Tuple[Hashable, float]:
    """Штамп сообщения: ключ для точного сравнения и секунды. Принимает и число — так пишут тесты."""
    seconds = getattr(stamp, "sec", None)
    if seconds is None:
        value = float(stamp)  # type: ignore[arg-type]
        return value, value
    nanoseconds = int(getattr(stamp, "nanosec", 0))
    return (int(seconds), nanoseconds), int(seconds) + nanoseconds * 1e-9


class Verdict(NamedTuple):
    """Решение проверки позы по одному кадру метки."""

    accepted: bool
    #: ``ok`` — согласен с опорой; ``anchored`` — стал опорой; ``unknown`` — проверить нечем; ``first`` — опоры
    #: нет, ждём второй согласный кадр; ``turned`` — разошёлся с опорой.
    reason: str
    #: На сколько кадр разошёлся с опорой сверх поворота робота, рад (для ``ok`` и ``turned``).
    extra_rad: float = 0.0


class _Seen(NamedTuple):
    rotation: Quaternion
    yaw: float
    stamp: float


class PoseCheck:
    """Не перевернулась ли поза метки в этом кадре. Расчёт без ROS; один объект на узел сторожа."""

    def __init__(
        self,
        limit_rad: float = POSE_TURN_LIMIT_RAD,
        blend: float = POSE_BLEND,
        first: int = POSE_FIRST_FRAMES,
        confirm: int = POSE_CONFIRM_FRAMES,
        anchor_age_s: float = POSE_ANCHOR_AGE_S,
        still_rad: float = POSE_STILL_RAD,
        still_age_s: float = POSE_STILL_AGE_S,
    ) -> None:
        self._limit_rad = limit_rad
        self._blend = blend
        self._first = first
        self._confirm = confirm
        self._anchor_age_s = anchor_age_s
        self._still_rad = still_rad
        self._still_age_s = still_age_s
        self._anchors: Dict[str, _Seen] = {}
        self._streaks: Dict[str, List[_Seen]] = {}
        #: Счётчики для журнала: кадров проверено, не пущено как перевёрнутые, придержано без опоры.
        self.judged = 0
        self.turned = 0
        self.held = 0

    def _expected(self, earlier: _Seen, yaw: float, camera: Optional[Quaternion]) -> Optional[Quaternion]:
        """Какой должна стать ориентация ``earlier`` к новому курсу робота. ``None`` — не посчитать."""
        delta = angle_between(earlier.yaw, yaw)
        if camera is None:
            # Без ориентации камеры ось поворота в её кадре неизвестна. Робот почти не повернулся — та же.
            return earlier.rotation if abs(delta) < 0.2 * self._limit_rad else None
        # Камера жёстко стоит на корпусе: корпус повернулся на delta вокруг своей вертикали — ориентация
        # неподвижной метки в кадре камеры повернулась на −delta вокруг той же оси, записанной в кадре камеры.
        swing = q_multiply(q_multiply(q_conjugate(camera), q_yaw(-delta)), camera)
        return q_multiply(swing, earlier.rotation)

    def _extra_turn(self, earlier: _Seen, rotation: Quaternion, yaw: float, camera: Optional[Quaternion]) -> float:
        """На сколько ориентация метки ушла от ``earlier`` сверх поворота робота, рад."""
        expected = self._expected(earlier, yaw, camera)
        if expected is not None:
            return q_angle(q_multiply(rotation, q_conjugate(expected)))
        # Запасной счёт по величине: угол между ориентациями против угла поворота робота. Переворот в сторону,
        # обратную повороту, он может не заметить — поэтому ориентацию камеры обвязка добывает первым делом.
        turned = q_angle(q_multiply(rotation, q_conjugate(earlier.rotation)))
        return abs(turned - abs(angle_between(earlier.yaw, yaw)))

    def forget(self, key: Optional[str] = None) -> None:
        """Забыть опору одной метки или всех: прежние кадры о нынешних ничего не говорят."""
        if key is None:
            self._anchors.clear()
            self._streaks.clear()
            return
        self._anchors.pop(key, None)
        self._streaks.pop(key, None)

    def judge(
        self,
        key: str,
        stamp_s: float,
        rotation: Sequence[float],
        yaw: Optional[float],
        camera: Optional[Quaternion] = None,
    ) -> Verdict:
        """Пускать ли кадр метки ``key`` с ориентацией ``rotation`` (метка в кадре камеры) дальше.

        ``yaw`` — курс робота по одометрии на момент снимка, ``camera`` — ориентация камеры в корпусе. Курса
        нет — проверить нечем: кадр идёт, опора забывается.
        """
        self.judged += 1
        unit = q_normalized(rotation)
        if unit is None or yaw is None or not math.isfinite(yaw) or not math.isfinite(stamp_s):
            self.forget(key)
            return Verdict(True, "unknown")
        seen = _Seen(unit, yaw, stamp_s)
        anchor = self._anchors.get(key)
        # Стоящий робот (курс с последнего принятого кадра почти тот же) видеть метку повернувшейся не может:
        # его опора не стареет за обычный срок и не сменяется серией несогласных кадров (POSE_STILL_RAD).
        still = anchor is not None and abs(angle_between(anchor.yaw, yaw)) <= self._still_rad
        age_limit_s = self._still_age_s if still else self._anchor_age_s
        if anchor is not None and not 0.0 <= stamp_s - anchor.stamp <= age_limit_s:
            # Опора устарела — или часы пошли назад (перезапуск сима).
            self.forget(key)
            anchor = None
            still = False
        extra = 0.0
        if anchor is not None:
            extra = self._extra_turn(anchor, unit, yaw, camera)
            if extra <= self._limit_rad:
                expected = self._expected(anchor, yaw, camera)
                blended = q_blend(expected, unit, self._blend) if expected is not None else unit
                self._anchors[key] = _Seen(blended, yaw, stamp_s)
                self._streaks.pop(key, None)
                return Verdict(True, "ok", extra)
        streak = self._streaks.get(key, [])
        agrees = (
            bool(streak)
            and 0.0 <= stamp_s - streak[-1].stamp <= self._anchor_age_s
            and self._extra_turn(streak[-1], unit, yaw, camera) <= self._limit_rad
        )
        streak = (streak + [seen])[-max(self._confirm, self._first):] if agrees else [seen]
        needed = self._first if anchor is None else self._confirm
        if len(streak) >= needed and not still:
            self._anchors[key] = seen
            self._streaks.pop(key, None)
            return Verdict(True, "anchored", extra)
        self._streaks[key] = streak
        if anchor is None:
            self.held += 1
            return Verdict(False, "first")
        self.turned += 1
        return Verdict(False, "turned", extra)

    def take_counts(self) -> Tuple[int, int, int]:
        """Счётчики с прошлого вызова: (проверено, перевёрнутых, придержано без опоры) — и обнулить."""
        counts = (self.judged, self.turned, self.held)
        self.judged = self.turned = self.held = 0
        return counts


class StaticFrames:
    """Неподвижные преобразования робота (``/tf_static``): ориентация кадра камеры относительно корпуса."""

    def __init__(self, bases: Sequence[str] = BASE_FRAMES) -> None:
        self._bases = tuple(bases)
        self._links: Dict[str, Tuple[str, Quaternion]] = {}
        self._known: Dict[str, Optional[Quaternion]] = {}

    def add(self, parent: str, child: str, rotation: Sequence[float]) -> None:
        unit = q_normalized(rotation)
        if unit is None:
            return
        self._links[child.lstrip("/")] = (parent.lstrip("/"), unit)
        self._known.clear()

    def in_base(self, frame: str) -> Optional[Quaternion]:
        """Ориентация кадра ``frame`` в кадре корпуса или ``None``, пока цепочка до корпуса не сложилась."""
        frame = frame.lstrip("/")
        if frame not in self._known:
            self._known[frame] = self._walk(frame)
        return self._known[frame]

    def _walk(self, frame: str) -> Optional[Quaternion]:
        rotation: Quaternion = (0.0, 0.0, 0.0, 1.0)
        for _ in range(64):  # дерево кадров робота мельче; петля в чужих данных не должна повесить узел
            if frame in self._bases:
                return rotation
            link = self._links.get(frame)
            if link is None:
                return None
            frame, step = link
            rotation = q_multiply(step, rotation)
        return None


class YawTrack:
    """Курс робота по одометрии за последние секунды: каким он был на момент снимка.

    Одометрия и кадр камеры приходят к заслонке с одной и той же задержкой (робот 14.12.2026: 0.13 с от штампа
    и там и там), поэтому самое свежее сообщение одометрии обычно на 0–0.1 с старше снимка. Ждать следующего —
    значит держать каждое обнаружение лишний кадр; вместо этого курс продлевается вперёд с последней скоростью
    поворота, не дальше ``reach_s``.
    """

    def __init__(self, keep_s: float = POSE_YAW_KEEP_S, reach_s: float = POSE_YAW_REACH_S) -> None:
        self._keep_s = keep_s
        self._reach_s = reach_s
        self._points: Deque[Tuple[float, float]] = deque()

    def add(self, stamp_s: float, yaw_rad: float) -> None:
        if not (math.isfinite(stamp_s) and math.isfinite(yaw_rad)):
            return
        if self._points and stamp_s <= self._points[-1][0]:
            if stamp_s > self._points[-1][0] - 1.0:
                return  # повтор или перестановка соседних сообщений
            self._points.clear()  # часы пошли назад: прежняя история — про другое время
        self._points.append((stamp_s, yaw_rad))
        while self._points and stamp_s - self._points[0][0] > self._keep_s:
            self._points.popleft()

    def clear(self) -> None:
        self._points.clear()

    def _rate(self) -> float:
        """Скорость поворота по двум последним сообщениям, рад/с; одно сообщение или разрыв между ними — ноль."""
        if len(self._points) < 2:
            return 0.0
        (earlier_stamp, earlier_yaw), (later_stamp, later_yaw) = self._points[-2], self._points[-1]
        gap = later_stamp - earlier_stamp
        if not 0.0 < gap <= self._reach_s:
            return 0.0
        return angle_between(earlier_yaw, later_yaw) / gap

    def at(self, stamp_s: float) -> Optional[float]:
        """Курс на момент ``stamp_s``: между сообщениями одометрии — по ним, чуть позже последнего — продлением.

        ``None`` — такого времени в истории нет и рядом с ней тоже.
        """
        if not self._points:
            return None
        newest_stamp, newest_yaw = self._points[-1]
        if stamp_s >= newest_stamp:
            ahead = stamp_s - newest_stamp
            return newest_yaw + self._rate() * ahead if ahead <= self._reach_s else None
        oldest_stamp, oldest_yaw = self._points[0]
        if stamp_s <= oldest_stamp:
            return oldest_yaw if oldest_stamp - stamp_s <= self._reach_s else None
        later = None
        for point in reversed(self._points):
            if point[0] <= stamp_s:
                earlier = point
                break
            later = point
        else:  # pragma: no cover — недостижимо: stamp_s больше самого старого штампа
            return None
        if later is None or later[0] <= earlier[0]:
            return earlier[1]
        share = (stamp_s - earlier[0]) / (later[0] - earlier[0])
        return earlier[1] + share * angle_between(earlier[1], later[1])


def parameter_text(value: object) -> str:
    """Значение параметра ROS строкой. Параметры rtabmap — строки; bool и число приняты на случай другой сборки."""
    kind = getattr(value, "type", 0)
    if kind == 1:
        return "true" if getattr(value, "bool_value", False) else "false"
    if kind == 2:
        return str(getattr(value, "integer_value", ""))
    if kind == 3:
        return str(getattr(value, "double_value", ""))
    return str(getattr(value, "string_value", ""))


def yaw_of(orientation: object) -> float:
    """Курс из кватерниона сообщения, рад."""
    x, y, z, w = (float(getattr(orientation, name)) for name in ("x", "y", "z", "w"))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def ros_types() -> Tuple[type, type, type]:
    """Типы сообщений обвязки: (обнаружения меток, одометрия, запрос параметров). Нет в образе — ImportError."""
    from apriltag_msgs.msg import AprilTagDetectionArray
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import GetParameters

    return AprilTagDetectionArray, Odometry, GetParameters


def ros_tf() -> Tuple[type, Callable[[object], object], object, Callable[..., object]]:
    """Что нужно проверке позы: тип сообщения TF, разбор сырого сообщения, QoS для ``/tf_static``, отвод темы.

    ``/tf_static`` издаётся с хранением последних сообщений: без того же хранения у подписчика узел, запущенный
    позже издателя, не получил бы их вовсе.

    Отвод (``Tap``) — подписка, которую исполнитель узла не ждёт: сообщения копятся в очереди подписки, и обвязка
    сама забирает их, когда ей нужно. Обычная подписка на ``/tf`` будила бы цикл узла на каждое сообщение, а их
    на роботе больше сотни в секунду: стенд 15.12.2026 — 23 % ядра на один только обход исполнителя при 150
    сообщениях в секунду.
    """
    from rclpy.callback_groups import CallbackGroup
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    class Unspun(CallbackGroup):
        """Группа, которую исполнитель не исполняет: её подписку он не кладёт в набор ожидания."""

        def can_execute(self, entity: object) -> bool:
            return False

        def beginning_execution(self, entity: object) -> bool:
            return False

        def ending_execution(self, entity: object) -> None:
            return None

    class Tap:
        """Отвод темы: ``take()`` отдаёт очередное сообщение из очереди подписки или ``None``."""

        def __init__(self, node: object, message_type: type, topic: str, depth: int, raw: bool) -> None:
            self._node = node
            self._type = message_type
            self._raw = raw
            self._subscription = node.create_subscription(
                message_type, topic, lambda _message: None, depth, raw=raw, callback_group=Unspun()
            )

        def take(self) -> Optional[object]:
            handle = self._subscription.handle
            with handle:
                taken = handle.take_message(self._type, self._raw)
            return None if taken is None else taken[0]

        def close(self) -> None:
            self._node.destroy_subscription(self._subscription)

    static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    return TFMessage, (lambda data: deserialize_message(data, TFMessage)), static_qos, Tap


class Relay:
    """Обвязка заслонки в узле сторожа: метки → заслонка → rtabmap, режим и пороги — опросом узла rtabmap.

    ``tick`` зовёт цикл узла между шагами ожидания: опрос режима, срок ответа и строка в журнал живут там,
    таймеров ROS нет (в симе таймер срабатывает сразу, когда часы узла прыгают на время ``/clock``).

    С проверкой позы (``pose_check``) сообщение детектора ждёт позу своих меток из ``/tf`` и одометрию на момент
    снимка, не дольше ``POSE_HOLD_S``; перевёрнутый кадр метки дальше не идёт (#5729).
    """

    def __init__(
        self,
        node: object,
        tags_in: str,
        tags_out: str,
        odom_topic: str,
        rtabmap_node: str,
        log: Callable[[str], None],
        types: Optional[Tuple[type, type, type]] = None,
        clock: Callable[[], float] = time.monotonic,
        pose_check: bool = True,
        tf: Optional[Tuple[type, Callable[[object], object], object, Callable[..., object]]] = None,
        nap: Callable[[float], None] = time.sleep,
        tag_ids: Optional[TagIds] = None,
    ) -> None:
        self._node = node
        self._log = log
        self._clock = clock
        self._nap = nap
        self._array_type, self._odometry_type, parameters_type = types or ros_types()
        self._request_type = parameters_type.Request
        self._odom_topic = odom_topic
        self._odom_subscription: Optional[object] = None
        self.gate = TagGate()
        #: Ориентиры графа (#6760): метка вне набора в rtabmap не идёт; о каждом чужом номере — строка в журнал.
        self.tag_ids = tag_ids if tag_ids is not None else parse_tag_ids(LANDMARK_TAG_IDS)
        self._foreign_ids: set = set()
        self._publisher = node.create_publisher(self._array_type, tags_out, 5)
        node.create_subscription(self._array_type, tags_in, self._on_tags, 10)
        self._client = node.create_client(parameters_type, rtabmap_node.rstrip("/") + "/get_parameters")
        self._pending: Optional[object] = None
        self._asked_at = 0.0
        self._next_poll = 0.0
        self._next_report: Optional[float] = None
        log(
            f"заслонка меток: {tags_in} → {tags_out}; режим узла {rtabmap_node} спрашиваю раз в {MODE_POLL_S:.0f} с, "
            f"окно {WINDOW_S} с; ориентиры карты — метки {self.tag_ids}"
        )
        #: Проверка позы метки (#5729); ``None`` — выключена, сообщения идут сразу, как до неё.
        self.poses: Optional[PoseCheck] = None
        self._decode_tf: Callable[[object], object] = lambda data: data
        self._frames = StaticFrames()
        self._yaws = YawTrack()
        #: (кадр метки, штамп снимка) → (ориентация метки в кадре камеры, когда пришла).
        self._tag_poses: Dict[Tuple[str, Hashable], Tuple[Quaternion, float]] = {}
        #: Сообщения детектора, которые ждут позу метки и одометрию: (сообщение, когда пришло).
        self._waiting: Deque[Tuple[object, float]] = deque()
        #: Отводы /tf и одометрии: их сообщения обвязка забирает сама (см. ``ros_tf``). Открыты, только пока
        #: в кадре есть метки.
        self._tf_tap: Optional[object] = None
        self._odom_tap: Optional[object] = None
        self._tap: Optional[Callable[..., object]] = None
        self._tf_type: Optional[type] = None
        self._taps_since = 0.0
        self._last_tags_at = 0.0
        #: Для строки в журнал: сколько сообщений /tf забрано и в скольких были метки.
        self._tf_taken = 0
        self._tf_with_tags = 0
        self._camera_known = False
        self._turned_unsaid = 0
        self._next_turned_line = 0.0
        self._next_pose_report = 0.0
        if pose_check:
            self._start_pose_check(tf)

    def _start_pose_check(
        self, tf: Optional[Tuple[type, Callable[[object], object], object, Callable[..., object]]]
    ) -> None:
        try:
            self._tf_type, self._decode_tf, static_qos, self._tap = tf or ros_tf()
        except ImportError as error:
            # Метки важнее проверки: без неё заслонка работает, как до #5729.
            self._log(f"заслонка меток: проверка позы метки не запустится ({error}) — кадры идут без неё")
            return
        self.poses = PoseCheck()
        self._node.create_subscription(self._tf_type, "/tf_static", self._on_tf_static, static_qos)
        self._next_pose_report = self._clock() + REPORT_S
        self._log(
            f"заслонка меток: проверка позы метки включена — кадр, где метка повернулась больше чем на "
            f"{math.degrees(POSE_TURN_LIMIT_RAD):.1f}° сверх поворота робота, в rtabmap не идёт"
        )

    # ── Вход: детектор, TF, одометрия ──

    def _on_tags(self, message: object) -> None:
        landmarks = self._landmarks_only(message)
        if landmarks is None:
            return
        message = landmarks
        now = self._clock()
        if self.poses is None:
            self._send(message, now, verdicts=None)
            return
        if not message.detections:
            return
        self._last_tags_at = now
        if self._tf_tap is None and not self._open_taps(now):
            self._send(message, now, verdicts=None)  # проверка только что отказала — как до неё
            return
        if now - self._taps_since < TAP_WARMUP_S:
            self.poses.held += len(message.detections)
            return
        self._waiting.append((message, now))
        self._pump(now)
        if not self._complete(message, *stamp_parts(message.header.stamp)):
            # Детектор шлёт TF кадра сразу за обнаружениями: пара миллисекунд — и поза уже в очереди отвода.
            # Без этой паузы сообщение ждало бы следующего пробуждения цикла — до целого кадра.
            self._nap(POSE_NAP_S)
            self._pump(now)
        self._drain(now)

    def _landmarks_only(self, message: object) -> Optional[object]:
        """Сообщение детектора без меток вне ``tag_ids``; ``None`` — в нём не осталось ни одной.

        Все метки — ориентиры: то же сообщение, нетронутым. Чужие метки не открывают отводы /tf и одометрии и
        не держат их открытыми: для заслонки их в кадре нет.
        """
        detections: Sequence[object] = message.detections
        kept = [detection for detection in detections if int(detection.id) in self.tag_ids]
        if len(kept) == len(detections):
            return message
        for detection in detections:
            tag_id = int(detection.id)
            if tag_id not in self.tag_ids and tag_id not in self._foreign_ids:
                self._foreign_ids.add(tag_id)
                self._log(
                    f"заслонка меток: метка {tag_id} — не ориентир карты (ориентиры {self.tag_ids}), "
                    "в rtabmap не идёт"
                )
        if not kept:
            return None
        partial = self._array_type()
        partial.header = message.header
        partial.detections = kept
        return partial

    def _open_taps(self, now: float) -> bool:
        """Метка в кадре: открыть отводы /tf и одометрии. ``False`` — не вышло, проверка позы выключена.

        /tf — отводом и сырым: цикл узла на его сообщения не просыпается, а разбирается только сообщение,
        в байтах которого есть имя кадра метки. Одометрия — тоже отводом: курс на момент снимка нужен и
        в localization, а будить цикл десять раз в секунду ради него незачем.
        """
        assert self._tap is not None and self._tf_type is not None
        try:
            self._tf_tap = self._tap(self._node, self._tf_type, "/tf", TF_TAP_DEPTH, True)
            self._odom_tap = self._tap(self._node, self._odometry_type, self._odom_topic, ODOM_TAP_DEPTH, False)
        except (AttributeError, TypeError, RuntimeError) as error:
            # Другая сборка rclpy. Метки важнее проверки: дальше заслонка работает, как до #5729.
            self._close_taps()
            self.poses = None
            if self.gate.mapping is True and self._odom_subscription is None:
                # Съёмка уже идёт, а одометрию заслонке давал бы отвод: без неё стоянка у метки плодила бы узлы.
                self._odom_subscription = self._node.create_subscription(
                    self._odometry_type, self._odom_topic, self._on_odom, 5
                )
            self._log(f"заслонка меток: проверка позы метки не запустится ({error}) — кадры идут без неё")
            return False
        self._taps_since = now
        return True

    def _close_taps(self) -> None:
        """Меток в кадре давно нет: подписки на /tf и одометрию не держим."""
        for tap in (self._tf_tap, self._odom_tap):
            if tap is not None:
                tap.close()
        self._tf_tap = self._odom_tap = None
        self._tag_poses.clear()
        self._yaws.clear()
        self.gate.forget_pose()

    def _pump(self, now: float) -> None:
        """Забрать из отводов всё, что накопилось: позы меток из /tf и курс из одометрии."""
        for tap, take in ((self._odom_tap, self._on_odom), (self._tf_tap, self._on_tf)):
            if tap is None:
                continue
            for _ in range(TAP_BATCH):
                message = tap.take()
                if message is None:
                    break
                take(message)

    def _on_tf(self, data: object) -> None:
        self._tf_taken += 1
        if isinstance(data, (bytes, bytearray)) and TAG_FRAME_PREFIX.encode() not in data:
            return
        now = self._clock()
        found = False
        for transform in self._decode_tf(data).transforms:
            child = str(transform.child_frame_id).lstrip("/")
            if not child.startswith(TAG_FRAME_PREFIX):
                continue
            turn = transform.transform.rotation
            rotation = q_normalized((turn.x, turn.y, turn.z, turn.w))
            if rotation is None:
                continue
            self._tag_poses[(child, stamp_parts(transform.header.stamp)[0])] = (rotation, now)
            found = True
        if not found:
            return
        self._tf_with_tags += 1
        if len(self._tag_poses) > 64:
            self._tag_poses = {
                key: value for key, value in self._tag_poses.items() if now - value[1] <= 4.0 * POSE_HOLD_S
            }

    def _on_tf_static(self, message: object) -> None:
        for transform in message.transforms:
            turn = transform.transform.rotation
            self._frames.add(
                str(transform.header.frame_id), str(transform.child_frame_id), (turn.x, turn.y, turn.z, turn.w)
            )

    def _on_odom(self, message: object) -> None:
        pose = message.pose.pose
        yaw = yaw_of(pose.orientation)
        now = self._clock()
        self.gate.on_pose(float(pose.position.x), float(pose.position.y), yaw, now)
        if self.poses is None:
            return
        header = getattr(message, "header", None)
        if header is not None:
            self._yaws.add(stamp_parts(header.stamp)[1], yaw)

    # ── Проверка позы и выход ──

    def _frame_of(self, detection: object) -> str:
        """Имя кадра метки в TF — то же, по которому её позу ищет rtabmap: ``семейство:номер``."""
        return f"{getattr(detection, 'family', '')}:{int(detection.id)}"

    def _complete(self, message: object, key: Hashable, stamp_s: float) -> bool:
        """Всё ли для проверки уже пришло: позы всех меток сообщения и курс робота на момент снимка."""
        if self._yaws.at(stamp_s) is None:
            return False
        return all((self._frame_of(detection), key) in self._tag_poses for detection in message.detections)

    def _drain(self, now: float) -> None:
        """Отпустить из очереди сообщения, которым хватает данных или вышел срок ожидания. Порядок сохраняется."""
        while self._waiting:
            message, arrived = self._waiting[0]
            key, stamp_s = stamp_parts(message.header.stamp)
            if now - arrived < POSE_HOLD_S and not self._complete(message, key, stamp_s):
                return
            self._waiting.popleft()
            self._send(message, now, self._judge(message, key, stamp_s, now))

    def _judge(self, message: object, key: Hashable, stamp_s: float, now: float) -> List[bool]:
        """По каждой метке сообщения: прошла ли она проверку позы. Позы или курса нет — прошла."""
        assert self.poses is not None
        yaw = self._yaws.at(stamp_s)
        camera = self._frames.in_base(str(message.header.frame_id))
        if camera is not None and not self._camera_known:
            self._camera_known = True
            self._log(f"заслонка меток: ориентация кадра {message.header.frame_id} в корпусе известна из /tf_static")
        passed: List[bool] = []
        for detection in message.detections:
            frame = self._frame_of(detection)
            pose = self._tag_poses.get((frame, key))
            if pose is None:
                passed.append(True)
                continue
            verdict = self.poses.judge(frame, stamp_s, pose[0], yaw, camera)
            passed.append(verdict.accepted)
            if verdict.reason == "turned":
                self._say_turned(frame, verdict.extra_rad, now)
            elif verdict.reason == "anchored" and verdict.extra_rad > POSE_TURN_LIMIT_RAD:
                # Редкое и важное: метку перевесили, одометрия прыгнула — или ложная поза продержалась секунду.
                self._log(
                    f"заслонка меток: кадр {frame} — метка держит новую ориентацию {POSE_CONFIRM_FRAMES} кадров "
                    f"подряд, верю ей (ушла от прежней на {math.degrees(verdict.extra_rad):.1f}° сверх поворота робота)"
                )
        return passed

    def _say_turned(self, frame: str, extra_rad: float, now: float) -> None:
        self._turned_unsaid += 1
        if now < self._next_turned_line:
            return
        more = f" (с прошлой строки таких кадров {self._turned_unsaid})" if self._turned_unsaid > 1 else ""
        self._turned_unsaid = 0
        self._next_turned_line = now + POSE_LINE_GAP_S
        self._log(
            f"заслонка меток: кадр {frame} в rtabmap не пущен — поза метки повернулась на "
            f"{math.degrees(extra_rad):.1f}° сверх поворота робота{more}"
        )

    def _send(self, message: object, now: float, verdicts: Optional[List[bool]]) -> None:
        detections: Sequence[object] = message.detections
        kept: List[object] = [
            detection
            for index, detection in enumerate(detections)
            if (verdicts is None or verdicts[index]) and self.gate.allow(int(detection.id), now)
        ]
        if not kept:
            return
        if len(kept) == len(detections):
            self._publisher.publish(message)
            return
        partial = self._array_type()
        partial.header = message.header
        partial.detections = kept
        self._publisher.publish(partial)

    # ── Режим узла rtabmap ──

    def _set_mode(self, mapping: Optional[bool], now: float) -> None:
        if not self.gate.set_mode(mapping):
            return
        if mapping is True:
            # Без проверки позы одометрию слушаем только во время съёмки: в localization заслонка её не читает.
            # С проверкой её даёт отвод — всё время, пока в кадре метка; без метки заслонке решать нечего.
            if self.poses is None:
                self._odom_subscription = self._node.create_subscription(
                    self._odometry_type, self._odom_topic, self._on_odom, 5
                )
            self._next_report = now + REPORT_S
            self.gate.take_counts()
            self._log(
                f"заслонка меток: узел снимает карту — метка идёт в rtabmap окнами по {WINDOW_S} с, "
                f"новое окно через {self.gate.linear_m:.2f} м или {self.gate.angular_rad:.2f} рад пути"
            )
            return
        if self._next_report is not None:
            self._report(now)
        if self._odom_subscription is not None:
            self._node.destroy_subscription(self._odom_subscription)
            self._odom_subscription = None
            self.gate.forget_pose()
        self._next_report = None
        self._log(
            "заслонка меток: узел в localization — метки идут в rtabmap все"
            if mapping is False
            else "заслонка меток: режим узла неизвестен — метки идут в rtabmap все"
        )

    def _report(self, now: float) -> None:
        seen, passed, windows = self.gate.take_counts()
        self._next_report = now + REPORT_S
        if seen:
            self._log(
                f"заслонка меток: за съёмку с прошлой строки пришло {seen} обнаружений, в rtabmap ушло {passed}, окон {windows}"
            )

    def _pose_report(self, now: float) -> None:
        assert self.poses is not None
        judged, turned, held = self.poses.take_counts()
        taken, with_tags = self._tf_taken, self._tf_with_tags
        self._tf_taken = self._tf_with_tags = 0
        self._next_pose_report = now + REPORT_S
        if turned or held:
            self._log(
                f"заслонка меток: за {REPORT_S:.0f} с проверено кадров меток {judged}, не пущено с перевёрнутой "
                f"позой {turned}, придержано первых после пропуска {held}; из /tf забрано сообщений {taken}, "
                f"с метками {with_tags}"
            )

    def _take_answer(self, future: object, now: float) -> None:
        try:
            values = list(future.result().values)
        except Exception as error:  # noqa: BLE001 — узел мог исчезнуть посреди вызова: режим неизвестен
            self._log(f"заслонка меток: узел не ответил на запрос параметров ({error})")
            self._set_mode(None, now)
            return
        if len(values) != 3:
            self._set_mode(None, now)
            return
        self.gate.set_steps(
            step_from_parameter(parameter_text(values[1]), DEFAULT_LINEAR_M),
            step_from_parameter(parameter_text(values[2]), DEFAULT_ANGULAR_RAD),
        )
        self._set_mode(mode_from_parameter(parameter_text(values[0])), now)

    def tick(self, now: Optional[float] = None) -> None:
        """Шаг обвязки: забрать ответ узла, спросить снова, отпустить заждавшиеся сообщения, написать строки."""
        now = self._clock() if now is None else now
        if self.poses is not None:
            if self._tf_tap is not None:
                self._pump(now)
                self._drain(now)
                if not self._waiting and now - self._last_tags_at > TAP_IDLE_S:
                    self._close_taps()
            if now >= self._next_pose_report:
                self._pose_report(now)
        if self._pending is not None:
            if self._pending.done():
                future, self._pending = self._pending, None
                self._take_answer(future, now)
            elif now - self._asked_at > MODE_ANSWER_S:
                self._client.remove_pending_request(self._pending)
                self._pending = None
                self._set_mode(None, now)
        if self._pending is None and now >= self._next_poll:
            self._next_poll = now + MODE_POLL_S
            if self._client.service_is_ready():
                request = self._request_type()
                request.names = [MODE_PARAMETER, LINEAR_PARAMETER, ANGULAR_PARAMETER]
                self._pending = self._client.call_async(request)
                self._asked_at = now
            else:
                self._set_mode(None, now)
        if self._next_report is not None and now >= self._next_report:
            self._report(now)
