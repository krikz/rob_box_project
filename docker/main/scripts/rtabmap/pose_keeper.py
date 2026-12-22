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

Счисление по колёсам (#5379) — то же решение на старте для робота, который ехал, пока узел не работал. Узел на
первом кадре ставит робота в позу из базы и о том, что было без него, не знает: стенд HIL 10.12.2026 — 24° ошибки
курса за 1.4 с поворота, маршрут доехал 1 из 24. Рядом с позой сторож пишет позу колёсной одометрии на время того же
кадра; колёсная одометрия живёт в контейнере ros2-control и перезапуск rtabmap переживает. На старте записанная поза
сдвигается на то, что колёса насчитали с тех пор, и отдаётся узлу — на время его следующего кадра, потому что к нему
узел её и применит (см. :data:`WHEEL_AHEAD_S`). Счислению сторож верит, только когда запись сделана в localization
для того же файла базы, издатель колёсной одометрии тот же и запись не старше :data:`WHEEL_MAX_AGE_S`; иначе решает
прежнее правило. Чего счисление не лечит: перезагрузку всей платы — там одометрия начинается с нуля.

Сцепление (#5379). Колёса могут крутиться, а робот — стоять: на подставках, упёршись в стену. Счисление сдвинуло бы
его позу на путь, которого не было. Поэтому, пока узел жив, сторож раз в обновление сверяет колёсную одометрию с
лидарной (``/odom`` узла ``icp_odometry``) — см. :class:`GripGuard` — и пишет итог в запись. Счислению верит только
запись с доказанным сцеплением: робот при живом узле проехал :data:`GRIP_PROVE_M` или повернулся на
:data:`GRIP_PROVE_DEG`, и обе одометрии насчитали одно и то же. Разошлись или сверить было нечем — решает прежнее
правило. Чего сверка не видит: колёса потеряли сцепление только на то время, пока узел не работал.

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
import threading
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

#: Счисление по колёсам (#5379). Узел rtabmap на старте ставит робота в позу из базы на первом же кадре, а что
#: робот проехал, пока узел не работал, не знает: стенд HIL 10.12.2026 - 24° ошибки курса за 1.4 с поворота,
#: маршрут доехал 1 из 24 (по одному лидару узел лечит не больше 15° и 0.2 м). Лидарная одометрия живёт в том же
#: контейнере и начинается заново; колёсная - в контейнере ros2-control и перезапуск rtabmap переживает. Сторож
#: пишет её позу рядом с позой робота и на старте сдвигает записанную позу на то, что колёса насчитали с тех пор.
DEFAULT_WHEEL_ODOM_TOPIC = "/diff_drive_controller/odom"
#: Как часто брать отсчёт колёс: на ходу и стоя. Одно сообщение на запрос через ворота - поток 50 Гц узел не будит.
#: Стоя - не реже, чем обновление узла отстаёт от своего кадра (робот, 14.12.2026: 0.25-0.47 с): иначе кадр
#: стоящего робота не попадал бы между отсчётами и запись шла бы без колёс.
WHEEL_SAMPLE_MOVING_S = 0.1
WHEEL_SAMPLE_STILL_S = 0.25
#: Сдвиг между соседними отсчётами, с которого робот «едет» и отсчёты берутся часто.
WHEEL_MOVING_M = 0.003
WHEEL_MOVING_DEG = 0.2
#: Сколько секунд отсчётов держать: обновление узла приходит позже своего кадра (в съёмке - на секунды, #5307).
WHEEL_KEEP_S = 8.0
#: Кадр узла не лежит между двумя отсчётами: раньше первого - годится он сам, позже последнего - он же, продолженный
#: своей скоростью; но не дальше этого.
WHEEL_NEAREST_S = 0.2
#: Узел применяет заданную позу не к тому кадру, по которому сторож её считал, а к следующему (rtabmap: поправка
#: ``map → odom`` = заданная поза ∘ одометрия⁻¹ на ближайшем обновлении). Едущему роботу поза нужна на время того
#: кадра: колёса продолжаются своей скоростью вперёд, но не дальше этого. Без этого поза отставала бы на целое
#: обновление: 0.3 м на прямой при 0.3 м/с, 28° на развороте при 0.5 рад/с - больше, чем узел лечит по лидару.
WHEEL_AHEAD_S = 1.5
#: Сколько от кадра до кадра узла, пока сторож не намерил сам: DetectionRate 1 Гц и до одного скана лидара (10 Гц)
#: сверху (робот, 14.12.2026: Rate=1.00s). Намеренное берётся, если оно в разумных пределах.
UPDATE_PERIOD_S = 1.05
UPDATE_PERIOD_MIN_S = 0.2
UPDATE_PERIOD_MAX_S = 3.0
#: Запись старше - счислению не верим: чем дольше ехали вслепую, тем больше накопили колёса. Перезапуск узла на
#: роботе - 16 с от старта контейнера до первого обновления (14.12.2026) плюс остановка; запас - вчетверо.
WHEEL_MAX_AGE_S = 120.0
#: Быстрее робот не ездит (пульт - до 1.0 м/с): сдвиг больше «скорость × время + запас» - одометрия не та.
WHEEL_MAX_SPEED_M_S = 1.2
WHEEL_SLACK_M = 0.5
#: Как часто узел заново спрашивает у графа, кто издаёт колёсную одометрию.
WHEEL_SOURCE_REFRESH_S = 1.0

#: Сцепление (#5379): едет ли робот туда, куда крутятся колёса. Лидарная одометрия узла ``icp_odometry`` - то, что
#: робот прошёл на самом деле; раз в обновление узла её поза сверяется с позой колёс на то же время.
DEFAULT_LIDAR_ODOM_TOPIC = "/odom"
#: За сколько секунд назад сравниваются отсчёты. Робот на рабочей скорости (0.15 м/с) за окно проходит путь
#: доказательства; молчание одометрии дольше окна - сравнение идёт заново.
GRIP_WINDOW_S = 10.0
#: Расхождение двух одометрий, которое ещё не расхождение: не строже порога, с которого сторож вмешивается в позу.
#: Стоящему роботу лидарная одометрия насчитывает 0.011-0.023 м за обновление (стенд HIL 10.12.2026), оценка позы
#: дрожит с размахом 0.035 м (робот, 09.12.2026): допуск втрое шире, ...
GRIP_SLACK_M = 0.10
GRIP_SLACK_DEG = 5.0
#: ...и доля пути и поворота сверх него: пробуксовка в 15 % на развороте в четверть оборота даёт счислению ошибку
#: 13.5° - столько узел ещё лечит сам по лидару (15°).
GRIP_SHARE = 0.15
#: Доказательство сцепления: колёса насчитали столько пути или поворота, и лидар - то же с точностью до доли
#: GRIP_SHARE, уже без постоянного допуска. Дрожанием лидарной одометрии столько не набрать.
GRIP_PROVE_M = 1.0
GRIP_PROVE_DEG = 45.0
#: Колёса на время отсчёта лидарной одометрии: он свежее последнего отсчёта колёс (стоя они берутся раз в
#: WHEEL_SAMPLE_STILL_S), ряд продолжается своей скоростью не дальше этого.
GRIP_REACH_S = 0.3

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
    #: Счисление по колёсам (#5379): поза колёсной одометрии на момент той же позы робота, отпечаток её издателя
    #: (сменился - одометрия началась заново) и время записи. Записи без этих полей читаются как раньше.
    wheel_x: Optional[float] = None
    wheel_y: Optional[float] = None
    wheel_yaw_deg: Optional[float] = None
    wheel_source: Optional[str] = None
    written_unix: Optional[float] = None
    #: Режим узла, в котором сделана запись. Счисление верит только записи из localization: там карта не меняется.
    mode: Optional[str] = None
    #: Сцепление колёс на момент записи (:class:`GripGuard`): ``True`` - колёсная и лидарная одометрии сошлись на
    #: настоящем пути, ``False`` - разошлись, ``None`` - сверить было нечем. Счисление верит только ``True``.
    wheel_grip: Optional[bool] = None

    @property
    def pose(self) -> Optional[Pose]:
        if self.pose_x is None or self.pose_y is None or self.pose_yaw_deg is None:
            return None
        return Pose(self.pose_x, self.pose_y, self.pose_yaw_deg)

    @property
    def wheel(self) -> Optional[Pose]:
        if self.wheel_x is None or self.wheel_y is None or self.wheel_yaw_deg is None:
            return None
        return Pose(self.wheel_x, self.wheel_y, self.wheel_yaw_deg)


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
    for name in ("pose_x", "pose_y", "pose_yaw_deg", "wheel_x", "wheel_y", "wheel_yaw_deg", "written_unix"):
        value = getattr(state, name)
        if value is None:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return None
    for name in ("boot", "db", "db_stamp", "wheel_source", "mode"):
        value = getattr(state, name)
        if value is not None and not isinstance(value, str):
            return None
    if state.wheel_grip is not None and not isinstance(state.wheel_grip, bool):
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


def same_file(stamp: Optional[str], other: Optional[str]) -> bool:
    """Два отпечатка - один файл (inode): базу могли дописать, но не подменили."""
    if not stamp or not other:
        return False
    return stamp.split(":", 1)[0] == other.split(":", 1)[0]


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


def between(first: Pose, second: Pose, share: float) -> Pose:
    """Поза на доле ``share`` пути от ``first`` к ``second``; курс - по короткой дуге."""
    turn = (second.yaw_deg - first.yaw_deg + 180.0) % 360.0 - 180.0
    return Pose(
        first.x + (second.x - first.x) * share,
        first.y + (second.y - first.y) * share,
        (first.yaw_deg + turn * share + 180.0) % 360.0 - 180.0,
    )


STILL = Pose(0.0, 0.0, 0.0)


def advance(pose: Pose, rate: Pose, seconds: float) -> Pose:
    """Поза через ``seconds`` при постоянной скорости ``rate`` в осях робота (м/с и °/с): дуга окружности."""
    spin = math.radians(rate.yaw_deg)
    turn = spin * seconds
    if abs(turn) < 1e-9:
        step = Pose(rate.x * seconds, rate.y * seconds, 0.0)
    else:
        step = Pose(
            (rate.x * math.sin(turn) - rate.y * (1.0 - math.cos(turn))) / spin,
            (rate.x * (1.0 - math.cos(turn)) + rate.y * math.sin(turn)) / spin,
            math.degrees(turn),
        )
    moved = compose(pose, step)
    return Pose(moved.x, moved.y, (moved.yaw_deg + 180.0) % 360.0 - 180.0)


class WheelTrack:
    """Отсчёты колёсной одометрии за последние секунды: где были колёса в момент кадра узла (#5379).

    Обновление rtabmap приходит позже кадра, по которому посчитана поза, - на доли секунды, в съёмке на секунды. Поза
    колёс берётся на время кадра, а не на время прихода обновления: за 0.3 с разворота на месте (0.5 рад/с) между
    ними набегает 9°. Отсчёт - время, поза и скорость в осях робота (м/с и °/с): ею ряд продолжается вперёд.
    """

    def __init__(self, keep_s: float = WHEEL_KEEP_S) -> None:
        self.keep_s = keep_s
        self.samples: Deque[Tuple[float, Pose, Pose]] = deque()

    def add(self, stamp: float, pose: Pose, rate: Pose = STILL) -> None:
        """Отсчёт колёс с его временем. Время пошло назад (другой издатель, часы сима с нуля) - ряд идёт заново."""
        if self.samples and stamp <= self.samples[-1][0]:
            if stamp == self.samples[-1][0]:
                return
            self.samples.clear()
        self.samples.append((stamp, pose, rate))
        while self.samples and stamp - self.samples[0][0] > self.keep_s:
            self.samples.popleft()

    def latest(self) -> Optional[Tuple[float, Pose]]:
        return self.samples[-1][:2] if self.samples else None

    def moving(self) -> bool:
        """Два последних отсчёта разошлись заметнее шума - робот едет."""
        if len(self.samples) < 2:
            return False
        moved, turned = self.samples[-1][1].distance_to(self.samples[-2][1])
        return moved > WHEEL_MOVING_M or turned > WHEEL_MOVING_DEG

    def at(self, stamp: Optional[float], reach_s: float = WHEEL_NEAREST_S) -> Optional[Pose]:
        """Поза колёс на время ``stamp``: между двумя отсчётами - по прямой; раньше первого - он сам; позже
        последнего - он же, продолженный своей скоростью. С краю - не дальше ``reach_s``. ``None`` - на это время
        колёс не знаем."""
        if stamp is None or not self.samples:
            return None
        previous: Optional[Tuple[float, Pose, Pose]] = None
        for sample in self.samples:
            moment, pose, _rate = sample
            if moment >= stamp:
                if previous is None:
                    return pose if moment - stamp <= min(reach_s, WHEEL_NEAREST_S) else None
                return between(previous[1], pose, (stamp - previous[0]) / (moment - previous[0]))
            previous = sample
        assert previous is not None
        ahead = stamp - previous[0]
        return advance(previous[1], previous[2], ahead) if ahead <= reach_s else None


def reckoned_pose(
    state: Optional[State],
    start_mode: str,
    database: str,
    stamp_of_db: Optional[str],
    wheel_now: Optional[Pose],
    source_now: Optional[str],
    now_unix: float,
) -> Tuple[Optional[Pose], str]:
    """Где робот должен стоять по записи и колёсам (#5379), и причина одной фразой.

    Записанная поза, сдвинутая на то, что колёсная одометрия насчитала с момента записи: ``запись ∘ (колёса тогда)⁻¹ ∘
    (колёса сейчас)``. От того, дописал ли узел базу при закрытии, не зависит: это поза робота сейчас, а не тогда.
    Верит только записи, сделанной в localization для того же файла базы: там карта не меняется, и поза в ней значит
    то же, что значила, - и только с доказанным сцеплением колёс (:class:`GripGuard`): иначе путь по колёсам может
    оказаться путём, которого робот не проходил. ``None`` - счислению верить нельзя, решает прежнее правило
    (:func:`decide`).
    """
    if state is None or state.pose is None:
        return None, "записи позы нет"
    anchor = state.wheel
    if anchor is None or state.wheel_source is None or state.written_unix is None:
        return None, "в записи нет колёсной одометрии"
    if start_mode != MODE_LOCALIZATION:
        return None, f"старт в режиме {start_mode}"
    if state.mode != MODE_LOCALIZATION:
        return None, f"запись сделана в режиме {state.mode}: карта с тех пор могла сдвинуться"
    if state.db != database:
        return None, f"запись сделана для другой базы: {state.db}"
    if not same_file(state.db_stamp, stamp_of_db):
        return None, f"файл базы {database} подменён или не читается"
    if wheel_now is None or source_now is None:
        return None, "колёсной одометрии на время кадра узла нет"
    if source_now != state.wheel_source:
        return None, "издатель колёсной одометрии сменился: она началась заново"
    age = now_unix - state.written_unix
    if not 0.0 <= age <= WHEEL_MAX_AGE_S:
        return None, f"запись сделана {age:.0f} с назад: счислению верю не дольше {WHEEL_MAX_AGE_S:.0f} с"
    if state.wheel_grip is not True:
        if state.wheel_grip is False:
            return None, "колёса расходились с лидарной одометрией: путь по ним - не путь робота"
        return None, (
            "сцепление колёс не проверено: при работающем узле колёсная и лидарная одометрии не сошлись ни на "
            f"{GRIP_PROVE_M:.1f} м пути, ни на {GRIP_PROVE_DEG:.0f}° поворота"
        )
    shift = compose(inverse(anchor), wheel_now)
    moved, turned = math.hypot(shift.x, shift.y), abs((shift.yaw_deg + 180.0) % 360.0 - 180.0)
    if moved > WHEEL_MAX_SPEED_M_S * age + WHEEL_SLACK_M:
        return None, f"колёса насчитали {moved:.2f} м за {age:.0f} с - столько робот проехать не мог"
    reckoned = compose(state.pose, shift)
    reckoned = Pose(reckoned.x, reckoned.y, (reckoned.yaw_deg + 180.0) % 360.0 - 180.0)
    return reckoned, f"запись {state.pose.text()} и сдвиг колёс {moved:.2f} м, {turned:.1f}° за {age:.0f} с"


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


def turn_of(pose: Pose) -> float:
    """Модуль поворота позы-сдвига, °: курс в пределах половины оборота."""
    return abs((pose.yaw_deg + 180.0) % 360.0 - 180.0)


#: Отсчёт сцепления: время; поза колёс; поза лидарной одометрии; путь и поворот колёс и лидара нарастающим итогом.
GripMark = Tuple[float, Pose, Pose, float, float, float, float]


class GripGuard:
    """Едет ли робот туда, куда крутятся колёса (#5379). Без ROS: проверяет pytest.

    Счисление по колёсам верно, пока колёса катят робота. На подставках или в упоре они крутятся, а робот стоит -
    сторож сдвинул бы позу на путь, которого не было. Свидетель - лидарная одометрия: она видит, что робот прошёл на
    самом деле. Раз в обновление узла сюда приходит её поза и поза колёс на то же время; каждая в своём кадре,
    поэтому сравниваются сдвиги между отсчётами окна :data:`GRIP_WINDOW_S`, а не сами позы. От карты, привязок и
    заданной узлу позы сравнение не зависит: обе одометрии о них не знают.

    * Разошлись - сдвиг по колёсам и сдвиг по лидару на каком-то отрезке окна отличаются больше допуска
      (:data:`GRIP_SLACK_M`, :data:`GRIP_SLACK_DEG` и доля :data:`GRIP_SHARE` пройденного): ``verdict`` - ``False``,
      сравнение идёт заново с этого отсчёта. В любую сторону: робота, которого несут, колёса тоже не описывают.
    * Сошлись - на каком-то отрезке колёса насчитали :data:`GRIP_PROVE_M` или :data:`GRIP_PROVE_DEG`, а лидар - то
      же с точностью до доли :data:`GRIP_SHARE`: ``verdict`` - ``True``.
    * Иначе ``verdict`` остаётся прежним; ``None`` - с запуска сторожа сверить было нечем.

    Издатель колёсной одометрии сменился (перезапуск ros2-control) - всё заново: это другая одометрия.
    """

    def __init__(self) -> None:
        self.verdict: Optional[bool] = None
        self.source: Optional[str] = None
        self.marks: Deque[GripMark] = deque()

    def inherit(self, verdict: Optional[bool], source: Optional[str]) -> None:
        """Итог из записи прошлого запуска сторожа - пока своего нет. Годится, только если издатель колёс тот же."""
        if self.verdict is None and (self.source is None or self.source == source):
            self.verdict = verdict
            self.source = source

    def on_sample(self, stamp: float, wheel: Optional[Pose], lidar: Pose, source: Optional[str]) -> Optional[str]:
        """Отсчёт лидарной одометрии и колёса на то же время. Возвращает строку для журнала, когда итог сменился."""
        if wheel is None or source is None:
            return None
        said: Optional[str] = None
        if self.source is not None and source != self.source:
            self.marks.clear()
            if self.verdict is not None:
                said = "издатель колёсной одометрии сменился: сцепление колёс проверяю заново"
            self.verdict = None
        self.source = source
        if self.marks and stamp <= self.marks[-1][0]:
            # Время лидарной одометрии пошло назад (её перезапустили, часы сима с нуля): прежний ряд с новым не сшить.
            self.marks.clear()
        totals = (0.0, 0.0, 0.0, 0.0)
        if self.marks:
            _, last_wheel, last_lidar, wheel_m, wheel_deg, lidar_m, lidar_deg = self.marks[-1]
            wheel_step = compose(inverse(last_wheel), wheel)
            lidar_step = compose(inverse(last_lidar), lidar)
            totals = (
                wheel_m + math.hypot(wheel_step.x, wheel_step.y),
                wheel_deg + turn_of(wheel_step),
                lidar_m + math.hypot(lidar_step.x, lidar_step.y),
                lidar_deg + turn_of(lidar_step),
            )
        self.marks.append((stamp, wheel, lidar, *totals))
        while self.marks[0][0] < stamp - GRIP_WINDOW_S:
            self.marks.popleft()
        return self._judge() or said

    def _judge(self) -> Optional[str]:
        """Сравнить новый отсчёт с каждым прежним в окне: сначала расхождение на любом отрезке, потом доказательство."""
        stamp, wheel, lidar, wheel_m, wheel_deg, lidar_m, lidar_deg = self.marks[-1]
        proof: Optional[str] = None
        for mark in list(self.marks)[:-1]:
            moment, old_wheel, old_lidar, old_wheel_m, old_wheel_deg, old_lidar_m, old_lidar_deg = mark
            wheel_shift = compose(inverse(old_wheel), wheel)
            lidar_shift = compose(inverse(old_lidar), lidar)
            off = compose(inverse(wheel_shift), lidar_shift)
            off_m, off_deg = math.hypot(off.x, off.y), turn_of(off)
            net_m, net_deg = math.hypot(wheel_shift.x, wheel_shift.y), turn_of(wheel_shift)
            slack_m = GRIP_SLACK_M + GRIP_SHARE * max(wheel_m - old_wheel_m, lidar_m - old_lidar_m)
            slack_deg = GRIP_SLACK_DEG + GRIP_SHARE * max(wheel_deg - old_wheel_deg, lidar_deg - old_lidar_deg)
            if off_m > slack_m or off_deg > slack_deg:
                changed = self.verdict is not False
                self.verdict = False
                # Дальше сравниваем с этого отсчёта: старое расхождение не повторяется и доказательству не мешает.
                newest = self.marks[-1]
                self.marks.clear()
                self.marks.append((newest[0], newest[1], newest[2], 0.0, 0.0, 0.0, 0.0))
                if not changed:
                    return None
                return (
                    f"колёса и лидарная одометрия разошлись: за {stamp - moment:.0f} с колёса насчитали "
                    f"{net_m:.2f} м и {net_deg:.1f}°, лидар - {math.hypot(lidar_shift.x, lidar_shift.y):.2f} м и "
                    f"{turn_of(lidar_shift):.1f}°. Счислению по колёсам не верю, пока они не сойдутся на "
                    f"{GRIP_PROVE_M:.1f} м пути или {GRIP_PROVE_DEG:.0f}° поворота"
                )
            by_path = net_m >= GRIP_PROVE_M and off_m <= GRIP_SHARE * net_m
            by_turn = net_deg >= GRIP_PROVE_DEG and off_deg <= GRIP_SHARE * net_deg
            if proof is None and (by_path or by_turn):
                proof = (
                    f"колёса и лидарная одометрия сошлись на {net_m:.2f} м и {net_deg:.1f}° за {stamp - moment:.0f} с "
                    f"(расхождение {off_m:.2f} м и {off_deg:.1f}°): счислению по колёсам верю"
                )
        if proof is None or self.verdict is True:
            return None
        self.verdict = True
        return proof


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


#: Что узел знает о колёсах на время кадра: поза колёсной одометрии и отпечаток её издателя; ``None`` - не знает.
WheelReading = Tuple[Optional[Pose], Optional[str]]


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
        wheel: Optional[Callable[[Optional[float], float], WheelReading]] = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self.state_path = state_path
        self.boot = boot
        self.start_mode = start_mode
        self.active_db_state = active_db_state
        self.default_db = default_db
        self.publish_pose = publish_pose
        self.stamp = stamp
        #: Колёса на время кадра (#5379): ``wheel(время, на сколько продолжать ряд вперёд)``. Нет источника - сторож
        #: работает как до счисления.
        self.wheel = wheel
        self.clock = clock
        self.recorder = Recorder()
        self.decided = False
        #: Идёт возврат позы: куда и откуда (поза узла в момент решения).
        self.restoring: Optional[Pose] = None
        self.restore_from: Optional[Pose] = None
        self.restore_updates = 0
        #: Запись, от которой идёт счисление, пока узел не принял позу: цель возврата едет вместе с роботом.
        self.reckoning: Optional[State] = None
        #: Время прошлого кадра узла и намеренный промежуток между кадрами: на столько вперёд отдаётся поза.
        self.last_frame: Optional[float] = None
        self.update_period_s = UPDATE_PERIOD_S
        #: База и её отпечаток в последней удачной записи.
        self.written: Optional[Tuple[Optional[str], Optional[str]]] = None
        self.write_failed = False
        #: Сцепление колёс (#5379) и итог, с которым сделана последняя запись: сменился - запись переписывается.
        self.grip = GripGuard()
        self.grip_written: Optional[bool] = None

    def database(self) -> Tuple[str, Optional[str]]:
        """Загруженная база и её отпечаток сейчас."""
        path = active_db(self.active_db_state, self.default_db)
        return path, self.stamp(path)

    def _wheel_at(self, stamp: Optional[float], reach_s: float = WHEEL_NEAREST_S) -> WheelReading:
        return self.wheel(stamp, reach_s) if self.wheel is not None else (None, None)

    def _reckon(
        self, state: Optional[State], stamp: Optional[float], reach_s: float = WHEEL_NEAREST_S
    ) -> Tuple[Optional[Pose], str]:
        """Поза робота по записи ``state`` и колёсам на время ``stamp`` (:func:`reckoned_pose`)."""
        database, stamp_of_db = self.database()
        wheel_now, source = self._wheel_at(stamp, reach_s)
        return reckoned_pose(state, self.start_mode, database, stamp_of_db, wheel_now, source, self.clock())

    def on_lidar_odometry(self, stamp: float, pose: Pose) -> None:
        """Отсчёт лидарной одометрии, раз в обновление узла: сверка с колёсами на то же время (:class:`GripGuard`)."""
        wheel_pose, source = self._wheel_at(stamp, GRIP_REACH_S)
        said = self.grip.on_sample(stamp, wheel_pose, pose, source)
        if said is not None:
            say(said)

    def _inherit_grip(self, state: Optional[State], stamp: Optional[float]) -> None:
        """Сцепление из записи прошлого запуска сторожа: короткий перезапуск узла его не отменяет.

        Только если издатель колёс тот же и запись свежая (:data:`WHEEL_MAX_AGE_S`): за долгую стоянку узла робота
        могли поднять на подставки, и доказывать надо заново.
        """
        if state is None or state.wheel_source is None or state.written_unix is None:
            return
        _wheel_pose, source = self._wheel_at(stamp)
        if source == state.wheel_source and 0.0 <= self.clock() - state.written_unix <= WHEEL_MAX_AGE_S:
            self.grip.inherit(state.wheel_grip, source)

    def _note_frame(self, stamp: Optional[float]) -> None:
        if stamp is None:
            return
        if self.last_frame is not None and UPDATE_PERIOD_MIN_S <= stamp - self.last_frame <= UPDATE_PERIOD_MAX_S:
            self.update_period_s = stamp - self.last_frame
        self.last_frame = stamp

    def on_update(self, pose: Pose, ref_id: int, stamp: Optional[float] = None) -> None:
        """Одно обновление rtabmap с позой ``map → base``; ``stamp`` - время кадра, по которому она посчитана."""
        self._note_frame(stamp)
        self._handle(pose, ref_id, stamp)

    def _handle(self, pose: Pose, ref_id: int, stamp: Optional[float]) -> None:
        if not self.decided:
            self._decide(pose, ref_id, stamp)
            return
        if self.reckoning is not None:
            self._confirm_reckoned(pose, ref_id, stamp)
            return
        if self.restoring is not None:
            self._confirm_restore(pose, ref_id, stamp)
            return
        to_record = self.recorder.feed(pose)
        if to_record is None and self.recorder.recorded is not None:
            # Робот стоит, а база изменилась (идёт съёмка, сменили карту) или прошлая запись не удалась:
            # та же поза пишется с нынешним отпечатком, иначе после обрыва ей не поверили бы. То же, когда
            # сменился итог сцепления (#5379): стоящий на подставках робот с крутящимися колёсами позу не меняет,
            # а запись с прежними колёсами и прежним «верю» после перезапуска узла сдвинула бы его.
            if self.database() != self.written or self.grip.verdict != self.grip_written:
                to_record = self.recorder.recorded
        if to_record is not None:
            self._record(to_record, ref_id, stamp)

    def _decide(self, pose: Pose, ref_id: int, stamp: Optional[float] = None) -> None:
        self.decided = True
        state = load_state(self.state_path)
        self._inherit_grip(state, stamp)
        if state is not None and state.boot == self.boot and state.pose is not None:
            say(f"сторож перезапущен в том же запуске контейнера: записано {state.pose.text()}, продолжаю")
            self.recorder.start_from(state.pose)
            self.written = (state.db, state.db_stamp)
            self._handle(pose, ref_id, stamp)
            return
        # Сначала счисление по колёсам (#5379): оно говорит, где робот сейчас, и годится и после штатной
        # остановки, когда поза в базе свежее записанной, но робот с тех пор ехал.
        reckoned, how = self._reckon(state, stamp)
        if reckoned is not None:
            self._decide_reckoned(state, pose, reckoned, how, ref_id, stamp)
            return
        database, stamp_of_db = self.database()
        restore, reason = decide(state, self.start_mode, database, stamp_of_db, pose)
        if state is not None and state.wheel is not None:
            reason = f"{reason}; счисления по колёсам нет: {how}"
        if not restore or state is None or state.pose is None:
            say(f"поза узла {pose.text()} остаётся: {reason}")
            self._settle(pose, ref_id, stamp)
            return
        say(f"узел поднялся в {pose.text()}, записано {state.pose.text()}: {reason}. Отдаю записанную")
        self.restoring = state.pose
        self.restore_from = pose
        self.restore_updates = 0
        self.publish_pose(state.pose)

    def _decide_reckoned(
        self, state: Optional[State], pose: Pose, reckoned: Pose, how: str, ref_id: int, stamp: Optional[float]
    ) -> None:
        moved, turned = pose.distance_to(reckoned)
        if close_enough(pose, reckoned):
            say(f"поза узла {pose.text()} сходится со счислением по колёсам ({moved:.2f} м, {turned:.1f}°): {how}")
            self._settle(pose, ref_id, stamp)
            return
        say(
            f"узел поднялся в {pose.text()}, по колёсам робот в {reckoned.text()}: {how}; "
            f"расхождение {moved:.2f} м и {turned:.1f}°. Отдаю поправленную"
        )
        self.reckoning = state
        self.restoring = reckoned
        self.restore_from = pose
        self.restore_updates = 0
        self._hand_over(reckoned, stamp)

    def _hand_over(self, now_pose: Pose, stamp: Optional[float]) -> None:
        """Отдать узлу позу счисления на время его следующего кадра: к нему узел её и применит.

        Колёса на то время - последний отсчёт, продолженный своей скоростью. Не выходит (отсчёт стар, времени кадра
        нет) - отдаётся поза на время этого кадра: стоящему роботу она та же.
        """
        ahead: Optional[Pose] = None
        if stamp is not None:
            ahead, _ = self._reckon(self.reckoning, stamp + self.update_period_s, WHEEL_AHEAD_S)
        self.publish_pose(ahead if ahead is not None else now_pose)

    def _confirm_reckoned(self, pose: Pose, ref_id: int, stamp: Optional[float] = None) -> None:
        """Принял ли узел позу счисления. Поза узла и колёса берутся на одно и то же время кадра: остаток точен."""
        target, how = self._reckon(self.reckoning, stamp)
        if target is None:
            say(f"счисление по колёсам пропало ({how}): узел сообщает {pose.text()}, позу больше не отдаю")
            self._settle(pose, ref_id, stamp)
            return
        self.restoring = target
        self.restore_updates += 1
        moved, turned = pose.distance_to(target)
        if close_enough(pose, target):
            say(
                f"поза восстановлена: узел сообщает {pose.text()}, до поправленной по колёсам "
                f"{moved:.2f} м и {turned:.1f}° (обновлений: {self.restore_updates})"
            )
            self._settle(pose, ref_id, stamp)
            return
        if self.restore_updates >= RESTORE_CONFIRM_UPDATES:
            say(
                f"ОШИБКА: узел не встал в позу по колёсам за {self.restore_updates} обновлений: сообщает "
                f"{pose.text()}, по колёсам {target.text()}, расхождение {moved:.2f} м и {turned:.1f}°. "
                "Дальше пишу то, что сообщает узел"
            )
            self._settle(pose, ref_id, stamp)
            return
        # Узел применил позу к своему кадру, а робот к тому времени уехал не туда, куда вели колёса (разгон,
        # торможение), либо позу ещё не применил. Остаток известен - отдаём позу на следующий кадр.
        say(f"узел сообщает {pose.text()}, по колёсам {target.text()}: ещё {moved:.2f} м и {turned:.1f}°, отдаю снова")
        self._hand_over(target, stamp)

    def _confirm_restore(self, pose: Pose, ref_id: int, stamp: Optional[float] = None) -> None:
        target, start = self.restoring, self.restore_from
        assert target is not None and start is not None
        self.restore_updates += 1
        moved, turned = pose.distance_to(target)
        if close_enough(pose, target):
            say(f"поза восстановлена: узел сообщает {pose.text()}, до записанной {moved:.2f} м и {turned:.1f}°")
            self._settle(pose, ref_id, stamp)
            return
        if not close_enough(pose, start):
            # Узел ушёл со стартовой позы, но не в записанную: робот уже едет или узел нашёл себя сам.
            # Повторять запись нельзя — она отбросила бы его назад.
            say(
                f"узел сообщает {pose.text()} — не стартовая {start.text()} и не записанная {target.text()}: "
                "позу больше не отдаю"
            )
            self._settle(pose, ref_id, stamp)
            return
        if self.restore_updates >= RESTORE_CONFIRM_UPDATES:
            say(
                f"ОШИБКА: узел позу не принял за {self.restore_updates} обновлений: сообщает {pose.text()}, "
                f"до записанной {target.text()} {moved:.2f} м и {turned:.1f}°. Дальше пишу то, что сообщает узел"
            )
            self._settle(pose, ref_id, stamp)
            return
        if self.restore_updates % RESTORE_REPEAT_UPDATES == 0:
            self.publish_pose(target)

    def _settle(self, pose: Pose, ref_id: int, stamp: Optional[float] = None) -> None:
        """Решение на старте принято: с этого обновления идёт обычная запись."""
        self.restoring = None
        self.restore_from = None
        self.reckoning = None
        self._record(pose, ref_id, stamp)
        self.recorder.start_from(pose)

    def _record(self, pose: Pose, ref_id: int, stamp: Optional[float] = None) -> None:
        database, stamp_of_db = self.database()
        wheel_pose, wheel_source = self._wheel_at(stamp)
        anchored = wheel_pose is not None and wheel_source is not None
        state = State(
            boot=self.boot,
            pose_x=pose.x,
            pose_y=pose.y,
            pose_yaw_deg=pose.yaw_deg,
            db=database,
            db_stamp=stamp_of_db,
            ref_id=int(ref_id),
            written_at=utc_now(),
            wheel_x=wheel_pose.x if anchored else None,
            wheel_y=wheel_pose.y if anchored else None,
            wheel_yaw_deg=wheel_pose.yaw_deg if anchored else None,
            wheel_source=wheel_source if anchored else None,
            written_unix=round(self.clock(), 3),
            mode=self.start_mode,
            wheel_grip=self.grip.verdict if anchored else None,
        )
        if save_state(self.state_path, state):
            self.written = (database, stamp_of_db)
            self.grip_written = self.grip.verdict
            if self.write_failed:
                self.write_failed = False
                say(f"запись в {self.state_path} снова идёт")
        elif not self.write_failed:
            self.write_failed = True
            say(f"ОШИБКА: не могу записать {self.state_path} — после обрыва питания поза не восстановится")


def gated_callback_group(callback_group_base: type) -> object:
    """Группа обратных вызовов rclpy, которая пускает одно сообщение на ``open()``.

    То же, что ``rob_box_core.message_gate`` (#5301): исполнитель кладёт подписку в ожидание, только пока ворота
    открыты, - поток 50 Гц узел не будит, сообщения копятся в очереди глубиной 1. Копия здесь, потому что скрипт
    едет в образ rtabmap один, без пакетов робота.
    """

    class GatedCallbackGroup(callback_group_base):  # type: ignore[misc, valid-type]
        def __init__(self) -> None:
            super().__init__()
            self._gate_open = False
            self._gate_lock = threading.Lock()

        def open(self) -> None:
            with self._gate_lock:
                self._gate_open = True

        def can_execute(self, entity: object) -> bool:
            return self._gate_open

        def beginning_execution(self, entity: object) -> bool:
            with self._gate_lock:
                if not self._gate_open:
                    return False
                self._gate_open = False
                return True

        def ending_execution(self, entity: object) -> None:
            return None

    return GatedCallbackGroup()


def odometry_pose(message: object) -> Tuple[float, Pose, Pose]:
    """Время, поза и скорость из ``nav_msgs/Odometry``: секунды штампа; метры и градусы; м/с и °/с в осях робота."""
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9  # type: ignore[attr-defined]
    pose = message.pose.pose  # type: ignore[attr-defined]
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    twist = message.twist.twist  # type: ignore[attr-defined]
    rate = Pose(float(twist.linear.x), float(twist.linear.y), math.degrees(float(twist.angular.z)))
    if not all(math.isfinite(value) for value in (rate.x, rate.y, rate.yaw_deg)):
        rate = STILL
    return stamp, Pose(float(pose.position.x), float(pose.position.y), math.degrees(yaw)), rate


class WheelFeed:
    """Обвязка счисления в узле (#5379): отсчёты колёсной одометрии через ворота и отпечаток её издателя.

    ``gate`` - группа с ``open()`` (:func:`gated_callback_group`); ``publishers`` - кто сейчас издаёт тему: список
    отпечатков (GID), по одному на издателя. Перезапуск издателя меняет отпечаток - одометрия началась заново.
    """

    def __init__(
        self,
        gate: object,
        publishers: Callable[[], Sequence[str]],
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._gate = gate
        self._publishers = publishers
        self._clock = clock
        self.track = WheelTrack()
        self._opened_at = -math.inf
        self._source: Optional[str] = None
        self._source_at = -math.inf

    def on_odometry(self, message: object) -> None:
        self.track.add(*odometry_pose(message))

    def period_s(self) -> float:
        return WHEEL_SAMPLE_MOVING_S if self.track.moving() else WHEEL_SAMPLE_STILL_S

    def tick(self) -> None:
        """Пора ли брать следующий отсчёт: на ходу - каждые 0.1 с, стоя - четыре раза в секунду."""
        now = self._clock()
        if now - self._opened_at >= self.period_s():
            self._opened_at = now
            self._gate.open()  # type: ignore[attr-defined]

    def source(self) -> Optional[str]:
        now = self._clock()
        if now - self._source_at >= WHEEL_SOURCE_REFRESH_S:
            self._source_at = now
            found = sorted(self._publishers())
            self._source = ",".join(found) if found else None
        return self._source

    def reading(self, stamp: Optional[float], reach_s: float = WHEEL_NEAREST_S) -> WheelReading:
        return self.track.at(stamp, reach_s), self.source()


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

    # Счисление по колёсам (#5379): одно сообщение колёсной одометрии на запрос. Темы нет в ключах или в образе
    # нет типа - сторож работает как до счисления.
    wheels: Optional[WheelFeed] = None
    if arguments.wheel_odom_topic:
        try:
            from nav_msgs.msg import Odometry
            from rclpy.callback_groups import CallbackGroup

            wheel_gate = gated_callback_group(CallbackGroup)

            def wheel_publishers() -> List[str]:
                infos = node.get_publishers_info_by_topic(arguments.wheel_odom_topic)
                return [bytes(bytearray(int(part) for part in info.endpoint_gid)).hex() for info in infos]

            wheels = WheelFeed(wheel_gate, wheel_publishers)
            node.create_subscription(
                Odometry, arguments.wheel_odom_topic, wheels.on_odometry, 1, callback_group=wheel_gate
            )
            say(f"счисление по колёсам: {arguments.wheel_odom_topic}")
        except ImportError as error:
            say(f"счисления по колёсам нет: {error}")

    # Сцепление колёс (#5379): одно сообщение лидарной одометрии на обновление узла, тем же способом, что колёса.
    # Темы нет в ключах - сверять не с чем, и счислению сторож не поверит ни разу.
    lidar_gate = None
    if wheels is not None and arguments.lidar_odom_topic:

        def on_lidar_odometry(message: object) -> None:
            stamp, pose, _rate = odometry_pose(message)
            keeper.on_lidar_odometry(stamp, pose)

        lidar_gate = gated_callback_group(CallbackGroup)
        node.create_subscription(Odometry, arguments.lidar_odom_topic, on_lidar_odometry, 1, callback_group=lidar_gate)
        say(f"сцепление колёс сверяю с лидарной одометрией: {arguments.lidar_odom_topic}")
    elif wheels is not None:
        say("темы лидарной одометрии нет: сцепление колёс не проверить, счислению по колёсам не поверю")

    keeper = Keeper(
        arguments.state,
        arguments.boot,
        arguments.start_mode,
        arguments.active_db_state,
        arguments.default_db,
        publish_pose,
        wheel=wheels.reading if wheels is not None else None,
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
        if lidar_gate is not None:
            lidar_gate.open()  # type: ignore[attr-defined]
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
        # Время кадра, по которому узел посчитал позу: на него берётся и поза колёс.
        frame_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        keeper.on_update(pose, message.ref_id, frame_stamp)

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
            tag_ids=tag_gate.parse_tag_ids(arguments.tags_ids) if arguments.tags_ids else None,
        )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    # Тишину меряем монотонными часами процесса: таймер ROS в симе срабатывает сразу, когда часы узла
    # прыгают с нуля на время /clock (стенд HIL 10.12.2026).
    silent_until: Optional[float] = time.monotonic() + SILENCE_WARNING_S
    try:
        spin_step_s = SPIN_STEP_S if tags is None else TAGS_SPIN_STEP_S
        while not stopping:
            # На ходу отсчёты колёс нужны каждые 0.1 с: шаг ожидания не длиннее их периода.
            step_s = spin_step_s if wheels is None else min(spin_step_s, wheels.period_s())
            executor.spin_once(timeout_sec=step_s)
            if wheels is not None:
                wheels.tick()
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
        command.add_argument(
            "--wheel-odom-topic",
            default=DEFAULT_WHEEL_ODOM_TOPIC,
            help="колёсная одометрия для счисления позы после перезапуска узла (#5379); пусто — без счисления",
        )
        command.add_argument(
            "--lidar-odom-topic",
            default=DEFAULT_LIDAR_ODOM_TOPIC,
            help="лидарная одометрия узла: с ней сверяется сцепление колёс (#5379); пусто — счислению не верить",
        )
        command.add_argument("--tags-in", default="", help="тема детектора меток; пусто — заслонки меток нет")
        command.add_argument("--tags-out", default="", help="тема, на которую подписан узел rtabmap")
        command.add_argument("--tags-odom", default="/odom", help="одометрия, по которой узел меряет сдвиг")
        command.add_argument("--tags-node", default="/rtabmap/rtabmap", help="узел rtabmap: его режим и пороги")
        command.add_argument(
            "--tags-ids",
            default="",
            help="номера меток-ориентиров графа: «0-99», «0-99,150», «all»; пусто — tag_gate.LANDMARK_TAG_IDS (0-99)",
        )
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
