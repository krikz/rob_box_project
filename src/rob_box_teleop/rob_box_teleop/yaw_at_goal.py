"""Финальный подъезд к цели, когда xy уже внутри допуска, а yaw нет (#4694).

DWB ``RotateToGoal`` обязан крутить на месте внутри ``xy_goal_tolerance``. На Depot он этого
не делает, и «разворот на месте» по истине идёт по окружности: Gate 2 21.11, проход 1, M3 —
``base_footprint`` описывает круг радиуса ``ROTATION_SWEEP_M`` (0.088 м). Один импульс курса
на границе 0.25 м сам выносит позу из окна, ``goal_from_plan`` при замороженном плане
(``PLAN_STALE_S``) возвращает ``None``, и разворот отпускает пол. Дальше DWB защёлкнут
(``rotating_`` снимается только ``setPlan``) и везти не может, а progress checker (только
трансляция) рвёт FollowPath.

Поэтому нода — не «только разворот», а детерминированный финальный подъезд: держит цель,
пока сама не доедет, даже если план замер; сначала доворачивает нос на точку и едет к ней;
у точки доворачивает на курс цели; если доворот вынес позу из окна — возвращает её прямым
ходом; отдаёт пол mux спуском команды до нуля и молчит (#5482). Допуск goal checker'а
(0.25 м / 0.22 рад) и допуск приёмки (0.32 м / 0.35 рад) не ослабляем.

Снос на довороте — не константа (#5297). Шасси вращается вокруг своего центра, а не вокруг
``base_footprint``: в HIL это задняя ось, 0.144 м позади (docs/research/2026-11-05-nav2-hil-tuning.md
§10), и доворот на угол Δ сдвигает позу на хорду 2·0.144·sin(Δ/2) — до 0.29 м. Запас
``APPROACH_TARGET_M`` + ``ROTATION_SWEEP_M`` держит окно только на малых доворотах. Depot 09.12:
доворот на 138° вынес позу с 0.084 на 0.354 м, нода довела курс и замолчала, DWB защёлкнут —
24 с стояния до «Failed to make progress» и recovery (M1, M4, R5: 21 случай из 24 за ночь).
Центр вращения живого робота не мерен, поэтому возврат его не знает: после доворота корпус
стоит по курсу цели, и прямой ход вдоль носа снимает продольную часть сноса при любом центре.

Решение — чистая функция. Нода подаёт сюда позу и удержанную цель и публикует решённый
``Twist`` (и ``linear.x``, и ``angular.z``) в ``/cmd_vel_yaw`` (twist_mux priority 15, выше
Nav2) только пока подъезд идёт. ``None`` и ``done`` нода не льёт нулями: timeout 0.2 с
должен истечь.

Команда курса меняется не быстрее углового ускорения DWB (#5297, п. 2). Решение считается
заново каждый такт, и между этапами знак ``angular.z`` меняется сразу: доворот на точку
−0.6 рад/с, такт спустя доворот к курсу цели +0.6. Depot 09.12: на таком развороте
``icp_odometry`` потерял кадр, оценка курса ушла на 10.6° и не вернулась до конца прохода.
``TurnRamp`` держит изменение команды в ``FollowPath.acc_lim_theta`` (тот же файл, что и
скорости) и на входе в подъезд стартует с той угловой скорости, с которой шасси уже едет:
пол у mux нода забирает у контроллера на ходу.

Вреден был не сам рывок, а расхождение одометрии с корпусом (стенд HIL 11.12.2026). До колёс
разворот мгновенным не доходил: ``diff_drive_controller`` ограничивает угловое ускорение
3.0 рад/с². Но колёсная одометрия ``open_loop`` интегрирует команду до ограничителя: в такт
разворота она уже сообщает +0.6 рад/с, а корпус ещё 0.4 с идёт от −0.6 — за разворот уходит от
корпуса на 8–12°, и ``icp_odometry`` берёт её начальным приближением. Поэтому предел подъезда
обязан быть не выше ограничителя шасси (тест ``test_turn_accel_stays_within_chassis_limiter``).

Команда хода — тоже через ограничитель, и пол отдаётся спуском (#5482). Со сглаживателем Nav2 в
цепочке (#5455) ступеньки подъезда остались единственными скачками команды на колёсах: стенд HIL
11.12.2026 — 32 и 37 скачков хода ≥ 0.05 м/с за проход Depot, все от подъезда (взял пол — сразу
0.10 м/с, отдал — один ноль). ``DriveRamp`` ведёт ход пределами сглаживателя: разгон
``velocity_smoother.max_accel``, торможение ``max_decel`` — те же, с которыми идёт Nav2, и не выше
ограничителя шасси. На такте захвата и ход, и курс стартуют с того, чем шасси едет сейчас.

Второй остаток — торможение сглаживателя. Пока пол у подъезда, DWB продолжает считать команды,
и сглаживатель ведёт их у себя. Подъезд закончен, контроллер шлёт ноль, сглаживатель гасит своё
состояние до 0.6 с — а mux уже через 0.2 с отдаёт ему пол: на колёса проходил хвост до 0.24 рад/с,
около 2° в сторону курса цели. Поэтому после спуска нода держит ноль, пока поток Nav2 в ``/cmd_vel``
затухает (``stream_decaying``).

Третий — пол, который возвращается к уже едущему Nav2: следующая цель пришла сразу за прежней,
дерево начало recovery, контроллер защёлкнут и крутит своё. mux отдаёт пол через 0.2 с после
нашего последнего сообщения, и на колёса шла ступенька от нашего нуля до того, что сглаживатель
успел набрать (чистый сим 12.12.2026, цели подряд: до 0.45 рад/с). Поэтому, когда Nav2 командует
движение, нода ведёт свою команду к его потоку теми же пределами и замолкает, когда команды сошлись
и поток перестал меняться: mux получает от Nav2 то же, что только что слал подъезд. Всё это —
``FloorHandover``, не дольше ``HANDOVER_CAP_S``. Оборванную поездку (отмена, срыв FollowPath) нода
не дотягивает вовсе: один ноль, пол сразу у recovery и «стоп».
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Optional

from rob_box_teleop.proximity import Thresholds

# Как SimpleGoalChecker (Humble и Nav2 1.5.4): stateful, цель принята только если |dyaw| ≤ допуск.
CHECKER_PLUGIN = "nav2_controller::SimpleGoalChecker"
# DWB: скорости боевого FollowPath. Не выдумываем — читаем из того же файла.
PLANNER_PLUGIN = "dwb_core::DWBLocalPlanner"

#: Поза: x, y, yaw (рад, любой обёртки).
Pose = tuple

# Gate 2 Depot 21.11, проход 1, M3 (develop 1898f12bd): «разворот на месте» по истине
# идёт по окружности этого радиуса вокруг точки, не совпадающей с целью. При yaw +0.2°
# дистанция до цели была 0.396 м при vx=0. Запас ниже считается от этого замера.
ROTATION_SWEEP_M = 0.088
# Куда подъезжаем, прежде чем крутить курс. 0.10 + 0.088 = 0.188 ≤ 0.25 − 0.062:
# даже если доворот к курсу цели снова снесёт корпус по окружности, поза останется
# внутри xy_goal_tolerance. Инвариант проверяет тест по боевому yaml.
APPROACH_TARGET_M = 0.10
# Нос дальше этого от направления на точку — сначала доворот, потом ход. 0.15 рад ≈ 8.6°.
BEARING_ALIGN_RAD = 0.15
# Потолок нашей трансляции. Реальный предел — min(это, FollowPath.max_speed_xy):
# быстрее контроллера не едем, даже если yaml поднимут.
APPROACH_MAX_VX_M_S = 0.10
# Потолок нашего курса на подъезде (не на чистом довороте: там предел — max_vel_theta).
APPROACH_MAX_W_RAD_S = 0.30
# Доворачиваем курс чуть глубже допуска checker'а, чтобы done не сел ровно на границу.
FINISH_YAW_MARGIN_RAD = 0.05
# Возврат в окно после доворота: едем, пока поза не окажется глубже границы xy-допуска на этот
# запас. Checker принимает цель на самой границе и гасит FollowPath раньше; запас нужен, чтобы
# подъезд не остановился ровно на ней сам.
RETURN_XY_MARGIN_M = 0.05
# Продольный остаток меньше этого прямым ходом не убрать — стоп, чтобы не дёргаться на шуме позы.
RETURN_ALONG_EPS_M = 0.02
# Поза ушла дальше этого от удержанной цели — это уже не финал, пол обратно Nav2.
ESCAPE_RADIUS_M = 0.60
# Дольше этого одну цель не держим: замороженный хвост не должен крутить вечно.
ENGAGE_TIME_CAP_S = 25.0
# После потолка столько тишины, прежде чем снова взять тот же хвост.
REENGAGE_COOLDOWN_S = 5.0
# Упор на подъезде (#5536): команда подъезда идёт, а шасси её не исполняет — стоп защиты корпуса (она держит
# его, пока команда толкает в препятствие ближе stop_m), замок руля, аварийный стоп. Стенд HIL 12.12.2026:
# точка цели в зоне стопа у стены, 24 с команды 0.10 м/с при стоящих колёсах, по истине корпус сместился на
# 0.005 м; дальше потолок, 5 с тишины и новый захват — до срока цели.
# Срок упора: защита держит стоп не меньше stop_hold_s и отпускает через release_s после ухода угрозы
# (вместе 2 с) — стоп от прошедшего мимо человека упором не считается; ещё секунда — разгон подъезда и запас.
_GUARD = Thresholds()
STALL_AFTER_S = _GUARD.stop_hold_s + _GUARD.release_s + 1.0
# Шасси «стоит»: колёсная одометрия не выше порогов «в движении» защиты корпуса — её признак, не свой.
STALL_REST_V_M_S = _GUARD.moving_v
STALL_REST_W_RAD_S = _GUARD.moving_w
# Команда «идёт»: вдвое выше тех же порогов. Команду у самого порога шасси исполнять не обязано
# (мёртвая зона, последние градусы доворота), и о ней упор ничего не говорит.
STALL_CMD_V_M_S = 2.0 * STALL_REST_V_M_S
STALL_CMD_W_RAD_S = 2.0 * STALL_REST_W_RAD_S
# Чем кончается этап после упора на ходу: курс цели взят там, где корпус встал. По этой причине нода закрывает
# хвост для подъезда до конца поездки — больше ему делать нечего.
COURSE_TAKEN_IN_PLACE = "курс цели взят с места"
# Сколько тактов подряд решение «ехать» должно держаться, прежде чем нода возьмёт пол (#5455).
# Что FollowPath закончен, нода узнаёт из темы статуса: контроллер цель уже принял и шлёт ноль, а нода
# ещё такт видит «идёт» и позу в окне. Стенд HIL 11.12.2026, маршрут 12 кабинетов, сглаживатель Nav2 в
# цепочке: у 8 целей из 12 подъезд брал пол на один такт — 0.10 м/с — и следующим снимал его нулём.
# Сглаживатель в это время тормозил робота плавно, а так тот вставал на 0.2 с и ехал дальше остатком
# его торможения. Без сглаживателя на том же маршруте таких захватов не было (0 из 12), но гонка та же:
# дело в том, на какой миллисекунде такта приходит статус. Третий такт подряд — через 0.2 с после
# первого: статус, опоздавший на такт, успевает, а настоящий подъезд (контроллер защёлкнут и цель не
# принял) начинается на те же 0.2 с позже.
ENGAGE_AFTER_TICKS = 3
# Отдача пола (#5482, FloorHandover): спуск команды, ноль, пока сглаживатель Nav2 дотормаживает своё, или
# сведение команды с потоком Nav2, если тот уже едет. Дольше этого пол не держим: спуск с 0.6 рад/с — 0.6 с,
# свой потолок (0.8 рад/с при 1.0 рад/с²) сглаживатель гасит или набирает за 0.8 с.
HANDOVER_CAP_S = 2.0
# Столько первых тактов отдачи пола нода не идёт за потоком Nav2, даже если FollowPath ещё жив: контроллер
# принимает цель тактом-двумя позже ноды (#5455), и до его нуля в потоке — прежняя команда DWB, от которой
# подъезд и спасал. Тот же счёт, что у ENGAGE_AFTER_TICKS.
HANDOVER_FOLLOW_AFTER_TICKS = 3
# Столько тактов после своего нуля нода ещё считает пол своим и смотрит на поток Nav2: вход подъезда у twist_mux
# живёт 0.2 с после последнего сообщения (timeout в twist_mux.yaml), и всё, что Nav2 начнёт за это время, mux
# отдаст колёсам разом, ступенькой (чистый сим 12.12.2026, цели подряд: 0 → 0.30…0.40 рад/с). Пока пол наш, нода
# успевает повести команду за новым потоком. Число держит тест по twist_mux.yaml и такту 10 Гц.
HANDOVER_MUX_TICKS = 2
# Поток «не меняется»: между соседними замерами (такт ноды) он сдвинулся меньше, чем на половину шага
# сглаживателя за тот же такт (0.2 м/с² и 1.0 рад/с² при 10 Гц). Пол, отданный такому потоку, через 0.2 с
# таймаута mux встречает почти ту же команду.
STREAM_STEADY_V_M_S = 0.01
STREAM_STEADY_W_RAD_S = 0.05
# Замер потока Nav2 старше этого о потоке не говорит: он молчит, ждать нечего. Поток идёт на 20 Гц, ворота
# открываются каждый такт (10 Гц) — живой поток даёт замер не старше 0.15 с.
STREAM_FRESH_S = 0.25
# Поток «стоит»: команда не больше мёртвой зоны сглаживателя (velocity_smoother.deadband_velocity; равенство
# держит тест по боевому yaml).
STREAM_REST_V_M_S = 0.02
STREAM_REST_W_RAD_S = 0.05
# Свежий хвост /plan отличается от удержанного — checker сравнивает с новым, берём его.
# Меньше этого — тот же замороженный план, часы захвата не сбрасываем.
GOAL_CHANGE_EPS_M = 0.005
GOAL_CHANGE_EPS_RAD = 0.01
# Когда нужна поза (#5301). Слушатель TF в Python разбирает каждое сообщение /tf: на роботе их
# 109 в секунду, и на это уходила пятая часть ядра Main Pi в покое и треть в движении (HIL Depot
# 09.12). Захват возможен только внутри xy_goal_tolerance, поэтому вдали от хвоста плана нода TF
# не слушает. «Вдали» она узнаёт без позы: план считается один раз на цель (#4682) и начинается
# в позе робота, а сколько робот с тех пор проехал, говорит колёсная одометрия. До хвоста не
# меньше, чем |начало плана → хвост| минус пройденное (неравенство треугольника).
# Одометрию нода берёт из-за ворот (rob_box_nav_common.message_gate) раз в столько секунд.
ODOM_SAMPLE_PERIOD_S = 0.5
# Замер одометрии старше этого о пройденном пути не говорит ничего: слушаем TF, как раньше.
ODOM_FRESH_S = 1.5
# Прогрев слушателя: подписка и первое сообщение самого редкого звена цепочки (10 Гц), с запасом.
TF_WARMUP_S = 1.0
# Запас дистанции: снос колёсной одометрии за цель, поправка map→odom, возраст опорного замера.
LISTEN_MARGIN_M = 0.50
# Уже слушаем — перестаём только на столько дальше порога: на самой границе слушатель
# не должен появляться и исчезать.
LISTEN_HYSTERESIS_M = 0.50


def shortest_yaw(current: float, goal: float) -> float:
    """Кратчайший поворот current → goal, рад, в (−π, π]."""
    return math.atan2(math.sin(goal - current), math.cos(goal - current))


def yaw_outside(current: float, goal: float, tolerance: float) -> bool:
    """Курс вне допуска goal checker'а. Допуск ≤ 0 — вне всегда (дырявый допуск не «уже на курсе»)."""
    if tolerance <= 0.0:
        return True
    return abs(shortest_yaw(current, goal)) > tolerance


def pose_distance(pose: Optional[Pose], goal: Optional[Pose]) -> float:
    """Расстояние до точки цели, м. Нет позы или цели — бесконечность (не «уже на месте»)."""
    if pose is None or goal is None:
        return math.inf
    return math.hypot(float(pose[0]) - float(goal[0]), float(pose[1]) - float(goal[1]))


def xy_inside(pose: Optional[Pose], goal: Pose, xy_tolerance_m: float) -> bool:
    """Поза внутри xy-допуска цели. Нет позы или допуск ≤ 0 — нет."""
    if pose is None or xy_tolerance_m <= 0.0:
        return False
    return pose_distance(pose, goal) <= xy_tolerance_m


def bearing_to(pose: Pose, goal: Pose) -> float:
    """Кратчайший угол от курса робота на точку цели, рад, в (−π, π]."""
    toward = math.atan2(
        float(goal[1]) - float(pose[1]), float(goal[0]) - float(pose[0])
    )
    return shortest_yaw(float(pose[2]), toward)


def goal_differs(
    a: Optional[Pose], b: Optional[Pose], eps_m: float, eps_rad: float
) -> bool:
    """Хвосты разные: точка дальше ``eps_m`` или курс дальше ``eps_rad``. Нет одного — разные."""
    if a is None or b is None:
        return a is not b
    if pose_distance(a, b) > eps_m:
        return True
    return abs(shortest_yaw(float(a[2]), float(b[2]))) > eps_rad


def listen_range_m(xy_tolerance_m: float, speed_m_s: float) -> float:
    """Ближе этого от хвоста плана (по нижней оценке) поза уже должна быть под рукой, м.

    Оценка стареет на период замера одометрии и на срок её годности, слушателю нужен прогрев.
    За это время робот на скорости ``speed_m_s`` не должен успеть войти в окно ``xy_tolerance_m``.
    """
    lead_s = ODOM_SAMPLE_PERIOD_S + ODOM_FRESH_S + TF_WARMUP_S
    return xy_tolerance_m + speed_m_s * lead_s + LISTEN_MARGIN_M


def remaining_at_least_m(start: Optional[Pose], tail: Optional[Pose], travelled_m: float) -> float:
    """Нижняя оценка расстояния до хвоста плана, м: ``|начало → хвост| − пройдено``.

    Пройдено — прямое смещение от начала плана, поэтому оценка верна при любой форме пути.
    Нет одной из точек — ноль: «далеко» из неизвестного не следует.
    """
    if start is None or tail is None:
        return 0.0
    return pose_distance(start, tail) - travelled_m


def _plugin(section: Mapping, name: str) -> Mapping:
    block = section.get(name)
    return block if isinstance(block, Mapping) else {}


def tolerances_from_nav2(doc: Mapping) -> tuple:
    """``(xy_m, yaw_rad, w_rad_s, v_m_s)`` из боевого nav2_params.

    xy и yaw — у ``general_goal_checker`` (SimpleGoalChecker). Скорость разворота —
    ``FollowPath.max_vel_theta``, скорость хода — ``FollowPath.max_speed_xy``
    (те же, что у DWB, не отдельные константы).
    Нет блока, чужой плагин или нечисло — ``ValueError``, не тихий дефолт.
    """
    params = doc.get("controller_server", {}).get("ros__parameters", {})
    if not isinstance(params, Mapping):
        raise ValueError("controller_server.ros__parameters нет")
    checker_name = "general_goal_checker"
    names = params.get("goal_checker_plugins")
    if isinstance(names, list) and names:
        checker_name = str(names[0])
    checker = _plugin(params, checker_name)
    if checker.get("plugin") != CHECKER_PLUGIN:
        raise ValueError(
            f"{checker_name}.plugin={checker.get('plugin')!r}, ждали {CHECKER_PLUGIN}"
        )
    planner = _plugin(params, "FollowPath")
    if planner.get("plugin") != PLANNER_PLUGIN:
        raise ValueError(
            f"FollowPath.plugin={planner.get('plugin')!r}, ждали {PLANNER_PLUGIN}"
        )
    try:
        xy = float(checker["xy_goal_tolerance"])
        yaw = float(checker["yaw_goal_tolerance"])
        omega = float(planner["max_vel_theta"])
        speed = float(planner["max_speed_xy"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"допуски цели не числа: {exc}") from exc
    if xy <= 0.0 or yaw <= 0.0 or omega <= 0.0 or speed <= 0.0:
        raise ValueError(
            f"допуски цели неположительны: xy={xy} yaw={yaw} w={omega} v={speed}"
        )
    return xy, yaw, omega, speed


def turn_accel_from_nav2(doc: Mapping) -> float:
    """Предел углового ускорения боевого DWB, рад/с²: ``FollowPath.acc_lim_theta``.

    С ним контроллер разгоняет и тормозит поворот сам; подъезд меняет команду не быстрее.
    Нет блока, чужой плагин, нечисло или неположительное — ``ValueError``, не тихий дефолт.
    """
    params = doc.get("controller_server", {}).get("ros__parameters", {})
    if not isinstance(params, Mapping):
        raise ValueError("controller_server.ros__parameters нет")
    planner = _plugin(params, "FollowPath")
    if planner.get("plugin") != PLANNER_PLUGIN:
        raise ValueError(
            f"FollowPath.plugin={planner.get('plugin')!r}, ждали {PLANNER_PLUGIN}"
        )
    try:
        accel = float(planner["acc_lim_theta"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"acc_lim_theta не число: {exc}") from exc
    if accel <= 0.0:
        raise ValueError(f"acc_lim_theta неположительно: {accel}")
    return accel


SMOOTHER_NODE = "velocity_smoother"


def _smoother_limit(params: Mapping, key: str) -> float:
    values = params.get(key)
    if not isinstance(values, (list, tuple)) or not values:
        raise ValueError(f"{SMOOTHER_NODE}.{key} нет или это не список")
    try:
        limit = abs(float(values[0]))
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{SMOOTHER_NODE}.{key}[0] не число: {exc}") from exc
    if limit <= 0.0:
        raise ValueError(f"{SMOOTHER_NODE}.{key}[0] не задаёт предела: {values[0]}")
    return limit


def drive_accel_from_nav2(doc: Mapping) -> tuple:
    """``(разгон, торможение)`` по ходу, м/с², оба положительные: пределы сглаживателя Nav2.

    ``velocity_smoother.max_accel[0]`` и ``max_decel[0]`` — с ними Nav2 ведёт робота в цепочке (#5455), и они
    не выше ограничителя шасси (``tests/unit/docker/test_nav2_velocity_smoother_chain.py``). Подъезд берёт те же:
    своя константа разошлась бы с ними при первой настройке. Нет блока или предела — ``ValueError``.
    """
    params = doc.get(SMOOTHER_NODE, {})
    params = params.get("ros__parameters") if isinstance(params, Mapping) else None
    if not isinstance(params, Mapping):
        raise ValueError(f"{SMOOTHER_NODE}.ros__parameters нет")
    return _smoother_limit(params, "max_accel"), _smoother_limit(params, "max_decel")


#: Запас сравнения шага: 0.1 − 0.1 в числах с плавающей точкой даёт не ноль, а 2.8e-17, и спуск к нулю
#: тянулся бы лишний такт с командой, которой нет (#5482). На девять порядков меньше любого шага ограничителя.
_SLEW_EPS = 1e-9


def slew(previous: float, wanted: float, limit_per_s: float, dt_s: float) -> float:
    """``wanted``, но не дальше ``limit_per_s · dt_s`` от ``previous``. В пределах шага — ровно ``wanted``."""
    step = limit_per_s * dt_s
    if abs(wanted - previous) <= step + _SLEW_EPS:
        return wanted
    return previous + math.copysign(step, wanted - previous)


class TurnRamp:
    """Команда курса между тактами меняется не быстрее ``accel_rad_s2`` (#5297, п. 2).

    Один объект на ноду. ``start`` — такт, которым подъезд забирает пол: отсчёт идёт от угловой
    скорости, с которой шасси едет сейчас (её даёт колёсная одометрия), а не от нуля — иначе
    встречный доворот контроллера сменился бы нашим за один такт. Скорости нет — от нуля.
    Остановка идёт через него же (#5482): нода отдаёт пол спуском команды до нуля. Оборванную поездку
    (отмена, срыв FollowPath) нода снимает одним нулём — там пол нужен recovery и «стоп» сразу.
    """

    def __init__(self, accel_rad_s2: float, dt_s: float) -> None:
        if accel_rad_s2 <= 0.0 or dt_s <= 0.0:
            raise ValueError(
                f"ускорение и такт положительны, получено {accel_rad_s2} и {dt_s}"
            )
        self._accel = accel_rad_s2
        self._dt = dt_s
        self._omega = 0.0

    def start(self, measured_rad_s: Optional[float]) -> None:
        """Начало подъезда: текущая угловая скорость шасси или ноль, если она неизвестна."""
        self._omega = 0.0 if measured_rad_s is None else float(measured_rad_s)

    def step(self, wanted_rad_s: float) -> float:
        """Команда этого такта: к ``wanted_rad_s`` не быстрее предела."""
        self._omega = slew(self._omega, float(wanted_rad_s), self._accel, self._dt)
        return self._omega


def slew_drive(previous: float, wanted: float, accel: float, decel: float, dt_s: float) -> float:
    """Скорость хода к ``wanted``: набирать не быстрее ``accel``, сбрасывать не быстрее ``decel``.

    Смена направления — сначала сброс до нуля: такт, которым скорость проходит ноль, на нём и встаёт,
    набор в другую сторону начинается следующим.
    """
    if previous * wanted < 0.0:
        return slew(previous, 0.0, decel, dt_s)
    if abs(wanted) < abs(previous):
        return slew(previous, wanted, decel, dt_s)
    return slew(previous, wanted, accel, dt_s)


class DriveRamp:
    """Команда хода между тактами: разгон не быстрее ``accel_m_s2``, торможение — ``decel_m_s2`` (#5482).

    Один объект на ноду, как :class:`TurnRamp`. ``start`` — такт, которым подъезд забирает пол: отсчёт от
    скорости, с которой шасси едет сейчас. Сглаживатель Nav2 в это время ещё тормозит робота, и команда
    с нуля была бы ступенькой вниз, а с 0.10 м/с — вверх.
    """

    def __init__(self, accel_m_s2: float, decel_m_s2: float, dt_s: float) -> None:
        if accel_m_s2 <= 0.0 or decel_m_s2 <= 0.0 or dt_s <= 0.0:
            raise ValueError(f"пределы и такт положительны, получено {accel_m_s2}, {decel_m_s2} и {dt_s}")
        self._accel = accel_m_s2
        self._decel = decel_m_s2
        self._dt = dt_s
        self._vx = 0.0

    def start(self, measured_m_s: Optional[float]) -> None:
        """Начало подъезда: текущая скорость хода шасси или ноль, если она неизвестна."""
        self._vx = 0.0 if measured_m_s is None else float(measured_m_s)

    def step(self, wanted_m_s: float) -> float:
        """Команда этого такта: к ``wanted_m_s`` в пределах разгона и торможения."""
        self._vx = slew_drive(self._vx, float(wanted_m_s), self._accel, self._decel, self._dt)
        return self._vx


def stream_at_rest(vx: float, omega: float) -> bool:
    """Команда Nav2 в ``/cmd_vel`` стоит: и ход, и курс не больше мёртвой зоны сглаживателя."""
    return abs(vx) <= STREAM_REST_V_M_S and abs(omega) <= STREAM_REST_W_RAD_S


def stream_decaying(previous: tuple, current: tuple) -> bool:
    """Поток Nav2 затухает: от замера ``previous`` к ``current`` (оба ``(vx, omega)``) ничего не выросло,
    и хоть что-то убыло — заметнее, чем на ``STREAM_STEADY_*``.

    Так выглядит торможение сглаживателя после нуля контроллера: за такт ноды он сбрасывает 0.05 м/с и 0.1 рад/с.
    Рост или та же команда — уже не остаток, а движение Nav2 (следующая цель, recovery, защёлкнутый контроллер).
    Порог нужен и против шума чисел: −0.6000000000000001 и −0.6 — одна команда, а не затухание.
    """
    grew = (
        abs(current[0]) > abs(previous[0]) + STREAM_STEADY_V_M_S
        or abs(current[1]) > abs(previous[1]) + STREAM_STEADY_W_RAD_S
    )
    fell = (
        abs(current[0]) < abs(previous[0]) - STREAM_STEADY_V_M_S
        or abs(current[1]) < abs(previous[1]) - STREAM_STEADY_W_RAD_S
    )
    return fell and not grew


def stream_steady(previous: tuple, current: tuple) -> bool:
    """Поток Nav2 не меняется: от замера к замеру сдвиг меньше половины шага сглаживателя за такт ноды."""
    return (
        abs(current[0] - previous[0]) <= STREAM_STEADY_V_M_S
        and abs(current[1] - previous[1]) <= STREAM_STEADY_W_RAD_S
    )


class FloorHandover:
    """Как подъезд отдаёт пол mux, такт за тактом (#5482). Чистая логика: команды, без ROS.

    Каждый такт — ``step(now, sample, nav_live)``: ``sample`` — свежая команда Nav2 в ``/cmd_vel``
    ``(ход, курс, когда)`` или ``None``; ``nav_live`` — жив ли FollowPath. Ответ — ``(команда, отдан, как)``:
    команду (если не ``None``) нода публикует; ``отдан`` — после этого такта она молчит.

    * Nav2 стоит или молчит — команда спускается к нулю пределами ограничителей. После нуля пол ещё
      ``HANDOVER_MUX_TICKS`` тактов наш (столько mux держит наш вход): нода молчит и смотрит на поток.
    * Поток Nav2 затухает при неживом FollowPath — это хвост торможения сглаживателя: спуск и ноль, пока
      поток не встанет. На колёса хвост не проходит.
    * Nav2 командует движение (FollowPath жив — следующая цель или защёлкнутый контроллер; либо поток не
      затухает — recovery) — команда идёт к потоку и пол отдаётся, когда она с ним сошлась, а поток не
      меняется. Первые ``HANDOVER_FOLLOW_AFTER_TICKS`` тактов за потоком не идём: контроллер мог ещё не принять цель.
    * Дольше ``HANDOVER_CAP_S`` пол не держится ни в каком случае.
    """

    def __init__(self, drive: "DriveRamp", turn: "TurnRamp") -> None:
        self._drive = drive
        self._turn = turn
        self._began: Optional[float] = None
        self._ticks = 0
        self._zero_at: Optional[float] = None
        self._zero_until: Optional[float] = None
        self._quiet = 0
        self._seen: Optional[tuple] = None

    @property
    def active(self) -> bool:
        return self._began is not None

    def reset(self) -> None:
        """Пол отдан или подъезд снова едет: следующая отдача начнётся заново."""
        self._began = self._zero_at = self._zero_until = self._seen = None
        self._ticks = self._quiet = 0

    def step(self, now: float, sample: Optional[tuple], nav_live: bool) -> tuple:
        if self._began is None:
            self.reset()
            self._began = now
        self._ticks += 1
        seen, self._seen = self._seen, sample
        # Новое сообщение за такт пришло и оно выше мёртвой зоны: Nav2 что-то командует или дотормаживает.
        moving = (
            sample is not None
            and (seen is None or sample[2] > seen[2])
            and not stream_at_rest(sample[0], sample[1])
        )
        if now - self._began > HANDOVER_CAP_S:
            return None, True, "поток Nav2 не унялся за срок" if moving else "срок отдачи пола вышел"
        follow = (
            moving
            and seen is not None
            and self._ticks > HANDOVER_FOLLOW_AFTER_TICKS
            and (nav_live or not stream_decaying(seen[:2], sample[:2]))
        )
        if follow:
            self._zero_at, self._quiet = None, 0
            lead = (float(sample[0]), float(sample[1]))
            command = (self._drive.step(lead[0]), self._turn.step(lead[1]))
            if command == lead and stream_steady(seen[:2], sample[:2]):
                return command, True, "команда сведена с потоком Nav2"
            return command, False, "веду команду к потоку Nav2"
        command = (self._drive.step(0.0), self._turn.step(0.0))
        if command != (0.0, 0.0):
            self._zero_at, self._quiet = None, 0
            return command, False, "спуск"
        if self._zero_at is None or moving:
            # Ноль этим тактом: первый после спуска или очередной над хвостом торможения сглаживателя.
            if self._zero_at is None:
                self._zero_at = now
            self._zero_until, self._quiet = now, 0
            return command, False, "держу ноль" if moving else "спуск до нуля"
        # Nav2 стоит или молчит, ноль уже сказан. Пол наш, пока mux держит наш вход: молчим и смотрим на поток.
        self._quiet += 1
        if self._quiet < HANDOVER_MUX_TICKS:
            return None, False, "жду таймаут mux"
        held = self._zero_until - self._zero_at
        return None, True, "спуск до нуля" if held <= 0.0 else f"спуск до нуля, ноль держал {held:.1f} с"


class StallWatch:
    """Упор на подъезде (#5536): команда идёт, а колёса стоят дольше ``STALL_AFTER_S``. Чистая логика.

    Каждый такт с полом — ``stalled(now, command, wheels)``: ``command`` — что нода опубликовала ``(ход, курс)``,
    ``wheels`` — что показала колёсная одометрия ``(ход, курс)`` или ``None``, если свежего замера нет.
    Одометрия шасси считается от команды после ``twist_mux`` и ограничителя, поэтому «колёса стоят при нашей
    команде» значит одно: команду перебил вход выше (стоп защиты, замок). Нет замера — не упор: отсчёт заново.
    """

    def __init__(self) -> None:
        self._since: Optional[float] = None

    def reset(self) -> None:
        """Пол отдан, цель другая или упор уже объявлен: отсчёт начнётся заново."""
        self._since = None

    def stalled(self, now: float, command: tuple, wheels: Optional[tuple]) -> bool:
        pushing = abs(command[0]) >= STALL_CMD_V_M_S or abs(command[1]) >= STALL_CMD_W_RAD_S
        standing = (
            wheels is not None
            and abs(wheels[0]) <= STALL_REST_V_M_S
            and abs(wheels[1]) <= STALL_REST_W_RAD_S
        )
        if not (pushing and standing):
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= STALL_AFTER_S


@dataclass(frozen=True)
class Approach:
    """Один такт подъезда. ``vx``/``omega`` — в ``Twist``; 0 и ``done`` — стоп, пол у Nav2."""

    vx: float
    omega: float
    done: bool
    reason: str


def _align(angle: float, max_w: float, reason: str) -> Approach:
    """Чистый доворот: vx=0, курс к знаку угла, не быстрее ``max_w``."""
    omega = math.copysign(min(abs(angle), max_w), angle)
    return Approach(0.0, omega, False, reason)


def approach_at_goal(
    pose: Optional[Pose],
    goal: Optional[Pose],
    xy_tol: float,
    yaw_tol: float,
    max_v: float,
    max_w: float,
) -> Optional[Approach]:
    """Финальный подъезд: доворот на точку, ход, доворот на курс цели.

    ``max_v``/``max_w`` ≤ 0 или нет позы/цели — ``None`` (нечего решать).
    Дальше ``APPROACH_TARGET_M`` нос не на точке — доворот на месте; нос на точке —
    ход не быстрее ``min(max_v, APPROACH_MAX_VX_M_S)`` с подруливанием.
    Ближе — доворот на курс цели чуть глубже ``yaw_tol``. Оба в допуске — ``done``.
    ``xy_tol`` — допуск checker'а: окно захвата проверяет нода, а заключительный этап
    по нему решает, вынес ли доворот позу наружу (``_return_into_window``).
    """
    if max_v <= 0.0 or max_w <= 0.0 or pose is None or goal is None:
        return None
    dist = pose_distance(pose, goal)
    if dist > APPROACH_TARGET_M:
        return _toward_point(pose, goal, max_v, max_w)
    return _finish_yaw(pose, goal, xy_tol, yaw_tol, max_v, max_w)


def goal_in_body(pose: Pose, goal: Pose) -> tuple:
    """Точка цели в системе корпуса: ``(вдоль носа, влево)``, м."""
    dx = float(goal[0]) - float(pose[0])
    dy = float(goal[1]) - float(pose[1])
    cos_yaw, sin_yaw = math.cos(float(pose[2])), math.sin(float(pose[2]))
    return dx * cos_yaw + dy * sin_yaw, -dx * sin_yaw + dy * cos_yaw


def cross_from_goal_line(pose: Pose, goal: Pose) -> float:
    """Боковое смещение позы от прямой «точка цели, курс цели», м (влево от курса цели — плюс)."""
    dx = float(pose[0]) - float(goal[0])
    dy = float(pose[1]) - float(goal[1])
    return -dx * math.sin(float(goal[2])) + dy * math.cos(float(goal[2]))


def _finish_yaw(
    pose: Pose, goal: Pose, xy_tol: float, yaw_tol: float, max_v: float, max_w: float, drive: bool = True
) -> Approach:
    """Заключительный этап: курс цели, затем возврат в окно. К курсу-на-точку не возвращаемся.

    Доворот на точку здесь снова открыл бы границу, а заметание разворота само качает dist
    через любой порог меньше ``ROTATION_SWEEP_M`` (модель: порог 0.088 м, знак wz скачет
    35 раз за 8 с). Порядок жёсткий: сначала курс, потом ход. Ход идёт вдоль носа, который
    уже смотрит по курсу цели, и курса не портит; разворот после хода снова снёс бы позу.
    ``drive=False`` — ход к этой цели закрыт упором (#5536): курс цели с места, возврата нет.
    """
    dyaw = shortest_yaw(float(pose[2]), float(goal[2]))
    if abs(dyaw) > yaw_tol - FINISH_YAW_MARGIN_RAD:
        return _align(dyaw, max_w, "доворот к курсу цели")
    if not drive:
        return Approach(0.0, 0.0, True, COURSE_TAKEN_IN_PLACE)
    back = _return_into_window(pose, goal, xy_tol, max_v, dyaw)
    if back is not None:
        return back
    return Approach(0.0, 0.0, True, "цель в допуске")


def _return_into_window(
    pose: Pose, goal: Pose, xy_tol: float, max_v: float, dyaw: float
) -> Optional[Approach]:
    """Курс уже цели, а поза вне окна — прямой ход вдоль носа. ``None`` — возвращать нечего.

    Нечего — когда поза глубже границы допуска на ``RETURN_XY_MARGIN_M`` или продольного
    остатка нет (``RETURN_ALONG_EPS_M``): боковое смещение прямым ходом не убрать, и крутить
    ради него нельзя — этап снова пошёл бы по кругу. Тогда ``done``, как до #5297; дальше
    решает Nav2. Скорость — как на подъезде к точке; курс на ходу держит ``omega`` по ``dyaw``.
    """
    if pose_distance(pose, goal) <= xy_tol - RETURN_XY_MARGIN_M:
        return None
    along, _ = goal_in_body(pose, goal)
    if abs(along) <= RETURN_ALONG_EPS_M:
        return None
    speed = math.copysign(min(max_v, APPROACH_MAX_VX_M_S), along)
    omega = max(-APPROACH_MAX_W_RAD_S, min(APPROACH_MAX_W_RAD_S, dyaw))
    return Approach(speed, omega, False, "возврат в окно прямым ходом")


def _course_first(pose: Pose, goal: Pose, xy_tol: float) -> bool:
    """Дальше точки подъезда, но до курса цели ближе, чем носом до точки, — начать с курса.

    Так поза входит в окно повторно: после сноса доворотом или после того, как DWB сдал назад.
    Точка тогда сбоку или позади, а курс почти цели. Доворот на точку здесь — лишний круг:
    Depot 09.12 (#5297) — нос ушёл на 80° к точке позади, дуга сама занесла позу в
    ``APPROACH_TARGET_M``, этап защёлкнулся, и команда за такт сменилась с −0.6 на +0.6 рад/с.
    Курс первым короче всегда (|δ| ≤ |β| + |δ − β|), но бокового смещения не убирает, поэтому
    только когда оно уже внутри окна с запасом возврата. И только из окна checker'а: удержанная
    цель живёт до радиуса побега, а ехать к ней задом полметра — уже не финал.
    """
    if pose_distance(pose, goal) > xy_tol:
        return False
    dyaw = abs(shortest_yaw(float(pose[2]), float(goal[2])))
    if dyaw >= abs(bearing_to(pose, goal)):
        return False
    return abs(cross_from_goal_line(pose, goal)) <= xy_tol - RETURN_XY_MARGIN_M


class ApproachStage:
    """Защёлка заключительного этапа. Один объект на одну удержанную цель.

    ``approach_at_goal`` сам по себе stateless и на границе ``APPROACH_TARGET_M``
    переключает режим. Разворот на месте двигает ``base_footprint`` по окружности
    ``ROTATION_SWEEP_M``, dist скачет через 0.10 м, знак ``wz`` перекидывается
    (Gate 2 21.11, passA_yaw.log 283–322). Защёлка входит при dist ≤ 0.10 и не
    отпускает этап, пока цель та же и поза внутри радиуса побега. Внутри этапа
    доворот на курс цели, затем возврат в окно прямым ходом — без доворота на точку.
    Второй вход (#5297) — когда до курса цели ближе, чем носом до точки
    (``_course_first``): поза вернулась в окно боком или задом, и начинать с точки незачем.

    Сброс — явные события ноды: новая цель (``goal_differs``), побег
    (dist > ``ESCAPE_RADIUS_M``), потолок времени и done (``forget``). Гистерезис
    по dist не нужен: побег и новая цель уже есть в контракте удержания.
    """

    def __init__(self) -> None:
        self._goal: Optional[Pose] = None
        self._no_drive = False

    @property
    def finishing(self) -> bool:
        return self._goal is not None

    @property
    def no_drive(self) -> bool:
        """Ход к удержанной цели закрыт упором: остался курс цели с места (#5536)."""
        return self._no_drive

    def forget(self) -> None:
        """Потолок, done, Nav погас, нет позы-удержания — этап снят."""
        self._goal = None
        self._no_drive = False

    def give_up_driving(self, goal: Pose) -> None:
        """Упор на ходу (#5536): ближе к точке не подъехать. Этап защёлкивается с места — курс цели и всё.

        Допуск checker'а по xy к этому времени выполнен (захват бывает только внутри окна), цели не хватает
        курса. Ход к точке и возврат в окно для этой цели больше не командуются; снимает запрет ``forget``,
        другая цель или побег.
        """
        self._goal = goal
        self._no_drive = True

    def step(
        self,
        pose: Optional[Pose],
        goal: Optional[Pose],
        xy_tol: float,
        yaw_tol: float,
        max_v: float,
        max_w: float,
    ) -> Optional[Approach]:
        """Такт с защёлкой. Контракт ``Approach`` тот же, что у ``approach_at_goal``."""
        if max_v <= 0.0 or max_w <= 0.0 or pose is None or goal is None:
            return None
        if self._goal is None or goal_differs(
            self._goal, goal, GOAL_CHANGE_EPS_M, GOAL_CHANGE_EPS_RAD
        ):
            self.forget()
        elif pose_distance(pose, self._goal) > ESCAPE_RADIUS_M:
            self.forget()
        if self._goal is None and (
            pose_distance(pose, goal) <= APPROACH_TARGET_M
            or _course_first(pose, goal, xy_tol)
        ):
            self._goal = goal
        if self._goal is not None:
            step = _finish_yaw(pose, goal, xy_tol, yaw_tol, max_v, max_w, drive=not self._no_drive)
            if step.done:
                self.forget()
            return step
        return approach_at_goal(pose, goal, xy_tol, yaw_tol, max_v, max_w)


def _toward_point(pose: Pose, goal: Pose, max_v: float, max_w: float) -> Approach:
    """Дальше точки подъезда: нос не туда — доворот, нос туда — ход с подруливанием."""
    bearing = bearing_to(pose, goal)
    if abs(bearing) > BEARING_ALIGN_RAD:
        return _align(bearing, max_w, "доворот на точку")
    speed = min(max_v, APPROACH_MAX_VX_M_S)
    omega = max(-APPROACH_MAX_W_RAD_S, min(APPROACH_MAX_W_RAD_S, bearing))
    return Approach(speed, omega, False, "подъезд к точке")
