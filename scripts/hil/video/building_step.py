#!/usr/bin/env python3
"""Шаг прогона «большая карта здания» (#4468) внутри rob-box-hil-gazebo: цели, телепорт, поворот, метки.

Шаги зовёт ``scripts/hil/building/run_building.sh`` через ``building_remote.sh start``; между шагами оркестр
перезапускает стек на Main Pi и зовёт тулы реестра на Sound Pi. По умолчанию шаги исполняет один процесс на весь
блок — ``building_step.py serve`` (#5317): новый процесс ROS в контейнере сима задерживает сканы у робота на
0.2–0.75 с, а сторож локализации снимает цели при молчании ``/odom`` дольше 0.5 с. Команды сервер берёт из каталога
очереди, протокол — ``rob_box_sim.step_spool``. ``BUILDING_STEP_MODE=process`` — прежний процесс на шаг. Лог шага —
построчно в stdout:
``GOAL_START/GOAL_END/TRACK/EM_*`` из ``route.py`` и ``EVENT <KIND> sim=…`` (формат —
``rob_box_sim.building_run.event_line``). Решений здесь нет: порядок, цели телепорта и вердикты считает
``rob_box_sim.building_run``, шаг только исполняет и пишет.

    building_step.py survey                               проезд-съёмка карты «оператором» через /cmd_vel_web
    building_step.py goto NAME [NAME ...]                 цели NavigateToPose по точкам ROUTE_GOALS_FILE
    building_step.py mark NAME [k=v ...]                  метка с sim time (SEG_START/SEG_END — name=, kind=)
    building_step.py teleport X Y YAW_DEG                 телепорт в Gazebo (set_pose), ждать скачка истины
    building_step.py wait_loc                             ждать первого обновления rtabmap после перезапуска
    building_step.py probe [--turns 1] [--wz 0.3] [--settle 20]   поворот на месте через /cmd_vel_web и выдержка
    building_step.py kidnap NAME                          похищение из building_run.KIDNAPS
    building_step.py arrive NAME [--timeout 300]          ждать, пока истина у точки (голосовой сценарий)
    building_step.py mapshot NAME                         один снимок /rtabmap/map в /tmp/building/NAME.npz
    building_step.py serve SPOOL TOKEN                    сервер шагов: команды из SPOOL, готовность — SERVER_READY TOKEN

Переменные: ROUTE_GOALS_FILE (/sim_worlds/building.goals.yaml), BUILDING_WORLD (building), BUILDING_MODEL (rob_box).
"""
import argparse
import contextlib
import datetime
import fcntl
import math
import os
import signal
import subprocess
import sys
import time
import traceback

sys.path.insert(0, "/")  # route.py кладёт рядом runvideo/run_building (docker cp … /route.py)

import rclpy  # noqa: E402
import route  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from rob_box_sim.geometry2d import Pose2D  # noqa: E402

from rob_box_sim import building_run as br  # noqa: E402
from rob_box_sim import building_survey as bs  # noqa: E402
from rob_box_sim import step_spool as ss  # noqa: E402

GOALS_FILE = os.environ.get("ROUTE_GOALS_FILE", "/sim_worlds/building.goals.yaml")
WORLD = os.environ.get("BUILDING_WORLD", "building")
MODEL = os.environ.get("BUILDING_MODEL", "rob_box")


def ts():
    return datetime.datetime.utcnow().strftime("%H:%M:%S.%f")[:-3]


def emit(n, event, **kv):
    print(f"{ts()} {br.event_line(event, n.simt(), **kv)}", flush=True)


def spin_for(n, sim_s):
    t0 = n.simt()
    while n.simt() - t0 < sim_s:
        rclpy.spin_once(n, timeout_sec=0.05)


def goals():
    return {g[0]: g for g in route.load_goals(GOALS_FILE)}


def goto(n, cl, names, stop=None):
    """Цели по одной; вернуть исход последней (route.run_goal пишет GOAL_START/GOAL_END)."""
    by = goals()
    unknown = [x for x in names if x not in by]
    assert not unknown, f"нет точек {unknown} в {GOALS_FILE}"
    result = None
    for name in names:
        _, x, y, yaw = by[name]
        # потолок времени — по длине пути от места, где робот стоит (решает building_run): этаж длинный
        budget = br.goal_timeout_s(n.gt[0], n.gt[1], name) if n.gt else route.TIMEOUT
        emit(n, "GOAL_BUDGET", name=name, timeout_s=float(budget))
        result, _ = route.run_goal(n, cl, name, x, y, yaw, timeout=budget, stop=stop)
        spin_for(n, 1.5)
    return result


def teleport(n, x, y, yaw_deg, wait_wall_s=15.0):
    """set_pose в Gazebo; ok=1, если истина прыгнула ближе 0.3 м к цели за wait_wall_s."""
    before = n.gt
    req = br.set_pose_request(MODEL, x, y, math.radians(yaw_deg))
    cmd = [
        "ign", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "ignition.msgs.Pose",
        "--reptype", "ignition.msgs.Boolean", "--timeout", "5000", "--req", req,
    ]  # fmt: skip
    rc = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    t_end = time.time() + wait_wall_s
    ok = 0
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.gt and math.hypot(n.gt[0] - x, n.gt[1] - y) < 0.3:
            ok = 1
            break
    fx, fy = (before[0], before[1]) if before else (float("nan"), float("nan"))
    emit(n, "TELEPORT", ok=ok, rc=rc.returncode, x=float(x), y=float(y), yaw=float(yaw_deg), from_x=fx, from_y=fy)
    return ok


def wait_loc(n, timeout_s=br.LOC_READY_TIMEOUT_S):
    """Ждать первого обновления rtabmap после перезапуска: сообщения в ``br.LOC_READY_TOPIC``.

    Позу из базы узел привязывает к первому обработанному кадру. Пока его нет, робота трогать нельзя: всё, что
    он успел проехать и повернуть, останется ошибкой позы (прогон l03b 10.12.2026 — 24° курса на весь маршрут).
    Код 1 — обновления за срок не было; оркестр идёт дальше, отрезок это покажет вердиктом.
    """
    got = []
    sub = n.create_subscription(PoseWithCovarianceStamped, br.LOC_READY_TOPIC, got.append, 10)
    t0, wall_end = n.simt(), time.time() + timeout_s
    while not got and time.time() < wall_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    emit(n, "LOC_READY", ok=int(bool(got)), wait_s=float(n.simt() - t0))
    n.destroy_subscription(sub)
    return 0 if got else 1


def probe(n, turns=1.0, wz=0.3, settle=20.0):
    """Поворот на месте (twist_mux, вход cmd_vel_web — как телеоп), затем выдержка: лидар видит всё вокруг."""
    pub = teleop_publisher(n)
    emit(n, "PROBE_START", turns=float(turns), wz=float(wz))
    dur, t0, nxt = abs(2 * math.pi * turns / wz), n.simt(), 0.0
    msg = Twist()
    while n.simt() - t0 < dur:
        if n.simt() >= nxt:
            msg.angular.z = math.copysign(abs(wz), wz)
            pub.publish(msg)
            nxt = n.simt() + 0.1
        rclpy.spin_once(n, timeout_sec=0.02)
    msg.angular.z = 0.0
    for _ in range(5):
        pub.publish(msg)
        rclpy.spin_once(n, timeout_sec=0.05)
    spin_for(n, settle)
    emit(n, "PROBE_END")


#: Вход веб-пульта twist_mux (priority 50, timeout 1.0 с): им едет оператор, Nav2 (10) под ним молчит.
TELEOP_TOPIC = "/cmd_vel_web"
SURVEY_RATE_HZ = 20.0


def teleop_publisher(n):
    """Один публикатор входа веб-пульта на узел: сервер шагов живёт весь блок, а probe и survey зовутся много раз."""
    pub = getattr(n, "teleop_pub", None)
    if pub is None:
        pub = n.teleop_pub = n.create_publisher(Twist, TELEOP_TOPIC, 10)
    return pub


def _truth(n):
    return Pose2D(n.gt[0], n.gt[1], math.radians(n.gt[2]))


def _teleop(pub, vx=0.0, wz=0.0):
    msg = Twist()
    msg.linear.x = float(vx)
    msg.angular.z = float(wz)
    pub.publish(msg)


def _release(n, pub, sim_s):
    """Отпустить стик на ``sim_s``: нулевая команда, пока proximity-guard не снимет стоп."""
    t0 = n.simt()
    while n.simt() - t0 < sim_s:
        _teleop(pub)
        rclpy.spin_once(n, timeout_sec=0.05)


def _survey_leg(n, pub, leg, a, drive, stall):
    """Один отрезок съёмки. Вернуть (ok, боковой уход макс, повторов).

    Решения — ``bs.steer``/``bs.turn_to`` (куда рулить) и ``bs.StallPolicy`` (что делать, когда корпус встал).
    """
    period, nxt = 1.0 / SURVEY_RATE_HZ, 0.0
    turning, cross_max, retries = False, 0.0, 0
    mark_t, mark = n.simt(), _truth(n)
    done_line = False
    while True:
        rclpy.spin_once(n, timeout_sec=0.02)
        now = n.simt()
        if now < nxt:
            continue
        nxt = now + period
        pose = _truth(n)
        if not done_line:
            cmd = bs.steer(pose, a, (leg.x, leg.y), turning, leg.slow, drive)
            turning = cmd.turning
            if not cmd.turning:
                cross_max = max(cross_max, abs(cmd.cross))
            done_line = cmd.done
            vx, wz = cmd.vx, cmd.wz
        if done_line:
            if leg.yaw is None:
                break
            wz, turned = bs.turn_to(pose.yaw, leg.yaw, drive)
            vx = 0.0
            if turned:
                break
        _teleop(pub, vx, wz)
        if stall.moved(mark, pose):
            mark_t, mark = now, pose
        elif stall.stalled(now - mark_t):
            retries += 1
            emit(n, "SURVEY_STALL", name=leg.name, x=pose.x, y=pose.y, retry=retries)
            if stall.give_up(retries):
                _release(n, pub, 0.5)
                return False, cross_max, retries
            _release(n, pub, stall.release_s)
            mark_t, mark = n.simt(), _truth(n)
    _teleop(pub)
    return True, cross_max, retries


def survey(n):
    """Проезд-съёмка карты (решение Шифу 08.12): маршрут и руление — ``rob_box_sim.building_survey``.

    Едет по истине Gazebo через вход веб-пульта, как оператор с джойстиком; Nav2 не участвует. Вернуть 0,
    если пройдены все отрезки.
    """
    if n.gt is None:
        emit(n, "SURVEY_END", ok=0, reason="no_truth", legs=0, done=0)
        return 1
    legs, drive, stall = bs.survey_route(), bs.Drive(), bs.StallPolicy()
    pub = teleop_publisher(n)
    start = _truth(n)
    a = bs.pivot_of(start, drive.pivot_m)  # по ломаной идёт центр вращения корпуса, не base_footprint
    emit(
        n, "SURVEY_START", legs=len(legs), length_m=bs.route_length(legs, a),
        est_s=bs.estimate_s(legs, drive, start), x=start.x, y=start.y,
    )  # fmt: skip
    t0, em0 = n.simt(), n.em_episodes
    path, last, done, retries_all, ok = 0.0, start, 0, 0, True
    for i, leg in enumerate(legs, 1):
        lt0, lem0 = n.simt(), n.em_episodes
        ok, cross_max, retries = _survey_leg(n, pub, leg, a, drive, stall)
        here = _truth(n)
        path += math.hypot(here.x - last.x, here.y - last.y)
        last, retries_all = here, retries_all + retries
        emit(
            n, "SURVEY_LEG", i=i, name=leg.name, ok=int(ok), dur_s=n.simt() - lt0, cross_max_m=cross_max,
            x=here.x, y=here.y, yaw=math.degrees(here.yaw), em=n.em_episodes - lem0, retries=retries,
        )  # fmt: skip
        if not ok:
            break
        done += 1
        a = (leg.x, leg.y)
    _release(n, pub, 1.0)
    emit(
        n, "SURVEY_END", ok=int(ok and done == len(legs)), legs=len(legs), done=done, path_m=path,
        dur_s=n.simt() - t0, em=n.em_episodes - em0, retries=retries_all,
    )  # fmt: skip
    return 0 if ok and done == len(legs) else 1


def mapshot(n, name, timeout_s=90.0):
    """Один снимок ``/rtabmap/map`` (публикуется с transient_local) в ``/tmp/building/<name>.npz`` — формат
    снимков ``rob_box_sim.map_recorder``. После перезапуска в локализацию это карта из сохранённой базы."""
    import numpy as np
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    got = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = n.create_subscription(OccupancyGrid, "/rtabmap/map", got.append, qos)
    t_end = time.time() + timeout_s
    while not got and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_subscription(sub)
    if not got:
        emit(n, "MAPSHOT", name=name, ok=0)
        return 1
    info = got[-1].info
    data = np.asarray(got[-1].data, dtype=np.int8).reshape(info.height, info.width)
    os.makedirs("/tmp/building", exist_ok=True)
    np.savez_compressed(
        f"/tmp/building/{name}.npz", t=n.simt(), resolution=info.resolution,
        origin_x=info.origin.position.x, origin_y=info.origin.position.y, data=data,
    )  # fmt: skip
    emit(
        n, "MAPSHOT", name=name, ok=1, width=int(info.width), height=int(info.height),
        resolution=float(info.resolution), known=int((data >= 0).sum()), occupied=int((data > 50).sum()),
    )  # fmt: skip
    return 0


def kidnap(n, cl, name):
    k = {x.name: x for x in br.KIDNAPS}[name]
    goto(n, cl, [k.approach])
    t0 = n.simt()
    emit(n, "KIDNAP_ARMED", goal=k.goal, after_s=k.after_s)
    goto(n, cl, [k.goal], stop=lambda: n.simt() - t0 >= k.after_s)
    if k.similar:
        p = br.similar_target(n.gt[0], n.gt[1], math.radians(n.gt[2]), k.similar)
        x, y, yaw = p.x, p.y, math.degrees(p.yaw)
    else:
        x, y, yaw = k.to
    if not teleport(n, x, y, yaw):
        emit(n, "KIDNAP_MISSING")
        return
    probe(n)
    goto(n, cl, [k.goal])


def arrive(n, name, timeout):
    _, x, y, _ = goals()[name]
    t0 = n.simt()
    while n.simt() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.gt and math.hypot(n.gt[0] - x, n.gt[1] - y) <= br.Criteria().arrive_m:
            spin_for(n, 3.0)
            emit(n, "ARRIVE", target=name, ok=1, waited_s=n.simt() - t0)
            return
    emit(n, "ARRIVE", target=name, ok=0, waited_s=n.simt() - t0)


STEPS = ("survey", "goto", "mark", "teleport", "wait_loc", "probe", "kidnap", "arrive", "mapshot")


def parse(argv):
    ap = argparse.ArgumentParser(description="шаг прогона здания (#4468)")
    ap.add_argument("cmd", choices=STEPS)
    ap.add_argument("args", nargs="*")
    ap.add_argument("--turns", type=float, default=1.0)
    ap.add_argument("--wz", type=float, default=0.3)
    ap.add_argument("--settle", type=float, default=20.0)
    ap.add_argument("--timeout", type=float, default=300.0)
    return ap.parse_args(argv)


def wait_truth(n, wall_s=15.0):
    """Ждать истину Gazebo и /clock (до ``wall_s`` с стены)."""
    t_end = time.time() + wall_s
    while (n.gt is None or n.simt() == 0) and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)


def run_step(n, a, nav):
    """Исполнить шаг ``a`` на живом узле, вернуть код. ``nav()`` — клиент NavigateToPose, готовый принять цель."""
    if a.cmd in ("goto", "kidnap"):
        cl = nav()
    else:
        wait_truth(n)
    rc = 0
    if a.cmd == "goto":
        goto(n, cl, a.args)
    elif a.cmd == "survey":
        rc = survey(n)
    elif a.cmd == "mark":
        event = "MARK"
        kv = dict(x.split("=", 1) for x in a.args[1:])
        if a.args[0] in ("SEG_START", "SEG_END"):
            event = a.args[0]
        else:
            kv = {"name": a.args[0], **kv}
        emit(n, event, **kv)
    elif a.cmd == "teleport":
        teleport(n, float(a.args[0]), float(a.args[1]), float(a.args[2]))
    elif a.cmd == "wait_loc":
        rc = wait_loc(n)
    elif a.cmd == "probe":
        probe(n, a.turns, a.wz, a.settle)
    elif a.cmd == "kidnap":
        kidnap(n, cl, a.args[0])
    elif a.cmd == "mapshot":
        rc = mapshot(n, a.args[0])
    else:
        arrive(n, a.args[0], a.timeout)
    return rc


# ── сервер шагов (#5317) ─────────────────────────────────────────────────────────────────────


class ServerStop(BaseException):
    """SIGTERM серверу: выйти, а не прервать шаг (шаг прерывает SIGINT)."""


def _stop(signum, frame):
    raise ServerStop()


class NavLink:
    """Клиент NavigateToPose на всю жизнь узла сервера. Клиент, буфер TF и клиент состояния навигатора создаются
    один раз — как в ``route.wait_ready``; готовность (истина, сервер действия, active и TF odom) — перед каждым
    шагом с целями: между блоками оркестр может перезапустить nav2."""

    def __init__(self, n):
        self.n = n
        self.cl = None
        self.get_state = None

    def ready(self):
        from lifecycle_msgs.srv import GetState
        from tf2_ros import Buffer, TransformListener

        n = self.n
        if self.cl is None:
            self.cl = ActionClient(n, NavigateToPose, "/navigate_to_pose")
            n.tf_buffer = Buffer()
            n.tf_listener = TransformListener(n.tf_buffer, n, spin_thread=False)
            self.get_state = n.create_client(GetState, f"/{route.NAV_NODE}/get_state")
        wait_truth(n)
        assert self.cl.wait_for_server(timeout_sec=60), "нет /navigate_to_pose"
        route.wait_nav_active(n, n.tf_buffer, self.get_state)
        return self.cl


def cancel_all_goals(n):
    """Снять все цели NavigateToPose: шаг прервали, а цель в Nav2 без клиента ехала бы дальше.

    Пустой ``goal_info`` (нулевой id и время) в протоколе действий ROS 2 — «все цели»."""
    from action_msgs.srv import CancelGoal

    client = n.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
    try:
        if client.wait_for_service(timeout_sec=2.0):
            future = client.call_async(CancelGoal.Request())
            rclpy.spin_until_future_complete(n, future, timeout_sec=5.0)
            print(f"{ts()} CANCEL_ALL done={int(future.done())}", flush=True)
        else:
            print(f"{ts()} CANCEL_ALL нет сервиса отмены", flush=True)
    finally:
        n.destroy_client(client)


def next_command(spool):
    """Следующая команда из очереди или ``None``. Взятый файл удаляется; недописанный ждёт, брошенный убирается."""
    for name in ss.pending(os.listdir(spool)):
        path = os.path.join(spool, name)
        try:
            with open(path, encoding="utf-8") as f:
                command = ss.parse_command(f.read(), name)
            age = time.time() - os.path.getmtime(path)
        except OSError:
            continue
        if command is None:
            if age > ss.PARTIAL_GRACE_S:
                os.remove(path)
                print(f"{ts()} очередь: {name} без конца команды {age:.0f} с — убран", file=sys.stderr, flush=True)
            continue
        os.remove(path)
        return command
    return None


def serve_one(n, nav, out, command):
    """Шаг из очереди: журнал — со строки BEGIN до строки RC. SIGINT прерывает шаг, сервер живёт дальше."""
    out.begin(command.label)
    rc = 1
    try:
        with contextlib.redirect_stderr(sys.stdout):  # ошибка разбора аргументов — в журнал шага, а не сервера
            a = parse(list(command.argv))
        rc = run_step(n, a, nav.ready)
    except KeyboardInterrupt:
        print(f"{ts()} STEP_ABORTED SIGINT", flush=True)
        rc = 130
        try:
            cancel_all_goals(n)
        except Exception:  # noqa: BLE001 — шаг уже прерван, отмена — по возможности
            traceback.print_exc(file=sys.stdout)
    except ServerStop:
        rc = 143
        raise
    except SystemExit as stop:  # argparse и FAIL wait_nav_active выходят через SystemExit
        rc = stop.code if isinstance(stop.code, int) else 1
        print(f"{ts()} STEP_EXIT code={rc} argv={list(command.argv)}", flush=True)
    except Exception:  # noqa: BLE001 — ошибка шага не роняет сервер: код и трассировка — в журнал шага
        traceback.print_exc(file=sys.stdout)
        rc = 1
    finally:
        out.end(rc)


def serve(argv):
    """Сервер шагов: один узел ROS на блок, команды — из каталога очереди (``rob_box_sim.step_spool``)."""
    ap = argparse.ArgumentParser(description="сервер шагов прогона здания (#5317)")
    ap.add_argument("spool")
    ap.add_argument("token")
    a = ap.parse_args(argv)
    os.makedirs(a.spool, exist_ok=True)
    lock = open(os.path.join(a.spool, ".lock"), "w")  # noqa: SIM115 — замок держится, пока жив процесс
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print(f"SERVER_BUSY {a.token}: очередь {a.spool} держит другой сервер шагов", flush=True)
        return 3
    for name in ss.pending(os.listdir(a.spool)):  # команды прежнего сервера не исполняем
        os.remove(os.path.join(a.spool, name))
    out = ss.StepOutput(sys.stdout)
    sys.stdout = out
    signal.signal(signal.SIGTERM, _stop)
    # SIGINT — KeyboardInterrupt, им прерывается шаг (и тогда, когда его игнорировал родитель). Обработчик SIGINT
    # rclpy закрыл бы контекст узла, и сервер после первого прерванного шага остался бы без ROS.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = route.Mon("shidi_building")
    nav = NavLink(n)
    wait_truth(n)
    out.server(f"SERVER_READY {a.token} pid={os.getpid()} truth={int(n.gt is not None)} sim={n.simt():.2f}")
    try:
        while True:
            try:
                command = next_command(a.spool)
                if command is None:
                    rclpy.spin_once(n, timeout_sec=0.05)
                else:
                    serve_one(n, nav, out, command)
            except KeyboardInterrupt:  # второй SIGINT посреди итога шага: итог всё равно нужен оркестру
                if out.label is not None:
                    out.end(130)
                out.server(f"{ts()} SIGINT вне шага — сервер работает дальше")
    except ServerStop:
        out.server(f"{ts()} SERVER_STOP {a.token}")
    finally:
        rclpy.try_shutdown()
    return 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["serve"]:
        return serve(argv[1:])
    a = parse(argv)
    rclpy.init()
    n = route.Mon("shidi_building")
    rc = run_step(n, a, lambda: route.wait_ready(n))
    rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
