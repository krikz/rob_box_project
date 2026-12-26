"""proximity_guard_node (#4365, HIL 05.11): стоп держится, пока команда в twist_mux толкает в стену; SIGTERM — выход.

Нода собирается на заглушках rclpy (conftest); скан и одометрия — ``SimpleNamespace`` с полями сообщений.
"""

import math
import signal
import types
from pathlib import Path

import pytest

from rob_box_teleop import proximity as px
from rob_box_teleop import proximity_guard_node as guard

REPO = Path(__file__).resolve().parents[3]
CONFIG = REPO / "docker" / "main" / "config"
LIDAR = px.Mount(-0.171, 0.0, 0.0)  # крепление lslidar_n10 на РОББОКСе (HIL 05.11)
N = 720


@pytest.fixture
def node(node_params):
    node_params["footprint_file"] = str(CONFIG / "nav2" / "nav2_params.yaml")
    node_params["twist_mux_file"] = str(CONFIG / "twist_mux" / "twist_mux.yaml")
    n = guard.ProximityGuardNode()
    n._mount = LIDAR
    n.clock = 0.0
    n._now = lambda: n.clock
    return n


def wall_scan(x):
    """Скан lslidar: стена поперёк хода в ``x`` (base_footprint), шириной 2 м."""
    ranges = []
    for i in range(N):
        a = -math.pi + i * 2 * math.pi / N
        r = (x - LIDAR.x) / math.cos(a) if math.cos(a) > 1e-6 else math.inf
        ranges.append(r if abs(r * math.sin(a)) <= 1.0 else math.inf)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="laser"),
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=2 * math.pi / N,
        range_min=0.15,
        range_max=12.0,
    )


def odom(v, w=0.0):
    t = types.SimpleNamespace(linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=w))
    return types.SimpleNamespace(twist=types.SimpleNamespace(twist=t))


def twist(v):
    return types.SimpleNamespace(linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=0.0))


def subscription(n, topic):
    return dict(n.subscriptions)[topic]


def stops(n):
    return [pub for topic, pub in n.publishers if topic == guard.EMERGENCY_TOPIC][0].messages


def drive(n, seconds, v_odom, cmd, gap=0.18):
    """``seconds`` тактов по 0.05 с: скан со стеной в ``gap`` от носа, одометрия ``v_odom``, команда Nav2 ``cmd``."""
    for _ in range(round(seconds / 0.05)):
        n.clock += 0.05
        n._on_scan(wall_scan(n.body.x_max + gap))
        n._on_odom(odom(v_odom))
        if cmd is not None:
            subscription(n, "cmd_vel")(twist(cmd))
        n._on_tick()


def test_node_listens_to_every_twist_mux_input_but_its_own_emergency_output(node):
    topics = {t for t, _ in node.subscriptions}
    assert {"cmd_vel", "cmd_vel_joy", "cmd_vel_quest", "cmd_vel_web", "cmd_vel_voice"} <= topics
    assert guard.EMERGENCY_TOPIC not in topics


def test_stop_is_held_while_nav2_keeps_pushing_and_released_when_it_backs_off(node):
    drive(node, 0.1, 0.10, 0.10)  # въехал в 0.18 м — стоп
    assert node.tracker.stopping
    drive(node, 5.0, 0.0, 0.10)  # встал, Nav2 толкает 5 с
    assert node.tracker.stopping
    sent = len(stops(node))
    assert sent >= 100  # нулевой Twist шёл все 5 с на 20 Гц
    drive(node, 1.0, 0.0, -0.05)  # Nav2 сдаёт назад
    assert not node.tracker.stopping
    assert len(stops(node)) - sent <= 12  # отпустил за release_s (+ такт)


def test_without_a_command_the_stop_releases_after_stop_hold_like_before(node):
    drive(node, 0.1, 0.10, None)
    drive(node, 2.1, 0.0, None)
    assert not node.tracker.stopping


def test_new_thresholds_are_node_parameters(node_params):
    node_params.update(
        footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"),
        side_stop_m=0.05,
        spin_stop_min_m=0.07,
        spin_stop_base_m=0.03,
        spin_stop_per_radps=0.2,
        corridor_margin_m=0.03,
    )
    n = guard.ProximityGuardNode()
    assert (n.th.side_stop_m, n.th.corridor_margin_m) == (0.05, 0.03)
    assert (n.th.spin_stop_min_m, n.th.spin_stop_base_m, n.th.spin_stop_per_radps) == (0.07, 0.03, 0.2)
    assert guard._DEFAULTS["side_stop_m"] == px.Thresholds.side_stop_m  # умолчания — из одного места
    assert guard._DEFAULTS["spin_stop_per_radps"] == px.Thresholds.spin_stop_per_radps


# -- стоп по пути остановки (#7016) ------------------------------------------------------------------


def test_stop_path_numbers_are_node_parameters(node_params):
    """Выбег на полу поправит эти числа параметрами узла, без пересборки образа."""
    measured = {
        "reaction_s": 0.4,
        "brake_mps2": 0.7,
        "turn_brake_radps2": 2.0,
        "top_speed_mps": 0.9,
        "top_turn_radps": 1.5,
        "brake_margin_m": 0.06,
        "free_reach_m": 0.1,
    }
    node_params.update(footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"), **measured)
    n = guard.ProximityGuardNode()
    assert {name: getattr(n.th, name) for name in measured} == measured
    assert all(guard._DEFAULTS[name] == getattr(px.Thresholds, name) for name in measured)


def zone_lines(n):
    return [c.args[0] for c in n.get_logger().warning.call_args_list if "🛡️ зона " in c.args[0]]


def test_fast_stop_writes_the_stop_path_to_compare_with_the_tape_measure(node):
    drive(node, 0.1, 0.50, 0.50, gap=0.30)
    assert node.tracker.stopping
    (line,) = zone_lines(node)
    assert line.endswith("w=+0.00 рад/с; путь остановки 0.30 м и 0° с v=+0.50 м/с w=+0.00 рад/с")


def test_stop_path_in_the_log_is_counted_from_the_speed_the_command_will_reach(node):
    """Одометрия 0.30 м/с, стик до упора: за время, что стоп идёт до колёс, они разгонятся до 0.59."""
    drive(node, 0.1, 0.30, 1.0, gap=0.30)
    (line,) = zone_lines(node)
    assert "; v=+0.30 м/с" in line and line.endswith("с v=+0.59 м/с w=+0.00 рад/с")


def test_stop_path_in_the_log_tells_the_turn_in_degrees(node):
    node.clock = 0.05
    node._on_scan(wall_scan(node.body.x_max + 0.25))
    node._on_odom(odom(0.40, 1.0))
    node._on_tick()
    (line,) = zone_lines(node)
    assert line.endswith("; путь остановки 0.22 м и 29° с v=+0.40 м/с w=+1.00 рад/с")


def test_warning_and_ordinary_stop_say_nothing_about_the_stop_path(node):
    drive(node, 0.1, 0.50, 0.50, gap=0.38)
    drive(node, 0.1, 0.10, 0.10, gap=0.18)
    warned, stopped = zone_lines(node)
    assert "→ warn" in warned and "→ stop" in stopped
    assert "путь остановки" not in warned + stopped


def test_start_line_tells_how_far_the_guard_stops_at_speed(node):
    (line,) = [c.args[0] for c in node.get_logger().info.call_args_list if "зона корпуса" in c.args[0]]
    assert "по пути остановки: 0.35 м с 0.5 м/с, 0.93 м с 1.0" in line


def test_missing_twist_mux_file_disables_only_the_hold(node_params, tmp_path):
    node_params.update(
        footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"), twist_mux_file=str(tmp_path / "nope.yaml")
    )
    n = guard.ProximityGuardNode()
    assert list(n.mux.sources) == []
    assert "twist_mux" in str(n.get_logger().error.call_args)


def test_sigterm_interrupts_spin_like_ctrl_c():
    """HIL 05.11: ``docker stop proximity-guard`` → Exited (137) через 10 с — нода не выходила по SIGTERM."""
    old = signal.getsignal(signal.SIGTERM)
    try:
        guard.exit_on_sigterm()
        with pytest.raises(KeyboardInterrupt):
            signal.raise_signal(signal.SIGTERM)
    finally:
        signal.signal(signal.SIGTERM, old)


def test_start_script_runs_the_node_as_pid_1_not_through_ros2_run():
    script = (REPO / "docker" / "main" / "scripts" / "teleop" / "start_proximity_guard.sh").read_text(encoding="utf-8")
    assert "exec python3 -m rob_box_teleop.proximity_guard_node" in script
    assert "ros2 run" not in script.split("exec ", 1)[1]


# -- HIL: звук и голос защиты не уходят на настоящего робота (#4470) -----------------------------------
def _sound_msgs(n):
    return [pub for topic, pub in n.publishers if topic == guard.SOUND_TRIGGER_TOPIC][0].messages


def _hil_node(node_params, hil):
    node_params.update(
        footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"),
        twist_mux_file=str(CONFIG / "twist_mux" / "twist_mux.yaml"),
        hil_mute_alarm=hil,
    )
    n = guard.ProximityGuardNode()
    n._mount = LIDAR
    n.clock = 0.0
    n._now = lambda: n.clock
    return n


@pytest.fixture
def spoken(monkeypatch):
    said = []
    monkeypatch.setattr(guard.speech_client, "say", lambda node, utt, agent=None: said.append(utt.text))
    return said


def test_hil_mutes_sound_and_speech_but_keeps_lights_and_emergency_stop(node_params, spoken, monkeypatch):
    n = _hil_node(node_params, True)
    lights = []
    monkeypatch.setattr(guard.expression_client, "express", lambda *a, **kw: lights.append(kw["gesture"]))
    drive(n, 3.0, 0.10, 0.10)
    assert n.tracker.stopping and len(stops(n)) > 0  # безопасность не тронута
    assert lights  # мигалка осталась
    assert _sound_msgs(n) == [] and spoken == []  # писка и «Осторожно!» нет
    muted = [c for c in n.get_logger().info.call_args_list if "HIL" in str(c)]
    assert len(muted) == 1  # одна строка на вход в зону, без спама


def test_live_mode_still_beeps_and_speaks(node_params, spoken, monkeypatch):
    n = _hil_node(node_params, False)
    monkeypatch.setattr(guard.expression_client, "express", lambda *a, **kw: None)
    drive(n, 3.0, 0.10, 0.10)
    assert len(_sound_msgs(n)) >= 2 and spoken
    assert not [c for c in n.get_logger().info.call_args_list if "HIL" in str(c)]


def _node_from_env(node_params):
    node_params.update(footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"))
    return guard.ProximityGuardNode()


@pytest.mark.parametrize(
    "sim, guard_sound, muted",
    [
        ("true", "off", True),  # HIL + флаг off -> глушим
        ("true", "on", False),  # HIL, явно on -> звук есть
        ("true", None, True),  # HIL, флага нет -> умолчание off: глушим
        ("false", "off", False),  # боевой режим: флаг не действует
        (None, "off", False),
        (None, None, False),
    ],
)
def test_mute_only_in_hil_with_guard_sound_off(node_params, monkeypatch, sim, guard_sound, muted):
    for name, val in ((px.SIM_TIME_ENV, sim), (px.GUARD_SOUND_ENV, guard_sound)):
        monkeypatch.delenv(name, raising=False)
        if val is not None:
            monkeypatch.setenv(name, val)
    assert _node_from_env(node_params).hil_mute is muted


def test_hil_explicit_on_keeps_sound_and_speech(node_params, spoken, monkeypatch):
    n = _hil_node(node_params, False)  # явно HIL_GUARD_SOUND=on: hil_mute_alarm=False
    monkeypatch.setattr(guard.expression_client, "express", lambda *a, **kw: None)
    drive(n, 3.0, 0.10, 0.10)
    assert _sound_msgs(n) and spoken


def test_hil_default_mutes_sound_and_speech(node_params, spoken, monkeypatch):
    # HIL без явного флага: hil_mute_sound читает умолчание off
    monkeypatch.delenv(px.GUARD_SOUND_ENV, raising=False)
    monkeypatch.setenv(px.SIM_TIME_ENV, "true")
    node_params.update(
        footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"),
        twist_mux_file=str(CONFIG / "twist_mux" / "twist_mux.yaml"),
    )
    # hil_mute_alarm не передаём — нода берёт px.hil_mute_sound(os.environ)
    n = guard.ProximityGuardNode()
    n._mount = LIDAR
    n.clock = 0.0
    n._now = lambda: n.clock
    assert n.hil_mute is True
    lights = []
    monkeypatch.setattr(guard.expression_client, "express", lambda *a, **kw: lights.append(kw["gesture"]))
    drive(n, 3.0, 0.10, 0.10)
    assert n.tracker.stopping and len(stops(n)) > 0
    assert lights
    assert _sound_msgs(n) == [] and spoken == []


def test_split_hil_effects_filters_only_in_hil():
    effects = [px.Effect(px.EFFECT_LIGHTS, "a", 1), px.Effect(px.EFFECT_SOUND, "b"), px.Effect(px.EFFECT_SPEECH, "c")]
    kept, muted = px.split_hil_effects(effects, True)
    assert [e.kind for e in kept] == [px.EFFECT_LIGHTS]
    assert [e.kind for e in muted] == [px.EFFECT_SOUND, px.EFFECT_SPEECH]
    assert px.split_hil_effects(effects, False) == (effects, [])


def test_hil_overlay_and_script_pass_the_same_flag_to_proximity_guard():
    overlay = (REPO / "docker" / "main" / "compose.hil.yaml").read_text(encoding="utf-8")
    conf = (REPO / "scripts" / "hil" / "hil.conf").read_text(encoding="utf-8")
    assert "proximity-guard:\n    environment:\n      - USE_SIM_TIME=true" in overlay
    assert "HIL_GUARD_SOUND=${HIL_GUARD_SOUND:-off}" in overlay
    assert "HIL_GUARD_SOUND:=off}" in conf
    assert "proximity-guard" in (REPO / "scripts" / "hil" / "hil.sh").read_text(encoding="utf-8")


# -- #5301: TF нужен один раз -----------------------------------------------------------------------


def _mount_tf(x=-0.171, y=0.0):
    """Ответ ``lookup_transform``: поза лидара в base_footprint, без поворота."""
    transform = types.SimpleNamespace(
        translation=types.SimpleNamespace(x=x, y=y, z=0.48),
        rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    return types.SimpleNamespace(transform=transform)


@pytest.fixture
def fresh_node(node_params):
    """Нода сразу после старта: поза лидара ещё не взята, слушатель TF жив."""
    node_params["footprint_file"] = str(CONFIG / "nav2" / "nav2_params.yaml")
    node_params["twist_mux_file"] = str(CONFIG / "twist_mux" / "twist_mux.yaml")
    n = guard.ProximityGuardNode()
    n.clock = 0.0
    n._now = lambda: n.clock
    return n


def test_tf_listener_is_dropped_once_the_lidar_mount_is_known(fresh_node):
    """Поза лидара статическая: взяли — и /tf (109 сообщений в секунду) узлу больше не идёт."""
    n = fresh_node
    listener = n._tf_listener
    assert listener is not None and n._mount is None
    lookups = []

    def lookup(target, source, when):
        lookups.append((target, source))
        return _mount_tf()

    n._tf_buffer.lookup_transform = lookup
    n._on_scan(wall_scan(1.0))
    assert n._mount == px.Mount(-0.171, 0.0, 0.0)
    assert n._tf_listener is None
    assert n.destroyed_subscriptions == [listener.tf_sub, listener.tf_static_sub]

    # Дальше скан идёт по взятой позе: ни нового поиска, ни повторного снятия.
    n._on_scan(wall_scan(1.0))
    assert lookups == [(n.base_frame, "laser")]
    assert len(n.destroyed_subscriptions) == 2
    assert len(n._points) > 0


def test_tf_listener_stays_while_the_lidar_mount_is_unknown(fresh_node):
    """TF ещё нет — слушатель остаётся, скан отбрасывается, нода ждёт."""
    n = fresh_node
    listener = n._tf_listener

    def lookup(target, source, when):
        raise RuntimeError("нет цепочки base_footprint <- laser")

    n._tf_buffer.lookup_transform = lookup
    n._on_scan(wall_scan(1.0))
    assert n._mount is None
    assert n._tf_listener is listener
    assert "destroyed_subscriptions" not in n.__dict__
    assert len(n._points) == 0


# -- #6715: статический TF издан заново — позу лидара перечитать --------------------------------------


def _yawed_tf(yaw_deg, x=-0.171, y=0.0):
    """Ответ ``lookup_transform``: лидар повёрнут вокруг вертикали на ``yaw_deg``."""
    half = math.radians(yaw_deg) / 2.0
    transform = types.SimpleNamespace(
        translation=types.SimpleNamespace(x=x, y=y, z=0.48),
        rotation=types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
    )
    return types.SimpleNamespace(transform=transform)


def _settled(n):
    """Нода после старта: поза лидара взята (курс 0), слушатель TF снят."""
    n._tf_buffer.lookup_transform = lambda target, source, when: _mount_tf()
    n._on_scan(wall_scan(1.0))
    assert n._mount == px.Mount(-0.171, 0.0, 0.0) and n._tf_listener is None
    n.get_logger().warning.reset_mock()
    return n


def test_guard_keeps_a_latched_subscription_to_static_tf_only(fresh_node):
    """Подписка на /tf_static — защёлкнутая, как у издателя: иначе сообщение пересозданного RSP не придёт."""
    import sys

    qos = sys.modules["rclpy.qos"]
    assert "/tf_static" in dict(fresh_node.subscriptions) and "/tf" not in dict(fresh_node.subscriptions)
    assert qos.QoSProfile.call_args.kwargs["durability"] is qos.DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.QoSProfile.call_args.kwargs["reliability"] is qos.ReliabilityPolicy.RELIABLE


def test_reissued_static_tf_makes_the_guard_take_the_new_lidar_yaw(fresh_node):
    """Робот 21.12.2026: курс лидара в URDF −7,7°, RSP пересоздан — сторож берёт новую позу без перезапуска."""
    n = _settled(fresh_node)
    n._tf_buffer.lookup_transform = lambda target, source, when: _yawed_tf(-7.7)
    n.clock = 60.0
    subscription(n, "/tf_static")(object())
    assert n._mount.yaw == 0.0  # до следующего скана — прежняя поза
    n._on_scan(wall_scan(1.0))
    assert n._mount.yaw == pytest.approx(math.radians(-7.7))
    # Слушатель поднят на одно чтение и снова снят: /tf узлу по-прежнему не идёт.
    assert n._tf_listener is None and len(n.destroyed_subscriptions) == 4
    told = n.get_logger().warning.call_args[0][0]
    assert "изменилась" in told and "yaw=0.0° → x=-0.171 y=0.000 yaw=-7.7°" in told
    # Луч прямо по оси лидара (1,171 м) теперь ложится на 7,7° правее: (0,989; −0,157), а не (1,0; 0).
    ahead = n._points[int(abs(n._points - [0.989, -0.157]).sum(axis=1).argmin())]
    assert ahead == pytest.approx([0.989, -0.157], abs=0.01)


def test_old_mount_keeps_the_guard_seeing_until_the_new_one_is_read(fresh_node):
    """Новый TF ещё не дошёл: скан считается по прежней позе — сторож не слепнет и ждёт."""
    n = _settled(fresh_node)

    def not_yet(target, source, when):
        raise RuntimeError("буфер пуст")

    n._tf_buffer.lookup_transform = not_yet
    n.clock = 60.0
    subscription(n, "/tf_static")(object())
    n._on_scan(wall_scan(1.0))
    assert n._mount == px.Mount(-0.171, 0.0, 0.0) and len(n._points) > 0
    assert n._tf_listener is not None
    # Пустой буфер нового слушателя скан-другой — не отказ: молчим. Не пришёл за 2 с — говорим.
    assert not n.get_logger().warning.called
    n.clock = 62.5
    n._on_scan(wall_scan(1.0))
    assert "нет TF base_footprint ← laser" in n.get_logger().warning.call_args[0][0]
    assert n._mount == px.Mount(-0.171, 0.0, 0.0) and len(n._points) > 0
    n._tf_buffer.lookup_transform = lambda target, source, when: _yawed_tf(-7.7)
    n._on_scan(wall_scan(1.0))
    assert n._mount.yaw == pytest.approx(math.radians(-7.7)) and n._tf_listener is None


def test_same_mount_after_a_reissue_is_one_quiet_reading(fresh_node):
    """Статический TF издали заново без правки (перезапуск RSP, второй издатель): одно чтение, без тревоги."""
    n = _settled(fresh_node)
    n.clock = 60.0
    for _ in range(2):
        subscription(n, "/tf_static")(object())
    n._on_scan(wall_scan(1.0))
    assert not n.get_logger().warning.called
    assert len(n.destroyed_subscriptions) == 4
    n._on_scan(wall_scan(1.0))
    assert len(n.destroyed_subscriptions) == 4


def test_static_tf_sent_over_and_over_costs_one_reading_per_five_seconds(fresh_node):
    """Издатель шлёт /tf_static раз в секунду: слушатель TF не поднимается на каждом скане (#5301)."""
    n = _settled(fresh_node)
    for tick in range(1, 100):  # 9,9 с сканов по 10 Гц, статический TF перед каждым
        n.clock = tick * 0.1
        subscription(n, "/tf_static")(object())
        n._on_scan(wall_scan(1.0))
    # Первая поза в 0 с, перечитывания в 5,0 с — и всё: по два снятия подписок на чтение.
    assert len(n.destroyed_subscriptions) == 4


def test_static_tf_before_the_first_mount_asks_for_nothing_extra(fresh_node):
    """На старте слушатель и так жив: защёлкнутые сообщения до первой позы повторного чтения не заказывают."""
    n = fresh_node
    subscription(n, "/tf_static")(object())
    assert n._mount_reissued is False
    _settled(n)
    assert len(n.destroyed_subscriptions) == 2


def blind(n, seconds, cmd):
    """``seconds`` тактов без скана и одометрии (лидар или колёса замолчали), команда Nav2 ``cmd``."""
    for _ in range(round(seconds / 0.05)):
        n.clock += 0.05
        subscription(n, "cmd_vel")(twist(cmd))
        n._on_tick()


def test_blind_guard_stops_a_forward_command_until_scan_and_odometry_return(node):
    """#6456: на ходу пропали скан и одометрия — стоп держится, пока команда толкает вперёд и данных нет."""
    drive(node, 1.0, 0.10, 0.10, gap=2.0)  # едем, стена далеко — чисто
    assert not node.tracker.stopping
    sent = len(stops(node))
    blind(node, 1.0, 0.10)  # данных нет дольше STALE_S, Nav2 ведёт вперёд
    assert node.tracker.stopping
    assert len(stops(node)) > sent  # нулевой Twist в cmd_vel_emergency
    assert "#6456" in str(node.get_logger().error.call_args)
    drive(node, 2.5, 0.0, 0.10, gap=2.0)  # данные вернулись, впереди чисто — стоп отпущен
    assert not node.tracker.stopping


def test_blind_guard_lets_the_robot_back_off(node):
    drive(node, 1.0, 0.10, 0.10, gap=2.0)
    blind(node, 1.0, -0.10)
    assert not node.tracker.stopping


# -- стек сима: без мигалки, писка и голоса (#6629) -----------------------------------------------------------------


def test_without_alarm_outputs_only_the_stop_and_the_zone_log_remain(node_params, spoken, monkeypatch):
    """Сим: сообщений диалога в образе нет — узел не создаёт их издателей, тревога не уходит, стоп — как в бою."""
    prepared, lights = [], []
    monkeypatch.setattr(guard.expression_client, "prepare", lambda *a, **kw: prepared.append("expression"))
    monkeypatch.setattr(guard.speech_client, "prepare", lambda *a, **kw: prepared.append("speech"))
    monkeypatch.setattr(guard.expression_client, "express", lambda *a, **kw: lights.append(kw["gesture"]))
    node_params.update(
        footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"),
        twist_mux_file=str(CONFIG / "twist_mux" / "twist_mux.yaml"),
        alarm_outputs=False,
    )
    n = guard.ProximityGuardNode()
    n._mount = LIDAR
    n.clock = 0.0
    n._now = lambda: n.clock
    assert prepared == []
    assert guard.SOUND_TRIGGER_TOPIC not in {topic for topic, _ in n.publishers}
    drive(n, 3.0, 0.10, 0.10)
    assert n.tracker.stopping and len(stops(n)) > 0  # стоп — как в бою
    assert lights == [] and spoken == []  # мигалки и «Осторожно!» нет
    quiet = [c for c in n.get_logger().info.call_args_list if "alarm_outputs=false" in str(c)]
    assert len(quiet) == 2  # строка старта и одна строка на вход в зону, без спама


def test_alarm_outputs_are_on_by_default(node_params, monkeypatch):
    prepared = []
    monkeypatch.setattr(guard.expression_client, "prepare", lambda *a, **kw: prepared.append("expression"))
    monkeypatch.setattr(guard.speech_client, "prepare", lambda *a, **kw: prepared.append("speech"))
    node_params.update(footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"))
    n = guard.ProximityGuardNode()
    assert n.alarm_outputs is True
    assert prepared == ["expression", "speech"]
    assert guard.SOUND_TRIGGER_TOPIC in {topic for topic, _ in n.publishers}


def test_without_the_dialog_core_the_guard_runs_only_with_alarm_outputs_off(node_params, monkeypatch):
    """Ядро диалога (rob_box_core по пину) в образе сима не стоит: без тревоги узел живёт, с тревогой — не стартует."""
    monkeypatch.setattr(guard, "_CORE_MISSING", ImportError("No module named 'rob_box_core'"))
    node_params.update(footprint_file=str(CONFIG / "nav2" / "nav2_params.yaml"), alarm_outputs=False)
    assert guard.ProximityGuardNode().alarm_outputs is False
    node_params.update(alarm_outputs=True)
    with pytest.raises(RuntimeError, match="rob_box_core"):
        guard.ProximityGuardNode()


# -- одометрия отводом: такт забирает последнее сообщение, свежесть — по штампу приёма (нагрузка Main, 22.12) ------


class FakeTap:
    """Отвод одометрии: пары (сообщение, штамп приёма rmw в нс системных часов), отдаёт накопленное и забывает."""

    def __init__(self):
        self.queue = []

    def take(self, limit=200):
        taken, self.queue = self.queue[:limit], self.queue[limit:]
        return taken


def odom_vw(v, w):
    t = types.SimpleNamespace(linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=w))
    return types.SimpleNamespace(twist=types.SimpleNamespace(twist=t))


def twist_vw(v, w):
    return types.SimpleNamespace(linear=types.SimpleNamespace(x=v), angular=types.SimpleNamespace(z=w))


@pytest.fixture
def tapped(node):
    """Узел с отводом одометрии; системные часы (штампы rmw) идут вместе с часами узла."""
    node._odom_tap = FakeTap()
    node.wall = 1000.0
    node._wall_ns = lambda: round(node.wall * 1e9)
    return node


def tapped_tick(n, gap, v=None, w=0.0, received_ago=0.01, cmd=None, dt=0.05):
    """Такт: скан со стеной в ``gap`` от носа; одометрия ``v``/``w`` в отвод, пришла ``received_ago`` с назад."""
    n.clock += dt
    n.wall += dt
    n._on_scan(wall_scan(n.body.x_max + gap))
    if v is not None:
        n._odom_tap.queue.append((odom_vw(v, w), round((n.wall - received_ago) * 1e9)))
    if cmd is not None:
        subscription(n, "cmd_vel")(cmd)
    n._on_tick()


def test_the_live_node_reads_wheel_odometry_through_a_tap_not_a_subscription(node):
    # Заглушки тестов дают отвод (группа обратных вызовов есть): подписка в группе, которую исполнитель не исполняет.
    assert node._odom_tap is not None
    args, kwargs = node.subscription_options["/diff_drive_controller/odom"]
    assert kwargs["callback_group"].can_execute(None) is False


def test_tick_takes_the_last_odometry_message_before_deciding(tapped):
    tapped._odom_tap.queue = [(odom_vw(0.0, 0.0), None), (odom_vw(0.12, -0.3), None)]
    tapped._take_odometry()
    assert tapped._vel == (0.12, -0.3)
    assert tapped._odom_tap.queue == []


def test_blind_counts_from_when_the_last_odometry_message_was_received(tapped):
    """#6456 через отвод: одометрия замолчала — «вслепую» через 0,5 с от ПРИЁМА последнего сообщения."""
    for _ in range(10):
        tapped_tick(tapped, gap=2.0, v=0.0)
    assert not tapped._blind_logged
    for _ in range(9):  # 0,45 с без одометрии (+0,01 с, что она шла до такта) — ещё зрячий
        tapped_tick(tapped, gap=2.0)
    assert not tapped._blind_logged
    for _ in range(2):  # 0,55 с
        tapped_tick(tapped, gap=2.0)
    assert tapped._blind_logged
    assert "#6456" in str(tapped.get_logger().error.call_args)


@pytest.mark.parametrize("scan_first", [True, False])
def test_the_first_tick_says_whether_the_zone_is_guarded(tapped, scan_first):
    """Набор №22: скан и одометрия пришли раньше первого такта, смены состояния не было — и журнал молчал. Дальше, как
    раньше, пишется только смена."""
    log = tapped.get_logger()
    log.info.reset_mock()
    log.error.reset_mock()
    if not scan_first:
        tapped._on_tick()
        assert "НЕ контролируется" in str(log.error.call_args)
    for _ in range(5):
        tapped_tick(tapped, gap=2.0, v=0.0)
    said = [str(call) for call in log.info.call_args_list if "зона под контролем" in str(call)]
    assert len(said) == 1 and log.error.call_count == (0 if scan_first else 1)


def test_an_old_message_taken_by_the_tick_is_not_fresh(tapped):
    # Сообщение пришло за 0,4 с до такта (такт простоял): через 0,15 с без новых — уже вслепую. По времени такта
    # (0,15 с) узел считал бы одометрию свежей ещё 0,35 с.
    for _ in range(5):
        tapped_tick(tapped, gap=2.0, v=0.0)
    tapped_tick(tapped, gap=2.0, v=0.0, received_ago=0.4)
    assert not tapped._blind_logged
    for _ in range(3):
        tapped_tick(tapped, gap=2.0)
    assert tapped._blind_logged


def test_stop_at_the_wall_comes_on_the_tick_the_odometry_is_taken(tapped):
    # «В движении» (|v| > 0,03) — по той скорости, что такт только что забрал: стоп в тот же такт, что и подпиской.
    direct = guard.ProximityGuardNode()
    direct._mount, direct.clock = LIDAR, 0.0
    direct._now = lambda: direct.clock
    for step in range(20):
        tapped_tick(tapped, gap=0.18, v=0.10, cmd=twist(0.10))
        direct.clock += 0.05
        direct._on_scan(wall_scan(direct.body.x_max + 0.18))
        direct._on_odom(odom(0.10))
        subscription(direct, "cmd_vel")(twist(0.10))
        direct._on_tick()
        assert tapped.tracker.stopping == direct.tracker.stopping, step
    assert tapped.tracker.stopping


def test_spin_threshold_sees_the_turn_rate_taken_on_this_tick(tapped):
    # #6783: порог разворота max(0,05; 0,02 + 0,13·|w|) — по |w| последнего сообщения, а не прошлого такта.
    tapped_tick(tapped, gap=2.0, v=0.0, w=0.0)
    tapped_tick(tapped, gap=2.0, v=0.0, w=0.3, cmd=twist_vw(0.0, 0.3))
    assert tapped._vel == (0.0, 0.3)


def test_receive_stamp_in_other_clocks_is_said_once_in_the_log(tapped):
    # Штамп приёма на 30 с «старше» системных часов: узел вслепую (безопасно) и говорит, почему (ревью #6910).
    tapped_tick(tapped, gap=2.0, v=0.0, received_ago=30.0)
    assert "часы rmw не системные" in str(tapped.get_logger().warning.call_args)
    assert tapped.get_logger().warning.call_args.kwargs.get("throttle_duration_sec") == 10.0
    tapped.get_logger().warning.reset_mock()
    tapped_tick(tapped, gap=2.0, v=0.0, received_ago=0.01)
    assert "часы rmw" not in str(tapped.get_logger().warning.call_args)
