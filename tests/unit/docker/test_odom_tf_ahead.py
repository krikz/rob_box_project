"""Узел поправки ``icp_odom → odom`` со штампом «сейчас + δ» (#6302, Lyrical) — логика без ROS.

Nav2 1.5 ждёт звено ``icp_odom → odom`` на штамп позы робота, а ``icp_odometry`` шлёт его со штампом скана, с
отставанием одометрии (#5315): контур управления в симе Lyrical шёл 4,7 Гц вместо 20 (доска KEK 19.12.2026).
``docker/main/scripts/rtabmap/odom_tf_ahead.py`` шлёт ту же поправку со штампом «сейчас + δ». Здесь проверяется:

* поправка считается как в ``OdometryROS`` (rtabmap_ros): ``поза base в icp_odom`` × обратная ``odom → base``;
* узел молчит, пока поправки не было, когда одометрия устарела, потерялась (пустая поза) или часы ушли назад —
  мёртвую одометрию он не маскирует свежим TF;
* сообщение одометрии ждёт TF колёс на свой штамп, но не дольше срока устаревания;
* штамп отправки — часы узла + δ, а δ не короче периода отправки.

Связка со стартовым скриптом, сторожем процессов и healthcheck — в ``test_rtabmap_process_guard.py``.
"""

from __future__ import annotations

import importlib.util
import math
import random
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "docker" / "main" / "scripts" / "rtabmap" / "odom_tf_ahead.py"
_spec = importlib.util.spec_from_file_location("odom_tf_ahead", SCRIPT)
tf_ahead = importlib.util.module_from_spec(_spec)
sys.modules["odom_tf_ahead"] = tf_ahead  # dataclass ищет свой модуль в sys.modules
_spec.loader.exec_module(tf_ahead)
Transform = tf_ahead.Transform

NANO = 1_000_000_000


def planar(x: float, y: float, yaw_deg: float) -> "Transform":
    half = math.radians(yaw_deg) / 2.0
    return Transform(x, y, 0.0, 0.0, 0.0, math.sin(half), math.cos(half))


def random_transform(rng: random.Random) -> "Transform":
    q = [rng.uniform(-1.0, 1.0) for _ in range(4)]
    norm = math.sqrt(sum(value * value for value in q))
    return Transform(*(rng.uniform(-5.0, 5.0) for _ in range(3)), *(value / norm for value in q))


def assert_same(first: "Transform", second: "Transform", tolerance: float = 1e-9) -> None:
    assert abs(first.x - second.x) < tolerance and abs(first.y - second.y) < tolerance
    assert abs(first.z - second.z) < tolerance
    # q и -q — одна и та же ориентация
    dot = first.qx * second.qx + first.qy * second.qy + first.qz * second.qz + first.qw * second.qw
    assert abs(abs(dot) - 1.0) < tolerance, (first, second)


# ── Математика поправки ──────────────────────────────────────────────────────


def test_correction_times_wheel_pose_gives_the_odometry_pose() -> None:
    rng = random.Random(6302)
    for _ in range(200):
        odometry, wheel = random_transform(rng), random_transform(rng)
        link = tf_ahead.correction(odometry, wheel)
        # icp_odom → odom → base_footprint обязан дать позу base в icp_odom — ровно то, что сказала одометрия.
        assert_same(tf_ahead.compose(link, wheel), odometry)
        assert abs(link.quaternion_norm() - 1.0) < 1e-12


def test_planar_correction_matches_hand_calculation() -> None:
    # Колёса насчитали 1 м прямо, лидар — 1 м прямо и поворот на 10°: поправка — поворот на 10° вокруг начала.
    link = tf_ahead.correction(planar(1.0, 0.0, 10.0), planar(1.0, 0.0, 0.0))
    yaw = math.degrees(2.0 * math.atan2(link.qz, link.qw))
    assert abs(yaw - 10.0) < 1e-9
    # Перенос поправки: P·W⁻¹ = (1,0,10°)·(-1,0,0°) → (1 - cos10°, -sin10°)
    assert abs(link.x - (1.0 - math.cos(math.radians(10.0)))) < 1e-9
    assert abs(link.y - (-math.sin(math.radians(10.0)))) < 1e-9


def test_inverse_undoes_compose() -> None:
    rng = random.Random(5315)
    for _ in range(100):
        pose = random_transform(rng)
        assert_same(tf_ahead.compose(pose, tf_ahead.inverse(pose)), Transform())


# ── Состояние узла ───────────────────────────────────────────────────────────


class Wheels:
    """Подставной TF колёс: поза ``odom → base`` на штамп; ``None`` — TF на штамп ещё не дошёл."""

    def __init__(self) -> None:
        self.known_until_ns = 0
        self.pose = planar(0.5, 0.0, 0.0)
        self.asked = []

    def __call__(self, target: str, source: str, stamp_ns: int):
        self.asked.append((target, source, stamp_ns))
        return self.pose if stamp_ns <= self.known_until_ns else None


def make_relay(wheels: Wheels, **kwargs):
    log = []
    relay = tf_ahead.Relay("odom", wheels, log=log.append, **kwargs)
    return relay, log


def seconds(value: float) -> int:
    return int(round(value * NANO))


LIDAR = planar(0.6, 0.05, 2.0)


def test_silent_until_the_first_correction() -> None:
    wheels = Wheels()
    relay, _log = make_relay(wheels)
    assert relay.tick(seconds(100.0)) is None


def test_sends_the_correction_with_the_stamp_ahead_of_the_node_clock() -> None:
    wheels = Wheels()
    wheels.known_until_ns = seconds(100.0)
    relay, log = make_relay(wheels)
    relay.on_odometry(seconds(99.9), "icp_odom", "base_footprint", LIDAR, 0.01)
    frames, stamp_ns, value = relay.tick(seconds(100.0))
    assert frames == ("icp_odom", "odom")
    assert stamp_ns == seconds(100.1)  # часы узла + 0,1 с, а не штамп скана + 0,1 с
    assert_same(value, tf_ahead.correction(LIDAR, wheels.pose))
    # Поза колёс — на штамп сообщения одометрии, кадр корпуса — из сообщения.
    assert wheels.asked[-1] == ("odom", "base_footprint", seconds(99.9))
    # Та же поправка уходит каждый такт, пока одометрия свежая.
    _frames, stamp_ns, _value = relay.tick(seconds(100.05))
    assert stamp_ns == seconds(100.15)
    assert any("шлю icp_odom → odom" in line for line in log)


def test_odometry_waits_for_the_wheel_tf_on_its_stamp() -> None:
    wheels = Wheels()
    wheels.known_until_ns = seconds(99.8)  # TF колёс ещё не дошёл до штампа скана
    relay, _log = make_relay(wheels)
    relay.on_odometry(seconds(99.9), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(100.0)) is None
    wheels.known_until_ns = seconds(100.0)
    assert relay.tick(seconds(100.05)) is not None


def test_odometry_whose_wheel_tf_never_comes_is_dropped_after_the_stale_time() -> None:
    wheels = Wheels()
    relay, _log = make_relay(wheels, stale_s=1.0)
    relay.on_odometry(seconds(99.9), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(101.0)) is None
    assert relay.pending is None  # старше срока — выброшено
    wheels.known_until_ns = seconds(200.0)
    assert relay.tick(seconds(101.05)) is None


def test_goes_silent_when_the_odometry_gets_stale_and_resumes_with_new_odometry() -> None:
    wheels = Wheels()
    wheels.known_until_ns = seconds(1000.0)
    relay, log = make_relay(wheels, stale_s=1.0)
    relay.on_odometry(seconds(100.0), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(100.9)) is not None
    # Одометрия встала: дольше 1 с нет нового скана — звено не обновляется, Nav2 видит отказ.
    assert relay.tick(seconds(101.1)) is None
    assert any("молчу: новой одометрии нет" in line for line in log)
    relay.on_odometry(seconds(101.2), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(101.3)) is not None


@pytest.mark.parametrize(
    "pose, covariance",
    [
        (Transform(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0),  # пустая поза OdometryROS: нулевой кватернион
        (LIDAR, 9999.0),  # BAD_COVARIANCE
    ],
)
def test_lost_odometry_silences_the_link_at_once(pose, covariance) -> None:
    wheels = Wheels()
    wheels.known_until_ns = seconds(1000.0)
    relay, log = make_relay(wheels)
    relay.on_odometry(seconds(100.0), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(100.05)) is not None
    relay.on_odometry(seconds(100.1), "icp_odom", "base_footprint", pose, covariance)
    assert relay.tick(seconds(100.15)) is None  # без ожидания срока устаревания
    assert any("одометрия потерялась" in line for line in log)


def test_clock_jump_back_resets_the_state() -> None:
    wheels = Wheels()
    wheels.known_until_ns = seconds(1000.0)
    relay, log = make_relay(wheels)
    relay.on_odometry(seconds(500.0), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(500.05)) is not None
    # Сброс сима: часы /clock начались заново.
    assert relay.tick(seconds(3.0)) is None
    assert any("часы ушли назад" in line for line in log)
    relay.on_odometry(seconds(3.1), "icp_odom", "base_footprint", LIDAR, 0.01)
    assert relay.tick(seconds(3.2)) is not None


def test_old_and_repeated_odometry_does_not_replace_the_newer_correction() -> None:
    wheels = Wheels()
    wheels.known_until_ns = seconds(1000.0)
    relay, _log = make_relay(wheels)
    relay.on_odometry(seconds(100.0), "icp_odom", "base_footprint", LIDAR, 0.01)
    relay.tick(seconds(100.05))
    relay.on_odometry(seconds(99.5), "icp_odom", "base_footprint", planar(9.0, 9.0, 90.0), 0.01)
    relay.on_odometry(seconds(100.0), "icp_odom", "base_footprint", planar(9.0, 9.0, 90.0), 0.01)
    _frames, _stamp, value = relay.tick(seconds(100.1))
    assert_same(value, tf_ahead.correction(LIDAR, wheels.pose))


def test_waits_for_the_sim_clock() -> None:
    wheels = Wheels()
    relay, _log = make_relay(wheels)
    assert relay.tick(0) is None  # use_sim_time: до первого /clock часы узла стоят на нуле


# ── Ключи и имя процесса ─────────────────────────────────────────────────────


def test_ahead_must_cover_the_send_period() -> None:
    # δ короче периода — между отправками звена на «сейчас» нет, и Nav2 снова ждёт.
    with pytest.raises(SystemExit):
        tf_ahead.main(["run", "--ahead", "0.02", "--rate", "20"])
    assert tf_ahead.DEFAULT_AHEAD_S * tf_ahead.DEFAULT_RATE_HZ >= 1.0
    assert tf_ahead.DEFAULT_STALE_S >= 1.0  # на роботе отставание одометрии доходило до 0,64 с (#5315)


@pytest.mark.skipif(sys.platform != "linux", reason="comm — это Linux /proc")
def test_process_name_is_what_the_guard_and_the_healthcheck_look_for() -> None:
    code = (
        "import importlib.util, sys;"
        f"spec = importlib.util.spec_from_file_location('m', {str(SCRIPT)!r});"
        "m = importlib.util.module_from_spec(spec); sys.modules['m'] = m; spec.loader.exec_module(m);"
        "m.set_process_name(); print(open('/proc/self/comm').read().strip())"
    )
    name = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout.strip()
    assert name == tf_ahead.PROCESS_NAME == "odom_tf_ahead"


# ── Проба на плате ───────────────────────────────────────────────────────────


def test_probe_summary_accepts_the_node_link_and_measures_the_odometry_lag() -> None:
    link = [(seconds(100.0 + i * 0.05), seconds(100.1 + i * 0.05), planar(0.3, -0.1, 5.0)) for i in range(100)]
    odometry = [(seconds(100.0 + i * 0.1), seconds(100.0 + i * 0.1 - 0.15)) for i in range(50)]
    result = tf_ahead.summarize_probe(link, odometry, 5.0)
    assert result["ok"] is True
    assert result["link_rate_hz"] == 20.0
    assert result["link_lead"]["median_ms"] == 100.0 and result["link_samples_behind_now"] == 0
    assert result["odometry_lag"]["median_ms"] == 150.0
    assert result["odometry_lag_share"] == {"over_300ms": 0.0, "over_1000ms": 0.0}
    assert result["last_correction"] == {"x": 0.3, "y": -0.1, "yaw_deg": 5.0}


def test_probe_summary_counts_the_share_of_odometry_older_than_the_stuck_and_stale_thresholds() -> None:
    # Порог «упёрся» (#6411) — 0,3 с, тишина узла — 1 с: доля, а не только p95 и max (просьба Штурмана, 20.12).
    link = [(seconds(100.0 + i * 0.05), seconds(100.1 + i * 0.05), Transform()) for i in range(100)]
    lags = [0.15] * 16 + [0.45] * 3 + [1.2]
    odometry = [(seconds(100.0 + i * 0.1), seconds(100.0 + i * 0.1 - lag)) for i, lag in enumerate(lags)]
    result = tf_ahead.summarize_probe(link, odometry, 5.0)
    assert result["odometry_lag_share"] == {"over_300ms": 0.2, "over_1000ms": 0.05}
    assert tf_ahead.summarize_probe(link, [], 5.0)["odometry_lag_share"] == {}


def test_probe_summary_flags_a_second_publisher_with_the_scan_stamp() -> None:
    # icp_odometry шлёт своё звено (publish_tf_odom не выключен): выборки со штампом позади — отказ.
    link = [(seconds(100.0 + i * 0.05), seconds(100.1 + i * 0.05), Transform()) for i in range(100)]
    link += [(seconds(100.0 + i * 0.1), seconds(100.0 + i * 0.1 - 0.15), Transform()) for i in range(50)]
    odometry = [(seconds(100.0 + i * 0.1), seconds(100.0 + i * 0.1 - 0.15)) for i in range(50)]
    result = tf_ahead.summarize_probe(link, odometry, 5.0)
    assert result["ok"] is False and result["link_samples_behind_now"] == 50


def test_probe_summary_fails_without_the_link_or_the_odometry() -> None:
    assert tf_ahead.summarize_probe([], [(1, 1)], 5.0)["ok"] is False
    link = [(seconds(100.0 + i * 0.05), seconds(100.1 + i * 0.05), Transform()) for i in range(100)]
    assert tf_ahead.summarize_probe(link, [], 5.0)["ok"] is False


# ─── Поза колёс без tf2 (4.1 второго захода: узел ел 19 % ядра, разбирая весь /tf) ──────────────────────────────

def yaw_deg(t: "Transform") -> float:
    return math.degrees(2.0 * math.atan2(t.qz, t.qw))


def test_wheel_track_interpolates_between_two_samples_like_tf2() -> None:
    track = tf_ahead.WheelTrack("odom")
    track.add("odom", "base_footprint", seconds(10.0), planar(0.0, 0.0, 0.0))
    track.add("odom", "base_footprint", seconds(10.1), planar(1.0, 0.2, 90.0))
    middle = track.lookup("odom", "base_footprint", seconds(10.05))
    assert middle.x == pytest.approx(0.5) and middle.y == pytest.approx(0.1)
    assert yaw_deg(middle) == pytest.approx(45.0, abs=1e-6)
    assert track.lookup("odom", "base_footprint", seconds(10.1)) == planar(1.0, 0.2, 90.0)


def test_wheel_track_does_not_extrapolate_and_ignores_other_frames() -> None:
    track = tf_ahead.WheelTrack("odom")
    track.add("odom", "base_footprint", seconds(10.0), planar(0.0, 0.0, 0.0))
    track.add("icp_odom", "odom", seconds(10.0), planar(5.0, 0.0, 0.0))  # своё же звено поправки — не колёса
    track.add("/odom", "/base_footprint", seconds(10.1), planar(1.0, 0.0, 0.0))  # ведущий «/», как терпит tf2
    assert track.lookup("odom", "base_footprint", seconds(9.99)) is None
    assert track.lookup("odom", "base_footprint", seconds(10.11)) is None
    assert track.lookup("icp_odom", "odom", seconds(10.0)) is None
    assert track.lookup("odom", "base_link", seconds(10.05)) is None


def test_wheel_track_keeps_the_cache_window_and_takes_late_samples_in_order() -> None:
    track = tf_ahead.WheelTrack("odom", cache_s=1.0)
    for step in range(30):
        track.add("odom", "base_footprint", seconds(10.0 + 0.1 * step), planar(0.1 * step, 0.0, 0.0))
    assert track.lookup("odom", "base_footprint", seconds(11.0)) is None  # старше секунды от последней — выброшено
    track.add("odom", "base_footprint", seconds(12.75), planar(9.0, 0.0, 0.0))  # опоздавшая выборка встаёт по штампу
    assert track.lookup("odom", "base_footprint", seconds(12.75)).x == pytest.approx(9.0)
    assert track.lookup("odom", "base_footprint", seconds(12.725)).x == pytest.approx(5.85)  # 2,7 … 9,0


def test_wheel_track_feeds_the_relay_like_the_tf_lookup_did() -> None:
    track = tf_ahead.WheelTrack("odom")
    wheel = planar(0.4, -0.1, 10.0)
    track.add("odom", "base_footprint", seconds(99.9), wheel)
    track.add("odom", "base_footprint", seconds(100.1), wheel)
    relay = tf_ahead.Relay("odom", track.lookup, log=lambda _text: None)
    relay.on_odometry(seconds(100.0), "icp_odom", "base_footprint", LIDAR, 0.01)
    frames, stamp_ns, value = relay.tick(seconds(100.2))
    assert frames == ("icp_odom", "odom") and stamp_ns == seconds(100.3)
    expected = tf_ahead.correction(LIDAR, wheel)
    assert value.x == pytest.approx(expected.x) and yaw_deg(value) == pytest.approx(yaw_deg(expected))


def test_node_takes_the_wheel_pose_from_the_wheel_odometry_topic_by_default() -> None:
    source = SCRIPT.read_text(encoding="utf-8")
    assert tf_ahead.DEFAULT_WHEEL_ODOM_TOPIC == "/diff_drive_controller/odom"
    assert "TransformListener(" not in source and "Buffer(" not in source
    start = (ROOT / "docker" / "main" / "scripts" / "rtabmap" / "start_rtabmap.sh").read_text(encoding="utf-8")
    assert 'TF_AHEAD_ARGS+=(--wheel-odom-topic "${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}")' in start
    assert 'off) TF_AHEAD_ARGS+=(--wheel-odom-topic "")' in start
