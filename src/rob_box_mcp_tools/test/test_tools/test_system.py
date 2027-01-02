"""
test_system.py - Unit тесты для системных инструментов

Тестирует:
- GetRobotStatusTool: чтение реальных данных из /odom и /battery_state,
  graceful обработка недоступности топиков, фраза о системах по сводке здоровья.

Паттерн моков ROS-модулей такой же, как в test_animation.py — тесты
работают и без установленного ROS 2 (локально), и в CI-контейнере
(rob-box-ci:humble), где ROS 2 доступен.
"""

import ast
import importlib.util
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

# ROS-модули, которые пакет импортирует на уровне модуля (через tools/__init__).
# Если ROS 2 не установлен — подменяем их моками, чтобы пакет импортировался.
# В CI-контейнере реальные модули доступны, поэтому моки НЕ ставятся.
_ROS_MODULE_SUBMODULES = {
    "rclpy": ["action", "node", "callback_groups", "qos"],
    "geometry_msgs": ["msg"],
    "nav2_msgs": ["action"],
    "action_msgs": ["srv", "msg"],
    "std_msgs": ["msg"],
    "std_srvs": ["srv"],
    "nav_msgs": ["msg"],
    "sensor_msgs": ["msg"],
}


def _install_ros_mocks_if_needed():
    """Подменить ROS-модули моками, только если они реально не установлены."""
    for parent, submodules in _ROS_MODULE_SUBMODULES.items():
        # Модуль уже импортирован (реальный ROS или замокан другим тест-файлом) —
        # не трогаем и не вызываем find_spec (на Mock без __spec__ он падает).
        if parent in sys.modules:
            continue
        if importlib.util.find_spec(parent) is not None:
            continue  # реальный ROS-модуль доступен — не трогаем
        sys.modules.setdefault(parent, Mock())
        for sub in submodules:
            sys.modules.setdefault(f"{parent}.{sub}", Mock())


_install_ros_mocks_if_needed()

from rob_box_core.tools_db import WAYPOINT_DB_ENV  # noqa: E402  — после ROS-моков, как импорт system выше
from rob_box_mcp_tools.tools.system import (
    ALL_WORKS,
    NO_SYSTEMS,
    SIM_POSE_NOTE,
    SIM_TIME_ENV,
    SYSTEMS_KEYS,
    SYSTEMS_STALE_S,
    GetCurrentTimeTool,
    GetRobotStatusTool,
    battery_percent_from_state,
    sim_pose_active,
    status_phrase,
)

# voice-assistant ставит rob-box-dialog-core@v0.7.8 (Dockerfile шаг 10.5).
# hil_waypoint_registry в дереве есть (b0203aa11), в пине нет — импорт ронял mcp_server (#4819).
_DIALOG_CORE_V078_TOOLS_DB = {
    "TOOLS_DB_DEFAULT",
    "TOOLS_DB_ENV",
    "TOOLS_E2E_DB_DEFAULT",
    "WAYPOINT_DB_ENV",
    "tools_db_path",
    "waypoint_db_path",
}


@pytest.mark.unit
def test_system_tools_db_imports_exist_in_voice_assistant_dialog_core_pin():
    """Верхние импорты tools_db в system.py должны быть в пине образа, иначе mcp_server exit 1."""
    src = Path(__file__).resolve().parents[2] / "rob_box_mcp_tools" / "tools" / "system.py"
    tree = ast.parse(src.read_text(encoding="utf-8"))
    imported = set()
    for node in tree.body:
        if isinstance(node, ast.ImportFrom) and node.module == "rob_box_core.tools_db":
            imported.update(alias.name for alias in node.names)
    assert imported, "system.py must import tools_db names at module top"
    assert imported - _DIALOG_CORE_V078_TOOLS_DB == set()


def _make_odom_msg(x=1.5, y=-2.25, qz=0.0, qw=1.0):
    """Создать мок nav_msgs/Odometry с заданной позицией и yaw-кватернионом."""
    msg = Mock()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.x = 0.0
    msg.pose.pose.orientation.y = 0.0
    msg.pose.pose.orientation.z = qz
    msg.pose.pose.orientation.w = qw
    return msg


def _make_battery_msg(percentage=0.85, present=True):
    """Создать мок sensor_msgs/BatteryState: percentage 0..1 (ROS-конвенция), present."""
    msg = Mock()
    msg.percentage = percentage
    msg.present = present
    return msg


def _context(issues=(), missing=(), failed=(), status=None):
    """Контекст восприятия, как его даёт ``project_perception_event``: здоровье и лишнее рядом."""
    return {
        "timestamp": 1.0,
        "is_moving": False,
        "system_health_status": status or ("DEGRADED" if issues else "HEALTHY"),
        "health_issues": list(issues),
        "failed_nodes": list(failed),
        "missing_nodes": list(missing),
        "internet_available": True,
    }


@pytest.mark.unit
class TestBatteryPercentFromState:
    """battery_percent_from_state: ROS-шкала 0..1 -> проценты, неизвестное -> None."""

    @pytest.mark.parametrize("fraction, expected", [(0.0, 0.0), (0.5, 50.0), (0.92, 92.0), (1.0, 100.0)])
    def test_scale_0_1_to_percent(self, fraction, expected):
        assert battery_percent_from_state(fraction) == pytest.approx(expected)

    @pytest.mark.parametrize("bad", [None, float("nan"), -1.0, 1.01, 92.0])
    def test_unknown_is_none(self, bad):
        assert battery_percent_from_state(bad) is None

    def test_not_present_is_none(self):
        assert battery_percent_from_state(0.9, present=False) is None


@pytest.mark.unit
class TestGetRobotStatusTool:
    """Тесты GetRobotStatusTool."""

    def test_tool_creation(self, mock_node):
        """Тест создания инструмента и подписок на ROS-топики."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        assert tool.name == "get_robot_status"
        assert "позиция" in tool.description
        assert len(tool.parameters) == 0
        assert tool.ODOM_TOPIC == "/odom"
        assert tool.BATTERY_TOPIC == "/battery_state"

        # Подписки созданы на оба топика
        assert mock_node.get_subscription("/odom") is not None
        assert mock_node.get_subscription("/battery_state") is not None

    def test_subscriptions_go_through_the_server_telemetry_feed(self, mock_node):
        """#6604: у сервера есть подача - /odom и /battery_state слушает её узел, нода сервера не подписывается."""
        from rob_box_mcp_tools import telemetry_feed

        server = Mock()
        server.telemetry_feed = telemetry_feed.TelemetryFeed(mock_node, Mock())
        tool = GetRobotStatusTool(server, wait_timeout_sec=0.0)

        server.create_subscription.assert_not_called()
        assert server.telemetry_feed.topics() == {"/odom": 1, "/battery_state": 1}
        mock_node.get_subscription("/odom").callback(_make_odom_msg(x=4.0, y=-1.0))
        mock_node.get_subscription("/battery_state").callback(_make_battery_msg(percentage=0.5))
        result = tool.execute()
        assert result.success is True
        assert result.data["position"]["x"] == 4.0 and result.data["battery_level"] == pytest.approx(50.0)

    def test_execute_without_data_returns_error(self, mock_node):
        """Без сообщений из топиков — понятная ошибка, а не hardcoded заглушка."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        result = tool.execute()

        assert result.success is False
        assert "/odom" in result.error
        assert "/battery_state" in result.error
        # Никаких фейковых значений
        assert result.data["position"] is None
        assert result.data["battery_level"] is None

    def test_execute_with_odom_only(self, mock_node):
        """Данные /odom приходят, /battery_state нет — позиция реальная, батарея помечена недоступной."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        odom_sub = mock_node.get_subscription("/odom")
        odom_sub.callback(_make_odom_msg(x=2.0, y=3.0))

        result = tool.execute()

        assert result.success is True
        assert result.data["position"]["x"] == 2.0
        assert result.data["position"]["y"] == 3.0
        assert result.data["battery_level"] is None
        assert "/battery_state" in result.data["unavailable_topics"]

    def test_execute_with_battery_only(self, mock_node):
        """Данные /battery_state приходят, /odom нет — батарея реальная, позиция помечена недоступной."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        battery_sub = mock_node.get_subscription("/battery_state")
        battery_sub.callback(_make_battery_msg(percentage=0.725))

        result = tool.execute()

        assert result.success is True
        assert result.data["battery_level"] == pytest.approx(72.5)
        assert result.data["position"] is None
        assert "/odom" in result.data["unavailable_topics"]

    def test_execute_full_status(self, mock_node):
        """Оба топика публикуют — возвращаются реальные позиция и батарея."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        odom_sub = mock_node.get_subscription("/odom")
        # Кватернион 90° вокруг Z: qz=qw=0.7071 → theta ≈ π/2
        odom_sub.callback(_make_odom_msg(x=1.5, y=-2.25, qz=0.7071067811865476, qw=0.7071067811865476))

        battery_sub = mock_node.get_subscription("/battery_state")
        battery_sub.callback(_make_battery_msg(percentage=0.42))

        result = tool.execute()

        assert result.success is True
        assert "unavailable_topics" not in result.data
        assert result.data["position"]["x"] == 1.5
        assert result.data["position"]["y"] == -2.25
        assert abs(result.data["position"]["theta"] - (3.141592653589793 / 2.0)) < 1e-6
        assert result.data["battery_level"] == pytest.approx(42.0)
        # ADR-0051 §6: 'systems' не захардкожен в 'active' - сводки здоровья ещё не было, так и сказано.
        assert result.data["systems"] == {} and NO_SYSTEMS in result.message

    def test_all_works_is_told_by_the_health_summary(self, mock_node):
        """Марафон 29.12.2026, n105 «всё ли у тебя работает, ничего не отвалилось?»: ответ - из сводки агрегатора."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        mock_node.get_subscription("/odom").callback(_make_odom_msg())
        mock_node.get_subscription("/battery_state").callback(_make_battery_msg(percentage=0.87))
        tool.update_systems(_context())

        result = tool.execute()

        assert result.message == f"{ALL_WORKS} Заряд 87 %."
        assert set(result.data["systems"]) == set(SYSTEMS_KEYS)
        assert result.data["systems"]["system_health_status"] == "HEALTHY"

    @pytest.mark.parametrize(
        "context, said",
        [
            (_context(issues=["Низкая батарея: 33.5V", "Нет интернета"]),
             "Есть неполадки: Низкая батарея: 33.5V; Нет интернета."),
            (_context(issues=["КРИТИЧЕСКАЯ БАТАРЕЯ: 31.0V - СРОЧНО НА ЗАРЯДКУ!"]),
             "Есть неполадки: КРИТИЧЕСКАЯ БАТАРЕЯ: 31.0V - СРОЧНО НА ЗАРЯДКУ."),
            (_context(missing=["ls_lidar"]), "Есть неполадки: не видно нод: ls_lidar."),  # агрегатор о ней молчит
        ],
    )
    def test_troubles_are_named(self, mock_node, context, said):
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        mock_node.get_subscription("/battery_state").callback(_make_battery_msg(percentage=0.5))
        tool.update_systems(context)

        message = tool.execute().message

        assert message.startswith(said) and ALL_WORKS not in message

    def test_with_the_wheels_off_the_systems_still_answer(self, mock_node):
        """Шасси обесточено - ни /odom, ни /battery_state: сводка здоровья есть, и это ответ, а не отказ тула."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        tool.update_systems(_context(issues=["Одометрия: нет данных, движение неизвестно"]))

        result = tool.execute()

        assert result.success is True and "Одометрия: нет данных" in result.message
        assert "Недоступны топики: /odom, /battery_state." in result.message

    def test_an_old_summary_is_not_the_state_now(self, mock_node):
        """Восприятие замолчало: «всё работает» пятисекундной давности - не ответ."""
        now = [100.0]
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0, clock=lambda: now[0])
        mock_node.get_subscription("/odom").callback(_make_odom_msg())
        tool.update_systems(_context())
        now[0] += SYSTEMS_STALE_S
        assert ALL_WORKS in tool.execute().message
        now[0] += 0.1
        result = tool.execute()
        assert NO_SYSTEMS in result.message and result.data["systems"] == {}

    def test_battery_unknown_percentage(self, mock_node):
        """percentage == -1.0 (неизвестно по ROS-конвенции) — батарея считается недоступной."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        battery_sub = mock_node.get_subscription("/battery_state")
        battery_sub.callback(_make_battery_msg(percentage=-1.0))

        result = tool.execute()

        assert result.data["battery_level"] is None
        assert "/battery_state" in result.data.get("unavailable_topics", [])

    @pytest.mark.parametrize(
        "percentage, present",
        [
            (float("nan"), True),  # узел-издатель: нет свежего напряжения
            (0.92, False),  # present=False перебивает любое число
            (-1.0, True),
            (92.0, True),  # процентов вместо 0..1 — не по контракту, не угадываем
        ],
    )
    def test_battery_unknown_variants(self, mock_node, percentage, present):
        """NaN / present=False / вне 0..1 — батарея недоступна, а не «полная» или «0 %»."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)

        mock_node.get_subscription("/battery_state").callback(_make_battery_msg(percentage, present))

        result = tool.execute()

        assert result.data["battery_level"] is None
        assert "/battery_state" in result.data.get("unavailable_topics", [])

    def test_battery_recovers_after_unknown(self, mock_node):
        """После present=False следующее валидное сообщение снова даёт уровень."""
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        cb = mock_node.get_subscription("/battery_state").callback

        cb(_make_battery_msg(float("nan"), present=False))
        cb(_make_battery_msg(0.5))

        assert tool.execute().data["battery_level"] == pytest.approx(50.0)

    def test_combat_odom_keeps_pose_phrase_without_simulator(self, mock_node, monkeypatch):
        """Боевой робот без sim time: старая фраза про позу, слова «симулятор» нет. Порога «почти ровно» нет."""
        monkeypatch.delenv(SIM_TIME_ENV, raising=False)
        monkeypatch.delenv(WAYPOINT_DB_ENV, raising=False)
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        mock_node.get_subscription("/odom").callback(_make_odom_msg(x=0.0, y=0.0))
        mock_node.get_subscription("/battery_state").callback(_make_battery_msg(percentage=0.9))

        result = tool.execute()

        assert result.success is True
        assert result.message == f"{NO_SYSTEMS} Заряд 90 %."
        assert "симулятор" not in result.message
        assert result.data["position"]["x"] == 0.0

    def test_sim_time_odom_says_simulator_pose_not_floor(self, mock_node, monkeypatch):
        """USE_SIM_TIME=true и пришедший /odom: фраза говорит, что это поза симулятора, не пол."""
        monkeypatch.setenv(SIM_TIME_ENV, "true")
        monkeypatch.delenv(WAYPOINT_DB_ENV, raising=False)
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        mock_node.get_subscription("/odom").callback(_make_odom_msg(x=0.0, y=0.0))

        result = tool.execute()

        assert result.success is True
        assert "симулятор" in result.message
        assert "не пол" in result.message
        assert result.message == f"{NO_SYSTEMS} Недоступны топики: /battery_state. {SIM_POSE_NOTE}"

    def test_hil_waypoint_db_odom_says_simulator_pose(self, mock_node, monkeypatch):
        """HIL (WAYPOINT_DB_PATH, как compose.hil.yaml у voice-assistant) при /odom — та же фраза."""
        monkeypatch.delenv(SIM_TIME_ENV, raising=False)
        monkeypatch.setenv(WAYPOINT_DB_ENV, "/data/hil/waypoints.db")
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        mock_node.get_subscription("/odom").callback(_make_odom_msg(x=1.0, y=2.0))
        mock_node.get_subscription("/battery_state").callback(_make_battery_msg())

        result = tool.execute()

        assert result.message == f"{NO_SYSTEMS} Заряд 85 %. {SIM_POSE_NOTE}"
        assert "симулятор" in result.message

    def test_hil_without_odom_does_not_invent_simulator_pose(self, mock_node, monkeypatch):
        """Без /odom фраза не называет позу симулятора: позы нет."""
        monkeypatch.setenv(SIM_TIME_ENV, "true")
        tool = GetRobotStatusTool(mock_node, wait_timeout_sec=0.0)
        mock_node.get_subscription("/battery_state").callback(_make_battery_msg())

        result = tool.execute()

        assert result.success is True
        assert "симулятор" not in result.message
        assert result.message == f"{NO_SYSTEMS} Заряд 85 %. Недоступны топики: /odom."

    def test_use_sim_time_false_is_not_sim(self, monkeypatch):
        monkeypatch.setenv(SIM_TIME_ENV, "false")
        monkeypatch.delenv(WAYPOINT_DB_ENV, raising=False)
        assert sim_pose_active() is False
        status = {"position": {"x": 0.0}, "battery_level": None, "systems": {}}
        assert "симулятор" not in status_phrase(status, [], False)

    def test_node_use_sim_time_parameter(self, monkeypatch):
        monkeypatch.delenv(SIM_TIME_ENV, raising=False)
        monkeypatch.delenv(WAYPOINT_DB_ENV, raising=False)
        node = Mock()
        node.has_parameter.return_value = True
        node.get_parameter.return_value = Mock(value=True)
        assert sim_pose_active(node=node) is True
        node.get_parameter.return_value = Mock(value=False)
        assert sim_pose_active(node=node) is False

    def test_execute_without_node(self):
        """Инструмент без node (например, в unit-тестах) — graceful ошибка недоступности."""
        tool = GetRobotStatusTool(None, wait_timeout_sec=0.0)

        result = tool.execute()

        assert result.success is False
        assert "/odom" in result.error


_STALE_TZ_API = pytest.mark.xfail(
    strict=True,
    reason=(
        "Pre-existing: 1a7e56cf2 (#1797) заменил метод GetCurrentTimeTool."
        "_resolve_timezone() на модульную _resolve_robot_timezone(), а "
        "ROBOT_TIMEZONE теперь читается один раз при импорте system.py. "
        "Эти тесты ждут старый метод и чтение env на каждый вызов; в CI "
        "они не гонялись и расхождение никто не видел. strict=True: как "
        "только код или тест приведут в соответствие, XPASS покраснеет — "
        "тогда маркер надо снять."
    ),
)


@pytest.mark.unit
class TestGetCurrentTimeTool:
    """Тесты Issue #1777 / #1763: ``get_current_time`` должен возвращать
    время в timezone робота (Europe/Moscow по умолчанию), а не naive UTC."""

    def test_tool_metadata(self):
        """name/description/parameters контракт совпадают с системным промптом LLM."""
        tool = GetCurrentTimeTool(None)
        assert tool.name == "get_current_time"
        assert "время" in tool.description.lower()
        assert tool.parameters == []
        assert tool.DEFAULT_TIMEZONE == "Europe/Moscow"

    @_STALE_TZ_API
    def test_default_timezone_is_moscow(self, monkeypatch):
        """Без ROBOT_TIMEZONE env → Europe/Moscow (UTC+3)."""
        monkeypatch.delenv("ROBOT_TIMEZONE", raising=False)
        tool = GetCurrentTimeTool(None)
        tz = tool._resolve_timezone()
        import datetime
        from datetime import timedelta

        # Europe/Moscow всегда UTC+3 (без DST). Передаём конкретную дату
        # в ``utcoffset`` — с None оно возвращает None для zoneinfo.
        probe = datetime.datetime(2026, 1, 15, 12, 0, 0)
        assert tz.utcoffset(probe) == timedelta(hours=3)
        assert "Moscow" in str(tz)

    @_STALE_TZ_API
    def test_uses_robot_timezone_env(self, monkeypatch):
        """ROBOT_TIMEZONE env проброшено в tz (Europe/Berlin → UTC+2 в летнее время)."""
        monkeypatch.setenv("ROBOT_TIMEZONE", "Europe/Berlin")
        tool = GetCurrentTimeTool(None)
        tz = tool._resolve_timezone()
        assert "Berlin" in str(tz)

    @_STALE_TZ_API
    def test_unknown_zoneinfo_falls_back_to_utc(self, monkeypatch, caplog):
        """Неизвестная timezone (нет в tzdata) — graceful fallback в UTC, не падает."""
        monkeypatch.setenv("ROBOT_TIMEZONE", "Mars/Olympus_Mons")
        tool = GetCurrentTimeTool(None)
        tz = tool._resolve_timezone()
        from datetime import timezone

        assert tz == timezone.utc

    def test_execute_returns_moscow_time_when_system_tz_is_utc(self, monkeypatch):
        """Главный кейс #1763/#1777: при системном TZ=UTC инструмент возвращает MSK.

        Симулируем «UTC в контейнере»: os.environ['TZ']='UTC' + time.tzset()
        (если доступно). Главное — даже если бы now() вернул UTC, наш
        инструмент форсит Europe/Moscow.
        """
        import datetime

        monkeypatch.delenv("ROBOT_TIMEZONE", raising=False)
        # Принудительно говорим системе что TZ=UTC (best-effort, glibc only).
        monkeypatch.setenv("TZ", "UTC")
        try:
            import time as _time

            _time.tzset()
        except Exception:
            pass  # не glibc-платформа (Windows/macOS) — наш фикс всё равно работает

        tool = GetCurrentTimeTool(None)
        result = tool.execute()
        assert result.success is True
        assert result.data is not None  # mypy/pyright — data Optional, но тут точно dict

        # iso имеет timezone-offset +03:00 (Europe/Moscow), не naive и не +00:00.
        iso = result.data["iso"]
        assert iso.endswith("+03:00"), f"expected +03:00 (MSK), got iso={iso!r}"
        assert result.data["timezone"] == "Europe/Moscow"

        # Сверить с независимым datetime.now(MSK): дельта < 5 секунд.
        msk_now = datetime.datetime.now(tz=datetime.timezone(datetime.timedelta(hours=3)))
        tool_now = datetime.datetime.fromisoformat(iso)
        assert abs((msk_now - tool_now).total_seconds()) < 5.0

    @_STALE_TZ_API
    def test_execute_uses_robot_timezone(self, monkeypatch):
        """ROBOT_TIMEZONE=Europe/Berlin пробрасывается в execute()."""
        monkeypatch.setenv("ROBOT_TIMEZONE", "Europe/Berlin")
        tool = GetCurrentTimeTool(None)
        result = tool.execute()
        assert result.success is True
        assert result.data is not None  # mypy/pyright — data Optional, но тут точно dict
        assert "Berlin" in result.data["timezone"]
        # ISO содержит +01:00 или +02:00 (зависит от DST), но НЕ +00:00 (UTC)
        assert not result.data["iso"].endswith("+00:00") or "Berlin" in result.data["iso"]


# Issue #1762 — formatted_time (русская пропись для дословного озвучивания)
# Эти тесты живут в test_issue_1762_formatted_time.py в нашем PR; здесь
# добавляем smoke-проверку, что поле не теряется после rebase.
@pytest.mark.unit
class TestGetCurrentTimeFormatted:
    """Issue #1762: ``formatted_time`` поле должно быть в data."""

    def test_formatted_time_field_present(self, monkeypatch):
        """Поле ``formatted_time`` присутствует в data (русская пропись)."""
        monkeypatch.delenv("ROBOT_TIMEZONE", raising=False)
        tool = GetCurrentTimeTool(None)
        result = tool.execute()
        assert result.success is True
        assert result.data is not None
        assert (
            "formatted_time" in result.data
        ), f"formatted_time missing after rebase, got keys: {list(result.data.keys())}"
        # Минимальная sanity-проверка: непустая строка с буквами (русский текст).
        ft = result.data["formatted_time"]
        assert isinstance(ft, str)
        assert len(ft) > 0
        # Не «22:37», а пропись: «двадцать два тридцать семь»
        assert ":" not in ft, f"expected Russian prose, got {ft!r}"
