"""Общие фикстуры unit-тестов rob_box_quest.

``quest_node_mod`` — ``rob_box_quest.quest_node``, импортированный поверх
ROS-заглушек, если настоящих ROS-модулей в окружении нет.

Зачем (issue #2135). ``quest_node`` импортирует ``rclpy``,
``audio_common_msgs`` и остальные ROS-пакеты на верхнем уровне, поэтому все
тесты ``QuestBridge`` исторически написаны через
``pytest.importorskip("geometry_msgs")`` и на dev-машине без ROS
пропускаются ЦЕЛИКОМ. Ровно из-за этого однажды по ошибке закрыли карточку
#1992: «тесты зелёные» на деле означало «78 тестов skipped».

Контракт фикстуры:

* заглушка ставится ТОЛЬКО для модуля, которого в ``sys.modules`` нет — в
  Docker-образе с ROS тесты гоняют настоящие сообщения;
* заглушки и импортированный поверх них ``quest_node`` снимаются в
  teardown, чтобы соседние файлы с ``importorskip`` продолжали честно
  скипаться, а не подхватывали фальшивый ROS.

Заглушки покрывают ровно то, что нужно ``QuestBridge``: конструкторы
сообщений и базовый ``Node``. Всё, что использует настоящую ROS-семантику
(QoS, executors, сервисы), в этих тестах не участвует.
"""

import importlib
import sys
import types

import pytest

# Ранний sys.path-бутстрап для rob_box_core: тесты QuestBridge импортируют
# ``rob_box_core.speech_segmentation`` на module-level (issue #2199 — единый
# сегментатор вместо локального wake_segmenter.py).
#
# Ядро — пакет пина rob-box-dialog-core (#4932): в CI его ставит
# scripts/testing/install_dialog_core.sh, и тесты консоли идут на нём, как образ
# quest. Копию ``src/rob_box_core`` из чекаута кладём в sys.path, только если
# ядра в окружении нет (dev-машина без пакета). Раньше копия вставала первой
# всегда и перекрывала пакет пина и в CI: из test_ws поиск вверх доходил до
# чекаута. Эвристика поиска копии прежняя: вверх от conftest.py, пока рядом не
# найдётся ``src/rob_box_core/rob_box_core/__init__.py``.
import importlib.util as _ilu_bootstrap
import os.path as _osp_bootstrap

_conftest_dir = _osp_bootstrap.dirname(_osp_bootstrap.abspath(__file__))
_bootstrap_done = _ilu_bootstrap.find_spec("rob_box_core") is not None
for _depth in range(8):
    if _bootstrap_done:
        break
    if _depth == 0:
        _candidate_root = _osp_bootstrap.dirname(_conftest_dir)
    else:
        _candidate_root = _osp_bootstrap.normpath(
            _osp_bootstrap.join(_conftest_dir, *([".."] * _depth))
        )
    _candidate_core = _osp_bootstrap.join(_candidate_root, "src", "rob_box_core")
    if _osp_bootstrap.isfile(
        _osp_bootstrap.join(_candidate_core, "rob_box_core", "__init__.py")
    ):
        if _candidate_core not in sys.path:
            sys.path.insert(0, _candidate_core)
        _bootstrap_done = True
        break


_ROS_MODULES = (
    "rclpy",
    "rclpy.executors",
    "rclpy.node",
    "rclpy.qos",
    "audio_common_msgs",
    "audio_common_msgs.msg",
    "geometry_msgs",
    "geometry_msgs.msg",
    "nav_msgs",
    "nav_msgs.msg",
    "sensor_msgs",
    "sensor_msgs.msg",
    "std_msgs",
    "std_msgs.msg",
    "rob_box_dialog_msgs",
    "rob_box_dialog_msgs.msg",
    "rob_box_core",
    "rob_box_core.avatar_command",
    "rob_box_core.speech_segmentation",
)


class _StubMsg:
    def __init__(self, *args, **kwargs) -> None:
        pass


class _StubAudioData:
    def __init__(self) -> None:
        self.data: list = []


class _StubVector3:
    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class _StubTwist:
    def __init__(self) -> None:
        self.linear = _StubVector3()
        self.angular = _StubVector3()


class _StubQuaternion:
    def __init__(self) -> None:
        # Достаточно для issue #2618: quest_node #2618 вычитывает q.w/q.x/q.y/q.z
        # в _on_localization_pose (msg.pose.pose.orientation); ставим нулевую ориентацию по умолчанию.
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.w = 1.0


class _StubPose:
    def __init__(self) -> None:
        self.position = _StubVector3()
        self.orientation = _StubQuaternion()


class _StubPoseWithCovariance:
    def __init__(self) -> None:
        self.pose = _StubPose()
        self.covariance = [0.0] * 36


class _StubPoseWithCovarianceStamped:
    def __init__(self) -> None:
        self.pose = _StubPoseWithCovariance()
        # header не используется в тестах _on_localization_pose, но если
        # кто-то начнёт — пусть будет MagicMock-friendly атрибутом.
        self.header = _StubMsg()


class _StubString:
    def __init__(self) -> None:
        self.data = ""


class _StubNode:
    def __init__(self, *args, **kwargs) -> None:
        pass


_STUB_ATTRS = {
    "rclpy.executors": {
        "ExternalShutdownException": type("ExternalShutdownException", (Exception,), {})
    },
    "rclpy.node": {"Node": _StubNode},
    "rclpy.qos": {
        "DurabilityPolicy": object,
        "HistoryPolicy": object,
        "QoSProfile": object,
        "ReliabilityPolicy": object,
    },
    "audio_common_msgs.msg": {"AudioData": _StubAudioData},
    "geometry_msgs.msg": {
        "Twist": _StubTwist,
        "PoseWithCovarianceStamped": _StubPoseWithCovarianceStamped,
        # #5660: контур корпуса из локального костмапа — поза робота в кадре слоёв.
        "PolygonStamped": _StubMsg,
    },
    # Path — issue #3151 (nav_path из /plan).
    "nav_msgs.msg": {"OccupancyGrid": _StubMsg, "Odometry": _StubMsg, "Path": _StubMsg},
    # #5558: quest_node читает заряд из /battery_state (BatteryState).
    "sensor_msgs.msg": {"BatteryState": _StubMsg, "CompressedImage": _StubMsg, "LaserScan": _StubMsg},
    "std_msgs.msg": {"String": _StubString},
    # ADR-0150 PR-2: /voice/speaker/result типизирован (SpeakerResult).
    # #4252: реплика ТАРС в шлем — SpeechRequest(sink=headset), её конец — SpeechEvent.
    "rob_box_dialog_msgs.msg": {"SpeakerResult": _StubMsg, "SpeechEvent": _StubMsg, "SpeechRequest": _StubMsg},
    "rob_box_core.avatar_command": {
        "AVATAR_COMMAND_RESULT_TOPIC": "/avatar/command/result"
    },
}


@pytest.fixture()
def quest_node_mod():
    """``rob_box_quest.quest_node`` (поверх ROS-заглушек, если ROS нет)."""
    installed: list[str] = []
    for name in _ROS_MODULES:
        if name in sys.modules:
            continue
        # Для rob_box_core.* сначала пробуем реальный импорт: пакет может
        # быть установлен через ``pip install -e src/rob_box_core`` или
        # лежать на PYTHONPATH (dev-машина с уже развёрнутым пакетом, но
        # без ROS — тогда ros-заглушки всё ещё нужны). Если импорт
        # невозможен — ставим типизированный stub, чтобы соседние
        # ``importorskip`` видели «модуль есть».
        if name.startswith("rob_box_core"):
            try:
                importlib.import_module(name)
                continue
            except ImportError:
                pass
        module = types.ModuleType(name)
        for attr, value in _STUB_ATTRS.get(name, {}).items():
            setattr(module, attr, value)
        sys.modules[name] = module
        installed.append(name)

    cached = sys.modules.pop("rob_box_quest.quest_node", None) if installed else None
    try:
        yield importlib.import_module("rob_box_quest.quest_node")
    finally:
        if installed:
            sys.modules.pop("rob_box_quest.quest_node", None)
            for name in installed:
                sys.modules.pop(name, None)
            if cached is not None:
                sys.modules["rob_box_quest.quest_node"] = cached


# Каталог пресетов стиля - профиль робота (ADR-0167 Ш1а-2): у ядра своего нет, путь даёт хост через env (на роботе -
# compose, /config/voice_presets.yaml). Тестам робота - тот же файл из чекаута (CI test_ws: ROB_BOX_REPO_ROOT).
# Ставится при загрузке conftest - ДО импорта тестами rob_box_core.bridge_protocol (белый список читается при
# импорте); сам conftest каталог не импортирует.
import os as _os_presets  # noqa: E402 - блок в конце: выше идёт ROS-бутстрап
from pathlib import Path as _Path_presets  # noqa: E402

_os_presets.environ.setdefault(
    "ROB_BOX_VOICE_PRESETS_YAML",
    str(
        _Path_presets(_os_presets.environ.get("ROB_BOX_REPO_ROOT") or _Path_presets(__file__).resolve().parents[4])
        / "docker" / "sound" / "config" / "voice_presets.yaml"
    ),
)
