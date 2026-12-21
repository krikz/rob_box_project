"""Узлы сервисов создаются под настоящим rclpy (#5665).

Зачем. 13.12.2026 образ `quest` ушёл на робота с конструктором узла, который падал на старте; контейнер
перезапускался по кругу, пока не выкатили правку. CI был зелёный: конструкторы узлов в нём не вызывались.
Для `QuestNode` это закрыто отдельным тестом (`src/rob_box_quest/test/unit/test_quest_node_constructs.py`).
Этот файл делает то же для остальных узлов: каждый создаётся в отдельном процессе Python, затем разбирается.

Где идёт. Задание CI «Unit Tests (ROS2 Humble)», кусок `rob_box_core`: там собрано рабочее пространство
со всеми пакетами `rob_box_*`. Без окружения ROS (нет `ROS_DISTRO`) создание узлов пропускается, а проверка
«каждая точка входа учтена» идёт на любой машине.

Три списка ниже покрывают все точки входа `console_scripts` пакетов `rob_box_*`:

* `CONSTRUCTS_IN_CI` - узел в CI создаётся. Перестал создаваться - тест красный, причина в сообщении.
* `NOT_IN_CI` - узел в CI не создать: в образе CI нет модуля, файла или устройства. У записи - строка,
  которая должна быть в ошибке. Узел начал создаваться - тест красный и просит перенести запись в
  `CONSTRUCTS_IN_CI`. Ошибка стала другой - тест красный: за старой причиной могла появиться новая.
* `OWN_TEST` и `NOT_A_NODE` - узел со своим тестом и сценарии, которые узлами не являются.

Как править. Добавил точку входа - впиши её в один из списков. Узлу понадобилось то, чего в CI нет, -
перенеси запись в `NOT_IN_CI` и назови, чего не хватает. Запуск вручную, в окружении ROS с собранными
пакетами: `python3 -m pytest src/rob_box_core/test/test_service_nodes_construct.py -q`.
"""

from __future__ import annotations

import concurrent.futures
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

CONSTRUCTS_IN_CI = (
    ("rob_box_mcp_tools.face_sightings_node", "FaceSightingsNode"),
    ("rob_box_mcp_tools.mcp_server", "MCPServer"),
    ("rob_box_perception.context_aggregator_node", "ContextAggregatorNode"),
    ("rob_box_perception.health_monitor", "HealthMonitor"),
    ("rob_box_perception.observe_node", "ObserveNode"),
    ("rob_box_perception.perception_bridge", "PerceptionBridge"),
    ("rob_box_perception.vision_face_node", "VisionFaceNode"),
    ("rob_box_perception.vision_hailo_node", "VisionHailoNode"),
    ("rob_box_supervisor.arbiter_node", "AvatarArbiter"),
    ("rob_box_supervisor.supervisor_node", "AvatarSupervisor"),
    ("rob_box_voice.command_node", "CommandNode"),
)

# Чего не хватает в образе CI. Значение - строка, которая должна быть в ошибке создания узла.
MISSING_MODULE = "ModuleNotFoundError"
NOT_IN_CI = {
    ("rob_box_perception.battery_state_node", "BatteryStateNode"): MISSING_MODULE,  # control_msgs
    ("rob_box_telegram.telegram_node", "TelegramNode"): MISSING_MODULE,  # PIL
    ("rob_box_teleop.followpath_watchdog_node", "FollowPathWatchdogNode"): "nav2_params.yaml",
    ("rob_box_teleop.joystick_control_node", "JoystickControlNode"): "pyserial not available",
    ("rob_box_teleop.proximity_guard_node", "ProximityGuardNode"): "nav2_params.yaml",
    ("rob_box_voice.audio_node", "AudioNode"): MISSING_MODULE,  # pyaudio
    ("rob_box_voice.dialog_node", "DialogNode"): "assistant.yaml",
    ("rob_box_voice.led_node", "LEDNode"): MISSING_MODULE,  # usb
    ("rob_box_voice.sound_node", "SoundNode"): MISSING_MODULE,  # sounddevice
    ("rob_box_voice.speaker_id_node", "SpeakerIdNode"): MISSING_MODULE,  # pyaudio
    ("rob_box_voice.stt_node", "STTNode"): MISSING_MODULE,  # grpc
    ("rob_box_voice.tts_node", "TTSNode"): MISSING_MODULE,  # sounddevice
}
# Параметры ROS для отдельных узлов. Узлы зрения без камеры ждут первый кадр 10 с (`first_frame_timeout_sec`)
# и уходят в заглушку; тесту хватает 0,2 с - путь в конструкторе тот же, задание CI не ждёт лишние 10 с.
ROS_PARAMETERS = {
    ("rob_box_perception.vision_face_node", "VisionFaceNode"): {"first_frame_timeout_sec": 0.2},
    ("rob_box_perception.vision_hailo_node", "VisionHailoNode"): {"first_frame_timeout_sec": 0.2},
}
OWN_TEST = {
    "rob_box_quest.quest_node": "src/rob_box_quest/test/unit/test_quest_node_constructs.py",
    # Узел без класса: main() собирает Node сам; расчёт позы станции по метке — свой тест.
    "rob_box_perception.dock_tag_pose_node": "src/rob_box_perception/test/test_dock_tag_pose.py",
    # Узел без класса: main() собирает Node сам; выбор раскладки активной карты — свой тест (#6760).
    "rob_box_perception.ceiling_tags_layout_node": "src/rob_box_perception/test/test_ceiling_tags_layout.py",
}
NOT_A_NODE = {"scripts.configure_respeaker_aec": "настройка микрофона, узла не создаёт"}

REPORT_MARK = "NODE_CONSTRUCT_REPORT "
CONSTRUCT_TIMEOUT_S = 90
PARALLEL = 6

CHILD = r"""
import importlib, json, os, sys, time, traceback

module_name, class_name, parameters = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
ros_arguments = ["--ros-args"] if parameters else []
for name, value in parameters.items():
    ros_arguments += ["-p", f"{name}:={value}"]
report = {"constructed": False, "destroyed": False}
started = time.monotonic()
try:
    module = importlib.import_module(module_name)
    import rclpy

    rclpy.init(args=ros_arguments)
    node = getattr(module, class_name)()
    report["constructed"] = True
    node.destroy_node()
    report["destroyed"] = True
    rclpy.shutdown()
except BaseException as error:
    report["error"] = f"{type(error).__name__}: {error}"[:400]
    own = [frame for frame in traceback.extract_tb(error.__traceback__) if "rob_box" in frame.filename]
    if own:
        report["where"] = f"{os.path.basename(own[-1].filename)}:{own[-1].lineno}"
report["seconds"] = round(time.monotonic() - started, 2)
print("NODE_CONSTRUCT_REPORT " + json.dumps(report, ensure_ascii=False), flush=True)
# Узел мог оставить потоки, которые не дают процессу выйти. Отчёт уже напечатан.
os._exit(0)
"""


def repo_root() -> Path:
    return Path(os.environ.get("ROB_BOX_REPO_ROOT") or Path(__file__).resolve().parents[3])


def entry_point_modules(root: Path) -> set[str]:
    """Модули всех точек входа `console_scripts` в `src/rob_box_*/setup.py`."""
    modules: set[str] = set()
    for setup in sorted((root / "src").glob("rob_box_*/setup.py")):
        text = setup.read_text(encoding="utf-8")
        position = text.find("console_scripts")
        if position < 0:
            continue
        modules.update(
            re.findall(r"([A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)+):[A-Za-z_]\w*", text[position:])
        )
    return modules


def construct(module: str, class_name: str) -> dict:
    """Создать и разобрать узел в отдельном процессе; отчёт словарём."""
    try:
        completed = subprocess.run(
            [sys.executable, "-c", CHILD, module, class_name, json.dumps(ROS_PARAMETERS.get((module, class_name), {}))],
            capture_output=True,
            text=True,
            timeout=CONSTRUCT_TIMEOUT_S,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return {"constructed": False, "destroyed": False, "error": f"не уложился в {CONSTRUCT_TIMEOUT_S} с"}
    reports = [line for line in completed.stdout.splitlines() if line.startswith(REPORT_MARK)]
    if not reports:
        tail = [line for line in completed.stderr.splitlines() if "PIN" not in line][-3:]
        return {
            "constructed": False,
            "destroyed": False,
            "error": f"процесс вышел с кодом {completed.returncode} без отчёта: {' / '.join(tail)}"[:400],
        }
    return json.loads(reports[-1][len(REPORT_MARK) :])


@pytest.fixture(scope="module")
def reports() -> dict[tuple[str, str], dict]:
    if not os.environ.get("ROS_DISTRO"):
        pytest.skip("нет окружения ROS (переменная ROS_DISTRO не задана): узлы создаёт задание CI с ROS")
    cases = [*CONSTRUCTS_IN_CI, *NOT_IN_CI]
    with concurrent.futures.ThreadPoolExecutor(max_workers=PARALLEL) as pool:
        results = pool.map(lambda case: construct(*case), cases)
    return dict(zip(cases, results))


def test_every_entry_point_is_in_exactly_one_list() -> None:
    listed = [module for module, _ in (*CONSTRUCTS_IN_CI, *NOT_IN_CI)] + [*OWN_TEST, *NOT_A_NODE]
    twice = sorted({module for module in listed if listed.count(module) > 1})
    assert twice == [], f"модуль записан дважды: {twice}"
    found = entry_point_modules(repo_root())
    assert found, f"в {repo_root() / 'src'} не найдено ни одной точки входа: не тот корень репозитория?"
    unlisted = sorted(found - set(listed))
    assert unlisted == [], (
        f"точки входа без записи в этом файле: {unlisted}. Впиши каждую в CONSTRUCTS_IN_CI, NOT_IN_CI, "
        "OWN_TEST или NOT_A_NODE."
    )
    stale = sorted(set(listed) - found)
    assert stale == [], f"записи без точки входа в setup.py: {stale}. Убери их из списков этого файла."
    unknown = sorted(set(ROS_PARAMETERS) - {*CONSTRUCTS_IN_CI, *NOT_IN_CI})
    assert unknown == [], f"параметры ROS записаны для узлов, которых нет в списках: {unknown}"


@pytest.mark.parametrize("case", CONSTRUCTS_IN_CI, ids=lambda case: f"{case[0]}:{case[1]}")
def test_node_constructs_and_shuts_down(case: tuple[str, str], reports) -> None:
    report = reports[case]
    if not report["constructed"]:
        pytest.fail(
            f"{case[1]}() не создаётся: {report.get('error')} ({report.get('where', 'место неизвестно')}). "
            "Если узлу теперь нужно то, чего в CI нет, перенеси запись в NOT_IN_CI и назови, чего не хватает.",
            pytrace=False,
        )
    if not report["destroyed"]:
        pytest.fail(f"{case[1]} создался, но destroy_node() упал: {report.get('error')}", pytrace=False)


@pytest.mark.parametrize("case", sorted(NOT_IN_CI), ids=lambda case: f"{case[0]}:{case[1]}")
def test_node_outside_ci_fails_for_the_recorded_reason(case: tuple[str, str], reports) -> None:
    report = reports[case]
    expected = NOT_IN_CI[case]
    if report["constructed"]:
        pytest.fail(
            f"{case[1]}() теперь создаётся в CI. Перенеси запись из NOT_IN_CI в CONSTRUCTS_IN_CI.", pytrace=False
        )
    if expected not in report.get("error", ""):
        pytest.fail(
            f"{case[1]}() не создаётся, но причина другая. Записано: «{expected}». Сейчас: {report.get('error')} "
            f"({report.get('where', 'место неизвестно')}). Это ошибка в узле или новая нехватка в CI: "
            "исправь узел или обнови запись в NOT_IN_CI.",
            pytrace=False,
        )
