"""Узлы сервисов создаются под настоящим rclpy (#5665).

Зачем. 13.12.2026 образ `quest` ушёл на робота с конструктором узла, который падал на старте; контейнер
перезапускался по кругу, пока не выкатили правку. CI был зелёный: конструкторы узлов в нём не вызывались.
Для `QuestNode` это закрыто отдельным тестом (`src/rob_box_quest/test/unit/test_quest_node_constructs.py`).
Этот файл делает то же для остальных узлов: каждый создаётся в отдельном процессе Python, затем разбирается.

Где идёт. Узлы создаёт задание CI «Unit Tests (ROS2 Lyrical)» (`.github/workflows/G-Run Tests.yml`, шаг
«Run unit tests»): там собрано рабочее пространство со всеми пакетами `rob_box_*`, ядро диалога стоит пакетом
пина. Без окружения ROS (нет `ROS_DISTRO`) создание узлов пропускается, а списки ниже сверяются на любой
машине - в CI это задание «Offline Unit Tests — tests/unit».

Почему файл лежит здесь, а не в пакете. Раньше он жил в `src/rob_box_core/test`. 16.12.2026 тесты ядра ушли из
G-Run Tests (#4932), 22.12.2026 удалена и копия ядра - вместе с этим файлом. Весь переход на Lyrical узлы под ROS
в CI не создавались, и ни одна проверка об этом не сказала. Теперь файл не принадлежит ни одному пакету, а
`test_ros_job_runs_this_file` краснеет, если задание с ROS перестанет его звать.

Списки покрывают все точки входа `console_scripts` пакетов `rob_box_*`:

* `CONSTRUCTS_IN_CI` - узел в CI создаётся. Перестал создаваться - тест красный, причина в сообщении.
* `NOT_IN_CI` - узел в CI не создать: в образе CI нет модуля, файла или устройства. У записи - строка,
  которая должна быть в ошибке. Узел начал создаваться - тест красный и просит перенести запись в
  `CONSTRUCTS_IN_CI`. Ошибка стала другой - тест красный: за старой причиной могла появиться новая.
* `MAIN_BUILDS_NODE` - узел без класса, его собирает сам `main()`. Тест зовёт `main()` и подменяет только ожидание
  (`rclpy.spin`): узел должен дойти до него с нужными темами, затем разобраться и выйти с кодом 0.
* `OWN_TEST` и `NOT_A_NODE` - узел со своим тестом и сценарии, которые узлами не являются.

Как править. Добавил точку входа - впиши её в один из списков. Узлу понадобилось то, чего в CI нет, -
перенеси запись в `NOT_IN_CI` и назови, чего не хватает. Запуск вручную, в окружении ROS с собранными
пакетами: `python3 -m pytest tests/unit/ros/test_service_nodes_construct.py -q`.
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
import yaml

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

# Чего не хватает в образе CI. Значение - строка, которая должна быть в ошибке создания узла. Модуль назван по имени:
# по одному «ModuleNotFoundError» прошёл бы и узел, у которого потерялся его собственный пакет.
NOT_IN_CI = {
    ("rob_box_perception.battery_state_node", "BatteryStateNode"): "No module named 'control_msgs'",
    ("rob_box_telegram.telegram_node", "TelegramNode"): "No module named 'PIL'",
    ("rob_box_teleop.followpath_watchdog_node", "FollowPathWatchdogNode"): "nav2_params.yaml",
    ("rob_box_teleop.joystick_control_node", "JoystickControlNode"): "pyserial not available",
    ("rob_box_teleop.proximity_guard_node", "ProximityGuardNode"): "nav2_params.yaml",
    ("rob_box_voice.audio_node", "AudioNode"): "No module named 'pyaudio'",
    ("rob_box_voice.dialog_node", "DialogNode"): "assistant.yaml",
    ("rob_box_voice.led_node", "LEDNode"): "No module named 'usb'",
    ("rob_box_voice.sound_node", "SoundNode"): "No module named 'sounddevice'",
    ("rob_box_voice.speaker_id_node", "SpeakerIdNode"): "No module named 'pyaudio'",
    ("rob_box_voice.stt_node", "STTNode"): "No module named 'grpc'",
    ("rob_box_voice.tts_node", "TTSNode"): "No module named 'sounddevice'",
}
# Параметры ROS для отдельных узлов. Узлы зрения без камеры ждут первый кадр 10 с (`first_frame_timeout_sec`)
# и уходят в заглушку; тесту хватает 0,2 с - путь в конструкторе тот же, задание CI не ждёт лишние 10 с.
ROS_PARAMETERS = {
    ("rob_box_perception.vision_face_node", "VisionFaceNode"): {"first_frame_timeout_sec": 0.2},
    ("rob_box_perception.vision_hailo_node", "VisionHailoNode"): {"first_frame_timeout_sec": 0.2},
}
# Узлы без класса. Значение - параметры ROS и темы, которые узел открывает до ожидания.
MAIN_BUILDS_NODE = {
    "rob_box_perception.dock_tag_pose_node": ({"tag_id": 21}, {"sub /tf", "pub /detected_dock_pose"}),
    "rob_box_perception.ceiling_tags_layout_node": ({}, {"pub /ceiling_tags/layout"}),
}
OWN_TEST = {"rob_box_quest.quest_node": "src/rob_box_quest/test/unit/test_quest_node_constructs.py"}
NOT_A_NODE = {"scripts.configure_respeaker_aec": "настройка микрофона, узла не создаёт"}

ROS_WORKFLOW = ".github/workflows/G-Run Tests.yml"
THIS_FILE = "tests/unit/ros/test_service_nodes_construct.py"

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


def construct_class(module, rclpy):
    rclpy.init(args=ros_arguments)
    node = getattr(module, class_name)()
    report["constructed"] = True
    node.destroy_node()
    report["destroyed"] = True
    rclpy.shutdown()


def run_main(module, rclpy):
    from rclpy.node import Node

    destroy_node = Node.destroy_node

    def instead_of_spin(node, *_args, **_kwargs):
        report["constructed"] = True
        report["topics"] = [f"pub {p.topic_name}" for p in node.publishers]
        report["topics"] += [f"sub {s.topic_name}" for s in node.subscriptions]

    def note_destroy(node):
        report["destroyed"] = True
        return destroy_node(node)

    rclpy.spin = instead_of_spin
    Node.destroy_node = note_destroy
    report["exit_code"] = module.main(ros_arguments)
    report["context_left_open"] = rclpy.ok()


started = time.monotonic()
try:
    module = importlib.import_module(module_name)
    import rclpy

    (construct_class if class_name else run_main)(module, rclpy)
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


def run_node(module: str, class_name: str, parameters: dict) -> dict:
    """Создать и разобрать узел в отдельном процессе; отчёт словарём. Без имени класса узел собирает `main()`."""
    try:
        completed = subprocess.run(
            [sys.executable, "-c", CHILD, module, class_name, json.dumps(parameters)],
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


def need_ros() -> None:
    if not os.environ.get("ROS_DISTRO"):
        pytest.skip("нет окружения ROS (переменная ROS_DISTRO не задана): узлы создаёт задание CI с ROS")


@pytest.fixture(scope="module")
def reports() -> dict[tuple[str, str], dict]:
    need_ros()
    cases = {case: ROS_PARAMETERS.get(case, {}) for case in (*CONSTRUCTS_IN_CI, *NOT_IN_CI)}
    cases.update({(module, ""): parameters for module, (parameters, _topics) in MAIN_BUILDS_NODE.items()})
    with concurrent.futures.ThreadPoolExecutor(max_workers=PARALLEL) as pool:
        results = pool.map(lambda case: run_node(*case, cases[case]), cases)
    return dict(zip(cases, results))


def test_every_entry_point_is_in_exactly_one_list() -> None:
    listed = [module for module, _ in (*CONSTRUCTS_IN_CI, *NOT_IN_CI)] + [*MAIN_BUILDS_NODE, *OWN_TEST, *NOT_A_NODE]
    twice = sorted({module for module in listed if listed.count(module) > 1})
    assert twice == [], f"модуль записан дважды: {twice}"
    found = entry_point_modules(repo_root())
    assert found, f"в {repo_root() / 'src'} не найдено ни одной точки входа: не тот корень репозитория?"
    unlisted = sorted(found - set(listed))
    assert unlisted == [], (
        f"точки входа без записи в этом файле: {unlisted}. Впиши каждую в CONSTRUCTS_IN_CI, NOT_IN_CI, "
        "MAIN_BUILDS_NODE, OWN_TEST или NOT_A_NODE."
    )
    stale = sorted(set(listed) - found)
    assert stale == [], f"записи без точки входа в setup.py: {stale}. Убери их из списков этого файла."
    unknown = sorted(set(ROS_PARAMETERS) - {*CONSTRUCTS_IN_CI, *NOT_IN_CI})
    assert unknown == [], f"параметры ROS записаны для узлов, которых нет в списках: {unknown}"
    lost = sorted(path for path in OWN_TEST.values() if not (repo_root() / path).is_file())
    assert lost == [], f"тесты из OWN_TEST не найдены: {lost}"


def test_ros_job_runs_this_file() -> None:
    """Без этого вызова узлы под ROS не создаёт ни одно задание: файл зелёный, потому что везде пропущен."""
    workflow = yaml.safe_load((repo_root() / ROS_WORKFLOW).read_text(encoding="utf-8"))
    commands = [
        line
        for step in workflow["jobs"]["unit-tests"]["steps"]
        for line in step.get("run", "").splitlines()
        if THIS_FILE in line and not line.lstrip().startswith("#")
    ]
    assert len(commands) == 1, (
        f"задание unit-tests в {ROS_WORKFLOW} зовёт {THIS_FILE} {len(commands)} раз, нужно один. Это единственное "
        "место, где узлы сервисов создаются до робота."
    )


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


@pytest.mark.parametrize("module", MAIN_BUILDS_NODE)
def test_main_builds_node_and_shuts_down(module: str, reports) -> None:
    report = reports[(module, "")]
    if not report["constructed"]:
        pytest.fail(
            f"main() в {module} не дошёл до rclpy.spin: {report.get('error', 'вышел раньше')} "
            f"({report.get('where', 'место неизвестно')}), код выхода {report.get('exit_code')}.",
            pytrace=False,
        )
    missing = sorted(MAIN_BUILDS_NODE[module][1] - set(report["topics"]))
    assert missing == [], f"{module}: к ожиданию не открыты {missing}, есть {report['topics']}"
    assert "error" not in report, f"{module}: после ожидания main() упал: {report['error']}"
    assert report["destroyed"], f"{module}: main() вышел и не вызвал destroy_node()"
    assert report["exit_code"] == 0
    assert report["context_left_open"] is False, f"{module}: main() вышел и не закрыл контекст rclpy"


def test_dock_tag_pose_without_tag_exits_with_a_reason() -> None:
    """Без номера метки узел не ждёт: пишет причину, разбирается и выходит с кодом 1."""
    need_ros()
    report = run_node("rob_box_perception.dock_tag_pose_node", "", {})
    report.pop("seconds", None)
    assert report == {"constructed": False, "destroyed": True, "exit_code": 1, "context_left_open": False}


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
