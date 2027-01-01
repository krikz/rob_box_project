"""Узлы сервисов создаются под настоящим rclpy (#5665).

Зачем. 13.12.2026 образ `quest` ушёл на робота с конструктором узла, который падал на старте; контейнер
перезапускался по кругу, пока не выкатили правку. CI был зелёный: конструкторы узлов в нём не вызывались.
Для `QuestNode` это закрыто отдельным тестом (`src/rob_box_quest/test/unit/test_quest_node_constructs.py`).
Этот файл делает то же для остальных узлов: каждый создаётся в отдельном процессе Python, затем разбирается.
Узлы, у которых на роботе есть файл настроек, стартуют с ним же, из `docker/<плата>/config`.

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
* `NOT_IN_CI` - узел в CI не создать: в образе CI нет модуля или устройства. У записи - строка,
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
import tempfile
from pathlib import Path

import pytest
import yaml

CONSTRUCTS_IN_CI = (
    ("rob_box_mcp_tools.face_sightings_node", "FaceSightingsNode"),
    ("rob_box_mcp_tools.mcp_server", "MCPServer"),
    ("rob_box_perception.battery_state_node", "BatteryStateNode"),
    ("rob_box_perception.context_aggregator_node", "ContextAggregatorNode"),
    ("rob_box_perception.health_monitor", "HealthMonitor"),
    ("rob_box_perception.observe_node", "ObserveNode"),
    ("rob_box_perception.perception_bridge", "PerceptionBridge"),
    ("rob_box_perception.pose_node", "PoseNode"),
    ("rob_box_perception.vision_face_node", "VisionFaceNode"),
    ("rob_box_perception.vision_hailo_node", "VisionHailoNode"),
    ("rob_box_supervisor.arbiter_node", "AvatarArbiter"),
    ("rob_box_supervisor.supervisor_node", "AvatarSupervisor"),
    ("rob_box_teleop.followpath_watchdog_node", "FollowPathWatchdogNode"),
    ("rob_box_teleop.proximity_guard_node", "ProximityGuardNode"),
    ("rob_box_voice.command_node", "CommandNode"),
    ("rob_box_voice.dialog_node", "DialogNode"),
    ("rob_box_voice.ear_node", "EarNode"),
)

# Чего не хватает в образе CI. Значение - строка, которая должна быть в ошибке создания узла. Модуль назван по имени:
# по одному «ModuleNotFoundError» прошёл бы и узел, у которого потерялся его собственный пакет.
NOT_IN_CI = {
    ("rob_box_telegram.telegram_node", "TelegramNode"): "No module named 'PIL'",
    ("rob_box_teleop.joystick_control_node", "JoystickControlNode"): "pyserial not available",
    ("rob_box_voice.audio_node", "AudioNode"): "No module named 'pyaudio'",
    ("rob_box_voice.led_node", "LEDNode"): "No module named 'usb'",
    ("rob_box_voice.sound_node", "SoundNode"): "No module named 'sounddevice'",
    ("rob_box_voice.speaker_id_node", "SpeakerIdNode"): "No module named 'pyaudio'",
    ("rob_box_voice.stt_node", "STTNode"): "No module named 'grpc'",
    ("rob_box_voice.tts_node", "TTSNode"): "No module named 'sounddevice'",
}
# С какими аргументами ROS узел стартует. `{repo}` - корень репозитория: каталог `docker/<плата>/config` на роботе
# смонтирован в `/config`, поэтому узел читает здесь те же файлы, что после выкатки. Тип параметра в них не тот, что
# в коде, - конструктор падает, на роботе это перезапуск по кругу. `{data}` - временный каталог узла.
MAIN_CONFIG = "{repo}/docker/main/config"
SOUND_CONFIG = "{repo}/docker/sound/config"
NAV2_PARAMS = f"{MAIN_CONFIG}/nav2/nav2_params.yaml"
# Без камеры узлы зрения ждут первый кадр 10 с и уходят в заглушку. Тесту хватает 0,2 с: путь в конструкторе тот же.
NO_CAMERA = ("-p", "first_frame_timeout_sec:=0.2")
ROS_ARGUMENTS = {
    ("rob_box_mcp_tools.mcp_server", "MCPServer"): (
        "--params-file",
        f"{SOUND_CONFIG}/voice_assistant/mcp_server.yaml",
    ),
    ("rob_box_perception.context_aggregator_node", "ContextAggregatorNode"): (
        "--params-file",
        f"{MAIN_CONFIG}/perception/context_aggregator.yaml",
    ),
    ("rob_box_perception.vision_face_node", "VisionFaceNode"): NO_CAMERA,
    ("rob_box_perception.vision_hailo_node", "VisionHailoNode"): NO_CAMERA,
    ("rob_box_teleop.followpath_watchdog_node", "FollowPathWatchdogNode"): ("-p", f"nav2_params_file:={NAV2_PARAMS}"),
    ("rob_box_teleop.proximity_guard_node", "ProximityGuardNode"): (
        "-p",
        f"footprint_file:={NAV2_PARAMS}",
        "-p",
        f"twist_mux_file:={MAIN_CONFIG}/twist_mux/twist_mux.yaml",
    ),
    ("rob_box_voice.command_node", "CommandNode"): (
        "--params-file",
        f"{SOUND_CONFIG}/voice_assistant/command_node.yaml",
    ),
    ("rob_box_voice.dialog_node", "DialogNode"): (
        "--params-file",
        f"{SOUND_CONFIG}/voice_assistant/dialog_node.yaml",
        "-p",
        f"profile_path:={SOUND_CONFIG}/assistant.yaml",
        "-p",
        "sqlite_db_path:={data}/harness_voice.db",
    ),
}
# Базы и файлы, которые узлы открывают при старте; на роботе они лежат в `/data`. Здесь у каждого узла свои, в `{data}`:
# тест не создаёт `/data` на машине и не открывает живую память людей, если его запустили на роботе.
DATA_FILES = {
    "VOICE_MEMORY_DB_PATH": "voice_memory.db",
    "MUSIC_LIBRARY_PATH": "music_library",
    "ROB_BOX_MCP_TOKEN_FILE": "mcp_token",
}
# Переменные окружения узла. Без ключа хотя бы одного провайдера LLM диалог не стартует; в сеть конструктор не ходит.
ENVIRONMENT = {("rob_box_voice.dialog_node", "DialogNode"): {"DEEPSEEK_API_KEY": "ci-no-key"}}
# Узлы без класса. Значение - аргументы ROS и темы, которые узел открывает до ожидания.
MAIN_BUILDS_NODE = {
    "rob_box_perception.dock_tag_pose_node": (("-p", "tag_id:=21"), {"sub /tf", "pub /detected_dock_pose"}),
    "rob_box_perception.dock_ceiling_pose_node": (
        ("-p", "layout_file:={repo}/src/rob_box_sim/worlds/polygon_dock_ceiling.dock_tags.json"),
        {"sub /tf_static", "sub /ceiling_camera/apriltag/tf", "pub /detected_dock_pose"},
    ),
    "rob_box_perception.ceiling_tags_layout_node": ((), {"pub /ceiling_tags/layout"}),
    "rob_box_perception.ceiling_relocalization_node": (
        ("-p", "enabled:=true"),
        {
            "sub /tf",
            "sub /tf_static",
            "sub /ceiling_tags/layout",
            "sub /ceiling_camera/apriltag/tf",
            "pub /rtabmap/initialpose",
        },
    ),
    "rob_box_perception.map_layer_node": (
        ("-p", "layer_root:={data}"),
        {
            "sub /perception/frames",
            "sub /rtabmap/info",
            "sub /rtabmap/map",
            "sub /rtabmap/initialpose",
            "sub /navigation/localization_guard",
            "pub /map_layer/items",
        },
    ),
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

module_name, class_name, *ros_arguments = sys.argv[1:]
if ros_arguments:
    ros_arguments.insert(0, "--ros-args")
report = {"constructed": False, "destroyed": False}


def topics_of(node):
    published = [f"pub {publisher.topic_name}" for publisher in node.publishers]
    return published + [f"sub {subscription.topic_name}" for subscription in node.subscriptions]


def construct_class(module, rclpy):
    rclpy.init(args=ros_arguments)
    node = getattr(module, class_name)()
    report["constructed"] = True
    report["topics"] = topics_of(node)
    names = node.list_parameters([], 0).names
    report["parameters"] = {name: node.get_parameter_or(name).value for name in names}
    node.destroy_node()
    report["destroyed"] = True
    rclpy.shutdown()


def run_main(module, rclpy):
    from rclpy.node import Node

    destroy_node = Node.destroy_node

    def instead_of_spin(node, *_args, **_kwargs):
        report["constructed"] = True
        report["topics"] = topics_of(node)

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
print("NODE_CONSTRUCT_REPORT " + json.dumps(report, ensure_ascii=False, default=list), flush=True)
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


def run_node(module: str, class_name: str, ros_arguments: tuple[str, ...]) -> dict:
    """Создать и разобрать узел в отдельном процессе; отчёт словарём. Без имени класса узел собирает `main()`."""
    root = str(repo_root())
    with tempfile.TemporaryDirectory(prefix="node_data_", ignore_cleanup_errors=True) as data:
        arguments = [argument.replace("{repo}", root).replace("{data}", data) for argument in ros_arguments]
        environment = {name: f"{data}/{file_name}" for name, file_name in DATA_FILES.items()}
        environment.update(ENVIRONMENT.get((module, class_name), {}))
        try:
            completed = subprocess.run(
                [sys.executable, "-c", CHILD, module, class_name, *arguments],
                capture_output=True,
                text=True,
                timeout=CONSTRUCT_TIMEOUT_S,
                check=False,
                env={**os.environ, **environment},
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
    return json.loads(reports[-1].removeprefix(REPORT_MARK))


def yaml_parameters(block: dict, prefix: str = "") -> dict[str, object]:
    """Параметры из `ros__parameters`; вложенные - через точку, как их называет ROS."""
    found: dict[str, object] = {}
    for name, value in block.items():
        if isinstance(value, dict):
            found.update(yaml_parameters(value, f"{prefix}{name}."))
        else:
            found[f"{prefix}{name}"] = value
    return found


def need_ros() -> None:
    if not os.environ.get("ROS_DISTRO"):
        pytest.skip("нет окружения ROS (переменная ROS_DISTRO не задана): узлы создаёт задание CI с ROS")


@pytest.fixture(scope="module")
def reports() -> dict[tuple[str, str], dict]:
    need_ros()
    cases = {case: ROS_ARGUMENTS.get(case, ()) for case in (*CONSTRUCTS_IN_CI, *NOT_IN_CI)}
    cases.update({(module, ""): arguments for module, (arguments, _topics) in MAIN_BUILDS_NODE.items()})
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
    unknown = sorted({*ROS_ARGUMENTS, *ENVIRONMENT} - {*CONSTRUCTS_IN_CI, *NOT_IN_CI})
    assert unknown == [], f"аргументы или окружение записаны для узлов, которых нет в списках: {unknown}"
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


def test_map_layer_hears_frames_of_one_node(reports) -> None:
    """Узел лиц собран из узла предметов. Напиши и он в эту тему - слой прочёл бы его кадры как «предметов нет»."""
    topic = "pub /perception/frames"
    writers = [module for (module, _), report in reports.items() if topic in report.get("topics", ())]
    assert writers == ["rob_box_perception.vision_hailo_node"]


@pytest.mark.parametrize(
    "case",
    [case for case, arguments in ROS_ARGUMENTS.items() if "--params-file" in arguments],
    ids=lambda case: f"{case[0]}:{case[1]}",
)
def test_node_gets_every_value_of_its_params_file(case: tuple[str, str], reports) -> None:
    """Ключ, которого узел не объявил, и блок с чужим именем узла ROS пропускает молча: файл есть, толку нет."""
    report = reports[case]
    if not report["constructed"]:
        pytest.skip("узел не создался, причину называет test_node_constructs_and_shuts_down")
    arguments = ROS_ARGUMENTS[case]
    params_file = arguments[arguments.index("--params-file") + 1].replace("{repo}", str(repo_root()))
    set_by_test = {argument.partition(":=")[0] for argument in arguments}
    lost = {}
    for block in yaml.safe_load(Path(params_file).read_text(encoding="utf-8")).values():
        for name, value in yaml_parameters(block["ros__parameters"]).items():
            if name not in report["parameters"]:
                lost[name] = "узел такого параметра не объявляет"
            elif name not in set_by_test and report["parameters"][name] != value:
                lost[name] = f"в файле {value!r}, у узла {report['parameters'][name]!r}"
    if lost:
        pytest.fail(
            f"{case[1]} не получил значения из {params_file}: {lost}. Не объявлен - объяви в узле или убери ключ "
            "из файла. Объявлен, а значение осталось прежним, - сверь имя блока в файле с именем узла.",
            pytrace=False,
        )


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


@pytest.mark.parametrize("module", ["dock_tag_pose_node", "dock_ceiling_pose_node"])
def test_dock_pose_node_without_its_tag_exits_with_a_reason(module: str) -> None:
    """Без номера метки и без раскладки узел не ждёт: пишет причину, разбирается и выходит с кодом 1."""
    need_ros()
    report = run_node(f"rob_box_perception.{module}", "", ())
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
