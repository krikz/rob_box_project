"""Шлюз «робот — площадка» (ADR-0178 §2.2, §2.5): белый список, собранный конфиг, стартовый скрипт, compose.

Шлюз — отдельный роутер zenoh на Main Pi. Через его линк к площадке проходит только то, что названо
в docker/main/config/site_gateway/whitelist.yaml. Тесты держат вместе четыре вещи:

* белый список равен тому, что публикует, читает и вызывает узел консоли (разбор исходника, без ROS);
* конфиг zenoh_site_gateway.json5 в репозитории равен сборке из белого списка;
* правила называют ровно эти темы: соседняя и вложенная тема под правило не попадает;
* стартовый скрипт и compose-файл запускают именно этот конфиг и не дают шлюзу молча стартовать без адреса.

Проба правил настоящими узлами ROS 2 на ПК — ADR-0178 §7. Docker и ROS тестам не нужны.
"""

from __future__ import annotations

import ast
import importlib.util
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

from tests.unit.core_source import core_source

REPO = Path(__file__).resolve().parents[3]
CONFIG_DIR = REPO / "docker" / "main" / "config" / "site_gateway"
WHITELIST = CONFIG_DIR / "whitelist.yaml"
TEMPLATE = CONFIG_DIR / "zenoh_site_gateway.template.json5"
GENERATED = CONFIG_DIR / "zenoh_site_gateway.json5"
START_SCRIPT = REPO / "docker" / "common" / "scripts" / "zenoh-router" / "start_zenoh_site_gateway.sh"
COMPOSE = REPO / "docker" / "main" / "compose.site-gateway.yaml"
MAIN_COMPOSE = REPO / "docker" / "main" / "docker-compose.yaml"
QUEST_PACKAGE = REPO / "src" / "rob_box_quest" / "rob_box_quest"
CORE_PACKAGE = core_source("src/rob_box_core/rob_box_core")  # пакет ядра по пину (#4932)
WRITE_COMMAND = "python scripts/quest/render_site_gateway.py --write"

SH = shutil.which("sh")
needs_sh = pytest.mark.skipif(SH is None, reason="нет sh в PATH")


def _load(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gateway = _load(REPO / "scripts" / "quest" / "render_site_gateway.py")
motion_halt = _load(REPO / "src" / "rob_box_nav_common" / "rob_box_nav_common" / "motion_halt.py")


# --------------------------------------------------------------------------------------------------------------
# Что узел консоли публикует, читает и вызывает — по исходнику.
# --------------------------------------------------------------------------------------------------------------

# Параметр узла, из которого берётся имя темы: выражение в коде -> имя параметра.
PARAMETER_OF = {
    "self._avatar_tts_audio_topic": "avatar_tts_audio_topic",
    "self._avatar_tts_audio_meta_topic": "avatar_tts_audio_meta_topic",
    "self._avatar_stt_result_topic": "avatar_stt_result_topic",
}


def _trees() -> dict[Path, ast.Module]:
    return {
        path: ast.parse(path.read_text(encoding="utf-8"))
        for path in sorted(QUEST_PACKAGE.rglob("*.py"))
        if "__pycache__" not in path.parts
    }


def _qos_text(tree: ast.Module, node: ast.expr) -> str:
    """Текст профиля QoS: для имени переменной — её определение в том же файле."""
    if isinstance(node, ast.Name):
        definitions = [
            ast.unparse(statement.value)
            for statement in ast.walk(tree)
            if isinstance(statement, ast.Assign)
            and any(isinstance(target, ast.Name) and target.id == node.id for target in statement.targets)
        ]
        assert definitions, f"не нашёл определение профиля QoS {node.id}"
        return " ".join(definitions)
    return ast.unparse(node)


def _interface() -> dict[str, set[str]]:
    """Имена в том виде, как они стоят в коде: строка или выражение. Раскладка по видам правил."""
    found: dict[str, set[str]] = {
        "to_robot": set(),
        "from_robot": set(),
        "latched": set(),
        "services": set(),
        "actions": set(),
    }
    for tree in _trees().values():
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            name = node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, "id", "")
            arguments = node.args
            if name == "create_publisher":
                found["to_robot"].add(_name_in_code(arguments[1]))
            elif name == "create_subscription":
                latched = "TRANSIENT_LOCAL" in _qos_text(tree, arguments[3])
                found["latched" if latched else "from_robot"].add(_name_in_code(arguments[1]))
            elif name == "create_client":
                found["services"].add(_name_in_code(arguments[1]))
            elif name == "ActionClient":
                found["actions"].add(_name_in_code(arguments[2]))
            elif name in ("create_service", "ActionServer"):
                raise AssertionError(
                    f"узел консоли завёл {name}: вызовы с робота на площадку шлюз не пропускает, "
                    "нужно новое правило и новая проба (ADR-0178 §2.5)"
                )
    return found


def _halt_services(own_actions: set[str]) -> set[str]:
    """Сервисы отмены общего «стой» (``MotionHalt``): их клиентов заводит не код консоли, а ``rob_box_nav_common``.

    Отмена действия, которое консоль вызывает сама, проходит по правилу этого действия.
    """
    uses_halt = any(
        isinstance(node, ast.ImportFrom) and node.module == "rob_box_nav_common.motion_halt"
        for tree in _trees().values()
        for node in ast.walk(tree)
    )
    if not uses_halt:
        return set()
    return {motion_halt.cancel_service(name) for name in motion_halt.MOTION_ACTIONS if f"/{name}" not in own_actions}


def _name_in_code(node: ast.expr) -> str:
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return _ros_name(node.value)
    return "код:" + ast.unparse(node)


def _ros_name(name: str) -> str:
    return name if name.startswith("/") else "/" + name


def _resolved(names: set[str], code_names: dict[str, str]) -> set[str]:
    resolved = set()
    for name in names:
        if not name.startswith("код:"):
            resolved.add(name)
            continue
        expression = name[len("код:") :]
        assert expression in code_names, (
            f"узел консоли берёт имя темы из выражения `{expression}`. Добавь его в code_names "
            f"файла {WHITELIST.relative_to(REPO).as_posix()} и собери конфиг: {WRITE_COMMAND}"
        )
        resolved.add(code_names[expression])
    return resolved


def test_whitelist_equals_what_the_console_node_uses() -> None:
    """Новая тема, сервис или действие в узле без строки в белом списке — и наоборот."""
    whitelist = gateway.load_whitelist(WHITELIST)
    code_names = whitelist["code_names"]
    found = _interface()
    found["services"] |= _halt_services(set(whitelist["actions"]))
    expected = {
        "to_robot": set(whitelist["to_robot"]),
        "from_robot": set(whitelist["from_robot"]),
        "latched": set(whitelist["from_robot_latched"]) | set(whitelist["from_robot_latched_no_history"]),
        "services": set(whitelist["services"]),
        "actions": set(whitelist["actions"]),
    }
    problems = []
    for section, names in found.items():
        in_code = _resolved(names, code_names)
        missing = sorted(in_code - expected[section])
        extra = sorted(expected[section] - in_code)
        if missing:
            problems.append(f"{section}: в узле есть, в белом списке нет: {missing}")
        if extra:
            problems.append(f"{section}: в белом списке есть, в узле нет: {extra}")
    assert not problems, (
        f"{WHITELIST.relative_to(REPO).as_posix()} разошёлся с узлом консоли:\n  "
        + "\n  ".join(problems)
        + f"\nПоправь белый список и собери конфиг: {WRITE_COMMAND}"
    )


# Какие сообщения несут байтовый буфер. В Lyrical поле ``uint8[]`` — это ``rosidl::Buffer``, и rmw_zenoh шлёт такие
# сообщения по ключу с участком буфера (проба 19.12.2026 в образе консоли: у издателей и подписчиков AudioData и
# CompressedImage роутер видит второй ключ …/_buf_cpu; у Odometry, LaserScan, String, OccupancyGrid, сообщений диалога,
# служб и действия Nav2 его нет). Заголовки Lyrical подтверждают: ``rosidl::Buffer`` стоит у ``uint8[]``
# (CompressedImage, Image, PointCloud2, UInt8MultiArray) и не стоит у ``int8[]`` (OccupancyGrid) и у массива
# постоянной длины ``uint8[16]`` (UUID цели действия).
#
# Тест решает по определению сообщения, а не по имени типа. Считает с запасом: последовательность ``uint8``, ``byte``
# или ``char`` (и с пределом длины) у самого типа или у вложенного. Лишняя строка в byte_buffers — правило шлюза для
# ключа, которого нет; забытая — тема, которая на Lyrical молча не доходит.

REPO_MSG_DEFINITIONS = {
    f"{path.parent.parent.name}/{path.stem}": path.read_text(encoding="utf-8")
    for path in sorted(REPO.glob("src/*/msg/*.msg"))
}

# Чужие типы: несут ли они байтовый буфер. Определений этих пакетов в репозитории нет, поэтому — таблица. Снята
# 20.12.2026 разбором установленных .msg в образе консоли Lyrical (``quest-lyrical-dev-2d29591``) тем же правилом.
# Нового чужого типа в узле консоли или в сообщении репозитория здесь нет — красный тест: посмотри определение
# (``ros2 interface show <пакет>/msg/<Тип>``) и допиши строку.
EXTERNAL_TYPE_HAS_BUFFER = {
    "audio_common_msgs/AudioData": True,
    "sensor_msgs/CompressedImage": True,
    "sensor_msgs/Image": True,
    "sensor_msgs/PointCloud2": True,
    "std_msgs/UInt8MultiArray": True,
    "action_msgs/GoalStatusArray": False,
    "builtin_interfaces/Time": False,
    "geometry_msgs/Point": False,
    "geometry_msgs/PolygonStamped": False,
    "geometry_msgs/Pose": False,
    "geometry_msgs/PoseWithCovarianceStamped": False,
    "geometry_msgs/Twist": False,
    "geometry_msgs/Vector3": False,
    "nav_msgs/OccupancyGrid": False,
    "nav_msgs/Odometry": False,
    "nav_msgs/Path": False,
    "sensor_msgs/BatteryState": False,
    "sensor_msgs/LaserScan": False,
    "std_msgs/Header": False,
    "std_msgs/String": False,
    "tf2_msgs/TFMessage": False,
    # VescState — числа; пакета в образе консоли нет, определение — в драйвере VESC на Main Pi.
    "vesc_msgs/VescStateStamped": False,
}

# Типы, которые узел берёт не строкой ``from <пакет>.msg import``: выражение в коде -> несёт ли буфер.
TYPE_EXPRESSION_HAS_BUFFER = {
    # NavigateToPose.Impl.FeedbackMessage: позы, времена и числа; идентификатор цели — uint8[16], массив
    # постоянной длины.
    "feedback": False,
}

MSG_PRIMITIVES = {
    "bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64",
    "uint64", "string", "wstring",
}  # fmt: skip
BYTE_BASES = {"uint8", "byte", "char"}
MSG_FIELD_TYPE = re.compile(r"^(?P<base>[A-Za-z0-9_/]+?)(?:<=\d+)?(?P<array>\[[^\]]*\])?$")


def _msg_field_types(definition: str) -> list[str]:
    """Типы полей определения ``.msg``; комментарии и константы пропущены."""
    types = []
    for raw in definition.splitlines():
        parts = raw.split("#", 1)[0].split()
        if len(parts) < 2 or "=" in parts[1] or (len(parts) > 2 and parts[2].startswith("=")):
            continue
        types.append(parts[0])
    return types


def carries_byte_buffer(
    type_key: str, definitions: dict[str, str], external: dict[str, bool], seen: frozenset[str] = frozenset()
) -> bool:
    """Несёт ли тип ``пакет/Тип`` байтовый буфер: последовательность байтов у него или у вложенного типа."""
    if type_key in external:
        return external[type_key]
    assert type_key in definitions, (
        f"тип сообщения {type_key} не описан: его нет ни среди .msg репозитория, ни в EXTERNAL_TYPE_HAS_BUFFER. "
        "Посмотри определение и допиши строку: забытая тема с uint8[] на Lyrical шлюз молча не пропускает (#6302)"
    )
    if type_key in seen:
        return False
    package = type_key.split("/", 1)[0]
    for field_type in _msg_field_types(definitions[type_key]):
        match = MSG_FIELD_TYPE.match(field_type)
        assert match is not None, f"{type_key}: не разобрал тип поля {field_type!r}"
        base, array = match.group("base"), match.group("array")
        if base in BYTE_BASES:
            # [] и [<=N] — последовательность; [16] — массив постоянной длины, буфером он не становится.
            if array is not None and not array[1:-1].isdigit():
                return True
            continue
        if base in MSG_PRIMITIVES:
            continue
        nested = base if "/" in base else f"{package}/{base}"
        if carries_byte_buffer(nested, definitions, external, seen | {type_key}):
            return True
    return False


def _message_imports(tree: ast.Module) -> dict[str, str]:
    """Имя в коде -> ``пакет/Тип`` по строкам ``from <пакет>.msg import <Тип> [as <имя>]`` файла."""
    names: dict[str, str] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module and node.module.endswith(".msg"):
            for alias in node.names:
                names[alias.asname or alias.name] = f"{node.module[: -len('.msg')]}/{alias.name}"
    return names


def _console_message_types() -> list[tuple[str, str, ast.expr]]:
    """Темы узла консоли: (выражение типа в коде, ``пакет/Тип`` или ``""``, имя темы как в коде)."""
    found = []
    for tree in _trees().values():
        imports = _message_imports(tree)
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
                continue
            if node.func.attr not in ("create_publisher", "create_subscription") or len(node.args) < 2:
                continue
            expression = ast.unparse(node.args[0])
            found.append((expression, imports.get(expression.rsplit(".", 1)[-1], ""), node.args[1]))
    return found


def _byte_buffer_topics() -> set[str]:
    """Темы узла консоли, у которых тип сообщения несёт байтовый буфер, — имена как в коде."""
    found: set[str] = set()
    for expression, type_key, topic in _console_message_types():
        if type_key:
            carries = carries_byte_buffer(type_key, REPO_MSG_DEFINITIONS, EXTERNAL_TYPE_HAS_BUFFER)
        else:
            assert expression in TYPE_EXPRESSION_HAS_BUFFER, (
                f"узел консоли берёт тип сообщения из выражения `{expression}`, а не импортом из <пакет>.msg. "
                "Допиши его в TYPE_EXPRESSION_HAS_BUFFER: несёт ли тип поле uint8[] (#6302)"
            )
            carries = TYPE_EXPRESSION_HAS_BUFFER[expression]
        if carries:
            found.add(_name_in_code(topic))
    return found


def test_every_message_type_of_the_console_node_is_resolved_to_its_definition() -> None:
    """Сверка по определению работает, только пока тест видит, какой тип стоит за именем в коде."""
    types = _console_message_types()
    assert len(types) >= 40, "разбор узла нашёл слишком мало издателей и подписок — тест читает не тот код?"
    by_expression = sorted({expression for expression, type_key, _ in types if not type_key})
    assert by_expression == sorted(TYPE_EXPRESSION_HAS_BUFFER), by_expression
    resolved = {type_key for _, type_key, _ in types if type_key}
    # Свои сообщения разбираются по .msg, чужие названы в таблице; заодно — таблица без лишних строк узла.
    own = {key for key in resolved if key in REPO_MSG_DEFINITIONS}
    assert {"rob_box_dialog_msgs/SpeechRequest", "rob_box_perception_msgs/VisionEvent"} <= own
    assert (resolved - own) <= set(EXTERNAL_TYPE_HAS_BUFFER), sorted(resolved - own - set(EXTERNAL_TYPE_HAS_BUFFER))


def test_a_message_carries_a_byte_buffer_by_its_definition_not_by_its_name() -> None:
    external = {"sensor_msgs/CompressedImage": True, "std_msgs/Header": False}
    definitions = {
        "pkg/Plain": (
            "std_msgs/Header header\nfloat32[] ranges\nint8[] cells\nstring<=16 name\nuint8 KIND_A=1\nuint8 kind"
        ),
        "pkg/Bytes": "uint8[] data  # сырые байты",
        "pkg/Bounded": "uint8[<=64] data",
        "pkg/Octets": "byte[] data",
        "pkg/Chars": "char[] data",
        "pkg/FixedId": "uint8[16] uuid",
        "pkg/Wraps": "string note\nBytes payload",
        "pkg/WrapsList": "pkg/Wraps[] items",
        "pkg/WithFrame": "sensor_msgs/CompressedImage frame",
        "pkg/Loop": "Loop[] children\nuint32 depth",
    }
    carries = {name: carries_byte_buffer(name, definitions, external) for name in definitions}
    assert carries == {
        "pkg/Plain": False,
        "pkg/Bytes": True,
        "pkg/Bounded": True,
        "pkg/Octets": True,
        "pkg/Chars": True,
        "pkg/FixedId": False,
        "pkg/Wraps": True,
        "pkg/WrapsList": True,
        "pkg/WithFrame": True,
        "pkg/Loop": False,
    }
    with pytest.raises(AssertionError, match="не описан"):
        carries_byte_buffer("other_msgs/Unknown", definitions, external)
    with pytest.raises(AssertionError, match="не описан"):
        carries_byte_buffer("pkg/UsesUnknown", {**definitions, "pkg/UsesUnknown": "other_msgs/Unknown item"}, external)


def test_repo_messages_are_classified_by_their_own_definitions() -> None:
    """Опора на настоящие .msg: конверт речи несёт ``uint8[]``, запрос речи и детекция — нет."""
    carries = {
        name: carries_byte_buffer(name, REPO_MSG_DEFINITIONS, EXTERNAL_TYPE_HAS_BUFFER) for name in REPO_MSG_DEFINITIONS
    }
    assert len(carries) >= 25
    assert carries["rob_box_dialog_msgs/SpeechEnvelope"] is True
    assert carries["rob_box_dialog_msgs/SpeechRequest"] is False
    assert carries["rob_box_perception_msgs/VisionEvent"] is False
    assert carries["robot_sensor_hub_msg/DeviceSnapshot"] is False


def test_byte_buffer_topics_equal_the_console_node_types() -> None:
    """Забытая тема со звуком или кадром на Humble работает, а на Lyrical шлюз её молча не пропускает (#6302)."""
    whitelist = gateway.load_whitelist(WHITELIST)
    in_code = _resolved(_byte_buffer_topics(), whitelist["code_names"])
    assert in_code, "разбор узла не нашёл ни одной темы со звуком или кадром — тест читает не тот код?"
    listed = set(whitelist["byte_buffers"])
    assert listed == in_code, (
        f"byte_buffers в {WHITELIST.relative_to(REPO).as_posix()} разошёлся с узлом консоли: "
        f"в узле есть, в списке нет: {sorted(in_code - listed)}; в списке есть, в узле нет: {sorted(listed - in_code)}. "
        f"Поправь список и собери конфиг: {WRITE_COMMAND}"
    )


def test_byte_buffer_topics_get_both_keys_in_their_direction() -> None:
    whitelist = gateway.load_whitelist(WHITELIST)
    domain = whitelist["domain_id"]
    rules = {rule["id"]: rule["keys"] for rule in gateway.site_rules(whitelist)}
    for name in whitelist["byte_buffers"]:
        rule_id = "site-sends" if name in whitelist["to_robot"] else "site-receives"
        other = "site-receives" if rule_id == "site-sends" else "site-sends"
        topic, buffer = gateway.topic_key(domain, name), gateway.buffer_key(domain, name)
        assert buffer == topic + BUFFER
        position = rules[rule_id].index(topic)
        assert rules[rule_id][position + 1] == buffer, f"{name}: ключ буфера стоит сразу за ключом темы"
        assert buffer not in rules[other], f"{name}: ключ буфера попал в обратное направление"
    plain = sorted(set(whitelist["to_robot"] + whitelist["from_robot"]) - set(whitelist["byte_buffers"]))
    every_key = [key for keys in rules.values() for key in keys]
    for name in plain:
        assert gateway.buffer_key(domain, name) not in every_key, f"{name}: темы без буфера второй ключ не получают"


def _string_constants(package: Path) -> dict[str, set[str]]:
    constants: dict[str, set[str]] = {}
    for path in sorted(package.rglob("*.py")):
        if "__pycache__" in path.parts:
            continue
        for statement in ast.parse(path.read_text(encoding="utf-8")).body:
            if isinstance(statement, ast.AnnAssign) and isinstance(statement.target, ast.Name):
                targets, value = [statement.target.id], statement.value
            elif isinstance(statement, ast.Assign):
                targets = [target.id for target in statement.targets if isinstance(target, ast.Name)]
                value = statement.value
            else:
                continue
            if isinstance(value, ast.Constant) and isinstance(value.value, str):
                for target in targets:
                    constants.setdefault(target, set()).add(value.value)
    return constants


def _parameter_defaults() -> dict[str, str]:
    defaults = {}
    for tree in _trees().values():
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == "declare_parameter"
                and len(node.args) >= 2
                and all(isinstance(argument, ast.Constant) for argument in node.args[:2])
                and isinstance(node.args[1].value, str)
            ):
                defaults[node.args[0].value] = node.args[1].value
    return defaults


def test_code_names_point_at_the_real_names() -> None:
    """code_names не верим на слово: константа и умолчание параметра читаются из исходников."""
    code_names = gateway.load_whitelist(WHITELIST)["code_names"]
    constants = _string_constants(QUEST_PACKAGE)
    for name, values in _string_constants(CORE_PACKAGE).items():
        constants.setdefault(name, set()).update(values)
    defaults = _parameter_defaults()
    for expression, ros_name in code_names.items():
        if expression in PARAMETER_OF:
            parameter = PARAMETER_OF[expression]
            assert parameter in defaults, f"узел больше не объявляет параметр {parameter} (code_names: {expression})"
            actual = {_ros_name(defaults[parameter])}
        else:
            constant = expression.rsplit(".", 1)[-1]
            assert constant in constants, f"не нашёл строковую константу {constant} (code_names: {expression})"
            actual = {_ros_name(value) for value in constants[constant]}
        assert actual == {ros_name}, f"code_names: {expression} -> {ros_name}, а в исходниках {sorted(actual)}"


@pytest.mark.parametrize("role", ["sound", "main", "vision"])
def test_compose_does_not_override_topic_parameters(role: str) -> None:
    """Умолчание параметра — настоящее имя темы, пока compose его не переопределяет."""
    text = (REPO / "docker" / role / "docker-compose.yaml").read_text(encoding="utf-8")
    overridden = sorted(parameter for parameter in PARAMETER_OF.values() if parameter in text)
    assert (
        not overridden
    ), f"docker/{role}/docker-compose.yaml задаёт {overridden}: белый список шлюза смотрит на умолчания"


# --------------------------------------------------------------------------------------------------------------
# Собранный конфиг и смысл правил.
# --------------------------------------------------------------------------------------------------------------


def test_generated_config_is_built_from_the_whitelist() -> None:
    rendered = gateway.render(TEMPLATE.read_text(encoding="utf-8"), gateway.load_whitelist(WHITELIST))
    current = GENERATED.read_text(encoding="utf-8").replace("\r\n", "\n")
    assert (
        current == rendered
    ), f"{GENERATED.relative_to(REPO).as_posix()} не равен сборке из whitelist.yaml. Запусти: {WRITE_COMMAND}"


def _includes(pattern: str, key: str) -> bool:
    """Покрывает ли выражение ключ. Участок с «@» совпадает только с самим собой: * и ** его не покрывают."""
    pattern_chunks, key_chunks = pattern.split("/"), key.split("/")

    def match(at_pattern: int, at_key: int) -> bool:
        if at_pattern == len(pattern_chunks):
            return at_key == len(key_chunks)
        chunk = pattern_chunks[at_pattern]
        if chunk == "**":
            if match(at_pattern + 1, at_key):
                return True
            return at_key < len(key_chunks) and not key_chunks[at_key].startswith("@") and match(at_pattern, at_key + 1)
        if at_key == len(key_chunks):
            return False
        if chunk == "*":
            return not key_chunks[at_key].startswith("@") and match(at_pattern + 1, at_key + 1)
        return chunk == key_chunks[at_key] and match(at_pattern + 1, at_key + 1)

    return match(0, 0)


def _site_allows(message: str, flow: str, key: str) -> bool:
    rules = gateway.site_rules(gateway.load_whitelist(WHITELIST))
    return any(
        message in rule["messages"]
        and flow in rule["flows"]
        and any(_includes(pattern, key) for pattern in rule["keys"])
        for rule in rules
    )


def _wire(name: str, kind: str = "std_msgs::msg::dds_::String_") -> str:
    """Ключ темы или сервиса на проводе: пространство имён робота, домен, имя, тип, хеш."""
    return f"robots/RBXU100001/0/{name.lstrip('/')}/{kind}/TypeHashNotSupported"


HISTORY = "/@adv/pub/0123456789abcdef0123456789abcdef/12/_"
# Участок ключа сообщения с байтовым буфером (rmw_zenoh Lyrical) и типы, у которых он есть.
BUFFER = "/" + gateway.BUFFER_CHUNK
IMAGE_TYPE = "sensor_msgs::msg::dds_::CompressedImage_"
AUDIO_TYPE = "audio_common_msgs::msg::dds_::AudioData_"

# Вид сообщения, направление на линке к площадке (ingress — от площадки), ключ, проходит ли.
POLICY = [
    # Команды площадки доходят до робота; обратно в линк они не уходят.
    ("put", "ingress", _wire("/cmd_vel_quest"), True),
    ("put", "ingress", _wire("/cmd_vel_emergency"), True),
    ("put", "ingress", _wire("/dialog/intent", "rob_box_dialog_msgs::msg::dds_::Intent_"), True),
    ("put", "egress", _wire("/cmd_vel_quest"), False),
    # Площадка не публикует в темы робота и в темы не из списка.
    ("put", "ingress", _wire("/cmd_vel"), False),
    ("put", "ingress", _wire("/odom"), False),
    ("put", "ingress", _wire("/avatar/preview_voice/result"), False),
    # Данные робота: только названные темы; вложенная тема под правило не попадает.
    ("put", "egress", _wire("/odom"), True),
    ("put", "egress", _wire("/odom/extra"), False),
    ("put", "egress", _wire("/tf"), False),
    ("put", "egress", _wire("/global_costmap/costmap_raw"), False),
    ("put", "egress", _wire("/avatar/preview_voice/result"), True),
    # К темам площадка запросов не шлёт: добора пропущенного нет.
    ("query", "ingress", _wire("/odom"), False),
    ("query", "ingress", _wire("/odom") + HISTORY, False),
    # «Защёлкнутая» тема с маленьким сообщением: история проходит.
    ("put", "egress", _wire("/voice/tts/voices"), True),
    ("query", "ingress", _wire("/voice/tts/voices") + HISTORY, True),
    ("declare_queryable", "egress", _wire("/voice/tts/voices") + HISTORY, True),
    ("reply", "egress", _wire("/voice/tts/voices"), True),
    # Карта: новые публикации проходят, истории нет — большой ответ в медленный линк задерживает издателя.
    ("put", "egress", _wire("/rtabmap/map"), True),
    ("query", "ingress", _wire("/rtabmap/map") + HISTORY, False),
    ("reply", "egress", _wire("/rtabmap/map"), False),
    ("declare_queryable", "egress", _wire("/rtabmap/map") + HISTORY, False),
    # Сервис и действие из списка; чужие — нет.
    ("query", "ingress", _wire("/supervisor/execute", "x::srv::dds_::Execute_"), True),
    ("reply", "egress", _wire("/supervisor/execute", "x::srv::dds_::Execute_"), True),
    ("query", "ingress", _wire("/rtabmap/reset", "std_srvs::srv::dds_::Empty_"), False),
    ("query", "ingress", _wire("/navigate_to_pose/_action/send_goal", "x::action::dds_::N_SendGoal_"), True),
    ("reply", "egress", _wire("/navigate_to_pose/_action/get_result", "x::action::dds_::N_GetResult_"), True),
    ("put", "egress", _wire("/navigate_to_pose/_action/feedback", "x::action::dds_::N_FeedbackMessage_"), True),
    ("query", "ingress", _wire("/follow_path/_action/send_goal", "x::action::dds_::F_SendGoal_"), False),
    # Байтовые буферы на Lyrical (#6302): кадр и звук идут по ключу с участком _buf_cpu после хеша типа.
    ("put", "egress", _wire("/camera/camera/color/image_raw/compressed", IMAGE_TYPE) + BUFFER, True),
    ("put", "ingress", _wire("/camera/camera/color/image_raw/compressed", IMAGE_TYPE) + BUFFER, False),
    ("put", "egress", _wire("/avatar/tts/audio", AUDIO_TYPE) + BUFFER, True),
    ("put", "ingress", _wire("/avatar/voice_in", AUDIO_TYPE) + BUFFER, True),
    ("put", "egress", _wire("/avatar/voice_in", AUDIO_TYPE) + BUFFER, False),
    # Тема без буфера второго ключа не получает; чужая тема и другой вид буфера не проходят.
    ("put", "egress", _wire("/odom") + BUFFER, False),
    ("put", "egress", _wire("/tf") + BUFFER, False),
    ("put", "egress", _wire("/camera/camera/color/image_raw/compressed", IMAGE_TYPE) + "/_buf_gpu", False),
    ("put", "egress", _wire("/camera/camera/color/image_raw/compressed", IMAGE_TYPE) + BUFFER + "/extra", False),
    # Граф ROS виден целиком; объявления подписчиков проходят.
    ("liveliness_token", "egress", "robots/RBXU100001/@ros2_lv/0/aa/1/2/MP/%/%/node/%odom/t/h/q", True),
    ("declare_subscriber", "ingress", _wire("/odom"), True),
]


@pytest.mark.parametrize("message,flow,key,allowed", POLICY)
def test_site_link_policy(message: str, flow: str, key: str, allowed: bool) -> None:
    assert _site_allows(message, flow, key) is allowed


@pytest.mark.parametrize("action", motion_halt.MOTION_ACTIONS)
def test_the_site_can_stop_every_motion_action_but_start_only_its_own(action: str) -> None:
    """«СТОП» и «ОТМЕНА» мостика снимают любую поездку робота; начать площадка может только действия из списка."""
    cancel = _wire(motion_halt.cancel_service(action), "action_msgs::srv::dds_::CancelGoal_")
    assert _site_allows("query", "ingress", cancel)
    assert _site_allows("reply", "egress", cancel)
    own = f"/{action}" in gateway.load_whitelist(WHITELIST)["actions"]
    start = _wire(f"/{action}/_action/send_goal", "x::action::dds_::A_SendGoal_")
    assert _site_allows("query", "ingress", start) is own


def test_data_rules_of_the_site_link_name_exact_keys() -> None:
    """Данные, запросы и ответы: ни одного ключа-шаблона шире одной темы или одного действия."""
    whitelist = gateway.load_whitelist(WHITELIST)
    prefix = f"robots/*/{whitelist['domain_id']}/"
    for rule in gateway.site_rules(whitelist):
        if not set(rule["messages"]) & {"put", "delete", "query", "reply"}:
            continue
        for key in rule["keys"]:
            assert key.startswith(prefix), f"{rule['id']}: {key}"
            tail = key[len(prefix) :]
            exact = (
                tail.endswith("/*/*")
                or tail.endswith("/*/*" + BUFFER)
                or tail.endswith("/_action/**")
                or tail.endswith("/*/*/@adv/**")
            )
            assert exact and "**" not in tail.rsplit("/", 1)[0].replace("/@adv", ""), f"{rule['id']}: {key}"


def test_board_link_names_keys_with_at_sign_explicitly() -> None:
    """Без строки **/@ros2_lv/** данные идут, а граф ROS — нет (проба ADR-0178 §7)."""
    text = GENERATED.read_text(encoding="utf-8")
    board_rule = re.search(r'\{ id: "inside-all".*?\] \},', text, re.S)
    assert board_rule, "нет правила inside-all"
    for key in ('"**"', '"**/@ros2_lv/**"', '"**/@adv/**"'):
        assert key in board_rule.group(0), f"в правиле линка к роутеру платы нет ключа {key}"
    assert 'default_permission: "deny"' in text


def test_gateway_listens_on_loopback_only() -> None:
    text = TEMPLATE.read_text(encoding="utf-8")
    assert re.search(
        r'listen: \{ endpoints: \["tcp/127\.0\.0\.1:\d+"\] \}', text
    ), "шлюз должен слушать только 127.0.0.1"
    assert re.search(r'rest: \{ http_port: "127\.0\.0\.1:8001" \}', text), "REST шлюза — только 127.0.0.1:8001"
    assert "storage_manager" not in text


def test_congestion_rule_makes_the_site_link_lossy() -> None:
    """Без правила издатель RELIABLE + KEEP_ALL стоит в publish(), пока линк к площадке занят (ADR-0178 §2.4)."""
    text = TEMPLATE.read_text(encoding="utf-8")
    rule = re.search(r'\{ id: "site-lossy".*?\},\n', text, re.S)
    assert rule, "нет правила qos.network site-lossy"
    for fragment in (
        'link_protocols: ["ws"]',
        'messages: ["put", "delete"]',
        'flows: ["egress"]',
        'key_exprs: ["**"]',
        'congestion_control: "drop"',
    ):
        assert fragment in rule.group(0), fragment


# Классы приоритета zenoh от старшего к младшему: линк шлёт очереди в этом порядке.
ZENOH_PRIORITIES = ("real_time", "interactive_high", "interactive_low", "data_high", "data", "data_low", "background")
# Класс сообщения, которому правило приоритет не назначило (rmw_zenoh публикует всё в data).
COMMON_PRIORITY = "data"
# Класс, в котором zenoh шлёт объявления (службы, подписки, токены графа) и состояние связей роутеров.
DECLARATION_PRIORITY = "control"
# Голос для шлема в порядке, в каком сообщения нужны консоли: quest_node сначала связывает запрос с сеансом шлема,
# описание звука даёт частоту, звук без запроса отбрасывается, «договорил» закрывает реплику (#4252, ADR-0078 §4).
VOICE_CLASSES = {
    "site-voice-head": ["/voice/speech/request", "/avatar/tts/audio_meta"],
    "site-voice-audio": ["/avatar/tts/audio", "/avatar/preview_voice/audio"],
    "site-voice-tail": ["/voice/speech/event"],
}
# Больше 16 пакетов в очереди zenohd 1.10.2 не принимает: шлюз не стартует (стенд #5692).
ZENOH_QUEUE_LIMIT = 16


def _qos_rules() -> dict[str, dict]:
    """Правила qos.network шаблона: id -> текст, ключи и то, что правило переписывает."""
    text = TEMPLATE.read_text(encoding="utf-8")
    block = re.search(r"  qos: \{\n    network: \[\n(.*?)\n    \],\n  \},", text, re.S)
    assert block, "нет блока qos.network"
    rules: dict[str, dict] = {}
    for match in re.finditer(r'\{ id: "([^"]+)",.*?overwrite: \{([^}]*)\} \},', block.group(1), re.S):
        keys = re.search(r"key_exprs: \[(.*?)\]", match.group(0), re.S)
        assert keys, f"у правила {match.group(1)} нет key_exprs"
        rules[match.group(1)] = {
            "text": match.group(0),
            "keys": re.findall(r'"([^"]+)"', keys.group(1)),
            "overwrite": dict(re.findall(r'(\w+): "(\w+)"', match.group(2))),
        }
    return rules


def test_no_rule_makes_the_site_link_wait() -> None:
    """Ни одно правило линка к площадке не ставит block: шлюз читает роутер платы одним линком, и пока он ждёт
    место для одного сообщения, с робота не уходит ничего, а издатели в режиме block стоят (ADR-0178 §2.4)."""
    rules = _qos_rules()
    assert set(rules) == {"site-lossy", *VOICE_CLASSES}, f"неожиданный набор правил qos.network: {sorted(rules)}"
    for rule_id, rule in rules.items():
        for fragment in ('link_protocols: ["ws"]', 'messages: ["put", "delete"]', 'flows: ["egress"]'):
            assert fragment in rule["text"], f"{rule_id}: {fragment}"
        # Правила применяются все по порядку, и поле пишет последнее подходящее: режим называет каждое.
        assert rule["overwrite"].get("congestion_control") == "drop", f"{rule_id}: режим должен быть drop"


def test_voice_for_the_headset_has_its_own_delivery_classes() -> None:
    """В общем классе голос делил два пакета очереди с камерами и на занятом линке терялся (#5692)."""
    rules = _qos_rules()
    whitelist = gateway.load_whitelist()
    domain = whitelist["domain_id"]
    for rule_id, topics in VOICE_CLASSES.items():
        for topic in topics:
            assert topic in whitelist["from_robot"], f"{topic} нет в from_robot белого списка: правило {rule_id} пустое"
        # Тема с байтовым буфером (звук) стоит в правиле обоими ключами: иначе на Lyrical она осталась бы в общем классе.
        assert rules[rule_id]["keys"] == [key for topic in topics for key in gateway.topic_keys(whitelist, topic)], rule_id
    rank = {rule_id: ZENOH_PRIORITIES.index(rules[rule_id]["overwrite"]["priority"]) for rule_id in VOICE_CLASSES}
    # Меньше номер — старше класс. Запрос и описание раньше звука, событие «договорил» — позже, всё раньше общего потока.
    assert rank["site-voice-head"] < rank["site-voice-audio"] < rank["site-voice-tail"] < ZENOH_PRIORITIES.index(
        COMMON_PRIORITY
    ), rank
    assert "priority" not in rules["site-lossy"]["overwrite"], "общее правило приоритет не трогает"


def _queue_sizes() -> dict[str, int]:
    """Очереди линка из шаблона: класс приоритета -> число пакетов."""
    text = TEMPLATE.read_text(encoding="utf-8")
    sizes = re.search(r"transport: \{ link: \{ tx: \{ queue: \{ size: \{([^}]*)\} \} \} \} \},", text)
    assert sizes, "нет transport.link.tx.queue.size"
    return {name: int(value) for name, value in re.findall(r"(\w+): (\d+)", sizes.group(1))}


def test_audio_class_queue_holds_a_whole_reply() -> None:
    """Очередь класса по умолчанию — 2 пакета: реплика из трёх и больше кусков zenoh зависела от скорости линка."""
    queue = _queue_sizes()
    audio_priority = _qos_rules()["site-voice-audio"]["overwrite"]["priority"]
    assert queue.get(audio_priority) == ZENOH_QUEUE_LIMIT, queue


def test_declaration_class_queue_holds_the_robot_graph() -> None:
    """Объявления графа робота уходят площадке одной пачкой в классе control — очередь должна её вместить (#5772).

    В очередь по умолчанию (2 пакета) пачка не помещалась: шлюз ждал места 5 с, сам закрывал связь с площадкой, и
    после переподключения у площадки не оставалось служб робота — руль и цель с мостика не работали.
    """
    queue = _queue_sizes()
    assert queue.get(DECLARATION_PRIORITY) == ZENOH_QUEUE_LIMIT, queue
    # Данные в класс объявлений не переводит ни одно правило: большая очередь держала бы там устаревшие кадры.
    for rule_id, rule in _qos_rules().items():
        assert rule["overwrite"].get("priority") != DECLARATION_PRIORITY, rule_id


def test_only_declarations_and_audio_have_a_long_queue() -> None:
    """Длинная очередь — память и задержка: она есть только у классов, которым нужна, остальные на 2 пакетах."""
    audio_priority = _qos_rules()["site-voice-audio"]["overwrite"]["priority"]
    assert set(_queue_sizes()) == {DECLARATION_PRIORITY, audio_priority}, _queue_sizes()


# --------------------------------------------------------------------------------------------------------------
# Прореживание на выходе к площадке (#5711).
# --------------------------------------------------------------------------------------------------------------

# Тема, которую шлюз прореживает, конфиг её камеры и сколько кадров в секунду должно доходить до площадки.
CEILING_TOPIC = "/ceiling_camera/image_raw/compressed"
CEILING_CAMERA_PARAMS = REPO / "docker" / "vision" / "config" / "ceiling-camera" / "camera_params.yaml"
CEILING_SITE_FPS = 5.0
# Поля и слова, которые zenohd 1.10.2 принимает в блоке downsampling. С другим полем или словом он не стартует
# (стенд ADR-0178 §7.4: `unknown variant push`, `unknown field link_protocol`), и площадка остаётся без робота.
DOWNSAMPLING_FIELDS = {"id", "interfaces", "link_protocols", "flows", "messages", "rules"}
DOWNSAMPLING_MESSAGES = {"put", "delete", "query", "reply"}


def _downsampling_items() -> dict[str, dict]:
    """Записи блока downsampling шаблона: id -> текст, имена полей, слова messages, пары (ключ, freq)."""
    text = TEMPLATE.read_text(encoding="utf-8")
    block = re.search(r"\n  downsampling: \[\n(.*?)\n  \],\n", text, re.S)
    assert block, "нет блока downsampling"
    items: dict[str, dict] = {}
    for match in re.finditer(r'\{ id: "([^"]+)",.*?rules: \[(.*?)\] \},', block.group(1), re.S):
        body, rules_text = match.group(0), match.group(2)
        outside_rules = re.sub(r'"[^"]*"', '""', body.replace(rules_text, ""))
        messages = re.search(r"messages: \[(.*?)\]", body, re.S)
        assert messages, f"у записи {match.group(1)} нет messages"
        rules = re.findall(r'\{ key_expr: "([^"]+)", freq: ([0-9.]+) \}', rules_text)
        assert len(rules) == rules_text.count("{"), f"запись {match.group(1)}: правило не в виде key_expr + freq"
        items[match.group(1)] = {
            "text": body,
            "fields": set(re.findall(r"(\w+):", outside_rules)),
            "messages": re.findall(r'"([^"]+)"', messages.group(1)),
            "rules": [(key, float(freq)) for key, freq in rules],
        }
    assert len(items) == block.group(1).count("{ id:"), "запись блока downsampling не разобрана"
    return items


def test_downsampling_block_uses_only_what_zenohd_accepts() -> None:
    """Опечатка в блоке не делает прореживание «выключенным»: с ней шлюз не стартует вовсе."""
    items = _downsampling_items()
    assert items, "блок downsampling пуст"
    for item_id, item in items.items():
        unknown = sorted(item["fields"] - DOWNSAMPLING_FIELDS)
        assert not unknown, f"{item_id}: zenohd 1.10.2 не знает полей {unknown}"
        assert item["messages"], f"{item_id}: messages не может быть пустым"
        strange = sorted(set(item["messages"]) - DOWNSAMPLING_MESSAGES)
        assert not strange, f"{item_id}: zenohd 1.10.2 не знает слов {strange} в messages"
        assert item["rules"], f"{item_id}: нет правил"
        assert all(freq > 0 for _, freq in item["rules"]), f"{item_id}: freq должен быть больше нуля"


def test_only_the_ceiling_camera_is_downsampled_and_only_towards_the_site() -> None:
    """Без link_protocols и flows правило резало бы и то, что идёт к роутеру платы; шире ключ — чужие темы."""
    items = _downsampling_items()
    assert set(items) == {"site-ceiling-camera"}, f"неожиданный набор правил downsampling: {sorted(items)}"
    item = items["site-ceiling-camera"]
    for fragment in ('link_protocols: ["ws"]', 'flows: ["egress"]', 'messages: ["put"]'):
        assert fragment in item["text"], fragment
    whitelist = gateway.load_whitelist()
    assert CEILING_TOPIC in whitelist["from_robot"], f"{CEILING_TOPIC} нет в from_robot белого списка: правило пустое"
    # Кадр — сообщение с байтовым буфером: правил два, на ключ темы (Humble) и на ключ буфера (Lyrical).
    assert CEILING_TOPIC in whitelist["byte_buffers"]
    assert [key for key, _ in item["rules"]] == gateway.topic_keys(whitelist, CEILING_TOPIC)


def test_downsampling_threshold_sits_between_camera_frames() -> None:
    """zenoh пропускает кадр, если от предыдущего пропущенного прошло не меньше 1/freq секунды. Порог на кратном
    периода камеры даёт рывки: на стенде freq 5.0 при 15 кадрах/с пропускал то третий кадр, то четвёртый."""
    parameters = yaml.safe_load(CEILING_CAMERA_PARAMS.read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    framerate = float(parameters["framerate"])
    thresholds = {freq for _, freq in _downsampling_items()["site-ceiling-camera"]["rules"]}
    assert len(thresholds) == 1, f"у ключа темы и ключа буфера один порог: {sorted(thresholds)}"
    (freq,) = thresholds
    periods = framerate / freq  # порог в периодах кадра камеры
    step = int(periods) + 1  # какой по счёту кадр после пропущенного проходит
    assert 0.25 <= periods % 1 <= 0.75, (
        f"порог прореживания 1/{freq} с — это {periods:.2f} периода камеры ({framerate} кадров/с): слишком близко "
        "к целому числу периодов, кадр на границе то проходит, то нет. Возьми freq посередине между кратными."
    )
    assert framerate / step == pytest.approx(CEILING_SITE_FPS), (
        f"до площадки дойдёт каждый {step}-й кадр: {framerate / step:.2f} кадра/с, а нужно {CEILING_SITE_FPS}"
    )


@pytest.mark.parametrize(
    "patch,reason",
    [
        ({"to_robot": ["/cmd_vel_quest", "/odom"]}, "назван дважды"),
        ({"services": ["supervisor/execute"]}, "не полное имя ROS"),
        ({"from_robot": ["/odom/*"]}, "не полное имя ROS"),
        ({"actions": ["/navigate_to_pose/"]}, "не полное имя ROS"),
        ({"code_names": {"X": "/нет_в_списке"}}, "нет ни в одном разделе"),
        ({"version": 2}, "version: 1"),
        ({"byte_buffers": ["/нет_в_списке"]}, "byte_buffers"),
        ({"byte_buffers": ["/voice/tts/voices"]}, "нужна тема из разделов to_robot, from_robot"),
        ({"byte_buffers": ["/avatar/voice_in", "/avatar/voice_in"]}, "назван дважды"),
        ({"byte_buffers": "/avatar/voice_in"}, "список имён тем"),
    ],
)
def test_whitelist_mistakes_are_refused(tmp_path: Path, patch: dict, reason: str) -> None:
    data = yaml.safe_load(WHITELIST.read_text(encoding="utf-8"))
    data.update(patch)
    broken = tmp_path / "whitelist.yaml"
    broken.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    with pytest.raises(gateway.WhitelistError, match=reason):
        gateway.load_whitelist(broken)


def test_empty_section_makes_no_rule() -> None:
    """Правило с пустым списком ключей zenoh не нужен: раздел опустел — правило исчезло."""
    whitelist = gateway.load_whitelist(WHITELIST)
    whitelist["from_robot_latched"] = []
    identifiers = [rule["id"] for rule in gateway.site_rules(whitelist)]
    assert "site-history-asks" not in identifiers and "site-history-answers" not in identifiers
    assert "site-sends" in identifiers


# --------------------------------------------------------------------------------------------------------------
# Стартовый скрипт.
# --------------------------------------------------------------------------------------------------------------


def _start(tmp_path: Path, **environment: str) -> tuple[subprocess.CompletedProcess, Path]:
    rendered = tmp_path / "gateway.json5"
    variables = {
        "PATH": os.environ.get("PATH", ""),
        "ZENOH_SITE_GATEWAY_CONFIG": GENERATED.as_posix(),
        "ZENOH_SITE_GATEWAY_CONFIG_OUT": rendered.as_posix(),
        "ZENOH_RENDER_ONLY": "1",
        "ZENOH_LISTEN_IP": "10.1.1.10",
        "ZENOH_SITE_ENDPOINT": "ws/192.0.2.7:7448",
        **environment,
    }
    result = subprocess.run(
        [SH, START_SCRIPT.as_posix()], env=variables, capture_output=True, text=True, encoding="utf-8", check=False
    )
    return result, rendered


@needs_sh
def test_start_script_puts_both_addresses_into_the_config(tmp_path: Path) -> None:
    result, rendered = _start(tmp_path)
    assert result.returncode == 0, result.stderr
    text = rendered.read_text(encoding="utf-8")
    assert 'endpoints: ["tcp/10.1.1.10:7447", "ws/192.0.2.7:7448"]' in text
    assert "${" not in text
    assert 'default_permission: "deny"' in text


@needs_sh
@pytest.mark.parametrize(
    "environment,reason",
    [
        ({"ZENOH_SITE_ENDPOINT": ""}, "ZENOH_SITE_ENDPOINT не задан"),
        ({"ZENOH_SITE_ENDPOINT": "tcp/192.0.2.7:7447"}, "только по ws"),
        ({"ZENOH_SITE_ENDPOINT": "tls/192.0.2.7:7448"}, "только по ws"),
        ({"ZENOH_SITE_ENDPOINT": "ws/192.0.2.7"}, "только по ws"),
        ({"ZENOH_SITE_ENDPOINT": "ws/192.0.2.7:7448,tcp/192.0.2.8:7447"}, "недопустимые символы"),
        ({"ZENOH_LISTEN_IP": ""}, "ZENOH_LISTEN_IP"),
        ({"ZENOH_LISTEN_IP": "main.local"}, "ZENOH_LISTEN_IP"),
    ],
)
def test_start_script_refuses_to_start_blind(tmp_path: Path, environment: dict, reason: str) -> None:
    """Линк не по ws не совпал бы ни с одним субъектом правил: шлюз работал бы и ничего не пропускал."""
    result, rendered = _start(tmp_path, **environment)
    assert result.returncode != 0
    assert reason in result.stderr, result.stderr
    assert not rendered.exists()


@needs_sh
def test_start_script_stops_on_missing_config(tmp_path: Path) -> None:
    result, _ = _start(tmp_path, ZENOH_SITE_GATEWAY_CONFIG=(tmp_path / "нет.json5").as_posix())
    assert result.returncode != 0
    assert "не найден" in result.stderr


# --------------------------------------------------------------------------------------------------------------
# Compose-файл шлюза.
# --------------------------------------------------------------------------------------------------------------


def _service() -> dict:
    return yaml.safe_load(COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-site-gateway"]


def test_deploy_does_not_pick_the_gateway_file_up() -> None:
    """Э1 — проба: шлюз запускают руками. Деплой читает docker/*/docker-compose*.y*ml."""
    assert not re.fullmatch(r"docker-compose.*\.ya?ml", COMPOSE.name)
    main_services = yaml.safe_load(MAIN_COMPOSE.read_text(encoding="utf-8"))["services"]
    assert "zenoh-site-gateway" not in main_services


def _zenoh_version(image: str) -> str:
    """Версия zenoh из имени образа роутера: штатного `eclipse/zenoh:<версия>` или своего
    `…:zenoh-router-<версия>-pr<номер>` (ADR-0179)."""
    match = re.fullmatch(r"eclipse/zenoh:(\d+\.\d+\.\d+)", image) or re.search(
        r":zenoh-router-(\d+\.\d+\.\d+)-pr\d+$", image
    )
    assert match, f"имя образа роутера не называет версию zenoh: {image}"
    return match.group(1)


def test_gateway_runs_the_same_image_as_the_board_router() -> None:
    """Шлюз — на том же образе, что роутер платы: zenoh с исправлением возврата ExprId (ADR-0179, #5242).

    Штатный `eclipse/zenoh:1.10.2` на шлюзе рос ~20 МиБ/ч и 18.12.2026 был убит по лимиту 128 МиБ посреди сеанса в
    шлеме, как роутеры плат до исправления. Образ платы на Main Pi уже есть — шлюзу его тянуть не нужно.
    """
    main_router = yaml.safe_load(MAIN_COMPOSE.read_text(encoding="utf-8"))["services"]["zenoh-router"]
    image = _service()["image"]
    assert image == main_router["image"], image
    assert _zenoh_version(image) == "1.10.2"


def test_gateway_service_is_bounded_and_stoppable() -> None:
    service = _service()
    assert service["init"] is True, "zenohd сам SIGTERM не ловит (#5340)"
    assert service["network_mode"] == "host"
    assert service["mem_limit"] == service["memswap_limit"] == "128m"
    assert service["logging"]["options"] == {"max-size": "50m", "max-file": "4"}
    assert "http://127.0.0.1:8001/@/local/router" in " ".join(service["healthcheck"]["test"])


def test_gateway_service_starts_the_generated_config() -> None:
    service = _service()
    assert service["entrypoint"] == ["/bin/sh", "/scripts/" + START_SCRIPT.name]
    assert "./config/site_gateway:/site_gateway:ro" in service["volumes"]
    assert "../common/scripts/zenoh-router:/scripts:ro" in service["volumes"]
    assert GENERATED.is_file() and START_SCRIPT.is_file()
    environment = "\n".join(service["environment"])
    assert (
        "ZENOH_SITE_ENDPOINT=${ZENOH_SITE_ENDPOINT:?" in environment
    ), "адрес площадки без умолчания: нет адреса — нет старта"
    assert "ZENOH_LISTEN_IP=${ZENOH_LISTEN_IP:-10.1.1.10}" in environment
