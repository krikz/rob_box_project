"""Правки драйвера лидара в Dockerfile ``lslidar`` (#6302, #7044, #7061): закреплённый коммит и проверка результата.

Драйвер собирается из клона github.com/Lslidar/lslidar_ros2_driver (ветка M10P/N10P, коммит закреплён), и четыре его
беды правятся при сборке. Lyrical: ``ament_target_dependencies`` в ament_cmake 2.8 нет — вызов через цели пакетов.
Остановка: свой обработчик SIGINT звал ``abort()`` (код 134, дамп памяти, «process has died … exit code -6» в журнале
launch), а без обработчика узел не выходит, пока лидар молчит (цикл чтения порта ``rclcpp::ok()`` не смотрит). Поэтому
в обработчике ``abort()`` → ``_exit(0)``. Замер — в комментарии Dockerfile. Лучи: время задом наперёд, углы мимо
измеренных и падение от пакета без единой точки — ``scan_rays.patch``, числа в его шапке. Порт, который после
сброса USB больше не лидара: драйвер держал его вечно — ``port_lost.patch``, числа там же.

Правка без проверки результата — тихая: другой коммит или другой текст, и образ соберётся с прежней бедой. Здесь
держим, что каждая правка проверяет и исходный текст, и итог, и что идёт до сборки.
"""

import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
DOCKERFILE = ROOT / "docker" / "main" / "lslidar" / "Dockerfile"
RAY_PATCH = DOCKERFILE.parent / "scan_rays.patch"
PORT_PATCH = DOCKERFILE.parent / "port_lost.patch"
DRIVER_SOURCE = "lslidar_ros2_driver/lslidar_driver/src/lslidar_driver.cc"


def _instructions() -> list:
    """Инструкции Dockerfile одной строкой каждая, без комментариев и продолжений строк."""
    lines = [line for line in DOCKERFILE.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined, current = [], ""
    for line in lines:
        if line.rstrip().endswith("\\"):
            current += line.rstrip()[:-1] + " "
            continue
        current += line
        if current.strip():
            joined.append(" ".join(current.split()))
        current = ""
    return joined


def _index(predicate) -> int:
    for number, instruction in enumerate(_instructions()):
        if predicate(instruction):
            return number
    raise AssertionError("инструкции нет в Dockerfile lslidar")


def _patch_lines(patch: Path, *marks: str) -> list:
    """Строки кусков правки с этими отметками (`` `` — контекст, ``+``, ``-``), пробелы сжаты."""
    lines = patch.read_text(encoding="utf-8").splitlines()
    first = next(number for number, line in enumerate(lines) if line.startswith("@@ "))
    return [" ".join(line[1:].split()) for line in lines[first:] if line[:1] in marks]


def test_sigint_handler_exits_instead_of_abort():
    number = _index(lambda line: DRIVER_SOURCE in line and "_exit(0);" in line)
    instruction = _instructions()[number]
    assert "sed -i 's/abort();/_exit(0);/'" in instruction
    # До правки: abort() в файле ровно один (в обработчике) — иначе текст драйвера другой, и правка не про него.
    assert "test \"$(grep -c 'abort();' \"$f\")\" = 1" in instruction
    # После: _exit(0) появился ровно один раз, abort() не осталось.
    assert "test \"$(grep -c '_exit(0);' \"$f\")\" = 1" in instruction
    assert "! grep -q 'abort()' \"$f\"" in instruction
    assert instruction.index("grep -c 'abort();'") < instruction.index("sed -i") < instruction.index("! grep -q")


def test_ray_patch_step_checks_the_source_and_the_result():
    """Что шаг ищет в драйвере после правки, то правка и пишет: разошлись — образ не соберётся, видно здесь."""
    copied = _index(lambda line: line == "COPY lslidar/scan_rays.patch /tmp/scan_rays.patch")
    number = _index(lambda line: DRIVER_SOURCE in line and "/tmp/scan_rays.patch" in line)
    assert copied < number
    before, after = _instructions()[number].split("git -C lslidar_ros2_driver apply --verbose /tmp/scan_rays.patch")
    deletes = re.compile(r"""test "\$\(grep -c 'delete packet_bytes;' "\$f"\)" = (\d+)""")
    was, became = int(deletes.search(before).group(1)), int(deletes.search(after).group(1))
    removed, added = _patch_lines(RAY_PATCH, "-"), _patch_lines(RAY_PATCH, "+")
    assert became - was == added.count("delete packet_bytes;") - removed.count("delete packet_bytes;") == -1
    sought = re.findall(r"grep -qF '([^']+)'", after)
    assert len(sought) == 2
    for text in sought:
        assert added.count(text) == 1, f"шаг ищет строку, которой правка не пишет: {text}"
        assert text not in removed


def test_port_patch_step_checks_the_source_and_the_result():
    copied = _index(lambda line: line == "COPY lslidar/port_lost.patch /tmp/port_lost.patch")
    number = _index(lambda line: DRIVER_SOURCE in line and "/tmp/port_lost.patch" in line)
    assert copied < number
    after = _instructions()[number].split("git -C lslidar_ros2_driver apply --verbose /tmp/port_lost.patch")[1]
    sought = dict(re.findall(r"""test "\$\(grep -c '([^']+)' "\$f"\)" = (\d+)""", after))
    assert sorted(sought) == ["_exit(1);", "last_packet = std::chrono::steady_clock::now();"]
    added = _patch_lines(PORT_PATCH, "+")
    for text, times in sought.items():
        assert sum(text in line for line in added) == int(times), f"правка пишет другое число строк: {text}"
    assert not _patch_lines(PORT_PATCH, "-")


def test_only_a_whole_packet_keeps_the_port():
    """Порт наш, пока с него идут пакеты лидара, а не просто байты: под прежним номером ttyACM после сброса USB может
    оказаться приёмник пульта, и его байты идут без остановки. Отметка — после контрольной суммы, перед выдачей."""
    text = _patch_lines(PORT_PATCH, " ", "+")
    mark = text.index("last_packet = std::chrono::steady_clock::now();")
    assert text.count(text[mark]) == 1
    assert text[mark - 3 : mark] == [
        "if (packet_bytes[PACKET_SIZE - 1] != N10_CalCRC8(packet_bytes, PACKET_SIZE - 1))",
        "return 0;",
        "}",
    ]
    assert text[mark + 1] == "return len;"


def test_a_lost_port_ends_the_driver_not_the_wait():
    """Выход с ошибкой до попытки открыть порт снова: контейнер поднимет докер, порт заново найдёт start_lslidar.sh."""
    text = _patch_lines(PORT_PATCH, " ", "+")
    check = text.index("if (quiet.count() > PORT_LOST_S)")
    assert check < text.index("_exit(1);") < text.index("link_time++;")
    compose = yaml.safe_load((ROOT / "docker" / "main" / "docker-compose.yaml").read_text(encoding="utf-8"))
    assert compose["services"]["lslidar"]["restart"] == "unless-stopped"


@pytest.mark.parametrize("patch", [RAY_PATCH, PORT_PATCH], ids=lambda patch: patch.name)
def test_patch_reaches_the_build_as_written(patch):
    """Контекст сборки закрыт ``*`` в .dockerignore; git apply не наложит на драйвер с LF правку с CRLF."""
    ignore = (ROOT / "docker" / "main" / ".dockerignore").read_text(encoding="utf-8").splitlines()
    assert ignore.index("*") < ignore.index(f"!lslidar/{patch.name}")
    attributes = (ROOT / ".gitattributes").read_text(encoding="utf-8").splitlines()
    assert "docker/main/lslidar/*.patch text eol=lf" in attributes
    assert b"\r" not in patch.read_bytes()


def test_rays_get_older_from_the_stamp():
    """Штамп — конец оборота, луч 0 — последний измеренный: дальше по индексу время идёт назад, и у шага времени минус.
    С плюсом icp_odometry (deskewing) на повороте сдвигал лучи не в ту сторону: перекос скана удваивался."""
    increments = [line for line in _patch_lines(RAY_PATCH, " ", "+") if line.startswith("scan->time_increment =")]
    assert increments == ["scan->time_increment = -scan_time / (last + 1);"]


def test_revolution_time_is_known_before_the_publisher_wakes():
    """``time_`` до ``notify_one`` — иначе издатель читал scan_time = 0; первый, неполный, оборот не публикуется."""
    text = _patch_lines(RAY_PATCH, " ", "+")
    keeps_start = text.index("pre_time_ = time_;")
    keeps_end = text.index("time_ = get_clock()->now();")
    wakes = text.index("pubscan_cond_.notify_one();")
    assert keeps_start < keeps_end < wakes
    assert text[wakes - 1] == "if (pre_time_.nanoseconds() > 0)"
    assert text.count("time_ = get_clock()->now();") == text.count("pubscan_cond_.notify_one();") == 1


def test_driver_patches_go_before_the_build_on_the_pinned_commit():
    pinned = _index(lambda line: line.startswith("ARG LSLIDAR_DRIVER_COMMIT="))
    cmake = _index(lambda line: "ament_target_dependencies" in line and "rev-parse HEAD" in line)
    sigint = _index(lambda line: DRIVER_SOURCE in line and "_exit(0);" in line)
    rays = _index(lambda line: DRIVER_SOURCE in line and "/tmp/scan_rays.patch" in line)
    port = _index(lambda line: DRIVER_SOURCE in line and "/tmp/port_lost.patch" in line)
    build = _index(lambda line: "colcon build" in line)
    assert pinned < cmake < sigint < rays < port < build
