"""Правки драйвера лидара в Dockerfile ``lslidar`` (#6302): под закреплённый коммит и с проверкой результата.

Драйвер собирается из клона github.com/Lslidar/lslidar_ros2_driver (ветка M10P/N10P, коммит закреплён), и две его
беды правятся при сборке. Lyrical: ``ament_target_dependencies`` в ament_cmake 2.8 нет — вызов через цели пакетов.
Остановка: свой обработчик SIGINT звал ``abort()`` (код 134, дамп памяти, «process has died … exit code -6» в журнале
launch), а без обработчика узел не выходит, пока лидар молчит (цикл чтения порта ``rclcpp::ok()`` не смотрит). Поэтому
в обработчике ``abort()`` → ``_exit(0)``. Замер — в комментарии Dockerfile.

Правка без проверки результата — тихая: другой коммит или другой текст, и образ соберётся с прежней бедой. Здесь
держим, что каждая правка проверяет и исходный текст, и итог, и что идёт до сборки.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DOCKERFILE = ROOT / "docker" / "main" / "lslidar" / "Dockerfile"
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


def test_driver_patches_go_before_the_build_on_the_pinned_commit():
    pinned = _index(lambda line: line.startswith("ARG LSLIDAR_DRIVER_COMMIT="))
    cmake = _index(lambda line: "ament_target_dependencies" in line and "rev-parse HEAD" in line)
    sigint = _index(lambda line: DRIVER_SOURCE in line and "_exit(0);" in line)
    build = _index(lambda line: "colcon build" in line)
    assert pinned < cmake < sigint < build
