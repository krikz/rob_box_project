"""Трассы OpenTelemetry голосовых узлов: пакеты из requirements.txt стоят в образе voice-assistant (#5413).

``rob_box_voice.observability.tracing`` без SDK и экспортёра молча работает как no-op (#1234) — это задумано для
юнит-тестов и чужих машин. На роботе это обернулось тем, что трасс не было вовсе: ``requirements.txt`` пакеты
называл, а Dockerfile образа ставит зависимости своим списком ``pip3 install`` и этот файл не читает. В образ
попадал только ``opentelemetry-api`` (зависимость ``mcp``), Tempo был пуст (10.12.2026).
"""

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
REQUIREMENTS = REPO / "src/rob_box_voice/requirements.txt"
DOCKERFILE = REPO / "docker/sound/voice_assistant/Dockerfile"
TRACING = REPO / "src/rob_box_voice/rob_box_voice/observability/tracing.py"
OTEL_BLOCK_HEADER = "# === OpenTelemetry traces"

_REQUIREMENT = re.compile(r"^([A-Za-z0-9_.-]+)\s*(==|>=|~=|<=|>|<)?\s*([A-Za-z0-9_.*+!-]+)?")


def _name(requirement: str) -> str:
    return _REQUIREMENT.match(requirement.strip()).group(1).lower().replace("_", "-")


def otel_requirements() -> list[str]:
    """Строки блока «OpenTelemetry traces» из requirements.txt пакета rob_box_voice."""
    lines = REQUIREMENTS.read_text(encoding="utf-8").splitlines()
    start = next(index for index, line in enumerate(lines) if line.startswith(OTEL_BLOCK_HEADER))
    block = []
    for line in lines[start + 1 :]:
        if line.startswith("# ==="):
            break
        if line.strip() and not line.startswith("#"):
            block.append(line.strip())
    return block


def image_pip_requirements() -> dict[str, str]:
    """Пакеты всех ``RUN pip3 install`` образа: имя → строка требования, как она стоит в Dockerfile."""
    found: dict[str, str] = {}
    command: list[str] = []
    for raw in DOCKERFILE.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not command and not line.startswith("RUN pip3 install"):
            continue
        command.append(line.rstrip("\\").strip())
        if raw.rstrip().endswith("\\"):
            continue
        for requirement in re.findall(r'"([^"]+)"', " ".join(command).split("&&")[0]):
            if " @ " not in requirement and not requirement.startswith(("import", "from")):
                found[_name(requirement)] = requirement
        command = []
    return found


def test_requirements_name_the_packages_the_tracing_module_imports():
    names = [_name(line) for line in otel_requirements()]
    assert names == ["opentelemetry-sdk", "opentelemetry-exporter-otlp", "opentelemetry-instrumentation-httpx"]
    source = TRACING.read_text(encoding="utf-8")
    for module in (
        "opentelemetry.sdk.trace",
        "opentelemetry.exporter.otlp.proto.grpc.trace_exporter",
        "opentelemetry.instrumentation.httpx",
    ):
        assert f"from {module} import" in source, module


def test_every_opentelemetry_requirement_is_installed_into_the_voice_image():
    installed = image_pip_requirements()
    assert "prometheus-client" in installed, "разбор Dockerfile сломан: соседний пакет того же слоя не найден"
    missing = [line for line in otel_requirements() if _name(line) not in installed]
    assert not missing, f"в docker/sound/voice_assistant/Dockerfile нет пакетов трасс: {missing}"


def test_image_pins_one_opentelemetry_release():
    """SDK, экспортёр и API обязаны быть одного выпуска, инструментация — парного ему (1.N.x ↔ 0.(N+21)bX).

    Требование без закрепления при следующей сборке образа взяло бы новый выпуск вместе с новым protobuf.
    """
    installed = image_pip_requirements()
    sdk = _REQUIREMENT.match(installed["opentelemetry-sdk"])
    exporter = _REQUIREMENT.match(installed["opentelemetry-exporter-otlp"])
    instrumentation = _REQUIREMENT.match(installed["opentelemetry-instrumentation-httpx"])
    assert sdk.group(2) == exporter.group(2) == instrumentation.group(2) == "=="
    assert sdk.group(3) == exporter.group(3)
    minor = int(sdk.group(3).split(".")[1])
    assert instrumentation.group(3).startswith(f"0.{minor + 21}b"), (sdk.group(3), instrumentation.group(3))
    for line in otel_requirements():
        floor = _REQUIREMENT.match(line)
        assert floor.group(2) == ">=", line
        pinned = _REQUIREMENT.match(installed[_name(line)]).group(3)
        assert _version_key(pinned) >= _version_key(
            floor.group(3)
        ), f"образ ставит {pinned}, requirements.txt просит {line}"


def _version_key(version: str) -> tuple:
    return tuple(int(part) for part in re.findall(r"\d+", version))


def test_image_build_checks_the_imports():
    """Сборка образа сама проверяет импорты: пакет поставился, а модуль не импортируется — сборка красная."""
    dockerfile = DOCKERFILE.read_text(encoding="utf-8")
    for module in (
        "opentelemetry.sdk.trace",
        "opentelemetry.exporter.otlp.proto.grpc.trace_exporter",
        "opentelemetry.instrumentation.httpx",
    ):
        assert f'python3 -c "from {module} import' in dockerfile or f"from {module} import" in dockerfile, module
