"""Версия rmw_zenoh закреплена в базах робота (#6302, Lyrical).

На Lyrical ``rmw_zenoh_cpp`` идёт из apt, и каждый образ службы делает свой ``dist-upgrade`` (#6351): без pin версия
в образе — та, что была в apt в час его сборки. Поведение на проводе меняется патч-выпуском (с 0.10.5 сообщения с
``uint8[]`` идут вторым ключом ``…/_buf_cpu``, шлюз площадки их не пропускал — #6409), и пересобранная позже служба
молча перестала бы слышать соседей (Боцман и Шкипер, доска KEK 19.12.2026). Поэтому каждая база, что ставит пакет:

* до установки пишет ``/etc/apt/preferences.d/rmw-zenoh``: версия автора ``RMW_ZENOH_VERSION-*``, приоритет 1001 —
  он действует и на ``dist-upgrade`` образов служб на этой базе;
* после установки сверяет, что встала закреплённая версия, и что штатные конфиги пакета совпадают с эталоном
  ``docker/base/rmw_zenoh/default-configs.sha256`` (с ними сверены наши ``docker/common/config/zenoh_*_config.json5``).

Версия одна во всех базах: обновление — правкой ``RMW_ZENOH_VERSION`` и эталона и пересборкой всех баз и служб.
"""

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
BASE_DIR = ROOT / "docker" / "base"
REFERENCE = BASE_DIR / "rmw_zenoh" / "default-configs.sha256"
DEFAULT_CONFIGS = {"DEFAULT_RMW_ZENOH_ROUTER_CONFIG.json5", "DEFAULT_RMW_ZENOH_SESSION_CONFIG.json5"}


def _instructions(path: Path) -> list:
    """Инструкции Dockerfile одной строкой каждая, без комментариев и продолжений строк."""
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _installs_rmw_zenoh(instruction: str) -> bool:
    return "apt-get install" in instruction and re.search(r"ros-(lyrical|\$\{ROS_DISTRO\})-rmw-zenoh-cpp", instruction)


BASES = sorted(
    path.name for path in BASE_DIR.glob("Dockerfile.*") if any(_installs_rmw_zenoh(i) for i in _instructions(path))
)


def test_every_base_that_installs_rmw_zenoh_is_checked_here() -> None:
    # depthai, ros2-zenoh, rtabmap ставят пакет сами; pcl наследует его (и pin) от ros2-zenoh.
    assert BASES == ["Dockerfile.depthai", "Dockerfile.ros2-zenoh", "Dockerfile.rtabmap"]


def _version(path: Path) -> str:
    found = re.findall(r"^ARG RMW_ZENOH_VERSION=(\S+)$", path.read_text(encoding="utf-8"), flags=re.MULTILINE)
    assert len(found) == 1, f"{path.name}: ожидался один ARG RMW_ZENOH_VERSION, найдено {found}"
    return found[0]


def test_all_bases_pin_one_upstream_version() -> None:
    versions = {name: _version(BASE_DIR / name) for name in BASES}
    assert len(set(versions.values())) == 1, versions
    # Версия автора, без ревизии сборки и даты синхронизации: та же версия, пересобранная новой синхронизацией, проходит.
    assert re.fullmatch(r"\d+\.\d+\.\d+", next(iter(versions.values())))


@pytest.mark.parametrize("name", BASES)
def test_pin_is_written_before_the_package_is_installed(name: str) -> None:
    instructions = _instructions(BASE_DIR / name)
    pins = [n for n, i in enumerate(instructions) if "/etc/apt/preferences.d/rmw-zenoh" in i]
    install = [n for n, i in enumerate(instructions) if _installs_rmw_zenoh(i)]
    assert len(pins) == 1 and len(install) == 1, (pins, install)
    pin = instructions[pins[0]]
    assert pins[0] < install[0], f"{name}: pin после установки не помешает поставить другую версию"
    assert "rmw-zenoh-cpp" in pin and "zenoh-cpp-vendor" in pin
    assert r"Pin: version %s-*" in pin and "Pin-Priority: 1001" in pin and '"$RMW_ZENOH_VERSION"' in pin


@pytest.mark.parametrize("name", BASES)
def test_build_checks_the_installed_version_and_the_default_configs(name: str) -> None:
    instructions = _instructions(BASE_DIR / name)
    install = next(n for n, i in enumerate(instructions) if _installs_rmw_zenoh(i))
    guards = [n for n, i in enumerate(instructions) if "sha256sum -c -" in i]
    assert len(guards) == 1 and guards[0] > install, f"{name}: нет сверки после установки"
    guard = instructions[guards[0]]
    assert "dpkg-query -W -f='${Version}'" in guard
    assert '"$RMW_ZENOH_VERSION"-*) ;;' in guard and "exit 1" in guard
    assert "rmw-zenoh-cpp" in guard and "zenoh-cpp-vendor" in guard
    assert "share/rmw_zenoh_cpp/config/" in guard
    copy = instructions[guards[0] - 1]
    assert copy == "COPY rmw_zenoh/default-configs.sha256 /tmp/rmw_zenoh-default-configs.sha256", copy


def test_reference_lists_both_default_configs() -> None:
    lines = REFERENCE.read_text(encoding="utf-8").splitlines()
    entries = dict(reversed(line.split("  ", 1)) for line in lines)
    assert set(entries) == DEFAULT_CONFIGS
    assert all(re.fullmatch(r"[0-9a-f]{64}", digest) for digest in entries.values())
