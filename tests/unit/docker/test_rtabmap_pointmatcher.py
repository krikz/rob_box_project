"""Ядро rtabmap в базе робота и в образе сима пересобирается с libpointmatcher (#6302, Lyrical).

На Humble ICP одометрии шёл через libpointmatcher: introlab брал его из ``ros-humble-libpointmatcher``. В Lyrical
libpointmatcher и libnabo не выпущены (в ``rosdistro`` ``lyrical/distribution.yaml`` у них нет ``version``), и
rtabmap собран без него — и в образе introlab (база робота), и в apt (сим). Умолчания ICP задаёт одна строка
``Version.h`` (``#define RTABMAP_POINTMATCHER``): без неё ``Icp/Strategy`` 1→0 (PCL), ``Icp/PointToPlane``
true→false, ``Icp/MaxCorrespondenceDistance`` 0,1→0,05. Наши конфиги их не задают — одометрия на Lyrical молча
сменила алгоритм, ``icp_odometry`` на Pi 5 занял 65–100 % ядра против 26 % (доска KEK 20.12, 14:17Z и 14:42Z).

``docker/base/rtabmap/rtabmap_pointmatcher.sh`` собирает libnabo и libpointmatcher статически и пересобирает ядро ТОЙ
ЖЕ версии из тех же исходников, меняя только ``librtabmap_core`` и ``Version.h``: ``rtabmap_ros`` образа собран против
установленных заголовков. Сам скрипт сверяет заголовки ядра и ``Version.h`` при сборке; здесь — что его зовут оба
образа с нужными префиксом и исходниками, а исходники ядра базы — от того образа introlab, что стоит в ``FROM``.
"""

import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "docker" / "base" / "rtabmap" / "rtabmap_pointmatcher.sh"
BASE = ROOT / "docker" / "base" / "Dockerfile.rtabmap"
SIM = ROOT / "docker" / "sim" / "Dockerfile"

# Индекс introlab3it/rtabmap_ros:lyrical-latest → коммит introlab/rtabmap, из которого собрано его ядро
# (provenance-аттестация arm64 его основы introlab3it/rtabmap:resolute, vcs:revision). Сменили FROM — найдите
# коммит в аттестации нового индекса (docker buildx imagetools inspect --format '{{json .Provenance}}') и добавьте сюда.
INTROLAB_CORE_BY_INDEX = {
    "sha256:978f5e765520bbe72d57dddede174b9cfe509010f14c4e9da535ed7b5b85f610": "239e8469223b06b226ea625dc187860a51d75257",
}

SHA256 = re.compile(r"[0-9a-f]{64}")


def _instructions(path: Path) -> list:
    """Инструкции Dockerfile одной строкой каждая, без комментариев и продолжений строк."""
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if not line.lstrip().startswith("#")]
    joined = re.sub(r"\\\n", " ", "\n".join(lines))
    return [" ".join(line.split()) for line in joined.splitlines() if line.strip()]


def _arg(path: Path, name: str) -> str:
    found = re.findall(rf"^ARG {name}=(\S+)$", path.read_text(encoding="utf-8"), flags=re.MULTILINE)
    assert len(found) == 1, f"{path.name}: ожидался один ARG {name}, найдено {found}"
    return found[0]


def _runs_of_script(path: Path) -> tuple:
    """(RUN шага deps, RUN шага core, инструкции): два слоя — сбой ядра не выбрасывает собранный libpointmatcher."""
    instructions = _instructions(path)
    runs = [n for n, i in enumerate(instructions) if i.startswith("RUN ") and "rtabmap_pointmatcher.sh" in i]
    assert len(runs) == 2, f"{path.name}: скрипт — двумя RUN (deps, core), найдено {len(runs)}"
    deps, core = runs
    assert instructions[deps].endswith("bash /tmp/rtabmap_pointmatcher.sh deps"), instructions[deps]
    assert "bash /tmp/rtabmap_pointmatcher.sh core" in instructions[core], instructions[core]
    return deps, core, instructions


def _run_of_script(path: Path) -> tuple:
    """RUN шага core и инструкции."""
    _, core, instructions = _runs_of_script(path)
    return core, instructions


def test_script_pins_its_sources_and_stops_on_mismatch() -> None:
    text = SCRIPT.read_text(encoding="utf-8")
    assert text.startswith("#!/usr/bin/env bash\n") and "set -euo pipefail" in text
    for name in ("LIBNABO", "LIBPOINTMATCHER"):
        assert re.search(rf"^{name}_VERSION=\d+\.\d+\.\d+$", text, flags=re.MULTILINE), name
        assert re.search(rf"^{name}_SHA256=[0-9a-f]{{64}}$", text, flags=re.MULTILINE), name
    # Каждый архив сверяется по sha256.
    fetches = re.findall(r'^\s*fetch "https://codeload\.github\.com/[^"]+" \\?\s*"(\$[A-Z0-9_]+)"', text, flags=re.MULTILINE)
    assert sorted(fetches) == ["$LIBNABO_SHA256", "$LIBPOINTMATCHER_SHA256", "$RTABMAP_SHA256"], fetches
    assert 'sha256sum -c -' in text
    # Статически и с -fPIC: обе библиотеки входят в librtabmap_core.so.
    assert text.count("-DCMAKE_POSITION_INDEPENDENT_CODE=ON") == 2
    assert "-DSHARED_LIBS=OFF" in text and "-DBUILD_SHARED_LIBS=OFF" in text
    # Сверки, без которых подмена ядра небезопасна или бесполезна.
    assert "cmp -s" in text, "нет сверки заголовков ядра с установленными"
    # Ядро ищет g2o и GTSAM в /opt/ros/<дистрибутив>: без окружения ROS Version.h теряет RTABMAP_G2O/GTSAM
    # (arm64, прогон 50650677434 — сверка остановила сборку).
    assert '/opt/ros/${ROS_DISTRO:-lyrical}/setup.sh' in text
    assert '"$added" != "RTABMAP_POINTMATCHER"' in text, "нет сверки Version.h"
    for expected in ('Icp/Strategy = "1"', 'Icp/PointToPlane = "true"', 'Icp/MaxCorrespondenceDistance = "0.1"'):
        assert expected in text, expected


@pytest.mark.parametrize(
    ("path", "copy_source", "prefix"),
    [
        (BASE, "rtabmap/rtabmap_pointmatcher.sh", "/usr/local"),
        (SIM, "docker/base/rtabmap/rtabmap_pointmatcher.sh", "/opt/ros/lyrical"),
    ],
)
def test_both_images_rebuild_the_core_with_their_prefix(path: Path, copy_source: str, prefix: str) -> None:
    deps, core, instructions = _runs_of_script(path)
    assert instructions[deps - 1] == f"COPY {copy_source} /tmp/rtabmap_pointmatcher.sh", instructions[deps - 1]
    for package in ("libboost-program-options-dev", "libboost-date-time-dev", "libboost-chrono-dev", "libyaml-cpp-dev"):
        assert package in instructions[deps], f"{path.name}: {package} нужен libpointmatcher"
    command = instructions[core]
    assert f"RTABMAP_PREFIX={prefix} " in command
    assert 'RTABMAP_REF="$RTABMAP_CORE_REF"' in command and 'RTABMAP_SHA256="$RTABMAP_CORE_SHA256"' in command
    assert SHA256.fullmatch(_arg(path, "RTABMAP_CORE_SHA256"))
    # ARG исходников ядра — после шага deps: их смена не пересобирает libpointmatcher.
    refs = [n for n, i in enumerate(instructions) if i.startswith("ARG RTABMAP_CORE_")]
    assert refs and min(refs) > deps, (refs, deps)


def test_base_core_source_is_the_one_of_the_introlab_image() -> None:
    index = re.search(r"^FROM introlab3it/rtabmap_ros:lyrical-latest@(sha256:[0-9a-f]{64})$",
                      BASE.read_text(encoding="utf-8"), flags=re.MULTILINE)
    assert index, "FROM базы rtabmap должен быть закреплён по digest"
    assert index.group(1) in INTROLAB_CORE_BY_INDEX, (
        f"новый индекс {index.group(1)}: впишите в INTROLAB_CORE_BY_INDEX коммит ядра из его provenance"
    )
    assert _arg(BASE, "RTABMAP_CORE_REF") == INTROLAB_CORE_BY_INDEX[index.group(1)]
    run, instructions = _run_of_script(BASE)
    # Те же опции, что у introlab (docker/resolute/Dockerfile: cmake -DWITH_OPENGV=ON).
    assert 'RTABMAP_CMAKE_ARGS="-DWITH_OPENGV=ON"' in instructions[run]
    # Через прокси apt: до его удаления.
    removal = next(n for n, i in enumerate(instructions) if i == "RUN rm -f /etc/apt/apt.conf.d/02proxy")
    assert run < removal


def test_sim_rebuilds_the_packaged_version_after_the_last_upgrade() -> None:
    run, instructions = _run_of_script(SIM)
    upgrades = [n for n, i in enumerate(instructions) if "dist-upgrade" in i]
    assert upgrades and max(upgrades) < run, "apt после пересборки вернул бы пакетное ядро без libpointmatcher"
    assert re.fullmatch(r"\d+\.\d+\.\d+-lyrical", _arg(SIM, "RTABMAP_CORE_REF"))
    # В пакете RealSense2 выключен, а librealsense2 в образе сима есть: без флага Version.h разойдётся.
    assert 'RTABMAP_CMAKE_ARGS="-DWITH_REALSENSE2=OFF"' in instructions[run]



# ── Правки ядра (#6302) ──────────────────────────────────────────────────────

PATCHES = ROOT / "docker" / "base" / "rtabmap" / "patches"
SCAN_INIT_PATCH = PATCHES / "0001-odomf2m-scan-init-min-complexity.patch"


def test_core_patches_are_applied_after_the_header_check() -> None:
    """Правки ложатся на исходники после побайтной сверки заголовков с установленными: установленные заголовки
    остаются прежними (rtabmap_ros образа собран против них), не легла — сборка стоит."""
    text = SCRIPT.read_text(encoding="utf-8")
    header_check = text.index("заголовков ядра не совпали")
    applying = text.index('patch -d "$work/rtabmap" -p1 --forward --batch')
    building = text.index('cmake -S "$work/rtabmap"')
    assert header_check < applying < building
    assert 'не легла на $RTABMAP_REF" >&2' in text
    # Правка 0001 — новый параметр ядра; сборка сверяет, что он виден в rtabmap-console --params.
    assert 'OdomF2M/ScanInitMinComplexity = "-1.0"' in text


@pytest.mark.parametrize(
    ("path", "copy_source"),
    [(BASE, "rtabmap/patches"), (SIM, "docker/base/rtabmap/patches")],
)
def test_both_images_copy_the_patches_for_the_core_step_only(path: Path, copy_source: str) -> None:
    deps, core, instructions = _runs_of_script(path)
    copies = [n for n, i in enumerate(instructions) if i == f"COPY {copy_source} /tmp/rtabmap_patches"]
    assert len(copies) == 1, f"{path.name}: правки ядра — одним COPY"
    # После шага deps: правка ядра не пересобирает libpointmatcher (под qemu ~30 мин).
    assert deps < copies[0] < core
    assert "patch" in instructions[core].split("--no-install-recommends", 1)[1].split("&&", 1)[0]
    assert "rm -rf /tmp/rtabmap_pointmatcher.sh /tmp/rtabmap_patches" in instructions[core]


def test_scan_init_patch_adds_one_parameter_and_one_gate() -> None:
    """0001: OdomF2M/ScanInitMinComplexity (умолчание -1 — как Icp/PointToPlaneMinComplexity, прежнее поведение) и
    порог первого кадра F2M из него. Только два файла ядра; CRLF контекста Parameters.h — как у апстрима."""
    raw = SCAN_INIT_PATCH.read_bytes()
    files = re.findall(rb"^\+\+\+ b/(\S+)", raw, flags=re.MULTILINE)
    assert files == [b"corelib/include/rtabmap/core/Parameters.h", b"corelib/src/odometry/OdometryF2M.cpp"]
    added = [line for line in raw.split(b"\n") if line.startswith(b"+") and not line.startswith(b"+++")]
    assert any(b"RTABMAP_PARAM(OdomF2M, ScanInitMinComplexity, float, -1.0," in line for line in added)
    assert any(b"Parameters::kOdomF2MScanInitMinComplexity()" in line for line in added)
    assert not [line for line in raw.split(b"\n") if line.startswith(b"-") and not line.startswith(b"---")], \
        "правка только добавляет строки"
