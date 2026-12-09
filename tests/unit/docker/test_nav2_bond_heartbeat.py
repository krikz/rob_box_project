"""#5301: пульс bond Nav2 — раз в 0.5 с вместо 0.1 с.

Семь серверов Nav2 и менеджер жизненного цикла слали в /bond 140 сообщений в
секунду (замер 09.12.2026, Main Pi). Тема у bond одна на всех, отбор по id идёт
уже в обработчике, поэтому каждое сообщение получает каждый процесс Nav2:
3.5–7 % ядра на процесс, около трети ядра на всё, в покое и на ходу одинаково.

Период в Humble — литерал в двух местах: nav2_util (LifecycleNode::createBond,
эта библиотека линкуется в каждый сервер) и nav2_lifecycle_manager. Параметра
нет, поэтому образ пересобирает обе библиотеки с патчем.

Чем платим: менеджер рвёт связь, когда пульса нет bond_timeout (4.0 с). Пульс
приходит раз в период, значит сервер может молчать без сброса Nav2 не 3.9 с,
а 3.5 с. Таймаут и реакция менеджера на разрыв не меняются.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
NAV2_DIR = REPO / "docker" / "main" / "nav2"
PATCH = NAV2_DIR / "bond_heartbeat_period.patch"
DOCKERFILE = NAV2_DIR / "Dockerfile"
PINNED_COMMIT = "a097086719c88f781aa59788eca29ac6ca5e56db"
UPSTREAM = f"https://raw.githubusercontent.com/ros-navigation/navigation2/{PINNED_COMMIT}"
PATCHED_FILES = (
    "nav2_util/src/lifecycle_node.cpp",
    "nav2_lifecycle_manager/src/lifecycle_manager.cpp",
)

sys.path.insert(0, str(REPO / "docker" / "main" / "scripts" / "nav2"))
from healthcheck_budget import BOND_TIMEOUT_S, PROBE_DEADLINE_S  # noqa: E402


def _fetch(url: str) -> bytes:
    import urllib.request

    try:
        with urllib.request.urlopen(url, timeout=30) as resp:
            return resp.read()
    except Exception as exc:  # noqa: BLE001 — честный отказ, если апстрим недоступен
        pytest.fail(f"could not fetch pinned Nav2 source: {exc}")


def _periods(sign: str) -> list[float]:
    """Значения setHeartbeatPeriod в строках патча с данным знаком («+» или «-»)."""
    found = []
    for line in PATCH.read_text(encoding="utf-8").splitlines():
        if line.startswith(sign) and not line.startswith(sign * 3):
            match = re.search(r"setHeartbeatPeriod\(([0-9.]+)\)", line)
            if match:
                found.append(float(match.group(1)))
    return found


def test_patch_changes_the_period_on_both_sides_and_nothing_else():
    assert _periods("-") == [0.10, 0.10]
    added = _periods("+")
    assert len(added) == 2
    # Сервер и менеджер шлют пульс с одним периодом.
    assert added[0] == added[1]
    changed = [
        line
        for line in PATCH.read_text(encoding="utf-8").splitlines()
        if line[:1] in "+-" and line[:3] not in ("+++", "---")
    ]
    # Таймаут в патче — только контекстом: ни одна изменённая строка его не трогает.
    assert not [line for line in changed if "setHeartbeatTimeout" in line]
    assert not [line for line in changed if "waitUntilFormed" in line]


def test_period_fits_the_bond_timeout_and_the_healthcheck_budget():
    period = _periods("+")[0]
    assert period > 0.10
    # Сколько сервер может молчать без сброса Nav2: таймаут минус один период (пульс мог уйти
    # прямо перед паузой). Дедлайн пробы healthcheck выбран «короче bond» — он обязан остаться
    # короче и этого окна, иначе число в healthcheck_budget.py теряет смысл.
    silence_tolerated_s = BOND_TIMEOUT_S - period
    assert PROBE_DEADLINE_S < silence_tolerated_s
    # Связь образуется по первому пульсу сервера, а менеджер ждёт её bond_timeout / 2
    # (lifecycle_manager.cpp, waitUntilFormed). Первый пульс уходит через период после start():
    # в окно ожидания должны влезть три пульса, чтобы потеря одного на обнаружении темы и
    # одного под нагрузкой не срывала запуск Nav2. Запас проектный, не замер: замер — запуск в HIL.
    assert 3 * period < BOND_TIMEOUT_S / 2


def test_dockerfile_rebuilds_util_and_manager_after_the_other_packages():
    df = DOCKERFILE.read_text(encoding="utf-8")
    assert PINNED_COMMIT in df
    assert "COPY bond_heartbeat_period.patch /tmp/bond_heartbeat_period.patch" in df
    apply_line = "patch -d /tmp/nav2-fix/src/navigation2 -p1 </tmp/bond_heartbeat_period.patch"
    assert apply_line in df
    builds = [match.start() for match in re.finditer(r"colcon build --symlink-install", df)]
    assert len(builds) == 2
    first_build, second_build = builds
    assert df.index(apply_line) < first_build
    # Первый прогон — четыре пакета против штатного nav2_util из apt, как было до #5301.
    first_select = df[first_build : df.index("--cmake-args", first_build)]
    assert "nav2_util" not in first_select
    assert "nav2_lifecycle_manager" not in first_select
    # Второй — только две библиотеки с пульсом, без тестов (тестам nav2_util нужен test_msgs).
    second_select = df[second_build : df.index("--cmake-args", second_build)]
    assert re.search(r"--packages-select\s+nav2_util\s+nav2_lifecycle_manager\b", second_select)
    second_args = df[df.index("--cmake-args", second_build) : df.index("\n", df.index("--cmake-args", second_build))]
    assert "-DBUILD_TESTING=OFF" in second_args
    # Копии — после второй сборки и до удаления дерева сборки.
    cleanup = df.index("rm -rf /tmp/nav2-fix")
    for artifact in (
        "/tmp/nav2-fix/install/nav2_util/lib/libnav2_util_core.so",
        "/tmp/nav2-fix/install/nav2_lifecycle_manager/lib/libnav2_lifecycle_manager_core.so",
        "/tmp/nav2-fix/install/nav2_lifecycle_manager/lib/nav2_lifecycle_manager/lifecycle_manager",
    ):
        assert second_build < df.index(artifact) < cleanup, artifact


def test_dockerfile_checks_which_nav2_util_the_servers_load():
    df = DOCKERFILE.read_text(encoding="utf-8")
    # Пересобранная библиотека обязана быть той, что грузят серверы из apt: проверка ldd в образе.
    assert "libnav2_util_core.so => /opt/ros/${ROS_DISTRO}/lib/libnav2_util_core.so (" in df
    assert "libnav2_lifecycle_manager_core.so => /opt/ros/${ROS_DISTRO}/lib/libnav2_lifecycle_manager_core.so (" in df
    for binary in (
        "nav2_lifecycle_manager/lifecycle_manager",
        "nav2_controller/controller_server",
        "nav2_planner/planner_server",
        "nav2_bt_navigator/bt_navigator",
    ):
        assert binary in df


def test_patch_applies_on_pinned_sources(tmp_path: Path):
    """Патч ложится на pinned-исходник обоих пакетов (нужна сеть)."""
    src = tmp_path / "navigation2"
    for rel in PATCHED_FILES:
        dest = src / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(_fetch(f"{UPSTREAM}/{rel}"))
    result = subprocess.run(
        ["patch", "-p1", "--forward", "--batch"],
        cwd=src,
        input=PATCH.read_text(encoding="utf-8"),
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, f"{result.stdout}{result.stderr}"
    period = _periods("+")[0]
    for rel in PATCHED_FILES:
        patched = (src / rel).read_text(encoding="utf-8")
        assert re.findall(r"setHeartbeatPeriod\(([0-9.]+)\)", patched) == [f"{period:.2f}"], rel
    # Сервер по-прежнему не рвёт связь сам, и таймаут у него прежний.
    node = (src / PATCHED_FILES[0]).read_text(encoding="utf-8")
    assert "bond_->setHeartbeatTimeout(4.0);" in node
    manager = (src / PATCHED_FILES[1]).read_text(encoding="utf-8")
    assert "bond_map_[node_name]->setHeartbeatTimeout(timeout_s);" in manager
