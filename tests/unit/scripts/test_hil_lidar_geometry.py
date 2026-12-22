"""Стенд HIL сверяет лидар робота и сима до замка (#6715).

На роботе URDF ставит звено lslidar_n10 на -7,7° (ноль данных N10), лидар Gazebo идеальный: сим-xacro (sim:=true)
даёт 0, оверлей robot-state-publisher на время HIL (docker/main/compose.hil.yaml) передаёт LIDAR_MOUNT_YAW_DEG=0.
21.12.2026 на роботе стоял чекаут с #6728 без #6729 (-7,7° без условия) - стенд разошёлся бы с симом на 7,7° молча.
`check_lidar_geometry` в hil.sh сравнивает origin звена у xacro робота (с переменной из оверлея) и образа сима.
"""

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
HIL_SH = REPO / "scripts" / "hil" / "hil.sh"
OVERLAY = REPO / "docker" / "main" / "compose.hil.yaml"

# Тот же разбор строки оверлея, что в hil.sh (sed -n 's/^[[:space:]]*-[[:space:]]*LIDAR_MOUNT_YAW_DEG=.../p').
YAW_LINE = re.compile(r"^\s*-\s*LIDAR_MOUNT_YAW_DEG=([-0-9.][0-9.]*)\s*$", re.MULTILINE)


def _function(name: str) -> str:
    script = HIL_SH.read_text(encoding="utf-8")
    start = script.index(f"{name}() {{")
    return script[start:script.index("\n}\n", start) + 3]


def test_preflight_checks_the_lidar_right_after_the_camera():
    script = HIL_SH.read_text(encoding="utf-8")
    assert "check_camera_geometry\n    check_lidar_geometry\n" in script
    body = _function("check_lidar_geometry")
    assert "docker exec -e LIDAR_MOUNT_YAW_DEG=" in body and "robot-state-publisher" in body
    assert "xacro $sim_xacro sim:=true" in body
    assert 'name=\\"lslidar_n10_joint\\"' in body
    assert 'same_origin "$robot" "$sim"' in body
    assert '"$REPO_ROOT/docker/main/compose.hil.yaml"' in body


def test_same_origin_reads_numbers_in_the_c_locale():
    # Песочница и платы в русской локали: mawk без LC_ALL=C читает «-0.134» как «-0», и любые углы «совпадают»
    # (проверено 21.12 на песочнице, mawk 1.3.4).
    assert "LC_ALL=C awk" in _function("same_origin")


def test_overlay_gives_the_value_hil_sh_reads():
    found = YAW_LINE.findall(OVERLAY.read_text(encoding="utf-8"))
    assert found == ["0"], found


ORIGIN_CASES = [
    ('<origin rpy="0 0 0" xyz="-0.170806 -0.000331 0.4765"/>', '<origin rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4765"/>', True),
    ('<origin rpy="0 0 -0.13439035240356337" xyz="-0.170806 -0.000331 0.4765"/>',
     '<origin rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4765"/>', False),
    ('<origin rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4765"/>', '<origin rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4766"/>', False),
    ('<origin xyz="-0.170806 -0.000331 0.4765"/>', '<origin rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4765"/>', False),
    ("", '<origin rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4765"/>', False),
]


@pytest.mark.skipif(shutil.which("bash") is None or shutil.which("awk") is None, reason="нет bash/awk")
@pytest.mark.parametrize(("robot", "sim", "same"), ORIGIN_CASES)
def test_same_origin_compares_numbers_not_text(robot, sim, same):
    # Сценарий - на stdin, значения - через окружение: в аргументах командной строки кавычки портятся на Windows.
    script = _function("same_origin") + 'same_origin "$ROBOT_ORIGIN" "$SIM_ORIGIN"\n'
    env = {**os.environ, "ROBOT_ORIGIN": robot, "SIM_ORIGIN": sim}
    result = subprocess.run([shutil.which("bash"), "-s"], input=script, text=True, env=env, check=False)
    assert (result.returncode == 0) is same
