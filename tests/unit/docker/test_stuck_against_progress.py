"""Патч #5003: упор в препятствие — свой отказ прогресса, без CPython (#5021).

Humble SimpleProgressChecker абортит FollowPath только после 30 с без
смещения 0.08 м. У стены DWB смещается вдоль стены, и NavigateRecovery
(ClearThenEscape, #5000) не тикается. Патч решает в самом controller_server:
команда держится, центр стоит, по курсу клетка препятствия —
``Failed to make progress: stuck against obstacle``.

#5021: встроенный CPython в конструкторе ронял процесс (Py_Initialize до spin,
2 из 4 стартов образа dev-b3de9ff). Решение — код на C++, не вызов
rob_box_teleop.stuck_against из процесса контроллера (ADR-0148).
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import urllib.request
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
NAV2_DIR = REPO / "docker" / "main" / "nav2"
PATCH = NAV2_DIR / "controller_stuck_against.patch"
DOCKERFILE = NAV2_DIR / "Dockerfile"
PINNED_COMMIT = "c98a7dbad3e9b5f196cdc8b6384b3355d311150d"  # Nav2 1.5.4, Lyrical (#6302)
UPSTREAM_CPP = (
    f"https://raw.githubusercontent.com/ros-navigation/navigation2/"
    f"{PINNED_COMMIT}/nav2_controller/src/controller_server.cpp"
)
UPSTREAM_HPP = (
    f"https://raw.githubusercontent.com/ros-navigation/navigation2/"
    f"{PINNED_COMMIT}/nav2_controller/include/nav2_controller/controller_server.hpp"
)
UPSTREAM_CMAKE = (
    f"https://raw.githubusercontent.com/ros-navigation/navigation2/" f"{PINNED_COMMIT}/nav2_controller/CMakeLists.txt"
)
UPSTREAM_MAIN = (
    f"https://raw.githubusercontent.com/ros-navigation/navigation2/" f"{PINNED_COMMIT}/nav2_controller/src/main.cpp"
)

# Nav2 1.5: отказ прогресса — FailedToMakeProgress (код FAILED_TO_MAKE_PROGRESS), как у штатной проверки.
THROW = 'throw nav2_core::FailedToMakeProgress("Failed to make progress: stuck against obstacle")'
# #5021: ни одного вызова CPython в том, что линкуется в controller_server.
CPYTHON = re.compile(r"Py_Initialize|Py_IsInitialized|PyGILState_Ensure|PyRun_SimpleString")
# Вызов проверки из конструктора или on_configure. Тик computeAndPublishVelocity
# — единственное место, где проверка имеет право тикать.
CTOR_OR_CONFIGURE_CALL = re.compile(r"stuckAgainst\w*\s*\(")


def _added(text: str) -> str:
    return "\n".join(line[1:] for line in text.splitlines() if line.startswith("+") and not line.startswith("+++"))


def _fetch(url: str) -> bytes:
    try:
        with urllib.request.urlopen(url, timeout=30) as resp:
            return resp.read()
    except Exception as exc:  # noqa: BLE001 — honest fail if upstream unreachable
        pytest.fail(f"could not fetch pinned Nav2 source: {exc}")


def test_patch_names_the_stuck_failure_and_does_not_touch_thresholds():
    added = _added(PATCH.read_text(encoding="utf-8"))
    assert THROW in added
    assert "stuckAgainstObstacle" in added
    # Решение в патче, не в импорте Python-модуля.
    assert "rob_box_teleop.stuck_against" not in added
    assert "reset_controller_state" not in added
    # Полоса — коридор защиты (stop_m 0.20), не касание борта (0.08): иначе
    # стена, до которой защита уже держит стоп, отказом не считается.
    assert "kBlockGapM = 0.20" in added
    assert "kBlockGapM = 0.08" not in added
    # Чужие пороги патч не двигает: радиус и окно остаются в nav2_params.yaml.
    assert "required_movement_radius:" not in added
    assert "movement_time_allowance" not in added
    assert "xy_goal_tolerance" not in added
    assert "terminate_all" not in added


def test_stuck_progress_uses_the_scan_odometry_frame_configured_on_the_robot():
    config = yaml.safe_load((NAV2_DIR.parent / "config/nav2/nav2_params.yaml").read_text(encoding="utf-8"))
    assert config["controller_server"]["ros__parameters"]["stuck_progress_frame"] == "icp_odom"
    local = config["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["global_frame"] == "odom"


def test_compiled_stuck_check_uses_icp_motion_and_forgets_tracking_loss(tmp_path):
    prefix = []
    if not shutil.which("c++") and os.name == "nt":
        prefix = ["wsl.exe", "--cd", str(tmp_path), "--exec"]
    tree = _patched_tree(tmp_path) / "nav2_controller"
    cpp = (tree / "src/controller_server.cpp").read_text(encoding="utf-8")
    header = (tree / "include/nav2_controller/controller_server.hpp").read_text(encoding="utf-8")

    def between(source, start, end):
        first = source.index(start)
        last = source.index(end, first)
        return source[first:last]

    declarations = between(header, "  static constexpr double kWindowS", "  std::string stuck_progress_frame_")
    methods = between(
        cpp, "void ControllerServer::stuckAgainstReset()", "bool ControllerServer::stuckAgainstCourseBlocked("
    )
    # #5551: и чтение клеток у корпуса (stuckAgainstSpinBlocked) — оно стоит перед stuckAgainstObstacle.
    methods += between(
        cpp, "bool ControllerServer::stuckAgainstSpinBlocked(", "void ControllerServer::updateGlobalPath()"
    )
    (tmp_path / "motion_declarations.inc").write_text(declarations, encoding="utf-8")
    (tmp_path / "motion_methods.inc").write_text(methods, encoding="utf-8")
    shutil.copyfile(Path(__file__).with_name("stuck_odom_progress.cpp"), tmp_path / "case.cpp")
    subprocess.run([*prefix, "c++", "-std=c++17", "case.cpp", "-o", "regression"], cwd=tmp_path, check=True)
    subprocess.run([*prefix, "./regression"], cwd=tmp_path, check=True)


def test_turn_in_place_is_motion_in_the_patch_and_in_its_python_twin():
    """#5512: поворот на месте — прогресс. Порог один у патча C++ и у близнеца на Python.

    Стенд HIL 12.12.2026: подъезд доворачивал корпус на месте у стены, контроллер под его полом считал команды,
    и признак рвал FollowPath (2 раза на 30 коротких целей). Поведение держит прогон ``stuck_odom_progress.cpp``
    выше; здесь — что обе копии правила смотрят на курс и одним числом.
    """
    import sys

    sys.path.insert(0, str(REPO / "src" / "rob_box_teleop"))
    try:
        from rob_box_teleop.stuck_against import PROGRESS_YAW_RAD
    finally:
        sys.path.pop(0)
    added = _added(PATCH.read_text(encoding="utf-8"))
    assert f"kProgressYawRad = {PROGRESS_YAW_RAD}" in added
    assert "double yaw{0.0};" in added
    assert "const double turn = std::remainder(sample.yaw - start.yaw, 6.283185307179586);" in added
    # Мера — размах курса в окне, а не отклонение от его начала: корпус, который повернул и вернулся, двигался.
    assert "if (turn_high - turn_low > yaw_rad) {" in added
    # Порог поворота и радиус проверка упора по курсу подаёт сама; у запертого разворота они свои (#5551).
    assert "stuckMotionStationary(stuck_samples_, kWindowS, kProgressRadiusM, kProgressYawRad)" in added
    assert "stuckOdomStationary(now_s, kWindowS, kProgressRadiusM, kProgressYawRad)" in added
    # Курс пишется в оба окна: по одометрии ICP и по позе контроллера.
    assert "tf2::getYaw(msg->pose.pose.orientation), false}" in added
    assert "tf2::getYaw(pose.pose.orientation), held}" in added
    # Радиус прогресса и окно правка не трогает.
    assert "kProgressRadiusM = 0.08" in added
    assert "kWindowS = 2.0" in added


def test_locked_turn_in_place_is_in_the_patch_with_the_numbers_of_its_python_twin():
    """#5551: запертый разворот на месте — второй признак упора. Числа одни у патча C++ и у близнеца на Python.

    Стенд HIL 12.12.2026: робот носом в 0.08 м от стены, до курса цели 102° — DWB хода не командует
    (`RotateToGoal`), разворот не проходит по габариту (`ObstacleFootprint`), первый признак молчит: 66.9 с на
    цель в 0.23 м. Поведение держит прогон ``stuck_odom_progress.cpp``; здесь — что обе копии правила считают
    одними числами, а габарит в патче — тот же, что у local_costmap.
    """
    import json
    import sys

    sys.path.insert(0, str(REPO / "src" / "rob_box_teleop"))
    try:
        from rob_box_teleop.stuck_against import (
            BLOCK_GAP_M,
            PROGRESS_RADIUS_M,
            PROGRESS_YAW_RAD,
            REST_RADIUS_M,
            REST_YAW_RAD,
            SPIN_MIN_CELLS,
            SPIN_WINDOW_S,
        )
    finally:
        sys.path.pop(0)
    added = _added(PATCH.read_text(encoding="utf-8"))
    assert f"kSpinWindowS = {SPIN_WINDOW_S}" in added
    assert f"kSpinMinCells = {SPIN_MIN_CELLS}" in added
    assert f"kBlockGapM = {BLOCK_GAP_M:.2f}" in added
    # Покой — половина порогов «сдвинулся», в обеих копиях.
    assert "kRestRadiusM = kProgressRadiusM / 2" in added
    assert "kRestYawRad = kProgressYawRad / 2" in added
    assert REST_RADIUS_M == pytest.approx(PROGRESS_RADIUS_M / 2)
    assert REST_YAW_RAD == pytest.approx(PROGRESS_YAW_RAD / 2)
    assert "stuckMotionStationary(stuck_samples_, kSpinWindowS, kRestRadiusM, kRestYawRad)" in added
    assert "stuckOdomStationary(now_s, kSpinWindowS, kRestRadiusM, kRestYawRad)" in added
    # Оба окна лежат в одном списке замеров: хранится длинное.
    assert "const double cutoff = sample.t - kSpinWindowS;" in added

    # Габарит в патче — footprint local_costmap, как у защиты корпуса и у близнеца.
    config = yaml.safe_load((NAV2_DIR.parent / "config/nav2/nav2_params.yaml").read_text(encoding="utf-8"))
    footprint = json.loads(config["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    xs = [point[0] for point in footprint]
    ys = [point[1] for point in footprint]
    for name, value in (("kXMax", max(xs)), ("kXMin", min(xs)), ("kYMax", max(ys)), ("kYMin", min(ys))):
        assert f"static constexpr double {name} = {value};" in added

    # У корпуса считаются клетки препятствия, а не вписанная инфляция: та у стены коридора есть всегда.
    scan = added[
        added.index("bool ControllerServer::stuckAgainstSpinBlocked(") : added.index(
            "bool ControllerServer::stuckAgainstObstacle("
        )
    ]
    assert "nav2_costmap_2d::LETHAL_OBSTACLE" in scan
    assert "INSCRIBED_INFLATED_OBSTACLE" not in scan
    assert "stuckNearBody(" in scan
    assert "++cells >= kSpinMinCells" in scan
    # Дереву — тот же отказ прогресса, журналу — свой текст: по нему разбор отличает один признак от другого.
    assert "throw nav2_core::FailedToMakeProgress(" in added
    assert '"Failed to make progress: stuck against obstacle, turn in place");' in added
    assert added.index("if (stuck_spin_) {") < added.index(THROW)


def test_stuck_patch_embeds_no_cpython_and_does_not_link_libpython():
    """#5021: патч и Dockerfile контроллера не зовут CPython и не линкуют libpython."""
    patch_text = PATCH.read_text(encoding="utf-8")
    df = DOCKERFILE.read_text(encoding="utf-8")
    assert CPYTHON.search(patch_text) is None, CPYTHON.findall(patch_text)
    assert "Python.h" not in patch_text
    assert "find_package(Python3" not in patch_text
    assert "Python3::Python" not in patch_text
    assert "-lpython" not in patch_text
    # Dockerfile по-прежнему ставит python3-dev: его линкует узел WouldSpinOnStall,
    # не controller_server. Линковка контроллера с libpython — только в патче.
    assert "target_link_libraries(${library_name} Python3::Python)" not in df
    assert "libcontroller_server_core.so" in df


def test_stuck_check_is_not_called_from_ctor_or_on_configure(tmp_path: Path):
    """#5021: ctor и on_configure не зовут stuckAgainst*. Образ везёт библиотеку,
    и конструктор тикает в `ros2 run` до spin — оттуда и был segfault.
    """
    src_root = _patched_tree(tmp_path)
    cpp = (src_root / "nav2_controller" / "src" / "controller_server.cpp").read_text(encoding="utf-8")
    header = (src_root / "nav2_controller" / "include" / "nav2_controller" / "controller_server.hpp").read_text(
        encoding="utf-8"
    )
    assert CPYTHON.search(cpp) is None
    assert CPYTHON.search(header) is None
    ctor = cpp.index("ControllerServer::ControllerServer(")
    ctor_end = cpp.index("ControllerServer::~ControllerServer()")
    configure = cpp.index("ControllerServer::on_configure(")
    configure_end = cpp.index("ControllerServer::on_activate(")
    tick = cpp.index("void ControllerServer::computeAndPublishVelocity()")
    assert CTOR_OR_CONFIGURE_CALL.search(cpp[ctor:ctor_end]) is None
    assert CTOR_OR_CONFIGURE_CALL.search(cpp[configure:configure_end]) is None
    assert "stuckAgainstObstacle(pose)" in cpp[tick:]


def test_dockerfile_applies_stuck_patch_after_progress_abort_on_pinned_controller():
    df = DOCKERFILE.read_text(encoding="utf-8")
    assert "controller_stuck_against.patch" in df
    assert PINNED_COMMIT in df
    assert df.index("controller_progress_abort.patch") < df.index("controller_stuck_against.patch")
    # Образ подменяет libcontroller_server_core.so — патч должен попасть в эту сборку.
    assert df.index("controller_stuck_against.patch") < df.index("libcontroller_server_core.so")
    patch_text = PATCH.read_text(encoding="utf-8")
    assert "stuckAgainstObstacle" in patch_text
    assert "stuckAgainstReset" in patch_text
    assert "kProgressRadiusM = 0.08" in patch_text
    assert "kWindowS = 2.0" in patch_text
    # #5003: стена читается в кадре корпуса. Мировые метры корпуса как индексы
    # клетки ищут полосу у начала карты и стену перед носом не видят.
    assert "tf2::getYaw" in patch_text
    assert "stuckAgainstCourseBlocked" in patch_text
    assert "worldToMapEnforceBounds" not in patch_text


def _patched_tree(tmp_path: Path) -> Path:
    src_root = tmp_path / "navigation2"
    cpp = src_root / "nav2_controller" / "src" / "controller_server.cpp"
    hpp = src_root / "nav2_controller" / "include" / "nav2_controller" / "controller_server.hpp"
    cmake = src_root / "nav2_controller" / "CMakeLists.txt"
    main = src_root / "nav2_controller" / "src" / "main.cpp"
    cpp.parent.mkdir(parents=True)
    hpp.parent.mkdir(parents=True)
    cpp.write_bytes(_fetch(UPSTREAM_CPP))
    hpp.write_bytes(_fetch(UPSTREAM_HPP))
    cmake.write_bytes(_fetch(UPSTREAM_CMAKE))
    main.write_bytes(_fetch(UPSTREAM_MAIN))
    # Lyrical (#6302): controller_goal_tf_fail не накладывается — Nav2 1.5 закрывает отказ TF сам.
    order = (
        "controller_progress_abort.patch",
        "controller_stuck_against.patch",
    )
    for name in order:
        result = subprocess.run(
            ["patch", "-p1", "--forward", "--batch", "--fuzz=0"],
            cwd=src_root,
            input=(NAV2_DIR / name).read_text(encoding="utf-8"),
            text=True,
            capture_output=True,
            check=False,
        )
        assert result.returncode == 0, f"{name}: {result.stdout}{result.stderr}"
    return src_root


def test_patch_applies_after_existing_controller_patches(tmp_path: Path):
    """Оба патча контроллера ложатся на pinned-исходник по порядку (нужна сеть)."""
    src_root = _patched_tree(tmp_path)
    cpp = src_root / "nav2_controller" / "src" / "controller_server.cpp"
    hpp = src_root / "nav2_controller" / "include" / "nav2_controller" / "controller_server.hpp"
    cmake = src_root / "nav2_controller" / "CMakeLists.txt"

    after = cpp.read_text(encoding="utf-8")
    assert THROW in after
    assert "stuckAgainstReset();" in after
    assert "have_last_cmd_ = true;" in after
    # Прежний отказ по радиусу патч не убрал.
    assert 'throw nav2_core::FailedToMakeProgress("Failed to make progress");' in after
    # Проверка упора — после записи команды этого тика, не до compute:
    # ноль из catch (NoValidControl в пределах failure_tolerance) иначе не виден.
    # И до публикации: команда тика, на котором признан упор, не уходит.
    assert after.index("Failed to make progress: stuck against obstacle") < after.index("publishVelocity(cmd_vel_2d);")
    assert after.index("have_last_cmd_ = true;") < after.index("Failed to make progress: stuck against obstacle")
    header = hpp.read_text(encoding="utf-8")
    assert "bool stuckAgainstObstacle(" in header
    assert "bool have_last_cmd_{false};" in header
    assert "std::vector<StuckSample> stuck_samples_;" in header
    cmake_text = cmake.read_text(encoding="utf-8")
    assert "Python3::Python" not in cmake_text
    assert "find_package(Python3" not in cmake_text
    # #5021: конструктор не инициализирует проверку до spin.
    assert "stuckAgainstInit" not in after
    # Nav2 1.5: параметры сервера — в ParameterHandler; stuck_progress_frame патч объявляет в on_configure.
    configure = after.index("ControllerServer::on_configure(")
    assert configure < after.index('"stuck_progress_frame"') < after.index("ControllerServer::on_activate(")
    main = (src_root / "nav2_controller" / "src" / "main.cpp").read_text(encoding="utf-8")
    assert "stuckAgainst" not in main
