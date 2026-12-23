"""Guard #4560: Nav2 чистого сима собран с патчами робота, а шаги взяты из docker/main/nav2/Dockerfile.

До 22.12.2026 образ сима ставил Nav2 1.5.4 из apt как есть, а образ робота пересобирал контроллер, NavFn и слои карты
со своими патчами. Прогон в чистом симе шёл не тем Nav2, что робот: срыв контроллера, упёршийся корпус и статический
слой вели себя по-разному, и заметить это было нечем. Теперь ``docker/sim/robot_nav2_patches.py`` выполняет шаги
патчей из Dockerfile робота при сборке образа сима и оставляет отметку, а ``nav2_plugin_fresh.sh`` сверяет её с
чекаутом (сам скрипт проверки — ``test_sim_nav2_plugin_fresh.py``).
"""

from __future__ import annotations

import importlib.util
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SIM = REPO_ROOT / "docker" / "sim"
ROBOT_NAV2 = REPO_ROOT / "docker" / "main" / "nav2"
TOOL = SIM / "robot_nav2_patches.py"

_spec = importlib.util.spec_from_file_location("robot_nav2_patches", TOOL)
patches = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = patches  # dataclass со строковыми аннотациями ищет свой модуль здесь
_spec.loader.exec_module(patches)

SH = shutil.which("sh")
needs_sh = pytest.mark.skipif(sys.platform == "win32" or SH is None, reason="нужен sh (Linux)")

#: Маленький Dockerfile той же формы, что у робота: до патчей — свои слои, после — плагин дерева.
TOY = """FROM base
RUN слой до патчей
ARG NAV2_PATCH_SET=light
ARG NAV2_SRC_URL="https://example.org/nav2.tar.gz"
# комментарий перед COPY
COPY one.patch \\
    # комментарий внутри COPY
    two.patch {target}/
RUN echo "$NAV2_PATCH_SET $NAV2_SRC_URL" > {target}/args \\
    # комментарий внутри RUN

    && ls {target} > {target}/listing
RUN cat {target}/one.patch {target}/two.patch > {target}/built
COPY would_spin_on_stall.cpp turn_in_place_py.hpp /tmp/turn-bt/
RUN слой после патчей
"""


def _toy(tmp_path: Path, text: str = TOY) -> tuple[Path, Path]:
    source = tmp_path / "nav2"
    source.mkdir()
    target = tmp_path / "image"
    (source / "Dockerfile").write_text(text.replace("{target}", target.as_posix()), encoding="utf-8")
    (source / "one.patch").write_text("первый\n", encoding="utf-8")
    (source / "two.patch").write_text("второй\n", encoding="utf-8")
    return source, target


# ── Dockerfile робота ─────────────────────────────────────────────────────────


def test_robot_dockerfile_is_understood_and_its_patches_exist():
    steps = patches.robot_steps((ROBOT_NAV2 / "Dockerfile").read_text(encoding="utf-8"))
    assert steps.args["NAV2_PATCH_SET"] in ("light", "full")
    assert steps.args["NAV2_SRC_URL"].endswith(".tar.gz")
    assert steps.patches and all((ROBOT_NAV2 / name).is_file() for name in steps.patches)
    # Наложение патчей, сборка с подменой библиотек и проверка ABI — все три, а не часть.
    body = "\n".join(steps.runs)
    assert "patch -d" in body and "colcon build" in body and "ldd -r" in body
    assert steps.order[0][0] == "COPY", "патчи должны лечь до RUN, который их накладывает"
    # Соседние слои робота (apt, плагин дерева, healthcheck) сим не повторяет.
    assert "apt-get dist-upgrade" not in body and "would_spin_on_stall" not in body


@needs_sh
def test_robot_steps_are_valid_shell_after_joining_the_lines():
    steps = patches.robot_steps((ROBOT_NAV2 / "Dockerfile").read_text(encoding="utf-8"))
    for body in steps.runs:
        result = subprocess.run([SH, "-n", "-c", body], capture_output=True, text=True, timeout=30, check=False)
        assert result.returncode == 0, f"{result.stderr}\n{body[:300]}"


# ── Разбор ────────────────────────────────────────────────────────────────────


def test_continuations_are_joined_and_comments_inside_them_dropped(tmp_path):
    source, target = _toy(tmp_path)
    steps = patches.robot_steps((source / "Dockerfile").read_text(encoding="utf-8"))
    assert steps.args == {"NAV2_PATCH_SET": "light", "NAV2_SRC_URL": "https://example.org/nav2.tar.gz"}
    assert steps.patches == ["one.patch", "two.patch"]
    assert len(steps.runs) == 2 and not any("комментарий" in body or "слой" in body for body in steps.runs)
    image = target.as_posix()
    joined = f'echo "$NAV2_PATCH_SET $NAV2_SRC_URL" > {image}/args && ls {image} > {image}/listing'
    assert steps.runs[0].split() == joined.split()


@pytest.mark.parametrize(
    "line",
    [
        "ENV NAV2=1",
        "ADD extra.patch /tmp/",
        "COPY --from=build /a /b",
        "RUN --mount=type=cache,target=/root/.cache true",
        'RUN ["true"]',
        "RUN <<EOF",
        "ARG БЕЗ_УМОЛЧАНИЯ",
    ],
)
def test_step_the_sim_cannot_repeat_stops_the_build(line):
    """Непонятная инструкция — отказ, а не пропуск: иначе сим молча разойдётся с роботом."""
    text = TOY.replace("RUN cat", f"{line}\nRUN cat")
    with pytest.raises(patches.UnsupportedStep):
        patches.robot_steps(text)


@pytest.mark.parametrize(
    "gone",
    ["ARG NAV2_PATCH_SET=light\n", "COPY would_spin_on_stall.cpp turn_in_place_py.hpp /tmp/turn-bt/\n"],
    ids=["начало", "конец"],
)
def test_without_the_borders_the_steps_are_unknown(gone):
    assert gone in TOY
    with pytest.raises(patches.UnsupportedStep):
        patches.robot_steps(TOY.replace(gone, ""))


# ── Отметка ───────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    ("change", "named"),
    [
        (lambda source: (source / "two.patch").write_text("другой\n", encoding="utf-8"), ["two.patch"]),
        (lambda source: _edit(source, "RUN cat", "RUN sort"), [patches.STEPS_NAME]),
        (lambda source: _edit(source, "=light", "=full"), [patches.STEPS_NAME]),
        (lambda source: _edit(source, "    two.patch", "   "), ["two.patch"]),
        (lambda source: _edit(source, "# комментарий перед COPY", "# другой комментарий"), []),
        (lambda source: _edit(source, "слой до патчей", "другой слой"), []),
        (lambda source: _edit(source, "слой после патчей", "другой слой"), []),
        (lambda source: None, []),
    ],
    ids=["патч", "шаг", "набор патчей", "патч убран", "комментарий", "слой до", "слой после", "без правок"],
)
def test_mark_differs_exactly_when_the_nav2_of_the_robot_does(tmp_path, change, named):
    source, _target = _toy(tmp_path)
    mark = tmp_path / "nav2_patches.sha256"
    mark.write_text("".join(f"{digest}  {name}\n" for name, digest in patches.mark(source).items()), encoding="utf-8")
    change(source)
    assert patches.changed(source, mark) == named
    assert patches.main(["check", str(source), "--mark", str(mark)]) == (1 if named else 0)


def _edit(source: Path, old: str, new: str) -> None:
    dockerfile = source / "Dockerfile"
    text = dockerfile.read_text(encoding="utf-8")
    assert text.count(old) == 1, old
    dockerfile.write_text(text.replace(old, new), encoding="utf-8")


def test_unreadable_checkout_is_not_a_fresh_image(tmp_path, capsys):
    source, _target = _toy(tmp_path)
    mark = tmp_path / "nav2_patches.sha256"
    mark.write_text("0  one.patch\n", encoding="utf-8")
    (source / "one.patch").unlink()
    assert patches.main(["check", str(source), "--mark", str(mark)]) == 1
    assert "one.patch" in capsys.readouterr().err


# ── Сборка ────────────────────────────────────────────────────────────────────


@needs_sh
def test_build_repeats_the_steps_in_order_and_leaves_the_mark(tmp_path):
    source, target = _toy(tmp_path)
    mark = tmp_path / "opt" / "rob_box" / "nav2_patches.sha256"
    assert patches.main(["build", str(source), "--mark", str(mark)]) == 0
    # ARG виден шагам, патчи лежат на месте до первого RUN, второй RUN идёт после первого.
    assert (target / "args").read_text(encoding="utf-8") == "light https://example.org/nav2.tar.gz\n"
    assert (target / "listing").read_text(encoding="utf-8").split() == ["args", "listing", "one.patch", "two.patch"]
    assert (target / "built").read_text(encoding="utf-8") == "первый\nвторой\n"
    assert patches.main(["check", str(source), "--mark", str(mark)]) == 0


@needs_sh
def test_failed_step_stops_the_build_without_a_mark(tmp_path, capfd):
    source, target = _toy(tmp_path, TOY.replace("&& ls {target}", "&& exit 7 && ls {target}"))
    mark = tmp_path / "nav2_patches.sha256"
    assert patches.main(["build", str(source), "--mark", str(mark)]) == 7
    assert not (target / "built").exists() and not mark.exists()
    assert "кодом 7" in capfd.readouterr().err


# ── Образ и compose сима ──────────────────────────────────────────────────────


def test_sim_image_runs_the_steps_after_the_upgrade_and_before_its_own_sources():
    text = (SIM / "Dockerfile").read_text(encoding="utf-8")
    assert "COPY docker/main/nav2/Dockerfile docker/main/nav2/*.patch /tmp/robot-nav2/\n" in text
    build = text.index("robot_nav2_patches.py build /tmp/robot-nav2 --mark /opt/rob_box/nav2_patches.sha256")
    # Пакеты Nav2 после шагов не обновляются: dist-upgrade после них вернул бы библиотеки из apt.
    assert text.rindex("apt-get dist-upgrade") < build < text.index("COPY src/rob_box_description")
    # Своей копии шагов у сима нет.
    assert "navigation2/archive" not in text and "colcon build --base-paths" not in text


def test_sim_nav2_mounts_the_tool_the_check_calls():
    class Loader(yaml.SafeLoader):
        pass

    Loader.add_constructor("!override", lambda loader, node: loader.construct_sequence(node))
    compose = yaml.load((SIM / "compose.yaml").read_text(encoding="utf-8"), Loader=Loader)  # noqa: S506 — SafeLoader
    assert f"./{TOOL.name}:/sim_checks/{TOOL.name}:ro" in compose["services"]["nav2"]["volumes"]
    check = (SIM / "nav2_plugin_fresh.sh").read_text(encoding="utf-8")
    assert f'patches_tool="${{NAV2_PATCHES_TOOL:-/sim_checks/{TOOL.name}}}"' in check
    assert 'patches_marker="${NAV2_PATCHES_MARKER:-/opt/rob_box/nav2_patches.sha256}"' in check
