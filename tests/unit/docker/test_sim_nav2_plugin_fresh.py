"""Guard #5484, #4560: nav2 в чистом симе не стартует с плагином дерева и патчами Nav2 из других исходников.

Дерево поведения Nav2 приходит из чекаута (том ``/config``), плагин дерева
``librob_box_would_spin_on_stall_bt_node.so`` в чистом симе — из образа ``docker/sim/Dockerfile``. 11.12.2026 образ
на песочнице был от 25.11, в его плагине не было узла ``TurnSpin`` (#4475): ``bt_navigator`` не загрузил дерево и не
активировался, без строки о причине. Теперь образ хранит отметку исходников плагина, а боевой скрипт запуска в симе
сверяет её с чекаутом до старта узлов. Так же — патчи Nav2 робота (#4560): с другими сим едет, но не как робот.

Проверяется: что именно помечает Dockerfile, что сим зовёт проверку, а робот и ступень B стенда — нет, и как
ведёт себя сам скрипт проверки (нужен bash; на Windows эти тесты пропускаются). Отметку патчей пишет и сверяет
``docker/sim/robot_nav2_patches.py`` — его тесты в ``test_sim_robot_nav2_patches.py``.
"""

from __future__ import annotations

import hashlib
import importlib.util
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SIM = REPO_ROOT / "docker" / "sim"
MAIN = REPO_ROOT / "docker" / "main"
PLUGIN_SOURCES = MAIN / "nav2"
CHECK = SIM / "nav2_plugin_fresh.sh"
PATCHES_TOOL = SIM / "robot_nav2_patches.py"
START = MAIN / "scripts" / "nav2" / "start_nav2_direct.sh"

MARKER_IN_IMAGE = "/opt/rob_box/nav2_bt_plugin.sha256"
SOURCES_IN_CONTAINER = "/checkout_nav2"
CHECK_IN_CONTAINER = "/sim_checks/nav2_plugin_fresh.sh"
STALE_EXIT = 78


class _Loader(yaml.SafeLoader):
    """SafeLoader + теги слияния compose (``!override`` / ``!reset``)."""


def _passthrough(loader, node):
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node)
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node)
    return loader.construct_scalar(node)


_Loader.add_constructor("!override", _passthrough)
_Loader.add_constructor("!reset", _passthrough)


def _services(path: Path) -> dict:
    return yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)["services"]  # noqa: S506 — SafeLoader


def _env(service: dict) -> dict:
    env = service.get("environment") or {}
    if isinstance(env, list):
        return dict(item.partition("=")[::2] for item in env)
    return {key: str(value) for key, value in env.items()}


def _copied_plugin_sources(dockerfile: Path) -> list:
    """Имена файлов из строки ``COPY ... /tmp/turn-bt/`` — из чего образ собирает плагин дерева."""
    match = re.search(r"^COPY (.+) /tmp/turn-bt/$", dockerfile.read_text(encoding="utf-8"), re.M)
    assert match, f"{dockerfile}: нет COPY исходников плагина в /tmp/turn-bt/"
    return [Path(item).name for item in match.group(1).split()]


# ── Образ ─────────────────────────────────────────────────────────────────────


def test_image_marks_exactly_the_sources_it_builds_the_plugin_from():
    text = (SIM / "Dockerfile").read_text(encoding="utf-8")
    copied = _copied_plugin_sources(SIM / "Dockerfile")
    marked = re.search(r"sha256sum (.+?) > (\S+)", text)
    assert marked, "docker/sim/Dockerfile не пишет отметку исходников плагина"
    assert marked.group(1).split() == copied
    assert marked.group(2) == MARKER_IN_IMAGE
    for name in copied:
        assert (PLUGIN_SOURCES / name).is_file(), name
    # Отметка пишется, пока исходники ещё лежат в образе: до сборки .so и до rm -rf.
    assert text.index(marked.group(0)) < text.index("rm -rf /tmp/turn-bt")


def test_sim_and_robot_images_build_the_plugin_from_the_same_sources():
    """Отметка сима следит за теми же файлами, из которых плагин собирает образ nav2 робота."""
    assert _copied_plugin_sources(SIM / "Dockerfile") == _copied_plugin_sources(PLUGIN_SOURCES / "Dockerfile")


# ── Кто зовёт проверку ───────────────────────────────────────────────────────────


def test_sim_nav2_names_the_check_and_mounts_what_it_compares():
    nav2 = _services(SIM / "compose.yaml")["nav2"]
    assert _env(nav2)["NAV2_BT_PLUGIN_CHECK"] == CHECK_IN_CONTAINER
    # Разрешение несвежего плагина доходит до контейнера: без этой строки переменная оператора в него не попадает
    # (чистый сим 12.12.2026: SIM_STALE_NAV2_PLUGIN=allow в окружении compose, а nav2 всё равно вышел с кодом 78).
    assert _env(nav2)["SIM_STALE_NAV2_PLUGIN"] == "${SIM_STALE_NAV2_PLUGIN:-}"
    assert f"./{CHECK.name}:{CHECK_IN_CONTAINER}:ro" in nav2["volumes"]
    assert f"../main/nav2:{SOURCES_IN_CONTAINER}:ro" in nav2["volumes"]
    assert CHECK.is_file()


def test_robot_and_stage_b_of_the_stand_do_not_call_the_check():
    """В образе робота плагин собран его же сборкой: проверки нет ни в боевом compose, ни в ступени B стенда."""
    assert "NAV2_BT_PLUGIN_CHECK" not in _env(_services(MAIN / "docker-compose.yaml")["nav2"])
    assert _env(_services(SIM / "compose.prod-nav2.yaml")["nav2"])["NAV2_BT_PLUGIN_CHECK"] == ""


def test_start_script_runs_the_check_before_it_starts_any_node():
    text = START.read_text(encoding="utf-8")
    call = 'if [ -n "${NAV2_BT_PLUGIN_CHECK:-}" ]; then\n    bash "$NAV2_BT_PLUGIN_CHECK"\nfi\n'
    assert call in text
    assert re.search(r"^set -e$", text, re.M), "без set -e отказ проверки не остановит запуск"
    first_node = re.search(r"^\s*ros2 run ", text, re.M)
    assert first_node and text.index(call) < first_node.start()
    assert text.index(call) < text.index("Waiting for /odom")


def test_check_defaults_are_the_paths_of_the_image_and_of_the_compose():
    text = CHECK.read_text(encoding="utf-8")
    assert f'marker="${{NAV2_PLUGIN_MARKER:-{MARKER_IN_IMAGE}}}"' in text
    assert f'sources="${{NAV2_PLUGIN_SOURCES:-{SOURCES_IN_CONTAINER}}}"' in text


# ── Сам скрипт проверки ──────────────────────────────────────────────────────────

needs_bash = pytest.mark.skipif(
    sys.platform == "win32" or shutil.which("bash") is None or shutil.which("sha256sum") is None,
    reason="нужны bash и sha256sum (Linux)",
)


def _stand(tmp_path: Path, *, marker: bool = True, patches_marker: bool = True) -> tuple:
    """Каталог исходников, как в чекауте, и отметки, как их пишет Dockerfile (плагин — ``sha256sum имена``)."""
    sources = tmp_path / "checkout_nav2"
    shutil.copytree(PLUGIN_SOURCES, sources)
    names = _copied_plugin_sources(SIM / "Dockerfile")
    marker_path = tmp_path / "image" / "nav2_bt_plugin.sha256"
    marker_path.parent.mkdir()
    if marker:
        lines = [f"{hashlib.sha256((sources / name).read_bytes()).hexdigest()}  {name}\n" for name in names]
        marker_path.write_text("".join(lines), encoding="utf-8")
    if patches_marker:
        lines = [f"{digest}  {name}\n" for name, digest in _patches_tool().mark(sources).items()]
        _patches_marker(marker_path).write_text("".join(lines), encoding="utf-8")
    return sources, marker_path, names


def _patches_tool():
    spec = importlib.util.spec_from_file_location("robot_nav2_patches_for_check", PATCHES_TOOL)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclass со строковыми аннотациями ищет свой модуль здесь
    spec.loader.exec_module(module)
    return module


def _patches_marker(marker: Path) -> Path:
    return marker.with_name("nav2_patches.sha256")


def _run(sources: Path, marker: Path, **extra) -> subprocess.CompletedProcess:
    env = {
        **os.environ,
        "NAV2_PLUGIN_SOURCES": str(sources),
        "NAV2_PLUGIN_MARKER": str(marker),
        "NAV2_PATCHES_MARKER": str(_patches_marker(marker)),
        "NAV2_PATCHES_TOOL": str(PATCHES_TOOL),
        **extra,
    }
    return subprocess.run(["bash", str(CHECK)], env=env, capture_output=True, text=True, encoding="utf-8", timeout=30)


@needs_bash
def test_image_built_from_this_checkout_passes_silently(tmp_path):
    sources, marker, _names = _stand(tmp_path)
    result = _run(sources, marker)
    assert result.returncode == 0, result.stderr
    assert result.stdout == "" and result.stderr == ""


@needs_bash
def test_changed_plugin_source_stops_nav2_and_names_the_file(tmp_path):
    """Случай 11.12: в чекауте плагин уже с новым узлом дерева, образ собран из прежнего файла."""
    sources, marker, names = _stand(tmp_path)
    with open(sources / names[0], "a", encoding="utf-8") as handle:
        handle.write("\n// новый узел дерева, которого в образе нет\n")
    result = _run(sources, marker)
    assert result.returncode == STALE_EXIT
    assert names[0] in result.stderr and names[1] not in result.stderr.split("Пересобери")[0]
    assert "собран из других исходников" in result.stderr
    assert "docker build -f docker/sim/Dockerfile" in result.stderr


@needs_bash
def test_image_without_the_mark_is_of_unknown_age_and_does_not_start(tmp_path):
    sources, marker, _names = _stand(tmp_path, marker=False)
    result = _run(sources, marker)
    assert result.returncode == STALE_EXIT
    assert "нет отметки" in result.stderr and "#5484" in result.stderr


@needs_bash
def test_missing_sources_do_not_pass_for_a_fresh_image(tmp_path):
    _sources, marker, _names = _stand(tmp_path)
    result = _run(tmp_path / "нет такого каталога", marker)
    assert result.returncode == STALE_EXIT
    assert "исходников Nav2 робота в контейнере нет" in result.stderr


@needs_bash
def test_source_named_in_the_mark_but_gone_from_the_checkout_is_stale(tmp_path):
    sources, marker, names = _stand(tmp_path)
    (sources / names[1]).unlink()
    result = _run(sources, marker)
    assert result.returncode == STALE_EXIT
    assert names[1] in result.stderr


@needs_bash
def test_stale_plugin_may_be_allowed_explicitly_and_still_warns(tmp_path):
    sources, marker, names = _stand(tmp_path)
    (sources / names[0]).write_text("// другое\n", encoding="utf-8")
    result = _run(sources, marker, SIM_STALE_NAV2_PLUGIN="allow")
    assert result.returncode == 0
    assert "собран из других исходников" in result.stderr and "SIM_STALE_NAV2_PLUGIN=allow" in result.stderr


# ── Патчи Nav2 робота (#4560) ─────────────────────────────────────────────────


@needs_bash
def test_changed_nav2_patch_stops_nav2_and_names_the_patch(tmp_path):
    sources, marker, _names = _stand(tmp_path)
    patch = sorted(sources.glob("*.patch"))[0]
    with open(patch, "a", encoding="utf-8") as handle:
        handle.write("\n")
    result = _run(sources, marker)
    assert result.returncode == STALE_EXIT
    assert f"с другими патчами, чем в чекауте: {patch.name}\n" in result.stderr
    assert "плагин дерева" not in result.stderr
    assert "docker build -f docker/sim/Dockerfile" in result.stderr


@needs_bash
def test_changed_build_step_of_the_robot_stops_nav2_but_a_comment_does_not(tmp_path):
    sources, marker, _names = _stand(tmp_path)
    dockerfile = sources / "Dockerfile"
    text = dockerfile.read_text(encoding="utf-8")
    dockerfile.write_text(f"# новый комментарий\n{text}", encoding="utf-8")
    assert _run(sources, marker).returncode == 0
    assert text.count("ARG NAV2_PATCH_SET=light") == 1
    dockerfile.write_text(text.replace("ARG NAV2_PATCH_SET=light", "ARG NAV2_PATCH_SET=full"), encoding="utf-8")
    result = _run(sources, marker)
    assert result.returncode == STALE_EXIT and "Dockerfile:RUN" in result.stderr


@needs_bash
def test_image_with_stock_nav2_does_not_start(tmp_path):
    """Образ, собранный до #4560: плагин свежий, Nav2 — из apt без патчей робота."""
    sources, marker, _names = _stand(tmp_path, patches_marker=False)
    result = _run(sources, marker)
    assert result.returncode == STALE_EXIT
    assert "нет отметки патчей Nav2" in result.stderr and "#4560" in result.stderr


@needs_bash
def test_stale_patches_may_be_allowed_explicitly_and_still_warn(tmp_path):
    sources, marker, _names = _stand(tmp_path, patches_marker=False)
    result = _run(sources, marker, SIM_STALE_NAV2_PLUGIN="allow")
    assert result.returncode == 0
    assert "Nav2 в симе не тот, что на роботе" in result.stderr
