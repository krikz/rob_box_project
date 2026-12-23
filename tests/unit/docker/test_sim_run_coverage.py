"""Обход склада Depot одной командой (#4560, #4607): docker/sim/compose.depot.yaml и docker/sim/run_coverage.sh.

* оверлей меняет только мир и место карты и добавляет сервис coverage; навигация, сеть и конфиги — как у стенда;
* склад стоит там же, где в видео из HIL (patch_compose.py), картография начинается с того же маршрута (route.py);
* скрипт: карта → обход → отчёт, чужие контейнеры и уже идущий обход не трогает, обрыв без итога — ошибка, стек за
  собой гасит.

docker в тестах скрипта — фейк в PATH; нужен bash (на Windows эти тесты пропускаются).
"""

from __future__ import annotations

import ast
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml
from test_sim_compose import REPO_ROOT, SIM, SIM_COMPOSE, _env, _load

VIDEO = REPO_ROOT / "scripts" / "hil" / "video"
SCRIPT = SIM / "run_coverage.sh"
DEPOT = _load(SIM / "compose.depot.yaml")["services"]
PROJECT = "rob_box_sim_coverage"
PREFIX = "rob-box-sim-coverage"


# ── Оверлей ──────────────────────────────────────────────────────────────────


def _depot_env(service: dict) -> dict[str, str]:
    return {key: value for key, value in _env(service).items() if key.startswith("DEPOT_")}


def _targets(service: dict) -> dict[str, str]:
    """Том в контейнере → источник на хосте (в источнике бывает ``${VAR:?…}``)."""
    pairs = [volume.removesuffix(":ro").rpartition(":") for volume in service["volumes"]]
    return {target: source for source, _, target in pairs}


def test_overlay_changes_only_the_world_and_the_place_of_the_map():
    assert set(DEPOT) == {"gazebo", "rtabmap", "nav2", "coverage"}
    assert set(DEPOT["gazebo"]) == {"environment", "volumes", "command"}
    assert set(DEPOT["rtabmap"]) == {"volumes", "stop_grace_period"}
    assert set(DEPOT["nav2"]) == {"volumes"}
    # Базу первой фазы берёт вторая: оба узла смотрят в один каталог хоста.
    maps = _targets(DEPOT["rtabmap"])
    assert set(maps) == {"/maps"} and maps == _targets(DEPOT["nav2"])
    assert "SIM_COVERAGE_DIR" in maps["/maps"]


def test_coverage_service_is_the_bench_with_sources_of_the_checkout():
    service = DEPOT["coverage"]
    assert service["extends"] == {"file": "compose.yaml", "service": "bench"}
    assert SIM_COMPOSE["bench"]["profiles"] == ["bench"]  # с ``up`` не стартует: команду даёт скрипт
    sources = _targets(service)
    assert (SIM / sources["/hil_video"] / "coverage_run.py").is_file()
    assert (SIM / sources["/cov/rob_box_sim"] / "coverage_plan.py").is_file()
    # Мир, журналы и отчёт — один каталог прогона: метка кадров и файлы там, где их ждут скрипты видео.
    assert sources["/sim_video"].startswith("${SIM_COVERAGE_DIR:?")


def test_depot_stands_where_it_stands_in_the_hil_video(tmp_path):
    copy = tmp_path / "docker" / "sim" / "compose.hil.yaml"
    copy.parent.mkdir(parents=True)
    shutil.copy(SIM / "compose.hil.yaml", copy)
    subprocess.run([sys.executable, str(VIDEO / "patch_compose.py"), str(tmp_path)], check=True, capture_output=True)
    hil = _depot_env(_load(copy)["services"]["gazebo"])
    assert set(hil) == {"DEPOT_POSE", "DEPOT_TOP", "DEPOT_CHASE"}
    assert _depot_env(DEPOT["gazebo"]) == hil
    assert _depot_env(DEPOT["coverage"]) == hil  # отчёт о зазорах ставит меши склада туда же


def test_mapping_starts_with_the_route_of_the_hil_video():
    tree = ast.parse((VIDEO / "route.py").read_text(encoding="utf-8"))
    assignments = [node for node in tree.body if isinstance(node, ast.Assign)]
    route = ast.literal_eval(next(node.value for node in assignments if node.targets[0].id == "GOALS"))
    doc = yaml.safe_load((VIDEO / "depot_map.goals.yaml").read_text(encoding="utf-8"))
    assert _env(DEPOT["coverage"])["ROUTE_GOALS_FILE"] == "/hil_video/depot_map.goals.yaml"
    goals = doc["goals"]
    assert [goal["name"] for goal in goals[: len(route)]] == [name for name, *_ in route]
    for goal, (name, x, y, yaw_deg) in zip(goals, route):
        assert (goal["x"], goal["y"]) == (x, y), name
        turn = math.radians(yaw_deg) - goal["yaw"]
        assert abs(math.atan2(math.sin(turn), math.cos(turn))) < 1e-3, name
    # Дальше — восточная половина склада: без неё карта кончается на 13 м из 26.
    assert max(goal["x"] for goal in goals) > 20.0
    assert len({goal["name"] for goal in goals}) == len(goals)


# ── Скрипт ───────────────────────────────────────────────────────────────────

FAKE_DOCKER = r"""#!/usr/bin/env bash
# Фейк docker: пишет вызов с переменными, от которых зависит стек, и отвечает за контейнеры.
call="$*"
echo "mode=${SIM_RTABMAP_MODE-} orphan=${SIM_ORPHAN_TIMEOUT_S-} docker ${call//$'\n'/ }" >> "$FAKE_LOG"
case "$*" in
    *" up -d "*) echo "up: $FAKE_UP" >&2; [ "$FAKE_UP" = ok ] && touch "$FAKE_LOG.stack" ;;
    *" down "*) rm -f "$FAKE_LOG.stack" ;;
    "inspect "*) [ -e "$FAKE_LOG.stack" ] && echo "$FAKE_HEALTH" ;;
    "stop "*-rtabmap) if [ -n "$FAKE_BASE" ]; then echo "$FAKE_BASE" > "$SIM_COVERAGE_DIR/maps/rtabmap.db"; fi ;;
    "logs "*) [ -e "$FAKE_LOG.stack" ] && echo "StaticLayer: Resizing costmap to 712 X 387 at 0.05 m/pix" ;;
    *" ps -a --status exited --status dead --services")
        if [ -e "$FAKE_LOG.covered" ]; then echo "$FAKE_FALLEN_LATER"; else echo "$FAKE_FALLEN"; fi ;;
    *" /hil_video/route.py") echo "ПРИЁМКА (0.32 м / 0.35 рад): 23/23 PASS" ;;
    *" /hil_video/coverage_run.py "*)
        touch "$FAKE_LOG.covered"
        printf "$FAKE_COVERAGE"
        if [ -n "$FAKE_CRASH" ]; then echo "$FAKE_CRASH"; exit 1; fi ;;
    *mesh_clearance*) [ -z "$FAKE_BROKEN_REPORT" ] || exit 1; echo "CLEARANCE min_m=0.05" ;;
    *coverage_anim*) [ -z "$FAKE_BROKEN_REPORT" ] || exit 1 ;;
esac
"""
PLAN_LINE = "12:00:00.000 PLAN axis=x poses=258\\n"
DONE_LINE = "13:00:00.000 COVERAGE_DONE goals=242 succeeded=239\\n"


needs_bash = pytest.mark.skipif(sys.platform == "win32" or shutil.which("bash") is None, reason="нужен bash (Linux)")


class Stand:
    """Прогон run_coverage.sh с фейковым docker: код выхода, вызовы docker, каталог прогона."""

    def __init__(
        self,
        tmp_path: Path,
        *args: str,
        up="ok",
        health="healthy",
        fallen="",
        fallen_later="",
        base="base",
        coverage=PLAN_LINE + DONE_LINE,
        crash="",
        **env: str,
    ):
        tools = tmp_path / "bin"
        tools.mkdir()
        for name, text in {"docker": FAKE_DOCKER, "sleep": "#!/usr/bin/env bash\n"}.items():
            (tools / name).write_text(text, encoding="utf-8")
            (tools / name).chmod(0o755)
        fuel = tmp_path / "fuel" / "Depot_vid"
        fuel.mkdir(parents=True)
        (fuel / "model.sdf").write_text("<sdf/>", encoding="utf-8")
        log = tmp_path / "docker.log"
        self.out = tmp_path / "out" / "run"
        inherited = {key: value for key, value in os.environ.items() if not key.startswith("SIM_")}
        self.proc = subprocess.run(
            ["bash", str(SCRIPT), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
            env={
                **inherited,
                "PATH": f"{tools}{os.pathsep}{os.environ['PATH']}",
                "FAKE_LOG": str(log),
                "FAKE_UP": up,
                "FAKE_HEALTH": health,
                "FAKE_FALLEN": fallen,
                "FAKE_FALLEN_LATER": fallen_later,
                "FAKE_BASE": base,
                "FAKE_COVERAGE": coverage,
                "FAKE_CRASH": crash,
                "SIM_COVERAGE_OUT": str(tmp_path / "out"),
                "SIM_COVERAGE_LABEL": "run",
                "SIM_DEPOT_FUEL": str(tmp_path / "fuel"),
                **env,
            },
        )
        self.calls = log.read_text(encoding="utf-8").splitlines() if log.exists() else []

    def steps(self) -> list[str]:
        """Вызовы, из которых складывается прогон, по порядку."""
        marks = {
            " up -d": "up",
            "/hil_video/route.py": "route",
            "docker stop -t 150 ": "save map",
            f"docker stop {PREFIX}-gazebo": "stop gazebo",
            "/rtabmap/initialpose": "seat",
            "/hil_video/coverage_run.py": "coverage",
            "rob_box_sim.mesh_clearance": "clearance",
            "rob_box_sim.coverage_anim": "gif",
            " down ": "down",
        }
        found = []
        for call in self.calls:
            step = next((name for mark, name in marks.items() if mark in call), None)
            if step == "up":
                step += " " + call.partition("mode=")[2].partition(" ")[0]
            if step:
                found.append(step)
        return found


@needs_bash
def test_script_maps_then_covers_then_reports(tmp_path):
    stand = Stand(tmp_path, "--max-poses", "40")
    assert stand.proc.returncode == 0, stand.proc.stderr
    assert stand.steps() == [
        "down",
        *("up mapping", "route", "save map", "down"),
        *("up localization", "seat", "coverage", "stop gazebo", "clearance", "gif", "down"),
    ]
    assert any(
        call.endswith("/hil_video/coverage_run.py --out /sim_video/coverage --max-poses 40") for call in stand.calls
    )
    summary = (stand.out / "summary.txt").read_text(encoding="utf-8")
    assert [line.split()[-2] for line in summary.splitlines()[:2]] == ["axis=x", "goals=242"]
    assert summary.splitlines()[2] == "CLEARANCE min_m=0.05"
    assert summary in stand.proc.stdout
    assert {path.name for path in (stand.out / "logs").glob("*-nav2.log")} == {
        "mapping-nav2.log",
        "localization-nav2.log",
    }


@needs_bash
def test_ready_map_skips_the_mapping_phase(tmp_path):
    base = tmp_path / "depot.db"
    base.write_text("ready", encoding="utf-8")
    stand = Stand(tmp_path, "--plan-only", SIM_COVERAGE_MAP=str(base), coverage=PLAN_LINE)
    assert stand.proc.returncode == 0, stand.proc.stderr
    assert stand.steps() == ["down", "up localization", "seat", "coverage", "down"]
    assert (stand.out / "maps" / "rtabmap.db").read_text(encoding="utf-8") == "ready"


@needs_bash
def test_script_touches_only_its_own_project(tmp_path):
    """На песочнице рядом едут чужие стенды: каждый вызов — в свой проект или к контейнеру со своим префиксом."""
    stand = Stand(tmp_path)
    for call in stand.calls:
        words = call.partition(" docker ")[2].split()
        if words[0] == "compose":
            assert words[1:3] == ["-p", PROJECT], call
        else:
            assert words[0] in {"logs", "inspect", "stop"}, call
            assert words[-1].startswith(f"{PREFIX}-"), call


@needs_bash
@pytest.mark.parametrize(("args", "orphan"), [((), None), (("--perimeter",), 600.0), (("--perimeter-only",), 600.0)])
def test_wall_pass_gets_a_longer_orphan_timeout(tmp_path, args, orphan):
    """Путь у стены — FollowPath без родительской цели: со сроком робота (1.5 с) сторож сирот гасит его в начале.

    Срок — с точкой: параметр узла дробный, и от ``600`` followpath-watchdog падал при старте, а с ним пропадал и
    финальный подъезд к цели.
    """
    stand = Stand(tmp_path, *args)
    ups = [call for call in stand.calls if " up -d" in call]
    assert ups
    for call in ups:
        value = yaml.safe_load(call.partition(" orphan=")[2].partition(" ")[0])
        assert value == orphan and type(value) is type(orphan), call


@needs_bash
@pytest.mark.parametrize(
    ("broken", "reason"),
    [
        ({"up": "no such image"}, "up: no such image"),
        ({"health": "starting"}, "nav2 не стал healthy"),
        ({"fallen": "followpath-watchdog"}, "упали: followpath-watchdog"),
        ({"base": ""}, "rtabmap не записал базу"),
        ({"coverage": PLAN_LINE}, "оборвался без итога"),
        ({"coverage": PLAN_LINE, "crash": "TypeError: goal"}, "TypeError: goal"),
    ],
)
def test_run_without_a_result_is_an_error_and_leaves_no_stack(tmp_path, broken, reason):
    stand = Stand(tmp_path, **broken)
    assert stand.proc.returncode == 1
    assert reason in stand.proc.stderr
    assert not (stand.out / "summary.txt").exists()
    assert stand.steps()[-1] == "down"
    # Второе сохранение журналов, уже без контейнеров, не затирает первое.
    assert all(path.read_text(encoding="utf-8") for path in (stand.out / "logs").glob("*-nav2.log"))


@needs_bash
def test_service_lost_on_the_way_is_named_in_the_result(tmp_path):
    """Сторож или подъезд упали посреди обхода: числа есть, но они не робота — об этом строка в итоге."""
    stand = Stand(tmp_path, fallen_later="proximity-guard")
    assert stand.proc.returncode == 0, stand.proc.stderr
    assert "упали: proximity-guard" in (stand.out / "summary.txt").read_text(encoding="utf-8").splitlines()[-1]


@needs_bash
def test_broken_report_does_not_cost_the_result_of_the_run(tmp_path):
    """Обход ехал часы: отчёт о зазорах или гифка упали — итог обхода всё равно в summary.txt."""
    stand = Stand(tmp_path, FAKE_BROKEN_REPORT="1")
    assert stand.proc.returncode == 0, stand.proc.stderr
    assert "зазоры не посчитались" in stand.proc.stdout and "гифка не собралась" in stand.proc.stdout
    assert (stand.out / "summary.txt").read_text(encoding="utf-8").splitlines()[-1].split()[-2] == "goals=242"


@needs_bash
def test_second_run_leaves_the_running_one_alone(tmp_path):
    """Прогон начинается с down своего проекта: без замка второй запуск снёс бы стек первого."""
    import fcntl

    (tmp_path / "out").mkdir()
    with open(tmp_path / "out" / f".{PROJECT}.lock", "w", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        stand = Stand(tmp_path)
    assert stand.proc.returncode == 1
    assert "обход уже идёт" in stand.proc.stderr
    assert stand.calls == []
