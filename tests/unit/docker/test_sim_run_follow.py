"""Слежение за человеком одной командой (#6080): docker/sim/compose.follow.yaml и docker/sim/run_follow_bench.sh.

* оверлей добавляет сервис follow и место карты, остальное — как у compose.yaml; скорость 0.4 — только опыт сима;
* скрипт: карта мира один раз, дальше каждый прогон — чистый стек с человеком и своей скоростью Nav2; сбой прогона не
  останавливает остальные, но и не проходит молча; чужие контейнеры и уже идущий замер не трогает.

docker в тестах скрипта — фейк в PATH; нужен bash (на Windows эти тесты пропускаются).
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
import yaml
from test_sim_compose import MAIN, REPO_ROOT, SIM, SIM_COMPOSE, _load

SCRIPT = SIM / "run_follow_bench.sh"
FOLLOW = _load(SIM / "compose.follow.yaml")["services"]
SCENES = yaml.safe_load((REPO_ROOT / "src" / "rob_box_sim" / "scenarios" / "follow.yaml").read_text(encoding="utf-8"))
SIM_NAV2 = REPO_ROOT / "src" / "rob_box_sim" / "config" / "nav2"
PROJECT = "rob_box_sim_follow"
PREFIX = "rob-box-sim-follow"


# ── Оверлеи ──────────────────────────────────────────────────────────────────


def _targets(service: dict) -> dict[str, str]:
    """Том в контейнере → источник на хосте (в источнике бывает ``${VAR:?…}``)."""
    pairs = [volume.removesuffix(":ro").rpartition(":") for volume in service["volumes"]]
    return {target: source for source, _, target in pairs}


def test_overlay_changes_only_the_place_of_the_map():
    assert set(FOLLOW) == {"rtabmap", "nav2", "follow"}
    assert set(FOLLOW["rtabmap"]) == {"volumes", "stop_grace_period"}
    assert set(FOLLOW["nav2"]) == {"volumes"}
    maps = _targets(FOLLOW["rtabmap"])
    assert set(maps) == {"/maps"} and maps == _targets(FOLLOW["nav2"])
    # Числа и карта — в одном каталоге прогона.
    assert maps["/maps"].startswith("${SIM_RESULTS_DIR:?") and maps["/maps"].endswith("}/maps")


def test_follow_service_is_the_bench_with_sources_of_the_checkout():
    service = FOLLOW["follow"]
    assert service["extends"] == {"file": "compose.yaml", "service": "bench"}
    assert SIM_COMPOSE["bench"]["profiles"] == ["bench"]  # с ``up`` не стартует: команду даёт скрипт
    sources = _targets(service)
    assert (SIM / sources["/follow/rob_box_sim"] / "follow_bench.py").is_file()
    assert (SIM / sources["/follow/scenarios"] / "follow.yaml").is_file()
    # Цель считает модуль тула робота, а не его копия; место лидара на роботе ищет модуль Nav-узлов.
    assert (SIM / sources["/follow/rob_box_mcp_tools"] / "core" / "follow.py").is_file()
    assert (SIM / sources["/follow/rob_box_nav_common"] / "tf_lookup.py").is_file()


def test_speed_of_the_trial_is_the_robot_overlay_scaled_and_stays_in_the_sim():
    robot = _load(MAIN / "config" / "nav2" / "speed_025.yaml")
    text = json.dumps(robot).replace("0.25", "0.4").replace("[0.3,", "[0.45,")
    assert _load(SIM_NAV2 / "speed_040.yaml") == json.loads(text)
    assert not (MAIN / "config" / "nav2" / "speed_040.yaml").exists()  # на роботе его не включить


# ── Скрипт ───────────────────────────────────────────────────────────────────

FAKE_DOCKER = r"""#!/usr/bin/env bash
# Фейк docker: пишет вызов с переменными, от которых зависит стек, и отвечает за контейнеры.
call="$*"
echo "world=${SIM_WORLD-} mode=${SIM_RTABMAP_MODE-} person=${SIM_PERSON-} speed=${SIM_SPEED_OVERLAY-}" \
    "docker ${call//$'\n'/ }" >> "$FAKE_LOG"
case "$*" in
    *" up -d "*) touch "$FAKE_LOG.stack" ;;
    *" down "*) rm -f "$FAKE_LOG.stack" "$FAKE_LOG.measured" ;;
    "inspect "*) [ -e "$FAKE_LOG.stack" ] && echo healthy ;;
    "stop "*-rtabmap) echo base > "$SIM_RESULTS_DIR/maps/rtabmap.db" ;;
    "logs "*) [ -e "$FAKE_LOG.stack" ] && echo "StaticLayer: Resizing costmap to 240 X 120 at 0.05 m/pix" ;;
    *" ps -a --status exited --status dead --services") [ ! -e "$FAKE_LOG.measured" ] || echo "$FAKE_FALLEN" ;;
    *rob_box_sim.nav_bench*) echo "[bench] {\"name\": \"home\", \"status\": \"$FAKE_MAPPING\"}" ;;
    *rob_box_sim.follow_bench*)
        touch "$FAKE_LOG.measured"
        case "$*" in *"$FAKE_CRASH"*) echo "SystemExit: человека не видно"; exit 1 ;; esac
        name=run; case "$*" in *" brake") name=brake ;; esac
        [ -s "$SIM_RESULTS_DIR/maps/rtabmap.db" ] || { echo "карты нет"; exit 1; }
        echo "$FAKE_RESULT" > "$SIM_RESULTS_DIR/$name.json"
        echo "[follow] $FAKE_RESULT" ;;
esac
"""
RESULT = {
    **{"scene": "doors", "robot_mps": 0.25, "person_mps": 0.25, "outcome": "caught_up"},
    **{"gap_end_m": 1.6, "gap_max_m": 1.7, "catch_up_s": 2.0, "robot_mean_mps": 0.24},
    **{"person_clearance_m": 0.9, "wall_clearance_m": 0.1, "guard_stops": 0},
}

needs_bash = pytest.mark.skipif(sys.platform == "win32" or shutil.which("bash") is None, reason="нужен bash (Linux)")


class Bench:
    """Запуски run_follow_bench.sh с фейковым docker в одном каталоге прогонов."""

    def __init__(self, tmp_path: Path, *maps: str):
        self.tools, self.log, self.out = tmp_path / "bin", tmp_path / "docker.log", tmp_path / "out"
        self.tools.mkdir()
        for name, text in {"docker": FAKE_DOCKER, "sleep": "#!/usr/bin/env bash\n"}.items():
            (self.tools / name).write_text(text, encoding="utf-8")
            (self.tools / name).chmod(0o755)
        (self.out / "maps").mkdir(parents=True)
        for world in maps:
            (self.out / "maps" / f"{world}.db").write_text("ready", encoding="utf-8")

    def run(self, *args: str, mapping="SUCCEEDED", fallen="", crash="никогда", **env: str):
        self.log.unlink(missing_ok=True)
        skip = ("SIM_", "FOLLOW_", "STAND_")
        inherited = {key: value for key, value in os.environ.items() if not key.startswith(skip)}
        fakes = {"FAKE_LOG": str(self.log), "FAKE_MAPPING": mapping, "FAKE_FALLEN": fallen, "FAKE_CRASH": crash}
        path = f"{self.tools}{os.pathsep}{os.environ['PATH']}"
        return subprocess.run(
            ["bash", str(SCRIPT), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=120,
            env={
                **inherited,
                **fakes,
                "PATH": path,
                "FAKE_RESULT": json.dumps(RESULT),
                "FOLLOW_OUT": str(self.out),
                **env,
            },
        )

    def calls(self) -> list[str]:
        return self.log.read_text(encoding="utf-8").splitlines() if self.log.exists() else []

    def ups(self) -> list[str]:
        """Поднятые стеки: мир, фаза, человек, оверлей скорости."""
        return [call.partition(" docker ")[0] for call in self.calls() if " up -d" in call]

    def runs(self) -> set[str]:
        return {path.parent.name for path in self.out.glob("*/run.json")}


@needs_bash
def test_first_run_maps_the_world_without_the_person_then_measures(tmp_path):
    bench = Bench(tmp_path)
    done = bench.run("one", "corner", "0.25", "0.5", "2")
    assert done.returncode == 0, done.stderr
    assert bench.ups() == [
        "world=turn90 mode=mapping person= speed=",
        "world=turn90 mode=localization person=1.5,0 speed=/config/nav2/speed_025.yaml",
    ]
    measured = next(call for call in bench.calls() if "rob_box_sim.follow_bench" in call)
    call = "rob_box_sim.follow_bench run --scene corner --robot 0.25 --person 0.5 --camera exact --seed 2"
    assert measured.endswith(call)
    assert bench.runs() == {"corner_r0.25_p0.5_2"}
    assert "[follow] {" in done.stdout
    assert " down " in bench.calls()[-1]
    # Карта осталась: следующий прогон в этом мире её не снимает.
    assert (bench.out / "maps" / "turn90.db").read_text(encoding="utf-8").strip() == "base"
    assert bench.run("one", "corner", "0.15", "0.5", "1").returncode == 0
    assert bench.ups() == ["world=turn90 mode=localization person=1.5,0 speed="]


@needs_bash
@pytest.mark.parametrize("scene", sorted(SCENES["scenes"]))
def test_world_of_every_scene_is_read_from_the_scenes(tmp_path, scene):
    world = SCENES["scenes"][scene]["world"]
    bench = Bench(tmp_path, world)
    assert bench.run("one", scene, "0.4", "0.25", "1").returncode == 0
    assert bench.ups() == [f"world={world} mode=localization person=1.5,0 speed=/sim_nav2/speed_040.yaml"]
    # Человек стоит там, откуда начинаются маршруты сцен.
    assert SCENES["scenes"][scene]["route"][0] == [1.5, 0.0]


@needs_bash
def test_noisy_camera_has_its_own_runs_and_the_repeat_is_its_seed(tmp_path):
    bench = Bench(tmp_path, "polygon")
    matrix = {"FOLLOW_SCENES": "doors", "FOLLOW_ROBOT": "0.25", "FOLLOW_PERSON": "0.5", "FOLLOW_REPEAT": "2"}
    assert bench.run("one", "doors", "0.25", "0.5", "1").returncode == 0
    done = bench.run(FOLLOW_CAMERA="exact noisy", **matrix)
    assert done.returncode == 0, done.stderr
    assert bench.runs() == {f"doors_r0.25_p0.5_{name}" for name in ("1", "2", "noisy_1", "noisy_2")}
    measured = [call.partition(" --person 0.5 ")[2] for call in bench.calls() if "rob_box_sim.follow_bench" in call]
    assert measured == ["--camera noisy --seed 1", "--camera exact --seed 2", "--camera noisy --seed 2"]


@needs_bash
def test_matrix_measures_every_pair_and_goes_on_from_where_it_stopped(tmp_path):
    bench = Bench(tmp_path, "polygon")
    matrix = {"FOLLOW_SCENES": "doors", "FOLLOW_ROBOT": "0.15 0.25", "FOLLOW_PERSON": "0.25", "FOLLOW_REPEAT": "2"}
    failed = bench.run(crash="--robot 0.15", **matrix)
    # Сбой одного сочетания не останавливает остальные и назван в конце.
    assert failed.returncode == 1
    assert "doors_r0.15_p0.25_1 doors_r0.15_p0.25_2" in failed.stderr and "человека не видно" in failed.stderr
    assert bench.runs() == {"doors_r0.25_p0.25_1", "doors_r0.25_p0.25_2"}
    done = bench.run(**matrix)
    assert done.returncode == 0, done.stderr
    assert len(bench.ups()) == 2  # сделанные прогоны не повторяются
    assert len(bench.runs()) == 4
    report = (bench.out / "report.md").read_text(encoding="utf-8")
    assert "догнал 4" in report and report.strip() in done.stdout


@needs_bash
def test_brake_stands_before_the_person_at_the_speed_of_the_robot(tmp_path):
    bench = Bench(tmp_path, "polygon")
    assert bench.run("brake").returncode == 0
    assert bench.ups() == ["world=polygon mode=localization person=1.5,0 speed="]
    assert (bench.out / "brake" / "brake.json").is_file()


@needs_bash
@pytest.mark.parametrize(
    ("args", "broken", "reason"),
    [
        (("one", "stairs", "0.15", "0.25", "1"), {}, "сцены stairs нет"),
        (("one", "doors", "0.3", "0.25", "1"), {}, "нет оверлея на 0.3"),
        (("one", "doors", "0.15", "0.25", "1", "blurry"), {}, "камеры blurry нет"),
        (("one", "doors"), {}, "usage:"),
        (("one", "doors", "0.15", "0.25", "1"), {"mapping": "FAILED"}, "картография не доехала"),
        (("one", "doors", "0.15", "0.25", "1"), {"fallen": "proximity-guard"}, "упали: proximity-guard"),
    ],
)
def test_broken_run_leaves_no_numbers_and_no_stack(tmp_path, args, broken, reason):
    bench = Bench(tmp_path)
    done = bench.run(*args, **broken)
    assert done.returncode == 1
    assert reason in done.stderr
    assert bench.runs() == set()
    calls = bench.calls()
    assert not calls or " down " in calls[-1]


@needs_bash
def test_script_touches_only_its_own_project(tmp_path):
    """На песочнице рядом едут чужие стенды: каждый вызов — в свой проект или к контейнеру со своим префиксом."""
    bench = Bench(tmp_path)
    assert bench.run("one", "doors", "0.15", "0.25", "1").returncode == 0
    for call in bench.calls():
        words = call.partition(" docker ")[2].split()
        if words[0] == "compose":
            assert words[1:3] == ["-p", PROJECT], call
        else:
            assert words[0] in {"logs", "inspect", "stop"}, call
            assert words[-1].startswith(f"{PREFIX}-"), call


@needs_bash
def test_second_run_leaves_the_running_one_alone(tmp_path):
    """Прогон начинается с down своего проекта: без замка второй запуск снёс бы стек первого."""
    import fcntl

    bench = Bench(tmp_path, "polygon")
    with open(bench.out / f".{PROJECT}.lock", "w", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        done = bench.run("brake")
    assert done.returncode == 1
    assert "замер слежения уже идёт" in done.stderr
    assert bench.calls() == []
