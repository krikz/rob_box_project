"""Слой карты в симе одной командой (#4369): docker/sim/compose.map_layer.yaml и docker/sim/run_map_layer_bench.sh.

* оверлей добавляет узел слоя и сервис проездов, карту и слой держит в каталоге прогона, остальное — как у compose.yaml;
* скрипт: карта этажа один раз, дальше шесть проездов с двумя перезапусками стека и переносом робота, потом поездки к
  предметам со слоем, каким он был после второго проезда; у проездов и поездок — по таблице. Сбой назван, стек погашен,
  чужие контейнеры и уже идущий прогон не тронуты.

docker, curl и расчёт таблицы в тестах скрипта — фейки в PATH; нужен bash (на Windows эти тесты пропускаются).
"""

from __future__ import annotations

import io
import os
import re
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest
from test_sim_compose import MAIN_COMPOSE, REPO_ROOT, SIM, SIM_COMPOSE, _load

sys.path.insert(0, str(REPO_ROOT / "src" / "rob_box_sim"))

from rob_box_sim.map_layer_scene import RIDES  # noqa: E402

SCRIPT = SIM / "run_map_layer_bench.sh"
OVERLAY = _load(SIM / "compose.map_layer.yaml")["services"]
PROJECT = "rob_box_sim_map_layer"
PREFIX = "rob-box-sim-map-layer"


# ── Оверлей ──────────────────────────────────────────────────────────────────


def _targets(service: dict) -> dict[str, str]:
    """Том в контейнере → источник на хосте (в источнике бывает ``${VAR:?…}``)."""
    pairs = [volume.removesuffix(":ro").rpartition(":") for volume in service["volumes"]]
    return {target: source for source, _, target in pairs}


def test_overlay_moves_the_map_into_the_run():
    assert set(OVERLAY) == {"rtabmap", "nav2", "map-layer", "lap"}
    assert set(OVERLAY["rtabmap"]) == {"volumes", "stop_grace_period"}
    assert set(OVERLAY["nav2"]) == {"volumes"}
    maps = _targets(OVERLAY["rtabmap"])
    assert set(maps) == {"/maps"} and maps == _targets(OVERLAY["nav2"])
    assert maps["/maps"].startswith("${SIM_RESULTS_DIR:?") and maps["/maps"].endswith("}/maps")


def test_layer_starts_with_the_stack_as_the_node_of_the_robot():
    service = OVERLAY["map-layer"]
    assert service["extends"] == {"file": "compose.yaml", "service": "bench"}
    assert service["profiles"] == []  # у bench профиль свой: с ``up`` он не стартует
    command = service["command"]
    assert f"'{command[command.index('-m') + 1]}:main'" in _perception_setup()
    assert command[-1] == "use_sim_time:=true"
    # Слой пишет туда же, куда на роботе, и после перезапуска стека находит там своё.
    kept = _targets(service)["/map_layer"]
    assert kept.startswith("${SIM_RESULTS_DIR:?") and kept.endswith("}/layer")
    assert not any(volume.endswith("/map_layer:ro") for volume in service["volumes"])
    assert any("./maps/layer:/map_layer" in each.get("volumes", []) for each in MAIN_COMPOSE.values())


def _perception_setup() -> str:
    return (REPO_ROOT / "src" / "rob_box_perception" / "setup.py").read_text(encoding="utf-8")


def test_layer_and_laps_run_one_code_of_the_checkout():
    assert OVERLAY["lap"]["extends"] == {"file": "compose.yaml", "service": "bench"}
    assert SIM_COMPOSE["bench"]["profiles"] == ["bench"]  # lap с ``up`` не стартует: команду даёт скрипт
    packages = {}
    for name in ("map-layer", "lap"):
        for target, source in _targets(OVERLAY[name]).items():
            if source.startswith("../"):
                assert (SIM / source / "__init__.py").is_file(), source
            packages.setdefault(target.rpartition("/")[2], set()).add(source)
    assert {package: len(sources) for package, sources in packages.items() if package.startswith("rob_box_")} == {
        "rob_box_sim": 1,
        "rob_box_perception": 1,
        "rob_box_nav_common": 1,
        "rob_box_mcp_tools": 1,
        "rob_box_core": 1,
        "rob_box_dialog": 1,
        "rob_box_dialog_host": 1,  # остаток пути поездки (#7025): без него тулы поездки не едут
    }


def test_image_carries_the_messages_the_node_talks_with():
    """Код узла приходит из чекаута, а типы сообщений - из образа: без них узел упал бы на старте проезда."""
    module = OVERLAY["map-layer"]["command"][OVERLAY["map-layer"]["command"].index("-m") + 1]
    node = REPO_ROOT / "src" / "rob_box_perception" / f"{module.replace('.', '/')}.py"
    needed = set(re.findall(r"from (rob_box_\w+_msgs)\.\w+ import", node.read_text(encoding="utf-8")))
    assert needed == {"rob_box_perception_msgs"}
    image = (SIM / "Dockerfile").read_text(encoding="utf-8").replace("\\\n", " ")
    for package in needed:
        assert f"COPY src/{package} /ws/src/{package}\n" in image
        assert re.search(rf"colcon build --packages-select[a-z_ ]* {package}\b", image)


# ── Скрипт ───────────────────────────────────────────────────────────────────

FAKE_DOCKER = r"""#!/usr/bin/env bash
# Фейк docker: пишет вызов с режимом rtabmap и отвечает за контейнеры и проезды.
call="$*"
echo "mode=${SIM_RTABMAP_MODE-} docker ${call//$'\n'/ }" >> "$FAKE_LOG"
case "$call" in *"${FAKE_CRASH:-никогда}"*) echo "SystemExit: робот встал"; exit 1 ;; esac
case "$call" in
    *" up -d "*) [ -d "$SIM_RESULTS_DIR/layer" ] && touch "$FAKE_LOG.stack" ;;
    *" down "*) rm -f "$FAKE_LOG.stack" "$FAKE_LOG.driven" ;;
    "inspect "*) [ -e "$FAKE_LOG.stack" ] && echo healthy ;;
    "stop "*-rtabmap) echo floor > "$SIM_RESULTS_DIR/maps/rtabmap.db" ;;
    "logs "*) [ -e "$FAKE_LOG.stack" ] && echo "StaticLayer: Resizing costmap to 240 X 120 at 0.05 m/pix" ;;
    *" ps -a --status exited --status dead --services") [ ! -e "$FAKE_LOG.driven" ] || echo "${FAKE_FALLEN:-}" ;;
    *"map_layer_bench lap "*)
        touch "$FAKE_LOG.driven"
        [ -s "$SIM_RESULTS_DIR/maps/rtabmap.db" ] || { echo "карты нет"; exit 1; }
        result="$SIM_RESULTS_DIR/${call##*/}"
        basename "$result" .json >> "$SIM_RESULTS_DIR/layer/laps"
        cp "$SIM_RESULTS_DIR/layer/laps" "$result" ;;
    *"map_item_trips "*)
        touch "$FAKE_LOG.driven"
        cp "$SIM_RESULTS_DIR/layer/laps" "$SIM_RESULTS_DIR/${call##*/}" ;;
    *"name_rooms_ride "*) echo "[rooms] 12 комнат"; echo "лишнее"; touch "$SIM_RESULTS_DIR/${call##*/}" ;;
    *"patrol_ride "*)
        touch "$FAKE_LOG.driven"
        echo "лишнее"; echo "[patrol] 498 с"
        cp "$SIM_RESULTS_DIR/maps/rtabmap.db" "$SIM_RESULTS_DIR/${call##*/}" ;;
esac
"""
#: Судят проезды test_sim_map_layer_metrics.py; здесь — что скрипт отдал судье и как обошёлся с приговором.
FAKE_PYTHON = r"""#!/usr/bin/env bash
case "$*" in
    "-m rob_box_sim.map_layer_metrics "*)
        for part in ${PYTHONPATH//:/ }; do [ -d "$part" ] || { echo "нет $part" >&2; exit 1; }; done
        for lap in "${@: -1}"/*.json; do echo "| $(basename "$lap" .json) |"; done
        exit "${FAKE_RC:-0}" ;;
esac
exec "$REAL_PYTHON" "$@"
"""
FAKE_CURL = r"""#!/usr/bin/env bash
echo "curl $*" >> "$FAKE_LOG"
[ -z "${FAKE_OFFLINE:-}" ] || exit 22
cat "$FAKE_LOG.core"
"""

needs_bash = pytest.mark.skipif(sys.platform == "win32" or shutil.which("bash") is None, reason="нужен bash (Linux)")


class Bench:
    """Запуски run_map_layer_bench.sh с фейками в одном каталоге прогонов."""

    def __init__(self, tmp_path: Path, floor: str = ""):
        self.log, self.out = tmp_path / "calls.log", tmp_path / "out"
        self._tools, self._core = tmp_path / "bin", tmp_path / "core"
        self._tools.mkdir()
        fakes = {"docker": FAKE_DOCKER, "python3": FAKE_PYTHON, "curl": FAKE_CURL, "sleep": "#!/usr/bin/env bash\n"}
        for name, text in fakes.items():
            (self._tools / name).write_text(text, encoding="utf-8")
            (self._tools / name).chmod(0o755)
        (self._core / "src" / "rob_box_core").mkdir(parents=True)
        with tarfile.open(f"{self.log}.core", "w:gz") as archive:
            member = tarfile.TarInfo("rob_box_dialog_core/src/rob_box_core/rob_box_core/__init__.py")
            archive.addfile(member, io.BytesIO())
        self.out.mkdir()
        self.floor = self.out / "building.db"
        if floor:
            self.floor.write_text(floor, encoding="utf-8")

    def run(self, *args: str, **env: str) -> subprocess.CompletedProcess:
        self.log.unlink(missing_ok=True)
        skip = ("SIM_", "MAP_LAYER_", "STAND_", "FAKE_")
        inherited = {key: value for key, value in os.environ.items() if not key.startswith(skip)}
        own = {
            "PATH": f"{self._tools}{os.pathsep}{os.environ['PATH']}",
            "REAL_PYTHON": sys.executable,
            "FAKE_LOG": str(self.log),
            "MAP_LAYER_OUT": str(self.out),
            "SIM_CORE_DIR": str(self._core),
        }
        return subprocess.run(
            ["bash", str(SCRIPT), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=120,
            env={**inherited, **own, **env},
        )

    def calls(self) -> list[str]:
        return self.log.read_text(encoding="utf-8").splitlines() if self.log.exists() else []

    def steps(self) -> list[str]:
        """Что стенд делал с роботом: включения, проезды, перенос."""
        told = (
            (r"mode=(\w+) .* up -d ", "up {0}"),
            (r"map_layer_bench map$", "map"),
            (r"map_layer_bench lap (\w+) --seed (\d) ", "lap {0} {1}"),
            (r"map_item_trips ", "trips"),
            (r"patrol_ride ", "patrol"),
            (r"name_rooms_ride ", "rooms"),
            (r"set_pose", "carry"),
        )
        found = [(re.search(pattern, call), step) for call in self.calls() for pattern, step in told]
        return [step.format(*match.groups()) for match, step in found if match]


LAPS = [
    *["up localization", "lap S1 1"],
    *["up localization", "lap S2 2", "carry", "lap S4 3"],
    *["up localization", "lap S3 4", "lap S3 5", "lap S3 6"],
]
TRIPS = ["up localization", "trips"]
NAMES = ["1-s1", "2-s2", "3-s4", "4-s3", "5-s3", "6-s3"]


@needs_bash
def test_first_run_maps_the_floor_then_drives_every_scenario(tmp_path):
    bench = Bench(tmp_path)
    done = bench.run()
    assert done.returncode == 0, done.stderr
    assert bench.steps() == ["up mapping", "map", *LAPS, *TRIPS]
    laps, trips = bench.out / "laps", bench.out / "trips"
    assert sorted(path.stem for path in laps.glob("*.json")) == NAMES
    # Слой у всех проездов один: перезапуск стека его не стёр. К предметам робот едет, пока мебель не переставляли.
    assert (laps / "6-s3.json").read_text(encoding="utf-8").split() == NAMES
    assert (trips / "trips.json").read_text(encoding="utf-8").split() == NAMES[:2]
    report = "".join(f"| {name} |\n" for name in NAMES)
    assert (laps / "report.md").read_text(encoding="utf-8") == report and report in done.stdout
    assert (trips / "report.md").read_text(encoding="utf-8") == "| trips |\n" and done.stdout.endswith("| trips |\n")
    # Журналы узла — с каждого включения.
    kept = {path.name for path in bench.out.glob("*/logs/on*-map-layer.log")}
    assert kept == {"on-1-map-layer.log", "on-2-map-layer.log", "on-3-map-layer.log", "on-map-layer.log"}
    assert " down " in bench.calls()[-1]


@needs_bash
def test_trips_alone_take_the_map_and_the_layer_of_the_last_run(tmp_path):
    bench = Bench(tmp_path, floor="прежняя")
    empty = bench.run("trips")
    assert empty.returncode == 1 and "сначала полный прогон" in empty.stderr
    assert bench.steps() == []
    (bench.out / "layer").mkdir()
    (bench.out / "layer" / "laps").write_text("1-s1\n2-s2\n", encoding="utf-8")
    for _ in range(2):  # поездки слой прошлого прогона не портят
        assert bench.run("trips").returncode == 0
        assert bench.steps() == TRIPS
        assert (bench.out / "trips" / "trips.json").read_text(encoding="utf-8").split() == NAMES[:2]
    assert bench.floor.read_text(encoding="utf-8") == "прежняя"


@needs_bash
def test_patrol_needs_only_the_map(tmp_path):
    bench = Bench(tmp_path)
    for begins in (["up mapping", "map"], []):  # карта снимается один раз
        done = bench.run("patrol")
        assert done.returncode == 0, done.stderr
        assert bench.steps() == [*begins, "up localization", "patrol"]
        assert done.stdout.endswith("[patrol] 498 с\n") and "лишнее" not in done.stdout
    assert (bench.out / "patrol" / "patrol.json").read_text(encoding="utf-8").strip() == "floor"
    assert " down " in bench.calls()[-1]


@needs_bash
def test_rooms_are_named_on_a_survey_of_their_own(tmp_path):
    bench = Bench(tmp_path, floor="прежняя")
    done = bench.run("rooms")
    assert done.returncode == 0, done.stderr
    assert bench.steps() == ["up mapping", "rooms"]
    assert done.stdout.endswith("[rooms] 12 комнат\n") and "лишнее" not in done.stdout
    assert bench.floor.read_text(encoding="utf-8") == "прежняя", "готовую карту этажа она не трогает"


@needs_bash
def test_floor_is_mapped_once_and_again_only_when_asked(tmp_path):
    bench = Bench(tmp_path, floor="прежняя")
    assert bench.run().returncode == 0
    assert bench.steps() == [*LAPS, *TRIPS]
    assert bench.floor.read_text(encoding="utf-8") == "прежняя"  # проезды идут на копии
    assert bench.run("map").returncode == 0
    assert bench.steps() == ["up mapping", "map"]
    assert bench.floor.read_text(encoding="utf-8").strip() == "floor"


@needs_bash
def test_robot_is_carried_to_where_the_ride_begins(tmp_path):
    bench = Bench(tmp_path, floor="ready")
    assert bench.run().returncode == 0
    (carried,) = [call for call in bench.calls() if "set_pose" in call]
    place = RIDES["S4"].carried_to
    assert f"docker exec {PREFIX}-gazebo " in carried and "/world/building/set_pose" in carried
    assert f"position: {{x: {place.x}, y: {place.y}, " in carried
    assert "orientation: {z: 0.707107, w: 0.707107}" in carried  # на север, к столу кабинета


@needs_bash
@pytest.mark.parametrize(
    ("args", "broken", "reason"),
    [
        ((), {"FAKE_CRASH": "map_layer_bench map"}, "съёмка карты не доехала до конца"),
        ((), {"FAKE_CRASH": "lap S3 --seed 5"}, "езда 5-s3 сорвалась"),
        ((), {"FAKE_CRASH": "set_pose"}, "робота не перенести"),
        ((), {"FAKE_FALLEN": "map-layer"}, "за езду 1-s1 упали: map-layer"),
        ((), {"FAKE_RC": "1"}, "взяты не все планки"),
        (("patrol",), {"FAKE_CRASH": "patrol_ride"}, "езда patrol сорвалась"),
        ((), {"SIM_CORE_DIR": "/nowhere"}, "нет /nowhere/src/rob_box_core"),
        (("fly",), {}, "usage:"),
        (("map", "now"), {}, "usage:"),
    ],
)
def test_broken_run_says_why_and_leaves_no_stack(tmp_path, args, broken, reason):
    bench = Bench(tmp_path)
    done = bench.run(*args, **broken)
    assert done.returncode == 1
    assert reason in done.stderr
    calls = bench.calls()
    assert not calls or " down " in calls[-1]
    # Таблица бывает только по всем проездам.
    assert (bench.out / "laps" / "report.md").exists() == ("FAKE_RC" in broken)


@needs_bash
def test_lap_with_a_fallen_service_is_not_a_lap(tmp_path):
    bench = Bench(tmp_path, floor="ready")
    assert bench.run(FAKE_FALLEN="proximity-guard").returncode == 1
    assert [path.name for path in (bench.out / "laps").glob("1-s1.*")] == ["1-s1.fallen"]


@needs_bash
def test_core_is_the_one_of_the_robot_and_comes_once(tmp_path):
    dockerfile = (REPO_ROOT / "docker" / "main" / "perception" / "Dockerfile").read_text(encoding="utf-8")
    (pin,) = set(re.findall(r"rob_box_dialog_core@([\w.-]+)", dockerfile))
    bench = Bench(tmp_path, floor="ready")
    offline = bench.run(SIM_CORE_DIR="", FAKE_OFFLINE="1")
    assert offline.returncode == 1 and f"ядро диалога {pin} не скачалось" in offline.stderr
    for downloads in (1, 0):  # оборванное за готовое не сошло, скачанное второй раз не качается
        done = bench.run(SIM_CORE_DIR="")
        assert done.returncode == 0, done.stderr
        asked = [call for call in bench.calls() if call.startswith("curl ")]
        assert len(asked) == downloads
        assert all(call.endswith(f"/krikz/rob_box_dialog_core/archive/refs/tags/{pin}.tar.gz") for call in asked)
    assert (bench.out / "core" / pin / "src" / "rob_box_core" / "rob_box_core" / "__init__.py").is_file()


@needs_bash
def test_script_touches_only_its_own_project(tmp_path):
    """На песочнице рядом едут чужие стенды: каждый вызов — в свой проект или к контейнеру со своим префиксом."""
    bench = Bench(tmp_path)
    assert bench.run().returncode == 0
    for call in bench.calls():
        words = call.partition(" docker ")[2].split()
        if words[0] == "compose":
            assert words[1:3] == ["-p", PROJECT], call
        else:
            assert words[0] in {"logs", "inspect", "stop", "exec"}, call
            assert (words[1] if words[0] == "exec" else words[-1]).startswith(f"{PREFIX}-"), call


@needs_bash
def test_second_run_leaves_the_running_one_alone(tmp_path):
    """Прогон начинается с down своего проекта: без замка второй запуск снёс бы стек первого."""
    import fcntl

    bench = Bench(tmp_path, floor="ready")
    with open(bench.out / f".{PROJECT}.lock", "w", encoding="utf-8") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        done = bench.run()
    assert done.returncode == 1
    assert "прогон слоя карты уже идёт" in done.stderr
    assert bench.calls() == []
