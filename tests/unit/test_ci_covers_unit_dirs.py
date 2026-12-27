"""Гард: tests/unit гоняется в CI каталогом целиком, а не поштучно (ADR-0057).

Если кто-то заменит каталожный прогон `tests/unit` на список файлов, новые каталоги (как tests/unit/sim) выпадут из
CI молча. Гард ловит это, а также потерю Pillow в задании каталога (без неё test_sim_coverage_anim не идёт).

Каталог идёт долями разом (задание `unit-tree-tests`, ключ `--shard K/N` из tests/unit/conftest.py). Гард сверяет,
что доли матрицы - ровно 1..N того же N, что стоит в ключе: иначе часть файлов не запустила бы ни одна доля. И что
файл каталога не назван отдельным шагом: он шёл бы на каждом PR дважды.
"""

import re
from pathlib import Path

import yaml

WORKFLOW = Path(__file__).resolve().parents[2] / ".github" / "workflows" / "G-Lint Code.yml"
SHARD_CALL = re.compile(r'python -m pytest tests/unit --shard "\$\{SHARD\}/(\d+)" \\\r?\n')


def _jobs() -> dict:
    return yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))["jobs"]


def _tree_job() -> dict:
    return _jobs()["unit-tree-tests"]


def _runs(job: dict) -> list[str]:
    return [step["run"] for step in job["steps"] if "run" in step]


def _shard_step() -> dict:
    steps = [step for step in _tree_job()["steps"] if SHARD_CALL.search(step.get("run", ""))]
    assert len(steps) == 1, "нет шага, который прогоняет каталог tests/unit целиком (pytest tests/unit --shard)"
    return steps[0]


def test_whole_tests_unit_dir_is_collected():
    run = _shard_step()["run"]
    # Сейчас исключений из прогона нет. Появится - вместе с причиной в комментарии задания и правкой этой строки.
    assert "--deselect" not in run and "--ignore" not in run and " -k " not in run


def test_files_of_the_directory_run_only_there():
    """До 27.12.2026 отдельными шагами шли ещё раз tests/unit/docker (338 с на PR) и десять файлов каталога."""
    again = [
        (name, step.get("name"))
        for name, job in _jobs().items()
        for step in job["steps"]
        if name != "unit-tree-tests"
        and re.search(r"(?m)^[^#\n]*(pytest tests/unit|tests/unit/\S+\.py)", step.get("run", ""))
    ]
    assert again == [], "tests/unit целиком идёт в unit-tree-tests: отдельный шаг запускает те же тесты второй раз"


def test_every_shard_of_the_directory_runs():
    job = _tree_job()
    step = _shard_step()
    total = int(SHARD_CALL.search(step["run"]).group(1))
    shards = job["strategy"]["matrix"]["shard"]
    assert shards == list(range(1, total + 1)), f"доли матрицы {shards}, а ключу названо {total}"
    assert step["env"] == {"SHARD": "${{ matrix.shard }}"}
    assert job["strategy"]["fail-fast"] is False, "отказ одной доли не должен отменять остальные"
    assert "if" not in job and "if" not in step, "задание каталога идёт всегда"
    assert "continue-on-error" not in job and "continue-on-error" not in step
    # Тесты одного файла держатся вместе: порознь по потокам файл с общей фикстурой модуля шёл бы несколько раз.
    for option in ("-n 4 --dist loadfile \\", "-v \\", '-o addopts="" \\', "-p no:cacheprovider"):
        assert option in step["run"]


def test_slow_directory_is_visible():
    """Замедление каталога видно: самые долгие тесты названы в журнале доли, а доля со сроком становится красной."""
    job = _tree_job()
    assert re.search(r"--durations=\d+ \\", _shard_step()["run"])
    assert 10 <= job["timeout-minutes"] <= 20, "самая долгая доля идёт 5-6 минут; срок в 2-3 раза больше, но не часы"


def test_shard_key_comes_from_the_directory_conftest():
    """Ключ --shard знает только tests/unit/conftest.py: без него pytest отказал бы каждой доле."""
    conftest = (WORKFLOW.parents[2] / "tests" / "unit" / "conftest.py").read_text(encoding="utf-8")
    assert '"--shard"' in conftest and "def pytest_collection_modifyitems" in conftest


def test_directory_job_is_part_of_the_lint_summary_and_keeps_its_name():
    jobs = _jobs()
    assert "unit-tree-tests" in jobs["lint-summary"]["needs"]
    # В имени - «Unit Tests»: по нему упавший чек относят к расхождению контракта, а не к кандидатам на rebase.
    assert "Unit Tests" in _tree_job()["name"]


def test_directory_job_installs_what_the_tests_import():
    """Пакеты - те, что стояли в окружении шага каталога внутри unit-offline-tests.

    Без пакета тест с importorskip пропускается молча: без openai - девять файлов tests/unit/dialog.
    """
    install = "\n".join(run for run in _runs(_tree_job()) if "pip install" in run)
    needed = "pillow numpy pyyaml pytest-asyncio pytest-xdist openai httpx respx cryptography".split()
    for package in needed:
        assert re.search(rf"pip install [^\n]*\b{re.escape(package)}\b", install), f"в задании каталога нет {package}"
    assert re.search(r"apt-get install [^\n]*\bminisign\b", install), "в задании каталога нет minisign"
    assert "-rs \\" in _shard_step()["run"], "причины пропусков названы в журнале доли"
    checkout = next(step for step in _tree_job()["steps"] if str(step.get("uses", "")).startswith("actions/checkout@"))
    assert checkout["with"]["submodules"] == "recursive", "tests/unit/docker импортирует модули из сабмодуля ros2leds"


#: Пакеты ядра диалога: с #4932 их нет в монорепо - только в krikz/rob_box_dialog_core (образы и CI - пакет пина).
GONE_CORE_PACKAGES = (
    "rob_box_core", "rob_box_llm", "rob_box_harness", "rob_box_dialog", "rob_box_dialog_host", "rob_box_music",
)


def test_directory_job_runs_on_the_pinned_core_without_the_src_copy():
    """#4932: ядро - пакет по пину Dockerfile голоса, ставится до прогона долей; копии ядра в чекауте нет.

    Часть тестов сама вставляет src/<пакет ядра> в sys.path (десятки файлов tests/unit/e2e_scripts и др.): вернись
    копия в чекаут, они молча брали бы её, а не пакет, которым говорит робот.
    """
    steps = _tree_job()["steps"]
    shard_index = steps.index(_shard_step())
    before = "\n".join(step.get("run", "") for step in steps[:shard_index])
    assert "bash scripts/testing/install_dialog_core.sh" in before, "ядро ставится по пину до прогона"
    for package in GONE_CORE_PACKAGES:
        assert not (WORKFLOW.parents[2] / "src" / package).exists(), f"копия {package} вернулась в чекаут (#4932)"
    assert "PYTHONPATH" not in _shard_step()["run"], "в путь доли копия ядра не кладётся"
