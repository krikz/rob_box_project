"""Деплой закреплён на коммит запуска (#5459): ``scripts/deploy/pin_checkout.sh`` и шаги ``L: Deploy and Verify``.

Что защищает. Деплой 48776641119 (11.12.2026): пока он шёл, в develop влили три PR. Шаг платы делал
``git reset --hard origin/<ветка>``, и Vision Pi получила один коммит, а Sound Pi и Main Pi — другой; запуск был создан
на третьем. Все три попытки шага могли не пройти — деплой шёл дальше на прежнем чекауте, молча.

Тесты исполняют настоящий скрипт на настоящих репозиториях git во временном каталоге. «Команда до платы» — фейк,
который выполняет команду локально с ``HOME`` платы. Робот и сеть не нужны.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "deploy" / "pin_checkout.sh"
WORKFLOW = ROOT / ".github" / "workflows" / "L-Deploy and Verify.yml"

BASH = shutil.which("bash")
pytestmark = pytest.mark.skipif(BASH is None or shutil.which("git") is None, reason="нужны bash и git")

GIT_ENV = {
    "GIT_AUTHOR_NAME": "t",
    "GIT_AUTHOR_EMAIL": "t@example.invalid",
    "GIT_COMMITTER_NAME": "t",
    "GIT_COMMITTER_EMAIL": "t@example.invalid",
    "GIT_CONFIG_GLOBAL": os.devnull,
    "GIT_CONFIG_NOSYSTEM": "1",
    # Сабмодули в тесте лежат в каталогах: git 2.38+ без этого транспорт file для них запрещает.
    "GIT_CONFIG_COUNT": "2",
    "GIT_CONFIG_KEY_0": "protocol.file.allow",
    "GIT_CONFIG_VALUE_0": "always",
    "GIT_CONFIG_KEY_1": "advice.detachedHead",
    "GIT_CONFIG_VALUE_1": "false",
}

# Фейк «команды до платы»: первый аргумент — домашний каталог платы, последний — команда на плате.
# FAKE_LINK_DOWN=N — первые N вызовов связь не работает (код 255, как у ssh).
FAKE_BOARD = """#!/usr/bin/env bash
home="$1"
shift
count_file="$home/.calls"
calls=$(( $(cat "$count_file" 2>/dev/null || echo 0) + 1 ))
echo "$calls" > "$count_file"
if [ "$calls" -le "${FAKE_LINK_DOWN:-0}" ]; then
    echo "ssh: connect to host board port 22: Connection timed out" >&2
    exit 255
fi
HOME="$home" exec bash -c "${@: -1}"
"""


def _git(cwd: Path, *arguments: str) -> str:
    env = {**os.environ, **GIT_ENV}
    done = subprocess.run(["git", *arguments], cwd=cwd, env=env, capture_output=True, text=True, encoding="utf-8")
    assert done.returncode == 0, f"git {' '.join(arguments)}: {done.stdout}{done.stderr}"
    return done.stdout.strip()


class Stand:
    """Репозиторий «GitHub», рабочая копия разработчика и платы."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.origin = root / "origin.git"
        self.dev = root / "dev"
        _git(root, "init", "--bare", "-b", "develop", str(self.origin))
        # GitHub отдаёт коммит по sha, даже если ветку переписали.
        _git(self.origin, "config", "uploadpack.allowAnySHA1InWant", "true")
        _git(root, "clone", str(self.origin), str(self.dev))
        _git(self.dev, "checkout", "-b", "develop")
        self.fake = root / "fake_board.sh"
        self.fake.write_bytes(FAKE_BOARD.encode("utf-8"))
        self.fake.chmod(0o755)

    def commit(self, name: str, branch: str = "develop") -> str:
        """Новый коммит в ветке на «GitHub»; возвращает sha."""
        if _git(self.dev, "symbolic-ref", "--short", "HEAD") != branch:
            _git(self.dev, "checkout", branch)
        (self.dev / "file.txt").write_text(name + "\n", encoding="utf-8")
        _git(self.dev, "add", "-A")
        _git(self.dev, "commit", "-m", name)
        _git(self.dev, "push", "origin", branch)
        return _git(self.dev, "rev-parse", "HEAD")

    def board(self, name: str) -> Path:
        """Плата с чекаутом develop на нынешней голове."""
        home = self.root / "boards" / name
        home.mkdir(parents=True)
        _git(home, "clone", str(self.origin), "rob_box_project")
        return home

    def pin(self, home: Path, *arguments: str, **extra: str) -> subprocess.CompletedProcess:
        env = {**os.environ, **GIT_ENV, "PIN_RETRY_WAIT_S": "0", **extra}
        return subprocess.run(
            [BASH, SCRIPT.as_posix(), *arguments, self.fake.as_posix(), home.as_posix()],
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            check=False,
        )

    def deploy(self, home: Path, branch: str, sha: str) -> subprocess.CompletedProcess:
        fetched = self.pin(home, "fetch", sha)
        assert fetched.returncode == 0, fetched.stdout + fetched.stderr
        return self.pin(home, "checkout", branch, sha)

    @staticmethod
    def head(home: Path) -> str:
        return _git(home / "rob_box_project", "rev-parse", "HEAD")

    @staticmethod
    def calls(home: Path) -> int:
        counter = home / ".calls"
        return int(counter.read_text(encoding="utf-8")) if counter.exists() else 0


@pytest.fixture()
def stand(tmp_path: Path) -> Stand:
    made = Stand(tmp_path)
    made.commit("начало")
    return made


def test_three_boards_get_the_run_commit_while_the_branch_moves(stand: Stand) -> None:
    """Случай деплоя 48776641119: между шагами плат в ветку вливают PR."""
    boards = {name: stand.board(name) for name in ("vision", "sound", "main")}
    run_sha = stand.commit("коммит запуска")

    stand.commit("PR влит до шага Vision")
    assert stand.deploy(boards["vision"], "develop", run_sha).returncode == 0
    stand.commit("PR влит до шага Sound")
    assert stand.deploy(boards["sound"], "develop", run_sha).returncode == 0
    newest = stand.commit("PR влит до шага Main")
    done = stand.deploy(boards["main"], "develop", run_sha)
    assert done.returncode == 0, done.stdout + done.stderr

    assert {name: stand.head(home) for name, home in boards.items()} == dict.fromkeys(boards, run_sha)
    main_repo = boards["main"] / "rob_box_project"
    assert _git(main_repo, "rev-parse", "origin/develop") == newest, "плата видела новую голову и не взяла её"
    assert _git(main_repo, "rev-parse", "--abbrev-ref", "HEAD") == "develop"
    assert _git(main_repo, "status", "--porcelain") == ""
    assert f"чекаут платы на коммите запуска {run_sha[:9]}" in done.stdout


def test_rerun_of_an_older_run_moves_the_board_back(stand: Stand) -> None:
    """Повтор запуска кнопкой Re-run выкатывает коммит того запуска, а не голову ветки."""
    run_sha = stand.commit("коммит старого запуска")
    stand.commit("голова ветки")
    home = stand.board("main")
    assert stand.head(home) != run_sha
    assert stand.deploy(home, "develop", run_sha).returncode == 0
    assert stand.head(home) == run_sha


def test_fetch_stops_the_deploy_when_the_board_cannot_get_the_commit(stand: Stand) -> None:
    home = stand.board("vision")
    before = stand.head(home)
    missing = "deadbeef" * 5
    done = stand.pin(home, "fetch", missing, PIN_ATTEMPTS="3")
    assert done.returncode == 1
    assert "::error title=Deploy pin (#5459)::" in done.stdout
    assert missing in done.stdout and "до изменений на роботе" in done.stdout
    assert stand.calls(home) == 3, "три попытки: связь платы с GitHub по Wi-Fi бывает неровной"
    assert stand.head(home) == before, "fetch чекаут не трогает"


def test_fetch_survives_a_flaky_link(stand: Stand) -> None:
    home = stand.board("vision")
    run_sha = stand.commit("коммит запуска")
    done = stand.pin(home, "fetch", run_sha, FAKE_LINK_DOWN="2")
    assert done.returncode == 0, done.stdout + done.stderr
    assert stand.calls(home) == 3
    assert f"коммит запуска {run_sha[:9]} есть на плате" in done.stdout


def test_fetch_does_not_move_the_checkout(stand: Stand) -> None:
    """Шаг идёт для трёх плат до первого изменения на роботе: он только приносит коммит."""
    home = stand.board("main")
    before = stand.head(home)
    run_sha = stand.commit("коммит запуска")
    assert stand.pin(home, "fetch", run_sha).returncode == 0
    assert stand.head(home) == before
    _git(home / "rob_box_project", "cat-file", "-e", f"{run_sha}^{{commit}}")


def test_checkout_fails_loudly_when_the_board_is_not_on_the_run_commit(stand: Stand) -> None:
    """Раньше три неудачные попытки шага заканчивались кодом 0, и деплой шёл на прежнем чекауте."""
    home = stand.board("sound")
    before = stand.head(home)
    done = stand.pin(home, "checkout", "develop", "deadbeef" * 5)
    assert done.returncode == 1
    assert "::error title=Deploy pin (#5459)::" in done.stdout
    assert "контейнеры этой платы не тронуты" in done.stdout
    assert stand.head(home) == before


def test_checkout_fails_when_the_link_is_down(stand: Stand) -> None:
    home = stand.board("sound")
    run_sha = stand.head(home)
    done = stand.pin(home, "checkout", "develop", run_sha, FAKE_LINK_DOWN="99", PIN_ATTEMPTS="2")
    assert done.returncode == 1
    assert stand.calls(home) == 2
    assert "Connection timed out" in done.stdout, "причина отказа видна в журнале шага"


def test_checkout_discards_hand_edits_and_keeps_untracked_files(stand: Stand) -> None:
    home = stand.board("main")
    repo = home / "rob_box_project"
    (repo / "file.txt").write_text("правка руками на роботе\n", encoding="utf-8")
    (repo / "notes.local").write_text("чужой файл\n", encoding="utf-8")
    run_sha = stand.commit("коммит запуска")
    assert stand.deploy(home, "develop", run_sha).returncode == 0
    assert (repo / "file.txt").read_text(encoding="utf-8") == "коммит запуска\n"
    assert (repo / "notes.local").read_text(encoding="utf-8") == "чужой файл\n"


def test_checkout_switches_the_branch_over_hand_edits(stand: Stand) -> None:
    """Правка руками в файле, который в другой ветке иной: `git checkout` без -f отказал бы."""
    home = stand.board("main")
    repo = home / "rob_box_project"
    _git(stand.dev, "checkout", "-b", "e2e/round-9")
    run_sha = stand.commit("раунд e2e", branch="e2e/round-9")
    (repo / "file.txt").write_text("правка руками на роботе\n", encoding="utf-8")
    done = stand.deploy(home, "e2e/round-9", run_sha)
    assert done.returncode == 0, done.stdout + done.stderr
    assert stand.head(home) == run_sha
    assert (repo / "file.txt").read_text(encoding="utf-8") == "раунд e2e\n"


def test_checkout_of_a_branch_the_board_has_never_seen(stand: Stand) -> None:
    home = stand.board("vision")
    _git(stand.dev, "checkout", "-b", "e2e/round-7")
    run_sha = stand.commit("раунд e2e", branch="e2e/round-7")
    assert stand.deploy(home, "e2e/round-7", run_sha).returncode == 0
    assert stand.head(home) == run_sha
    assert _git(home / "rob_box_project", "rev-parse", "--abbrev-ref", "HEAD") == "e2e/round-7"


def test_commit_of_a_rewritten_branch_is_fetched_by_sha(stand: Stand) -> None:
    """Раунды e2e переписывают свои ветки. Запуск создан на коммите, которого в ветке уже нет."""
    home = stand.board("vision")
    _git(stand.dev, "checkout", "-b", "e2e/round-8")
    run_sha = stand.commit("раунд e2e, первая версия", branch="e2e/round-8")
    _git(stand.dev, "reset", "--hard", "HEAD~1")
    (stand.dev / "file.txt").write_text("раунд e2e, ветка переписана\n", encoding="utf-8")
    _git(stand.dev, "commit", "-am", "раунд e2e, ветка переписана")
    _git(stand.dev, "push", "--force", "origin", "e2e/round-8")
    assert stand.deploy(home, "e2e/round-8", run_sha).returncode == 0
    assert stand.head(home) == run_sha


@pytest.fixture()
def stand_with_submodule(tmp_path: Path) -> tuple[Stand, Path]:
    made = Stand(tmp_path)
    library = tmp_path / "library.git"
    library_dev = tmp_path / "library_dev"
    _git(tmp_path, "init", "--bare", "-b", "main", str(library))
    _git(tmp_path, "clone", str(library), str(library_dev))
    _git(library_dev, "checkout", "-b", "main")
    (library_dev / "lib.txt").write_text("v1\n", encoding="utf-8")
    _git(library_dev, "add", "-A")
    _git(library_dev, "commit", "-m", "v1")
    _git(library_dev, "push", "origin", "main")
    _git(made.dev, "submodule", "add", str(library), "src/library")
    _git(made.dev, "commit", "-m", "сабмодуль v1")
    _git(made.dev, "push", "origin", "develop")
    return made, library_dev


def test_submodules_follow_the_run_commit(stand_with_submodule: tuple[Stand, Path]) -> None:
    """#4579: `reset --hard` сабмодули не двигает."""
    stand, library_dev = stand_with_submodule
    home = stand.board("main")
    repo = home / "rob_box_project"
    _git(repo, "submodule", "update", "--init", "--recursive")
    (library_dev / "lib.txt").write_text("v2\n", encoding="utf-8")
    _git(library_dev, "commit", "-am", "v2")
    _git(library_dev, "push", "origin", "main")
    library_v2 = _git(library_dev, "rev-parse", "HEAD")
    _git(stand.dev / "src" / "library", "pull", "origin", "main")
    _git(stand.dev, "commit", "-am", "сабмодуль v2")
    _git(stand.dev, "push", "origin", "develop")
    run_sha = _git(stand.dev, "rev-parse", "HEAD")

    done = stand.deploy(home, "develop", run_sha)
    assert done.returncode == 0, done.stdout + done.stderr
    assert stand.head(home) == run_sha
    assert _git(repo / "src" / "library", "rev-parse", "HEAD") == library_v2
    assert "::warning" not in done.stdout


def test_failed_submodule_update_is_a_warning_and_the_board_is_on_the_run_commit(
    stand_with_submodule: tuple[Stand, Path],
) -> None:
    """Плата, на которой сабмодуль ещё не развёрнут, а его репозиторий недоступен."""
    stand, _library_dev = stand_with_submodule
    home = stand.board("main")
    run_sha = stand.commit("коммит запуска")
    assert stand.pin(home, "fetch", run_sha).returncode == 0
    shutil.move(str(stand.root / "library.git"), str(stand.root / "library.git.offline"))

    done = stand.pin(home, "checkout", "develop", run_sha, PIN_ATTEMPTS="2")
    assert done.returncode == 0, "сабмодули сверяет отдельный шаг деплоя; чекаут платы уже на коммите запуска"
    assert stand.head(home) == run_sha
    assert "::warning title=Deploy pin (#5459)::Сабмодули платы не обновились за 2 попытки" in done.stdout
    assert stand.calls(home) == 4, "fetch, checkout и две попытки сабмодулей"


@pytest.mark.parametrize(
    "arguments",
    [
        (),
        ("fetch",),
        ("fetch", "abc123"),
        ("fetch", "DEADBEEF" * 5),
        ("checkout", "develop"),
        ("checkout", "develop", "deadbeef"),
        ("checkout", "develop; reboot", "deadbeef" * 5),
        ("checkout", "$(reboot)", "deadbeef" * 5),
        ("checkout", "-f", "deadbeef" * 5),
        ("pull", "develop", "deadbeef" * 5),
    ],
)
def test_bad_arguments_never_reach_the_board(stand: Stand, arguments: tuple[str, ...]) -> None:
    home = stand.board("main")
    done = stand.pin(home, *arguments)
    assert done.returncode == 2, done.stdout + done.stderr
    assert stand.calls(home) == 0


# --- Шаги workflow ---------------------------------------------------------------------------------------------------


def _steps() -> list[dict]:
    data = yaml.safe_load(WORKFLOW.read_text(encoding="utf-8"))
    return [step for job in data["jobs"].values() for step in job.get("steps", [])]


def _index(name: str) -> int:
    found = [index for index, step in enumerate(_steps()) if step.get("name") == name]
    assert len(found) == 1, name
    return found[0]


def test_runner_checks_out_the_run_commit() -> None:
    step = _steps()[_index("Checkout repository")]
    assert step["with"]["ref"] == "${{ github.sha }}", "раннер брал бы голову ветки на момент шага"


def test_no_step_takes_the_branch_head_on_a_board() -> None:
    text = WORKFLOW.read_text(encoding="utf-8")
    assert not re.search(r"reset --hard origin/", text)
    assert not re.search(r"^\s*git (pull|checkout) ", text, re.M), "чекаут платы меняет только pin_checkout.sh"


@pytest.mark.parametrize(
    "name,address",
    [
        ("[Vision Pi] Update Code", "env.vision_pi_ip"),
        ("[Sound Pi] Update Code", "env.sound_pi_ip"),
        ("[Main Pi] Update Code", "env.main_pi_ip"),
    ],
)
def test_board_step_pins_the_checkout_to_the_run_commit(name: str, address: str) -> None:
    step = _steps()[_index(name)]
    assert step["if"] == "!inputs.dry_run"
    command = " ".join(step["run"].replace("\\\n", " ").split())
    assert (
        'bash scripts/deploy/pin_checkout.sh checkout "${{ github.ref_name }}" "${{ github.sha }}" '
        f"sshpass -p 'open' ssh $SSH_OPTS ros2@${{{{ {address} }}}}"
    ) in command


def test_all_boards_have_the_run_commit_before_the_first_board_changes() -> None:
    fetch = _index("[All Pi] Fetch the run commit (#5459)")
    step = _steps()[fetch]
    assert step["if"] == "!inputs.dry_run"
    assert 'pin_checkout.sh fetch "${{ github.sha }}"' in step["run"]
    for address in ("env.vision_pi_ip", "env.sound_pi_ip", "env.main_pi_ip"):
        assert f"${{{{ {address} }}}}" in step["run"]
    first_change = min(_index(f"[{board} Pi] Update Code") for board in ("Vision", "Sound", "Main"))
    assert _index("[Main Pi] HIL lock (#4371)") < fetch < first_change
    after_fetch = fetch + 1
    names = [step.get("name", "") for step in _steps()[after_fetch:first_change]]
    assert names == [], f"между fetch и первым изменением платы появились шаги: {names}"


def _run_fetch_step(tmp_path: Path, failing_ip: str | None) -> tuple[subprocess.CompletedProcess, list[str]]:
    """Шаг исполняется как в Actions (`bash -e`), pin_checkout.sh подменён: пишет вызов и падает на failing_ip."""
    stub = tmp_path / "scripts" / "deploy" / "pin_checkout.sh"
    stub.parent.mkdir(parents=True)
    fail_case = f'case "$*" in *{failing_ip}*) exit 1 ;; esac\n' if failing_ip else ""
    stub.write_bytes(f'#!/usr/bin/env bash\necho "$*" >> calls.log\n{fail_case}'.encode("utf-8"))
    values = {
        "github.sha": "a" * 40,
        "github.ref_name": "develop",
        "env.vision_pi_ip": "10.0.0.1",
        "env.sound_pi_ip": "10.0.0.2",
        "env.main_pi_ip": "10.0.0.3",
    }
    run = _steps()[_index("[All Pi] Fetch the run commit (#5459)")]["run"]
    script = re.sub(r"\$\{\{(.*?)\}\}", lambda match: values.get(match.group(1).strip(), ""), run)
    (tmp_path / "step.sh").write_bytes(script.encode("utf-8"))
    done = subprocess.run(
        [BASH, "-e", "step.sh"], cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False
    )
    calls = (tmp_path / "calls.log").read_text(encoding="utf-8").splitlines()
    return done, calls


def test_fetch_step_asks_all_three_boards_and_fails_if_one_has_no_commit(tmp_path: Path) -> None:
    """#3660: платы опрашиваются параллельно; отказ одной — отказ шага, и в журнале видно, какой."""
    done, calls = _run_fetch_step(tmp_path, failing_ip="10.0.0.2")
    assert done.returncode != 0
    assert sorted(line.split()[-1] for line in calls) == ["ros2@10.0.0.1", "ros2@10.0.0.2", "ros2@10.0.0.3"]
    assert all(line.startswith(f"fetch {'a' * 40} sshpass -p open ssh") for line in calls)
    assert "[Sound Pi] ОТКАЗ" in done.stdout
    assert "[Vision Pi] ok" in done.stdout and "[Main Pi] ok" in done.stdout
    assert "коммита запуска нет на платах: Sound" in done.stdout


def test_fetch_step_passes_when_every_board_has_the_commit(tmp_path: Path) -> None:
    done, calls = _run_fetch_step(tmp_path, failing_ip=None)
    assert done.returncode == 0, done.stdout + done.stderr
    assert len(calls) == 3
    for board in ("Vision", "Sound", "Main"):
        assert f"[{board} Pi] ok" in done.stdout


@pytest.mark.parametrize("name", ["Dry Run Notice", "Deployment Summary", "Dry Run Summary"])
def test_summaries_name_the_commit(name: str) -> None:
    assert "Commit: ${{ github.sha }}" in _steps()[_index(name)]["run"]
