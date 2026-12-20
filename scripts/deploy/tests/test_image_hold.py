"""Образы на плате, которые уборка выкатки не удаляет (#6302).

Шаг «Cleanup Docker Artifacts» удаляет образы без контейнеров. При смене дистрибутива ROS так пропали бы образы
прежнего дистрибутива (откат качал бы их заново) и скачанные заранее образы нового. ``scripts/deploy/image_hold.sh``
пишет списки, которые уборка (``docker_prune_safe.sh``) читает и не трогает.

Скрипт идёт через bash с подставным ``docker``. Последний тест сводит его с настоящим скриптом уборки: список,
записанный одним, обязан удержать образ в другом.
"""

from __future__ import annotations

import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "scripts" / "deploy" / "image_hold.sh"
PRUNE = ROOT / "scripts" / "deploy" / "docker_prune_safe.sh"
pytestmark = pytest.mark.skipif(os.name != "posix" or shutil.which("bash") is None, reason="нужен bash и POSIX")

REGISTRY = "192.168.2.122:5000/krikz/rob_box"

# Подставной docker. Каталог $FAKE:
#   containers.<плата>   строки «контейнер образ» стека платы;
#   digests/<ключ>       ссылки по digest образа (ключ — имя или ID, знаки / : @ заменены на _);
#   registry/<ключ>      то же для образа, который лежит только в реестре: появится после pull;
#   pull_failures/<ключ> сколько раз pull ещё откажет;
#   images               ID образов на плате, tags — «имя ID» (для настоящего скрипта уборки).
FAKE_DOCKER = r"""#!/usr/bin/env bash
echo "docker $*" >> "$FAKE/calls"
key() { printf '%s' "$1" | tr '/:@' '___'; }
case "$1 $2" in
    "ps -aq")
        board="${4##*=}"
        awk '{print $1}' "$FAKE/containers.$board" 2>/dev/null
        cat "$FAKE"/containers.* 2>/dev/null | awk -v all="$3" 'all == "" {print $1}'
        ;;
    "inspect -f")
        cat "$FAKE"/containers.* 2>/dev/null | awk -v id="$4" '$1 == id {print $2}'
        ;;
    "image inspect")
        if [ "$3" = "-f" ]; then
            target="$5"
            if [ "$4" = "{{.Id}}" ]; then
                [ -e "$FAKE/digests/$(key "$target")" ] || exit 1
                cat "$FAKE/ids/$(key "$target")"
                exit 0
            fi
            cat "$FAKE/digests/$(key "$target")" 2>/dev/null || exit 1
        else
            [ -e "$FAKE/digests/$(key "$3")" ] || exit 1
        fi
        ;;
    "pull --quiet")
        left="$(cat "$FAKE/pull_failures/$(key "$3")" 2>/dev/null || echo 0)"
        if [ "$left" -gt 0 ]; then
            echo $((left - 1)) > "$FAKE/pull_failures/$(key "$3")"
            echo "Error response from daemon: manifest unknown" >&2
            exit 1
        fi
        [ -e "$FAKE/registry/$(key "$3")" ] || { echo "not found" >&2; exit 1; }
        cp "$FAKE/registry/$(key "$3")" "$FAKE/digests/$(key "$3")"
        ;;
esac
exit 0
"""


def _key(name: str) -> str:
    return name.replace("/", "_").replace(":", "_").replace("@", "_")


def _digest(letter: str) -> str:
    return f"{REGISTRY}@sha256:{letter * 64}"


class Board:
    def __init__(self, root: Path):
        self.fake = root / "fake"
        self.releases = root / "releases"
        for name in ("digests", "registry", "pull_failures", "ids"):
            (self.fake / name).mkdir(parents=True)
        self.releases.mkdir()
        self.bin = root / "bin"
        self.bin.mkdir()
        (self.bin / "docker").write_text(FAKE_DOCKER, encoding="utf-8", newline="\n")
        (self.bin / "docker").chmod(0o755)

    def container(self, board: str, container: str, image_id: str, *digests: str) -> None:
        with (self.fake / f"containers.{board}").open("a", encoding="utf-8", newline="\n") as handle:
            handle.write(f"{container} {image_id}\n")
        if digests:
            (self.fake / "digests" / _key(image_id)).write_text("\n".join(digests) + "\n", encoding="utf-8")

    def in_registry(self, ref: str, *digests: str) -> None:
        (self.fake / "registry" / _key(ref)).write_text("\n".join(digests) + "\n", encoding="utf-8")

    def pull_fails(self, ref: str, times: int) -> None:
        (self.fake / "pull_failures" / _key(ref)).write_text(f"{times}\n", encoding="utf-8")

    def held(self, name: str, board: str) -> list[str]:
        path = self.releases / name / board / ".chuangong-images"
        return path.read_text(encoding="utf-8").splitlines() if path.exists() else []

    def calls(self) -> list[str]:
        path = self.fake / "calls"
        return path.read_text(encoding="utf-8").splitlines() if path.exists() else []

    def env(self) -> dict[str, str]:
        return {
            **os.environ,
            "PATH": f"{self.bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
            "FAKE": str(self.fake),
            "CHUANGONG_RELEASES_ROOT": str(self.releases),
            "IMAGE_HOLD_PULL_PAUSE_S": "0",
        }

    def run(self, *arguments: str, stdin: str = "") -> subprocess.CompletedProcess:
        return subprocess.run(
            ["bash", str(SCRIPT), *arguments],
            env=self.env(),
            input=stdin,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60,
        )


@pytest.fixture()
def board(tmp_path):
    return Board(tmp_path)


# --- running: точка возврата


def test_running_holds_every_image_of_the_stack_by_digest(board):
    board.container("main", "c-nav2", "sha256:1111", _digest("a"))
    board.container("main", "c-teleop", "sha256:2222", _digest("b"))
    board.container("main", "c-guard", "sha256:2222", _digest("b"))
    board.container("main", "c-cadvisor", "sha256:3333", "gcr.io/cadvisor/cadvisor@sha256:" + "c" * 64)

    done = board.run("running", "rollback-humble", "main")

    assert done.returncode == 0, done.stdout + done.stderr
    assert board.held("rollback-humble", "main") == sorted(
        [_digest("a"), _digest("b"), "gcr.io/cadvisor/cadvisor@sha256:" + "c" * 64]
    ), "по строке на образ, без повторов; сторонние образы стека удерживаются тоже"
    assert "контейнеров 4, образов удержано 3" in done.stdout
    assert (board.releases / "rollback-humble" / ".image-hold").exists()


def test_running_takes_only_the_named_stack(board):
    board.container("main", "c-nav2", "sha256:1111", _digest("a"))
    board.container("sound", "c-voice", "sha256:4444", _digest("d"))

    done = board.run("running", "rollback-humble", "sound")

    assert done.returncode == 0, done.stdout + done.stderr
    assert board.held("rollback-humble", "sound") == [_digest("d")]
    assert board.held("rollback-humble", "main") == []


def test_running_reports_an_image_it_cannot_hold(board):
    """Образ, собранный на плате, ссылки по digest не имеет: уборка его по списку не узнает."""
    board.container("vision", "c-oak", "sha256:1111", _digest("a"))
    board.container("vision", "c-local", "sha256:9999")

    done = board.run("running", "rollback-humble", "vision")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "у образа контейнера c-local нет ссылки по digest" in done.stdout
    assert board.held("rollback-humble", "vision") == [_digest("a")], "остальные удержаны"


def test_running_without_containers_writes_nothing(board):
    done = board.run("running", "rollback-humble", "main")

    assert done.returncode == 1, done.stdout + done.stderr
    assert "нет контейнеров" in done.stdout
    assert not (board.releases / "rollback-humble").exists()


# --- pull: предзагрузка нового набора


def test_pull_downloads_and_holds_the_named_images(board):
    nav2 = f"{REGISTRY}:nav2-lyrical-test-8004d93"
    teleop = f"{REGISTRY}:teleop-lyrical-test-8004d93"
    board.in_registry(nav2, _digest("a"))
    board.in_registry(teleop, _digest("b"))

    done = board.run("pull", "lyrical-8004d93", "main", stdin=f"# набор Main\n{nav2}\n\n  {teleop}  # с пробелами\n")

    assert done.returncode == 0, done.stdout + done.stderr
    assert board.held("lyrical-8004d93", "main") == sorted([_digest("a"), _digest("b")])
    assert "названо 2, скачано и удержано 2" in done.stdout
    assert [call for call in board.calls() if call.startswith("docker pull")] == [
        f"docker pull --quiet {nav2}",
        f"docker pull --quiet {teleop}",
    ]


def test_pull_keeps_a_digest_reference_as_it_is(board):
    board.in_registry(_digest("a"), _digest("a"))

    done = board.run("pull", "lyrical-8004d93", "main", stdin=_digest("a") + "\n")

    assert done.returncode == 0, done.stdout + done.stderr
    assert board.held("lyrical-8004d93", "main") == [_digest("a")]


def test_pull_takes_the_digest_of_the_registry_it_pulled_from(board):
    """У образа две ссылки по digest: его же тянули с ghcr. Уборка сверит ту, что записана."""
    ref = f"{REGISTRY}:nav2-lyrical-test-8004d93"
    board.in_registry(ref, "ghcr.io/krikz/rob_box@sha256:" + "e" * 64, _digest("a"))

    done = board.run("pull", "lyrical-8004d93", "main", stdin=ref + "\n")

    assert done.returncode == 0, done.stdout + done.stderr
    assert board.held("lyrical-8004d93", "main") == [_digest("a")]


def test_pull_retries_a_failed_download(board):
    ref = f"{REGISTRY}:nav2-lyrical-test-8004d93"
    board.in_registry(ref, _digest("a"))
    board.pull_fails(ref, 2)

    done = board.run("pull", "lyrical-8004d93", "main", stdin=ref + "\n")

    assert done.returncode == 0, done.stdout + done.stderr
    assert done.stdout.count("повтор через") == 2
    assert board.held("lyrical-8004d93", "main") == [_digest("a")]


def test_pull_names_what_it_could_not_download_and_holds_the_rest(board):
    good = f"{REGISTRY}:teleop-lyrical-test-8004d93"
    absent = f"{REGISTRY}:nav2-lyrical-test-0000000"
    board.in_registry(good, _digest("b"))

    done = board.run("pull", "lyrical-8004d93", "main", stdin=f"{absent}\n{good}\n")

    assert done.returncode == 1, done.stdout + done.stderr
    assert f"{absent} не скачан за 3 попытки — не удержан" in done.stdout
    assert board.held("lyrical-8004d93", "main") == [_digest("b")]


def test_pull_without_images_writes_nothing(board):
    done = board.run("pull", "lyrical-8004d93", "main", stdin="# пусто\n\n")

    assert done.returncode == 1, done.stdout + done.stderr
    assert not (board.releases / "lyrical-8004d93").exists()


def test_a_second_run_replaces_the_list(board):
    """Набор пересобрали: список называет новый набор, а не сумму двух."""
    old = f"{REGISTRY}:nav2-lyrical-test-8004d93"
    new = f"{REGISTRY}:nav2-lyrical-test-9115e04"
    board.in_registry(old, _digest("a"))
    board.in_registry(new, _digest("f"))
    board.run("pull", "lyrical", "main", stdin=old + "\n")

    done = board.run("pull", "lyrical", "main", stdin=new + "\n")

    assert done.returncode == 0, done.stdout + done.stderr
    assert board.held("lyrical", "main") == [_digest("f")]


# --- list и release


def test_list_shows_how_many_held_images_are_on_the_board(board):
    board.container("main", "c-nav2", "sha256:1111", _digest("a"))
    board.run("running", "rollback-humble", "main")
    (board.fake / "digests" / _key(_digest("a"))).write_text(_digest("a") + "\n", encoding="utf-8")
    agent = board.releases / "dev-a2c6e05-1548" / "vision"
    agent.mkdir(parents=True)
    (agent / ".chuangong-images").write_text(_digest("b") + "\n" + _digest("c") + "\n", encoding="utf-8")

    done = board.run("list")

    assert done.returncode == 0, done.stdout + done.stderr
    assert "rollback-humble/main: образов в списке 1, на плате 1 (список этого скрипта)" in done.stdout
    assert "dev-a2c6e05-1548/vision: образов в списке 2, на плате 0 (релиз агента обновления)" in done.stdout


def test_list_without_holds_says_so(board):
    done = board.run("list")

    assert done.returncode == 0
    assert "списков удержания нет" in done.stdout


def test_release_removes_only_its_own_directory(board):
    board.container("main", "c-nav2", "sha256:1111", _digest("a"))
    board.run("running", "rollback-humble", "main")
    agent = board.releases / "dev-a2c6e05-1548" / "main"
    agent.mkdir(parents=True)
    (agent / ".chuangong-images").write_text(_digest("b") + "\n", encoding="utf-8")

    own = board.run("release", "rollback-humble")
    foreign = board.run("release", "dev-a2c6e05-1548")
    absent = board.run("release", "never-was")

    assert own.returncode == 0 and "удержание rollback-humble снято" in own.stdout
    assert not (board.releases / "rollback-humble").exists()
    assert foreign.returncode == 1 and "создан не этим скриптом" in foreign.stdout
    assert (agent / ".chuangong-images").exists(), "релиз агента обновления не тронут"
    assert absent.returncode == 0


# --- вызов


@pytest.mark.parametrize(
    "arguments",
    [
        [],
        ["hold"],
        ["running"],
        ["running", "rollback-humble"],
        ["running", "rollback-humble", "bridge"],
        ["running", "../etc", "main"],
        ["running", "Rollback", "main"],
        ["pull", "lyrical", "main", "extra"],
        ["list", "extra"],
        ["release"],
        ["release", "a/b"],
    ],
)
def test_wrong_call_changes_nothing(board, arguments):
    done = board.run(*arguments)

    assert done.returncode == 2, done.stdout + done.stderr
    assert "image_hold.sh running <имя> <плата>" in done.stderr
    assert board.calls() == [] and list(board.releases.iterdir()) == []


# --- договор с уборкой

# docker для настоящего скрипта уборки: на плате два образа без контейнеров. $HELD_REF названа в списке
# удержания, у второго образа один тег $LOOSE_TAG; после rmi этого тега образа нет ($GONE).
PRUNE_DOCKER = r"""#!/usr/bin/env bash
echo "$*" >> "$PRUNE_LOG"
case "$1 $2" in
    "images -aq") printf 'sha256:held\nsha256:loose\n' ;;
    "image inspect")
        if [ "$3" = "-f" ] && [ "$4" = "{{.Id}}" ]; then
            [ "$5" = "$HELD_REF" ] || exit 1
            echo sha256:held
            exit 0
        fi
        case "$*" in
            *RepoTags*sha256:loose) [ -e "$GONE" ] || echo "$LOOSE_TAG" ;;
            *RepoDigests*) ;;
            *sha256:loose) [ ! -e "$GONE" ] || exit 1 ;;
            *) exit 1 ;;
        esac
        ;;
    "rmi $LOOSE_TAG") : > "$GONE" ;;
    "compose config") exit 1 ;;
esac
exit 0
"""


def test_the_prune_script_keeps_what_this_script_holds(board, tmp_path):
    """Образ без контейнера, названный в списке, уборка оставляет; такой же без списка — удаляет."""
    held_ref, loose_tag = _digest("a"), f"{REGISTRY}:nav2-humble-dev-0000000"
    board.in_registry(held_ref, held_ref)
    assert board.run("pull", "lyrical", "main", stdin=held_ref + "\n").returncode == 0
    prune_bin = tmp_path / "prune_bin"
    prune_bin.mkdir()
    (prune_bin / "docker").write_text(PRUNE_DOCKER, encoding="utf-8", newline="\n")
    (prune_bin / "docker").chmod(0o755)
    env = {
        **board.env(),
        "PATH": f"{prune_bin}{os.pathsep}{os.environ.get('PATH', '/usr/bin:/bin')}",
        "PRUNE_LOG": str(tmp_path / "prune.log"),
        "HELD_REF": held_ref,
        "LOOSE_TAG": loose_tag,
        "GONE": str(tmp_path / "loose_gone"),
    }

    done = subprocess.run(
        ["bash", str(PRUNE)], env=env, cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", timeout=60
    )

    assert done.returncode == 0, done.stdout + done.stderr
    assert "release images kept: 1" in done.stdout
    removed = [
        line for line in (tmp_path / "prune.log").read_text(encoding="utf-8").splitlines() if line.startswith("rmi ")
    ]
    assert removed == [f"rmi {loose_tag}"], "удалён только образ вне списка"
