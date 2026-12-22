"""Консоль площадки следует за чекаутом: scripts/deploy/site_console_follow.py (#6302, ADR-0178).

Консоль площадки собирается отдельно от плат робота, и после выкатки её меняли руками. На Lyrical отставшая консоль
молча не слышит темы с изменённым сообщением. Скрипт держит консоль и клон стека площадки на коммите выкатки, когда
это безопасно: та же ли консоль, решает отпечаток входов образа (#6543), а не тег; клон с правками руками не трогается;
сеансов шлема нет; новая консоль не встала — откат и образа, и клона.

docker и git подставные: «машина площадки» — состояние в памяти и файлы во временном каталоге, клон стека переходит
между коммитами копированием файлов. Время тоже подставное: ожидание ``healthy`` идёт без сна. Отдельные тесты
сверяют имена в скрипте с настоящим ``docker/site/compose.site.yaml`` и спецификацию отпечатка — с той, что
``gen_build_matrix`` отдаёт сборке.
"""

from __future__ import annotations

import importlib.util
import json
import os
import shutil
import stat
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = REPO_ROOT / "scripts" / "deploy" / "site_console_follow.py"

PREFIX = "registry.example/krikz/rob_box"
OLD, NEW = "0123abc", "89def01"
COMMIT_OLD, COMMIT_NEW = OLD + "e" * 33, NEW + "f" * 33
TAG_OLD, TAG_NEW = f"dev-{OLD}-amd64", f"dev-{NEW}-amd64"
IMAGE_OLD, IMAGE_NEW = f"{PREFIX}:quest-lyrical-{TAG_OLD}", f"{PREFIX}:quest-lyrical-{TAG_NEW}"
FP_OLD, FP_NEW = "a" * 64, "b" * 64
PIN = "246810"
STAMP = "20261220T030000Z"

# Что консоль и остальные службы площадки берут с диска томом: путь от корня клона стека.
CONSOLE_MOUNTS = ("docker/sound/config", "docker/common/scripts", "docker/common/config", "docker/site/quest/scripts")
OTHER_MOUNTS = {
    "zenoh-site-router": ("docker/site/config",),
    "zenoh-site-gate": ("docker/site/config", "docker/site/scripts"),
}
STACK_FILES = {
    "docker/site/compose.site.yaml": "services: {quest: {}}\n",
    "docker/site/config/zenoh_site_router.json5": "{ mode: 'router' }\n",
    "docker/site/scripts/start_site_gate.sh": "#!/bin/sh\n",
    "docker/site/scripts/site_gate_watchdog.py": "# сторож\n",
    "docker/site/compose.site-logs.yaml": "services: {promtail-site: {}, health-agent-site: {}}\n",
    "docker/site/promtail/promtail-site.yaml": "server: {}\n",
    "docker/sound/config/voice_presets.yaml": "voices: []\n",
    "docker/sound/config/tool_catalog.json": "{}\n",
    "docker/common/scripts/ros_with_namespace.sh": "#!/bin/bash\n",
    "docker/common/config/zenoh_session_config.json5": "{ mode: 'client' }\n",
    "docker/site/quest/scripts/start_quest.sh": "#!/bin/bash\n",
}
SITE_ENV = (
    "# стек площадки\n"
    f"SERVICE_IMAGE_PREFIX={PREFIX}\n"
    f"QUEST_TAG={TAG_OLD}\n"
    "ROBOT_ID=RBXU100001\n"
    f"QUEST_PIN={PIN}\n"
    "ZENOH_SITE_IP=192.168.2.122\n"
)
JOURNAL = (
    "2026-12-20T03:00:00Z [INFO] quest_node: listening on 127.0.0.1:8766\n"
    f"2026-12-20T03:00:01Z Quest PIN: {PIN}\n"
    "2026-12-20T03:00:02Z [INFO] quest: WELCOME session\n"
)


def _load():
    spec = importlib.util.spec_from_file_location("site_console_follow", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    import sys

    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


follow = _load()


def health(age_ms: int = 40, mismatch=(), status: str = "ok", sessions: int = 0) -> dict:
    robot: dict = {"age_ms": age_ms, "supervisor_service": "ok"}
    if mismatch is not None:
        robot["type_mismatch"] = list(mismatch)
    return {"status": status, "sessions_active": sessions, "robot": robot}


def labels(fingerprint: str | None, distro: str = "lyrical") -> dict:
    found = {"maintainer": "rob_box_project", follow.DISTRO_LABEL: distro}
    if fingerprint is not None:
        found[follow.FINGERPRINT_LABEL] = fingerprint
    return found


def files_of(root: Path) -> dict[str, str]:
    return {
        path.relative_to(root).as_posix(): path.read_text(encoding="utf-8")
        for path in sorted(root.rglob("*"))
        if path.is_file()
    }


class FakeSite:
    """Машина площадки: контейнер консоли, образы, реестр, клон стека с историей и чекаут выкатки."""

    def __init__(self, tmp_path: Path) -> None:
        self.site_home = tmp_path / "rob_box_site"
        self.clone = self.site_home / "repo"
        self.workspace = tmp_path / "workspace"
        for root in (self.clone, self.workspace):
            for name, body in STACK_FILES.items():
                (root / name).parent.mkdir(parents=True, exist_ok=True)
                (root / name).write_text(body, encoding="utf-8")
        self.env_file = self.site_home / "site.env"
        self.env_file.write_text(SITE_ENV, encoding="utf-8")
        if os.name == "posix":
            self.env_file.chmod(0o600)
        self.container: dict | None = {"status": "running", "image": IMAGE_OLD}
        self.images = {IMAGE_OLD, IMAGE_NEW}
        # Порядок выдачи `docker images` — новые первыми; в нём же шаг ищет образ того же отпечатка.
        self.image_order: list[str] = [IMAGE_NEW, IMAGE_OLD]
        self.registry: set[str] = set()
        self.health_of = {IMAGE_OLD: health(), IMAGE_NEW: health()}
        # Сколько опросов консоль с этим образом ещё не healthy; None — не встаёт вовсе.
        self.unhealthy_polls: dict[str, int | None] = {IMAGE_OLD: 0, IMAGE_NEW: 2}
        self.up_fails_for: set[str] = set()
        self.up_failure = "Error response from daemon: no such image\n"
        # Метка коммита у образа; None — у образа меток нет вовсе (образы до метки).
        self.revision_label: dict[str, str | None] = {}
        # Метки образов (отпечаток входов, дистрибутив) и архитектура; None — образ без меток.
        self.labels: dict[str, dict | None] = {IMAGE_OLD: labels(FP_OLD), IMAGE_NEW: labels(FP_NEW)}
        self.arch = "amd64"
        self.arch_of: dict[str, str] = {}
        # Отпечаток чекаута, который «посчитает» source_hash.sh; None — скрипт упал.
        self.fingerprint: str | None = FP_NEW
        self.spec_error: Exception | None = None
        self.logs_work = True
        self.head = COMMIT_NEW
        # Клон стека: где стоит, какие коммиты в нём есть, какие можно скачать, что в нём правлено руками.
        self.clone_head = COMMIT_OLD
        self.clone_has = {COMMIT_OLD}
        self.fetchable = {COMMIT_NEW, COMMIT_OLD}
        self.dirty: list[str] = []
        self.git_fails: dict[str, str] = {}
        self.trees: dict[str, dict[str, str]] = {}
        self.owner = (1000, 1000)
        self.euid = 1000
        self.git_env: dict | None = None
        self.polls = 0
        self.now = 1000.0
        self.calls: list[list[str]] = []
        self.ups: list[str] = []
        self.recreated: list[str] = []
        # Сторож площадки: на каком коммите клона его пересоздавали; провал его compose up.
        self.watchdog_recreated: list[str] = []
        self.watchdog_up_fails = False
        # Стек наблюдения (site-logs): контейнеры проекта; его compose up — аргументы и коммит клона.
        self.logs_containers: list[str] = []
        self.logs_ups: list[tuple[tuple[str, ...], str]] = []
        # Имена стека, которые ждёт подставной docker: боевые; проба шага идёт на пробном стеке с другими.
        self.container_name, self.project, self.compose_file, self.service = (
            "rob-box-quest-site", "site", "compose.site.yaml", "quest",
        )

    # --- подставные git и docker ----------------------------------------------------------------------------------

    def run(self, args, *, cwd=None, env=None, timeout=300.0):
        self.calls.append(list(args))
        if args[0] == "setpriv":
            assert args[1:5] == [f"--reuid={self.owner[0]}", f"--regid={self.owner[1]}", "--clear-groups", "--"], args
            args = args[5:]
        if args[0] == "bash":
            assert args[1] == str(self.workspace / "scripts" / "ci" / "source_hash.sh") and args[2] == "spec", args
            assert Path(cwd) == self.workspace
            return (0, self.fingerprint + "\n") if self.fingerprint else (1, "find: 'src/x': No such file\n")
        if args[0] == "git":
            if str(self.workspace) in args:
                assert args[-2:] == ["rev-parse", "HEAD"], args
                return (0, self.head + "\n") if self.head else (128, "fatal: not a git repository")
            return self.git(args, env)
        assert args[0] == "docker", args
        verb = args[1]
        if verb == "inspect":
            assert args[-1] == self.container_name, args
            if self.container is None:
                return 1, f"Error: No such object: {self.container_name}"
            template = args[3]
            if "State.Status" in template:
                return 0, f"{self.container['status']}|{self.container['image']}\n"
            assert "State.Health" in template, template
            left = self.unhealthy_polls.get(self.container["image"], 0)
            self.polls += 1
            healthy = left is not None and self.polls > left
            return 0, f"{'healthy' if healthy else 'starting'}|{self.container['image']}\n"
        if verb == "compose":
            if args[3] == follow.LOGS_PROJECT:
                return self.logs_compose(args, cwd)
            return self.compose(args, cwd, env)
        if verb == "ps":
            assert args[2:] == [
                "-a", "--filter", f"label=com.docker.compose.project={follow.LOGS_PROJECT}", "--format", "{{.Names}}",
            ], args
            return 0, "".join(f"{name}\n" for name in self.logs_containers)
        if verb == "image":
            if args[-1] not in self.images:
                return 1, "Error: No such image"
            if args[4] == "{{json .Config.Labels}}|{{.Architecture}}":
                found = self.labels.get(args[-1])
                return 0, f"{json.dumps(found)}|{self.arch_of.get(args[-1], self.arch)}\n"
            if "Config.Labels" in args[4]:
                assert follow.REVISION_LABEL in args[4], args
                label = self.revision_label.get(args[-1])
                return (1, "template: index of untyped nil") if label is None else (0, label + "\n")
            return 0, "sha256:abc\n"
        if verb == "images":
            assert args[2] == "--filter" and args[4:] == ["--format", "{{.Repository}}:{{.Tag}}"], args
            wanted = args[3].removeprefix(f"label={follow.FINGERPRINT_LABEL}=")
            return 0, "".join(
                f"{image}\n" for image in self.image_order
                if image in self.images and (self.labels.get(image) or {}).get(follow.FINGERPRINT_LABEL) == wanted
            )
        if verb == "pull":
            if args[-1] in self.registry:
                self.images.add(args[-1])
                return 0, args[-1] + "\n"
            return 1, "manifest unknown"
        if verb == "exec":
            assert args[2:4] == [self.container_name, "curl"] and args[-1] == "http://127.0.0.1:8766/healthz", args
            body = self.health_of.get(self.container["image"]) if self.container else None
            if isinstance(body, list):  # ответы по очереди, последний повторяется
                body = body.pop(0) if len(body) > 1 else body[0]
            return (0, json.dumps(body)) if body is not None else (7, "")
        if verb == "logs":
            assert args[-1] == self.container_name, args
            return (0, JOURNAL) if self.logs_work else (1, "Error response from daemon")
        raise AssertionError(f"неожиданная команда: {args}")

    def git(self, args, env):
        assert args[1:3] == ["-C", str(self.clone)], args
        assert env["HOME"] == str(self.site_home) and env["GIT_TERMINAL_PROMPT"] == "0", "git клона — с домом площадки"
        self.git_env = env
        verb = args[3]
        if verb in self.git_fails:
            return 128, self.git_fails[verb]
        if verb == "rev-parse":
            return 0, self.clone_head + "\n"
        if verb == "status":
            assert args[4:8] == ["--porcelain", "--untracked-files=all", "--ignored", "--"], args
            assert f"docker/site/{self.compose_file}" in args and "docker/sound/config" in args, args
            return 0, "".join(f" M {name}\n" for name in self.dirty)
        if verb == "cat-file":
            return (0, "") if args[5].split("^")[0] in self.clone_has else (1, "fatal: Not a valid object name")
        if verb == "fetch":
            assert args[4:7] == ["--quiet", "--no-recurse-submodules", "origin"], args
            if args[7] not in self.fetchable:
                return 128, "fatal: remote error: upload-pack: not our ref\n"
            self.clone_has.add(args[7])
            return 0, ""
        assert verb == "checkout" and args[4:6] == ["--quiet", "--detach"], args
        target = args[6]
        assert target in self.clone_has, "checkout коммита, которого в клоне нет"
        # Файлы коммитов: прежний — как клон до первого перехода, новый — как чекаут выкатки.
        self.trees.setdefault(self.clone_head, files_of(self.clone))
        self.trees.setdefault(COMMIT_NEW, files_of(self.workspace))
        for name in files_of(self.clone):
            (self.clone / name).unlink()
        for name, body in self.trees[target].items():
            (self.clone / name).parent.mkdir(parents=True, exist_ok=True)
            (self.clone / name).write_text(body, encoding="utf-8")
        self.clone_head = target
        return 0, ""

    def compose(self, args, cwd, env):
        # Файл — полным путём: по нему compose узнаёт работающие контейнеры проекта своими. Читается compose-файл
        # клона (что работает) или чекаута (что нужно): пути томов — от того каталога, чей файл.
        root = self.workspace if str(self.workspace) in args[5] else self.clone
        compose_path = str(root / "docker" / "site" / self.compose_file)
        assert args[2:6] == ["-p", self.project, "-f", compose_path], args
        assert Path(cwd) == root / "docker" / "site", cwd
        assert env["QUEST_PIN"] == PIN and env["ROBOT_ID"] == "RBXU100001", "compose получает окружение site.env"
        image = f"{env['SERVICE_IMAGE_PREFIX']}:quest-lyrical-{env['QUEST_TAG']}"
        if args[6:] == ["config", "--format", "json"]:
            return 0, json.dumps(self.model(image, root))
        assert root == self.clone, "поднимается стек клона, а не чекаута"
        up = ["up", "-d", "--no-deps", "--pull", "never"]
        if args[6:] == up + ["--force-recreate", follow.WATCHDOG_SERVICE]:
            assert self.compose_file == "compose.site.yaml", "в пробном стеке сторожа нет"
            if self.watchdog_up_fails:
                return 1, "Error response from daemon: Conflict. The container name is already in use\n"
            self.watchdog_recreated.append(self.clone_head)
            return 0, " Container zenoh-site-watchdog  Started\n"
        assert args[6:] in (up + [self.service], up + ["--force-recreate", self.service]), args
        assert env["QUEST_PLATFORM"] == "linux/amd64"
        self.ups.append(env["QUEST_TAG"])
        if "--force-recreate" in args:
            self.recreated.append(env["QUEST_TAG"])
        if env["QUEST_TAG"] in self.up_fails_for:
            return 1, self.up_failure
        self.container = {"status": "running", "image": image}
        self.polls = 0
        return 0, " Container rob-box-quest-site  Started\n"

    def logs_compose(self, args, cwd):
        compose_path = self.clone / "docker" / "site" / follow.LOGS_COMPOSE_FILE
        assert args[2:6] == ["-p", follow.LOGS_PROJECT, "-f", str(compose_path)], "стек наблюдения — из клона"
        assert Path(cwd) == compose_path.parent, cwd
        assert args[6:9] == ["up", "-d", "--pull"] and args[9] == "missing", args
        self.logs_ups.append((tuple(args[10:]), self.clone_head))
        return 0, " Container promtail-site  Running\n"

    def model(self, console_image: str, root: Path) -> dict:
        def binds(paths):
            return [{"type": "bind", "source": str(root / path), "target": "/x", "read_only": True} for path in paths]

        services = {
            self.service: {
                "image": console_image,
                "volumes": binds(CONSOLE_MOUNTS) + [{"type": "volume", "source": "certs"}],
            },
        }
        if self.compose_file == "compose.site.yaml":
            services[follow.WATCHDOG_SERVICE] = {
                "image": "python:3.12-alpine",
                "volumes": binds(("docker/site/scripts",))
                + [{"type": "bind", "source": "/var/run/docker.sock", "target": "/var/run/docker.sock"}],
            }
        for name, paths in OTHER_MOUNTS.items():
            services[name] = {"image": f"{PREFIX}:other", "volumes": binds(paths)}
        return {"name": "site", "services": services}

    def sleep(self, seconds: float) -> None:
        self.now += seconds

    # --- запуск шага ----------------------------------------------------------------------------------------------

    def spec_reader(self, workspace: Path) -> str:
        assert workspace == self.workspace
        if self.spec_error is not None:
            raise self.spec_error
        return "spec"

    def follow(self, sessions: str = "0", commit: str = COMMIT_NEW, **names):
        settings = follow.Settings(
            site_home=self.site_home, workspace=self.workspace, health_timeout_s=60.0, robot_timeout_s=30.0, poll_s=5.0,
            **names,
        )
        report = follow.Report()
        step = follow.ConsoleFollow(
            settings, run=self.run, report=report, sleep=self.sleep, clock=lambda: self.now, stamp=lambda: STAMP,
            spec_reader=self.spec_reader, euid=lambda: self.euid, owner=lambda: self.owner,
        )
        step.follow(commit, sessions)
        return report

    @property
    def env_tag(self) -> str:
        return follow.read_env_file(self.env_file)["QUEST_TAG"]

    def change(self, root: Path, name: str, body: str = "изменено\n") -> None:
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        (root / name).write_text(body, encoding="utf-8")

    def git_verbs(self) -> list[str]:
        verbs = []
        for call in self.calls:
            command = call[5:] if call[0] == "setpriv" else call
            if command[0] == "git" and str(self.clone) in command:
                verbs.append(command[3])
        return verbs


@pytest.fixture()
def site(tmp_path: Path) -> FakeSite:
    return FakeSite(tmp_path)


def warnings(report) -> list[str]:
    return [line for line in report.lines if line.startswith("::warning")]


def notices(report) -> list[str]:
    """«Консоль ждёт» — не сбой: строка ``::notice``, в итоге выкатки не жёлтая."""
    return [line for line in report.lines if line.startswith("::notice")]


def untouched(site: FakeSite) -> bool:
    return (
        site.ups == []
        and site.container == {"status": "running", "image": IMAGE_OLD}
        and site.env_tag == TAG_OLD
        and site.clone_head == COMMIT_OLD
    )


# --- замена ---------------------------------------------------------------------------------------------------------


def test_console_and_the_clone_move_to_the_commit_and_the_tag_is_recorded(site: FakeSite) -> None:
    report = site.follow()
    assert site.ups == [TAG_NEW] and site.recreated == []
    assert site.container["image"] == IMAGE_NEW
    assert site.env_tag == TAG_NEW
    assert site.clone_head == COMMIT_NEW
    assert warnings(report) == []
    assert "заменена" in report.lines[-1] and IMAGE_NEW in report.lines[-1]
    assert f"клон стека {COMMIT_OLD[:9]} → {COMMIT_NEW[:9]}" in report.lines[-1]
    assert "робота слышит" in report.lines[-1] and "версии сообщений совпали" in report.lines[-1]
    # Только служба консоли и без зависимостей: роутер и ворота площадки не пересоздаются.
    up = next(call for call in site.calls if call[1] == "compose" and "up" in call)
    assert up[6:] == ["up", "-d", "--no-deps", "--pull", "never", "quest"]
    # Клон двигается до подъёма новой консоли: она сразу берёт файлы своего коммита.
    order = [call[3] if call[0] == "git" else call[1] if call[0] == "docker" and call[1] != "compose" else
             (call[6] if call[0] == "docker" else call[0]) for call in site.calls]
    assert order.index("checkout") < order.index("up")


def test_site_env_keeps_everything_but_the_tag_and_a_copy_of_the_old_file(site: FakeSite) -> None:
    site.follow()
    assert site.env_file.read_text(encoding="utf-8") == SITE_ENV.replace(TAG_OLD, TAG_NEW)
    backup = site.env_file.with_name(f"site.env.bak-{STAMP}")
    assert backup.read_text(encoding="utf-8") == SITE_ENV
    if os.name == "posix":
        assert stat.S_IMODE(site.env_file.stat().st_mode) == 0o600


def test_old_copies_of_site_env_are_pruned_to_the_last_ones_and_copies_by_hand_stay(site: FakeSite) -> None:
    """В каждой копии site.env — PIN консоли; 22.12.2026 их лежало 88. Шаг держит BACKUPS_KEPT последних своих."""
    home = site.env_file.parent
    for day in range(1, 31):
        (home / f"site.env.bak-202611{day:02d}T0100Z").write_text(SITE_ENV, encoding="utf-8")
    # Часы ушли назад: копия «из будущего» по имени последняя, но только что сделанная всё равно остаётся.
    (home / "site.env.bak-20261231T2359Z").write_text(SITE_ENV, encoding="utf-8")
    for by_hand in ("site.env.bak", "site.env.bak_20261218T1435Z", "site.env.bak-old"):
        (home / by_hand).write_text(SITE_ENV, encoding="utf-8")
    site.follow()
    copies = sorted(path.name for path in home.iterdir() if follow.BACKUP_NAME.match(path.name))
    assert len(copies) == follow.BACKUPS_KEPT
    assert f"site.env.bak-{STAMP}" in copies and "site.env.bak-20261101T0100Z" not in copies
    assert "site.env.bak-20261130T0100Z" in copies
    for by_hand in ("site.env.bak", "site.env.bak_20261218T1435Z", "site.env.bak-old"):
        assert (home / by_hand).is_file(), "копии с другими именами шаг не трогает"



def test_old_journal_is_saved_without_the_pin_and_the_pin_never_reaches_the_step_log(site: FakeSite) -> None:
    report = site.follow()
    saved = site.site_home / "logs" / f"rob-box-quest-site_{TAG_OLD}_{STAMP}.log"
    body = saved.read_text(encoding="utf-8")
    assert "listening on 127.0.0.1:8766" in body and "WELCOME" in body
    assert PIN not in body and "PIN" not in body
    assert all(PIN not in line for line in report.lines)
    assert str(saved) in "\n".join(report.lines)


def test_journal_is_saved_before_the_old_console_is_replaced(site: FakeSite) -> None:
    site.follow()
    verbs = [call[6] if call[1] == "compose" else call[1] for call in site.calls if call[0] == "docker"]
    assert verbs.index("logs") < verbs.index("up")


def test_image_missing_locally_is_pulled_from_the_registry(site: FakeSite) -> None:
    site.images.discard(IMAGE_NEW)
    site.registry.add(IMAGE_NEW)
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []


def test_commit_missing_in_the_clone_is_fetched_first(site: FakeSite) -> None:
    site.follow()
    assert site.git_verbs()[-3:] == ["cat-file", "fetch", "checkout"]
    assert COMMIT_NEW in site.clone_has


# --- та же консоль: по отпечатку входов, по тегу ---------------------------------------------------------------------


def test_console_with_the_same_fingerprint_stays_and_only_the_clone_moves(site: FakeSite) -> None:
    """Входы консоли в коммите те же: образа под новый коммит не нужно, консоль не пересоздаётся."""
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    site.images.discard(IMAGE_NEW)
    report = site.follow()
    assert site.ups == [] and site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert site.clone_head == COMMIT_NEW
    assert warnings(report) == []
    assert "та же по содержимому" in report.lines[-1] and f"отпечаток входов {FP_NEW[:12]}" in report.lines[-1]
    assert f"клон стека {COMMIT_OLD[:9]} → {COMMIT_NEW[:9]}" in report.lines[-1]
    assert not any(call[1] == "logs" for call in site.calls if call[0] == "docker")


def test_same_console_with_the_clone_already_on_the_commit_is_left_alone(site: FakeSite) -> None:
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    site.clone_head = COMMIT_NEW
    report = site.follow()
    assert site.ups == [] and "checkout" not in site.git_verbs() and warnings(report) == []
    assert "не трогаю" in report.lines[-1] and "клон стека" not in report.lines[-1]


def test_same_image_by_the_tag_is_left_alone(site: FakeSite) -> None:
    site.head = COMMIT_OLD
    site.fingerprint = None
    report = site.follow(commit=COMMIT_OLD)
    assert untouched(site) and warnings(report) == []
    assert "тег коммита" in report.lines[-1]


@pytest.mark.parametrize(
    ("running", "why"),
    [
        (None, "у образа нет меток (собран до #6543)"),
        (labels(""), "метка пустая"),
        (labels("not-a-hash"), "метка не отпечаток"),
        (labels(FP_NEW, distro="humble"), "другой дистрибутив"),
    ],
)
def test_console_is_not_called_the_same_without_an_equal_fingerprint(site: FakeSite, running, why) -> None:
    site.labels[IMAGE_OLD] = running
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW, why
    assert warnings(report) == []


def test_console_of_another_architecture_is_not_the_same(site: FakeSite) -> None:
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    site.arch = "arm64"
    site.follow()
    assert site.container["image"] == IMAGE_NEW


@pytest.mark.parametrize("broken", ["spec", "script"])
def test_fingerprint_that_cannot_be_computed_means_a_new_image(site: FakeSite, broken: str) -> None:
    """Боцман, 20.12.2026: ошибка вычисления отпечатка — не «образ тот же»."""
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    if broken == "spec":
        site.spec_error = ImportError("No module named 'yaml'")
    else:
        site.fingerprint = None
    site.images.discard(IMAGE_NEW)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль отстала" in warning and "не посчитан" in warning
    assert ("yaml" in warning) if broken == "spec" else ("source_hash.sh" in warning)


def test_same_image_with_other_console_files_is_recreated_on_the_new_files(site: FakeSite) -> None:
    """Образ тот же, а start_quest.sh в коммите другой: клон на коммит, консоль заново с тем же тегом."""
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    site.change(site.workspace, "docker/site/quest/scripts/start_quest.sh", "#!/bin/bash\necho новое\n")
    report = site.follow()
    assert site.ups == [TAG_OLD] and site.recreated == [TAG_OLD]
    assert site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert site.clone_head == COMMIT_NEW
    assert (site.clone / "docker/site/quest/scripts/start_quest.sh").read_text(encoding="utf-8").endswith("новое\n")
    assert warnings(report) == []
    assert "заново: файлы консоли другие" in "\n".join(report.lines)
    assert not site.env_file.with_name(f"site.env.bak-{STAMP}").exists(), "тег тот же — site.env не переписывается"


# --- когда шаг консоль не трогает -----------------------------------------------------------------------------------


def test_no_container_or_a_stopped_one_is_left_alone(site: FakeSite) -> None:
    site.container = None
    report = site.follow()
    assert site.ups == [] and warnings(report) == [] and "нет" in report.lines[-1]
    site.container = {"status": "exited", "image": IMAGE_OLD}
    report = site.follow()
    assert site.ups == [] and warnings(report) == [] and "exited" in report.lines[-1]


@pytest.mark.parametrize("tag", ["stable", "dev-amd64", "", "mybuild-1"])
def test_a_tag_set_by_hand_is_left_alone(site: FakeSite, tag: str) -> None:
    site.env_file.write_text(SITE_ENV.replace(f"QUEST_TAG={TAG_OLD}", f"QUEST_TAG={tag}"), encoding="utf-8")
    report = site.follow()
    assert site.ups == [] and warnings(report) == []
    assert "руками" in report.lines[-1]


def test_console_started_not_from_site_env_needs_a_human(site: FakeSite) -> None:
    """В site.env один тег, а работает другой образ: куда откатываться, шаг не знает."""
    site.container["image"] = f"{PREFIX}:quest-lyrical-dev-7777777-amd64"
    report = site.follow()
    assert site.ups == [] and site.env_tag == TAG_OLD and site.clone_head == COMMIT_OLD
    assert len(warnings(report)) == 1 and "нужен человек" in warnings(report)[0]


def test_no_image_for_the_commit_means_the_console_is_behind(site: FakeSite) -> None:
    site.images.discard(IMAGE_NEW)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль отстала" in warning and IMAGE_NEW in warning and "build_site_image.py" in warning
    assert FP_OLD[:12] in warning and FP_NEW[:12] in warning
    assert not any(call[1] == "logs" for call in site.calls if call[0] == "docker")


TWIN_TAG = "dev-fcf3295-amd64"
TWIN = f"{PREFIX}:quest-lyrical-{TWIN_TAG}"


def with_twin(site: FakeSite, image: str = TWIN, **label_overrides) -> None:
    """Образа коммита выкатки нет, зато в демоне есть образ другого коммита (вершина ветки до пинов)."""
    site.images.discard(IMAGE_NEW)
    site.images.add(image)
    site.image_order.insert(0, image)
    site.labels[image] = {**labels(FP_NEW), **label_overrides}
    site.health_of[image] = health()
    site.unhealthy_polls[image] = 1


def test_image_of_the_same_fingerprint_stands_in_for_the_missing_image_of_the_commit(site: FakeSite) -> None:
    """Набор №4, 21.12.2026: образ консоли собирали руками с коммита ветки испытания, хотя сверху только пины."""
    with_twin(site)
    report = site.follow()
    assert site.container["image"] == TWIN and site.env_tag == TWIN_TAG and site.clone_head == COMMIT_NEW
    assert warnings(report) == []
    expected = f"образа {IMAGE_NEW} нет — беру {TWIN}: тот же отпечаток входов {FP_NEW[:12]}"
    assert any(expected in line for line in report.lines)


@pytest.mark.parametrize(
    ("image", "overrides"),
    [
        (TWIN, {follow.FINGERPRINT_LABEL: FP_OLD}),
        (TWIN, {follow.DISTRO_LABEL: "humble"}),
        (f"{PREFIX}:quest-lyrical-dev-fcf3295-arm64", {}),
        (f"{PREFIX}:quest-humble-{TWIN_TAG}", {}),
        (f"other.registry/krikz/rob_box:quest-lyrical-{TWIN_TAG}", {}),
        (f"{PREFIX}:quest-lyrical-latest", {}),
    ],
    ids=[
        "other-fingerprint",
        "other-distro-label",
        "other-platform",
        "other-distro-name",
        "other-repository",
        "no-commit-tag",
    ],
)
def test_image_that_is_not_the_same_by_content_does_not_stand_in(site: FakeSite, image: str, overrides: dict) -> None:
    with_twin(site, image, **overrides)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль отстала" in warning and "с тем же отпечатком в демоне нет" in warning


def test_without_a_checkout_fingerprint_no_image_stands_in(site: FakeSite) -> None:
    with_twin(site)
    site.fingerprint = None
    report = site.follow()
    assert untouched(site)
    assert not [call for call in site.calls if call[:2] == ["docker", "images"]], "искать по пустому отпечатку нечего"
    assert "консоль отстала" in warnings(report)[0]


def test_twin_of_another_architecture_is_skipped_for_the_next_one(site: FakeSite) -> None:
    """Образы с меткой того же отпечатка, но другой архитектуры (по ошибке) пропускаются — берётся следующий годный."""
    older = f"{PREFIX}:quest-lyrical-dev-1234567-amd64"
    with_twin(site, older)
    with_twin(site)
    site.arch_of = {TWIN: "arm64"}
    report = site.follow()
    assert site.container["image"] == older and site.env_tag == "dev-1234567-amd64"
    assert warnings(report) == []


def test_image_of_the_commit_built_from_other_inputs_needs_a_human(site: FakeSite) -> None:
    site.labels[IMAGE_NEW] = labels("c" * 64)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "других входов" in warning and "c" * 12 in warning


@pytest.mark.parametrize(("sessions", "words"), [("2", "сеансов: 2"), ("unknown", "неизвестно")])
def test_console_waits_while_a_headset_is_in_or_unknown(site: FakeSite, sessions: str, words: str) -> None:
    report = site.follow(sessions=sessions)
    assert untouched(site)
    (notice,) = notices(report)
    assert "консоль ждёт" in notice and words in notice
    assert warnings(report) == [], "ждать сеанса — не сбой выкатки"


def test_console_waits_when_its_own_healthz_reports_a_session(site: FakeSite) -> None:
    """Счёт раннера — соединения на портах; сама консоль знает о сеансе точнее. Любой из двух — «ждёт»."""
    site.health_of[IMAGE_OLD] = health(sessions=1)
    report = site.follow(sessions="0")
    assert untouched(site)
    (notice,) = notices(report)
    assert "консоль ждёт" in notice and "/healthz" in notice and "сеансов: 1" in notice
    assert warnings(report) == []


def test_old_console_that_does_not_answer_healthz_is_judged_by_the_runner_count(site: FakeSite) -> None:
    site.health_of[IMAGE_OLD] = None
    assert untouched(site) and "консоль ждёт" in notices(site.follow(sessions="3"))[0]
    report = site.follow(sessions="0")
    assert site.container["image"] == IMAGE_NEW and "не слышала и прежняя" in report.lines[-1]


@pytest.mark.parametrize("label", [COMMIT_NEW, NEW, COMMIT_NEW.upper()])
def test_image_labelled_with_the_commit_is_accepted(site: FakeSite, label: str) -> None:
    site.revision_label[IMAGE_NEW] = label
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []


def test_image_labelled_with_another_commit_needs_a_human(site: FakeSite) -> None:
    """Тег назвал один коммит, метка — другой: образ переложили под чужим тегом."""
    site.revision_label[IMAGE_NEW] = OLD + "0" * 33
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "по метке" in warning and OLD in warning


@pytest.mark.parametrize("label", ["", "<no value>", "unknown", None])
def test_image_without_a_commit_label_is_judged_by_its_tag(site: FakeSite, label) -> None:
    site.revision_label[IMAGE_NEW] = label
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []


def test_files_the_step_creates_get_the_owner_of_the_site_directory(site: FakeSite, monkeypatch) -> None:
    """Раннер — root, каталог площадки — пользователя машины: без этого журнал и копию потом руками не тронуть."""
    chowned: dict[str, tuple[int, int]] = {}
    monkeypatch.setattr(
        follow.os, "chown", lambda path, uid, gid: chowned.update({Path(path).name: (uid, gid)}), raising=False
    )
    site.follow()
    logs_owner = (site.site_home / "logs").stat()
    env_owner = site.env_file.stat()
    assert chowned == {
        f"rob-box-quest-site_{TAG_OLD}_{STAMP}.log": (logs_owner.st_uid, logs_owner.st_gid),
        f"site.env.bak-{STAMP}": (env_owner.st_uid, env_owner.st_gid),
    }


def test_site_env_is_rewritten_in_place_not_replaced_by_a_new_file(site: FakeSite) -> None:
    """Новый файл на месте прежнего принадлежал бы root и потерял бы 0600 — меняется содержимое, а не файл."""
    if os.name != "posix":
        pytest.skip("номер inode есть только на POSIX")
    before = site.env_file.stat().st_ino
    site.follow()
    assert site.env_file.stat().st_ino == before and site.env_tag == TAG_NEW


def test_step_must_run_from_the_checkout_of_the_commit(site: FakeSite) -> None:
    site.head = OLD + "0" * 33
    report = site.follow()
    assert untouched(site)
    assert "не из чекаута" in warnings(report)[0]
    site.head = ""
    assert "git не ответил" in warnings(site.follow())[0] and untouched(site)


def test_stack_directory_the_runner_cannot_see_is_reported(site: FakeSite) -> None:
    site.env_file.unlink()
    report = site.follow()
    assert site.ups == [] and "не виден" in warnings(report)[0]


# --- клон стека -----------------------------------------------------------------------------------------------------


def test_root_runner_runs_git_as_the_owner_of_the_clone(site: FakeSite) -> None:
    """Раннер — root, клон — пользователя машины: git от root оставил бы файлы root и упёрся бы в safe.directory."""
    site.euid = 0
    site.follow()
    clone_calls = [call for call in site.calls if str(site.clone) in call and "git" in call]
    assert clone_calls and all(call[0] == "setpriv" for call in clone_calls)
    assert site.clone_head == COMMIT_NEW


def test_runner_that_is_neither_root_nor_the_owner_leaves_everything(site: FakeSite) -> None:
    site.euid = 1001
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "не владелец клона" in warning


def test_clone_with_edits_by_hand_in_console_files_needs_a_human(site: FakeSite) -> None:
    site.dirty = ["docker/sound/config/voice_presets.yaml"]
    report = site.follow()
    assert untouched(site) and "checkout" not in site.git_verbs()
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "правки руками" in warning and "voice_presets.yaml" in warning


def test_clone_on_the_commit_with_other_console_files_needs_a_human(site: FakeSite) -> None:
    """Клон уже на коммите, а файлы консоли не те (правка вне git): двигать нечего, решает человек."""
    site.clone_head = COMMIT_NEW
    site.change(site.workspace, "docker/common/scripts/ros_with_namespace.sh", "#!/bin/bash\n# новое\n")
    report = site.follow()
    assert site.ups == [] and site.container["image"] == IMAGE_OLD
    (warning,) = warnings(report)
    assert "нужен человек" in warning and "ros_with_namespace.sh" in warning


@pytest.mark.parametrize("verb", ["rev-parse", "status"])
def test_clone_whose_state_is_unknown_needs_a_human(site: FakeSite, verb: str) -> None:
    site.git_fails[verb] = "fatal: not a git repository\n"
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "нужен человек" in warning and f"git {verb}" in warning


@pytest.mark.parametrize("verb", ["fetch", "checkout"])
def test_clone_that_cannot_move_leaves_the_console_as_it_was(site: FakeSite, verb: str) -> None:
    site.git_fails[verb] = "error: Your local changes to the following files would be overwritten by checkout\n"
    report = site.follow()
    assert site.ups == [] and site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert site.clone_head == COMMIT_OLD
    (warning,) = warnings(report)
    assert "клон стека не встал" in warning and "консоль не трогаю" in warning and f"git {verb}" in warning


def test_same_console_whose_clone_cannot_move_is_reported(site: FakeSite) -> None:
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    site.fetchable.discard(COMMIT_NEW)
    report = site.follow()
    assert untouched(site)
    (warning,) = warnings(report)
    assert "консоль та же" in warning and "клон стека не встал" in warning and "upload-pack" in warning


def test_another_compose_file_in_the_commit_moves_the_clone_and_names_it_for_the_other_services(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/compose.site.yaml", "services: {quest: {mem_limit: 2g}}\n")
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.clone_head == COMMIT_NEW
    (warning,) = warnings(report)
    assert "compose.site.yaml" in warning and "перезапустить руками" in warning


@pytest.mark.parametrize(
    "name",
    [
        "docker/sound/config/voice_presets.yaml",
        "docker/common/scripts/ros_with_namespace.sh",
        "docker/common/config/zenoh_session_config.json5",
        "docker/site/quest/scripts/start_quest.sh",
    ],
)
def test_a_file_the_console_mounts_arrives_with_the_clone(site: FakeSite, name: str) -> None:
    site.change(site.workspace, name, "из коммита выкатки\n")
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and warnings(report) == []
    assert (site.clone / name).read_text(encoding="utf-8") == "из коммита выкатки\n"


def test_files_of_the_router_and_the_gate_differ_the_console_still_moves_with_a_warning(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/config/zenoh_site_router.json5")
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW and site.clone_head == COMMIT_NEW
    (warning,) = warnings(report)
    assert "zenoh_site_router.json5" in warning and "перезапустить руками" in warning


@pytest.mark.parametrize("name", sorted(follow.PROBE_ONLY_FILES))
def test_a_probe_file_in_the_gate_directory_asks_no_restart(site: FakeSite, name: str) -> None:
    """Набор №4, 21.12.2026: в коммите другие link_trial_*.py — шаг просил «перезапустить руками» ворота и сторожа,
    которые эти файлы не читают. Файл пробы приходит с клоном молча."""
    site.change(site.workspace, name, "# проба, новая версия\n")
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.clone_head == COMMIT_NEW
    assert warnings(report) == []
    assert (site.clone / name).read_text(encoding="utf-8") == "# проба, новая версия\n"


def test_a_start_script_of_the_gate_still_asks_a_restart_next_to_a_probe_file(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/scripts/link_trial_check.py", "# проба\n")
    site.change(site.workspace, "docker/site/scripts/start_site_gate.sh", "#!/bin/sh\n# новое\n")
    (warning,) = warnings(site.follow())
    assert "start_site_gate.sh" in warning and "link_trial_check.py" not in warning and "(1: " in warning


def test_every_file_of_the_site_scripts_is_a_start_script_or_a_probe() -> None:
    """Новый файл в docker/site/scripts не должен тихо выпасть из сверки: он либо стартовый скрипт службы площадки
    (его называет compose.site.yaml), либо файл пробы из PROBE_ONLY_FILES."""
    scripts = REPO_ROOT / "docker" / "site" / "scripts"
    on_disk = {f"docker/site/scripts/{path.name}" for path in scripts.iterdir() if path.is_file()}
    compose_text = (REPO_ROOT / "docker" / "site" / "compose.site.yaml").read_text(encoding="utf-8")
    started = {name for name in on_disk if f"/scripts/{Path(name).name}" in compose_text}
    assert started, "compose.site.yaml не называет ни одного стартового скрипта — сверка устарела"
    assert not (started & follow.PROBE_ONLY_FILES), "стартовый скрипт службы не может быть файлом пробы"
    assert on_disk == started | follow.PROBE_ONLY_FILES


# --- соседи консоли: сторож площадки и стек наблюдения (#6904, #6894, #6901) ---------------------------------------


def _same_console(site: FakeSite) -> None:
    """Входы консоли в коммите те же: консоль остаётся, клон переходит — шаг ведёт только соседей."""
    site.labels[IMAGE_OLD] = labels(FP_NEW)
    site.images.discard(IMAGE_NEW)


def test_a_new_watchdog_script_recreates_the_watchdog_and_asks_nobody(site: FakeSite) -> None:
    """#6904 (отсрочка стенда HIL) после выкатки ждала бы человека: сторож читает скрипт только на старте."""
    _same_console(site)
    site.change(site.workspace, "docker/site/scripts/site_gate_watchdog.py", "# сторож с отсрочкой стенда\n")
    report = site.follow()
    assert site.ups == [] and site.clone_head == COMMIT_NEW
    assert site.watchdog_recreated == [COMMIT_NEW], "сторож пересоздан уже на файлах нового коммита"
    assert warnings(report) == []
    assert any(f"сторож площадки пересоздан на файлах {COMMIT_NEW[:9]}" in line for line in report.lines)


def test_the_watchdog_follows_a_replaced_console_too(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/scripts/site_gate_watchdog.py", "# сторож с отсрочкой стенда\n")
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.watchdog_recreated == [COMMIT_NEW]
    assert warnings(report) == []


def test_a_gate_script_still_needs_a_human_while_the_watchdog_follows(site: FakeSite) -> None:
    _same_console(site)
    site.change(site.workspace, "docker/site/scripts/site_gate_watchdog.py", "# сторож\n# новое\n")
    site.change(site.workspace, "docker/site/scripts/start_site_gate.sh", "#!/bin/sh\n# новое\n")
    (warning,) = warnings(site.follow())
    assert site.watchdog_recreated == [COMMIT_NEW]
    assert "start_site_gate.sh" in warning and "site_gate_watchdog.py" not in warning and "(1: " in warning
    assert "роутера или ворот" in warning and "перезапустить руками" in warning


def test_unchanged_watchdog_files_leave_the_watchdog_alone(site: FakeSite) -> None:
    site.change(site.workspace, "docker/site/config/zenoh_site_router.json5")
    site.follow()
    assert site.watchdog_recreated == []


def test_a_watchdog_that_does_not_come_up_is_a_warning_and_the_console_is_not_touched(site: FakeSite) -> None:
    _same_console(site)
    site.watchdog_up_fails = True
    site.change(site.workspace, "docker/site/scripts/site_gate_watchdog.py", "# сторож\n# новое\n")
    (warning,) = warnings(site.follow())
    assert "сторож площадки не пересоздался" in warning and "Conflict" in warning
    assert site.ups == [] and site.container["image"] == IMAGE_OLD


def test_the_trial_stack_has_no_watchdog_to_recreate(site: FakeSite) -> None:
    site.container_name, site.project, site.compose_file, site.service = (
        "site-trial-quest", "site-trial", "compose.trial.yaml", "trial-quest",
    )
    for root in (site.clone, site.workspace):
        site.change(root, "docker/site/compose.trial.yaml", "services: {trial-quest: {}}\n")
    site.change(site.workspace, "docker/site/scripts/site_gate_watchdog.py", "# сторож\n# новое\n")
    site.follow(container="site-trial-quest", project="site-trial", compose_file="compose.trial.yaml",
                service="trial-quest")
    assert site.watchdog_recreated == []


def test_a_running_logs_stack_follows_the_clone_and_is_recreated_only_on_its_files(site: FakeSite) -> None:
    site.logs_containers = ["promtail-site", "health-agent-site"]
    _same_console(site)
    site.change(site.workspace, "docker/site/config/zenoh_site_router.json5")
    site.follow()
    assert site.logs_ups == [((), COMMIT_NEW)], "файлы стека наблюдения те же — up -d из клона без пересоздания"

    again = FakeSite(site.site_home.parent / "again")
    again.logs_containers = ["promtail-site", "health-agent-site"]
    _same_console(again)
    again.change(again.workspace, "docker/site/promtail/promtail-site.yaml", "server: {http_listen_port: 9081}\n")
    report = again.follow()
    assert again.logs_ups == [(("--force-recreate",), COMMIT_NEW)]
    assert any("стек наблюдения площадки пересоздан" in line and "promtail-site.yaml" in line for line in report.lines)
    assert warnings(report) == []


def test_the_health_agent_script_recreates_the_logs_stack(site: FakeSite) -> None:
    """Агент сторожа контейнеров берёт docker/common/scripts/health — его правка доходит до площадки с выкаткой."""
    site.logs_containers = ["promtail-site", "health-agent-site"]
    site.change(site.workspace, "docker/common/scripts/health/container_agent.py", "# агент\n")
    site.follow()
    assert site.logs_ups == [(("--force-recreate",), COMMIT_NEW)]


def test_a_logs_stack_that_was_never_raised_is_named_not_raised(site: FakeSite) -> None:
    _same_console(site)
    site.change(site.workspace, "docker/site/config/zenoh_site_router.json5")
    report = site.follow()
    assert site.logs_ups == []
    assert any("стек наблюдения площадки (site-logs) не поднят" in line for line in report.lines)


def test_a_commit_older_than_the_logs_stack_leaves_it_alone(site: FakeSite) -> None:
    site.logs_containers = ["promtail-site"]
    _same_console(site)
    (site.workspace / "docker/site/compose.site-logs.yaml").unlink()
    site.follow()
    assert site.logs_ups == [] and not any(call[1] == "ps" for call in site.calls if call[0] == "docker")


def test_neighbour_names_are_the_names_of_the_real_stacks() -> None:
    site_compose = yaml.safe_load((REPO_ROOT / "docker" / "site" / follow.COMPOSE_FILE).read_text(encoding="utf-8"))
    watchdog = site_compose["services"][follow.WATCHDOG_SERVICE]
    for name in follow.WATCHDOG_FILES:
        assert (REPO_ROOT / name).is_file()
        assert f"/scripts/{Path(name).name}" in " ".join(watchdog["command"]), "сторож запускает этот скрипт"
    assert "./scripts:/scripts:ro" in watchdog["volumes"]
    logs = yaml.safe_load((REPO_ROOT / "docker" / "site" / follow.LOGS_COMPOSE_FILE).read_text(encoding="utf-8"))
    assert set(logs["services"]) == {"promtail-site", "health-agent-site"}
    for relative in follow.LOGS_FILES:
        assert (REPO_ROOT / relative).exists(), relative
    runbook = (REPO_ROOT / "docs" / "runbooks" / "quest-site-probe.md").read_text(encoding="utf-8")
    assert f"docker compose -p {follow.LOGS_PROJECT} -f {follow.LOGS_COMPOSE_FILE} up -d" in runbook


def test_many_differing_files_of_other_services_are_counted_and_only_the_first_are_named(site: FakeSite) -> None:
    for index in range(9):
        site.change(site.workspace, f"docker/site/config/extra_{index}.json5")
    (warning,) = warnings(site.follow())
    assert "(9: " in warning and "и ещё 4" in warning


def test_the_real_spec_is_the_one_the_build_uses() -> None:
    """Шаг считает отпечаток по той же спецификации, что сборка образа: запись quest манифеста через
    gen_build_matrix."""
    spec_path = REPO_ROOT / "scripts" / "ci" / "gen_build_matrix.py"
    module_spec = importlib.util.spec_from_file_location("gen_build_matrix_for_follow_test", spec_path)
    matrix = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(matrix)
    manifest = matrix.load_manifest(REPO_ROOT / "docker" / "build-manifest.yaml")
    entry = matrix.matrix_entry(
        "quest", matrix.services_for_pi(manifest, "sound"), matrix.build_context(manifest, docker_tag="dev")
    )
    assert follow.source_hash_spec(REPO_ROOT) == entry["source_hash_spec"]
    assert "docker/site/quest/Dockerfile" in entry["source_hash_spec"]


@pytest.mark.skipif(shutil.which("bash") is None or os.name != "posix", reason="source_hash.sh — bash и coreutils")
def test_the_real_fingerprint_is_a_sha256(tmp_path: Path) -> None:
    step = follow.ConsoleFollow(follow.Settings(site_home=tmp_path, workspace=REPO_ROOT))
    value, why = step.checkout_fingerprint()
    assert why == "" and follow.FINGERPRINT_PATTERN.match(value)


# --- новая консоль не встала ----------------------------------------------------------------------------------------


def test_console_that_never_gets_healthy_is_rolled_back_with_the_clone(site: FakeSite) -> None:
    site.change(site.workspace, "docker/sound/config/voice_presets.yaml", "voices: [new]\n")
    site.unhealthy_polls[IMAGE_NEW] = None
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.recreated == [TAG_OLD]
    assert site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    # Клон вернулся на прежний коммит вместе с файлами: прежняя консоль — на своих файлах.
    assert site.clone_head == COMMIT_OLD
    assert (site.clone / "docker/sound/config/voice_presets.yaml").read_text(encoding="utf-8") == "voices: []\n"
    (warning,) = warnings(report)
    assert "замена не удалась" in warning and "не healthy" in warning and "Откатил" in warning
    assert f"клон стека — на {COMMIT_OLD[:9]}" in warning
    assert not site.env_file.with_name(f"site.env.bak-{STAMP}").exists()
    failed = site.site_home / "logs" / f"rob-box-quest-site_{TAG_NEW}_failed_{STAMP}.log"
    assert failed.is_file() and str(failed) in warning


def test_health_wait_is_bounded_by_the_timeout_not_by_the_number_of_polls(site: FakeSite) -> None:
    site.unhealthy_polls[IMAGE_NEW] = None
    started = site.now
    site.follow()
    # Ждали новую консоль не дольше срока (60 с) плюс шаг опроса; откат встал сразу.
    assert 60.0 <= site.now - started <= 70.0


def test_healthz_that_is_not_ok_is_rolled_back(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = health(status="degraded")
    report = site.follow()
    assert site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert "/healthz" in warnings(report)[0] and "degraded" in warnings(report)[0]


def test_healthz_that_does_not_answer_is_rolled_back(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = None
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert "нет ответа" in warnings(report)[0]


def test_console_that_stopped_hearing_the_robot_is_rolled_back(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = health(age_ms=-1)
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.container["image"] == IMAGE_OLD and site.env_tag == TAG_OLD
    assert "робота слышала" in warnings(report)[0]


def test_console_is_given_time_to_hear_the_robot_again(site: FakeSite) -> None:
    """Подписки новой консоли доходят до робота через шлюз не сразу: первые ответы — «ещё не слышала»."""
    site.health_of[IMAGE_NEW] = [health(age_ms=-1), health(age_ms=-1), health(age_ms=35)]
    report = site.follow()
    assert site.ups == [TAG_NEW] and site.container["image"] == IMAGE_NEW and warnings(report) == []


@pytest.mark.parametrize("old_age", [-1, 999_999])
def test_robot_that_was_silent_before_is_not_demanded_after(site: FakeSite, old_age: int) -> None:
    """Робот выключен или линк лежит — это не вина нового образа: консоль меняется."""
    site.health_of[IMAGE_OLD] = health(age_ms=old_age)
    site.health_of[IMAGE_NEW] = health(age_ms=-1)
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW and warnings(report) == []
    assert "не слышала и прежняя" in report.lines[-1]


def test_message_version_mismatch_is_reported_but_the_new_console_stays(site: FakeSite) -> None:
    """Откат на образ старше плат версии не сведёт — оператору имена тем, образ остаётся."""
    site.health_of[IMAGE_NEW] = health(mismatch=["/voice/llm_status", "/supervisor/execute"])
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW
    (warning,) = warnings(report)
    assert "версии сообщений расходятся" in warning and "/voice/llm_status" in warning and "(2:" in warning
    assert "версии сообщений совпали" not in report.lines[-1]


def test_console_older_than_the_type_check_is_not_called_matching(site: FakeSite) -> None:
    site.health_of[IMAGE_NEW] = health(mismatch=None)
    report = site.follow()
    assert warnings(report) == [] and "совпали" not in report.lines[-1] and site.env_tag == TAG_NEW


def test_compose_up_that_fails_is_rolled_back(site: FakeSite) -> None:
    site.up_fails_for.add(TAG_NEW)
    report = site.follow()
    assert site.ups == [TAG_NEW, TAG_OLD] and site.container["image"] == IMAGE_OLD
    assert "docker compose up не прошёл" in warnings(report)[0] and "no such image" in warnings(report)[0]


def test_pin_in_docker_output_is_masked_in_the_step_log(site: FakeSite) -> None:
    site.up_fails_for.add(TAG_NEW)
    site.up_failure = f"invalid interpolation: QUEST_PIN={PIN}\n"
    report = site.follow()
    assert "docker compose up не прошёл" in warnings(report)[0]
    assert all(PIN not in line for line in report.lines)
    assert "<скрыто>" in warnings(report)[0]


def test_journal_that_cannot_be_read_does_not_stop_the_replacement(site: FakeSite) -> None:
    site.logs_work = False
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_NEW
    assert any("сохранить не удалось" in line for line in report.lines)


def test_step_can_be_rehearsed_on_the_trial_stack_under_other_names(site: FakeSite) -> None:
    """Проба шага без боевой консоли: имена стека — из настроек (``compose.trial.yaml``, runbook 9.1)."""
    site.container_name, site.project, site.compose_file, site.service = (
        "site-trial-quest", "site-trial", "compose.trial.yaml", "trial-quest",
    )
    for root in (site.clone, site.workspace):
        site.change(root, "docker/site/compose.trial.yaml", "services: {trial-quest: {}}\n")
    trial_pin = "975310"
    site.env_file.write_text(SITE_ENV + f"TRIAL_PIN={trial_pin}\n", encoding="utf-8")
    site.up_fails_for.add(TAG_NEW)
    site.up_failure = f"invalid interpolation: TRIAL_PIN={trial_pin}\n"
    report = site.follow(
        container="site-trial-quest", project="site-trial", compose_file="compose.trial.yaml", service="trial-quest"
    )
    assert site.ups == [TAG_NEW, TAG_OLD]
    # Секрет пробы назван иначе, чем боевой, — и тоже не попадает в журнал шага.
    assert "docker compose up не прошёл" in warnings(report)[0] and "<скрыто>" in warnings(report)[0]
    assert all(trial_pin not in line and PIN not in line for line in report.lines)
    saved = site.site_home / "logs" / f"site-trial-quest_{TAG_OLD}_{STAMP}.log"
    assert saved.is_file()


def test_short_values_are_not_masked_as_secrets(site: FakeSite) -> None:
    """Секрет из одной цифры замазал бы её во всех именах образов — такие значения не трогаем."""
    site.env_file.write_text(SITE_ENV + "DEBUG_KEY=1\n", encoding="utf-8")
    report = site.follow()
    assert IMAGE_NEW in report.lines[-1] and "<скрыто>" not in "\n".join(report.lines)


def test_failed_rollback_is_loud(site: FakeSite) -> None:
    site.unhealthy_polls[IMAGE_NEW] = None
    site.up_fails_for.add(TAG_OLD)
    report = site.follow()
    (warning,) = warnings(report)
    assert "ОТКАТ НЕ ПРОШЁЛ" in warning and "не работает" in warning
    assert site.env_tag == TAG_OLD


def test_clone_that_cannot_go_back_is_loud_even_when_the_old_console_is_up(site: FakeSite) -> None:
    """Прежний образ на файлах нового коммита — несогласованный набор: молчать нельзя."""
    site.unhealthy_polls[IMAGE_NEW] = None
    original = site.git

    def git_without_way_back(args, env):
        if args[3] == "checkout" and args[6] == COMMIT_OLD:
            return 1, "error: unable to unlink old 'docker/sound/config/voice_presets.yaml': Permission denied\n"
        return original(args, env)

    site.git = git_without_way_back
    report = site.follow()
    assert site.container["image"] == IMAGE_OLD and site.clone_head == COMMIT_NEW
    (warning,) = warnings(report)
    assert "ОТКАТ НЕ ПРОШЁЛ" in warning and "чужих файлах" in warning and "Permission denied" in warning


def test_tag_that_cannot_be_written_is_reported_and_the_console_stays_new(site: FakeSite, monkeypatch) -> None:
    def refuse(*_args, **_kwargs):
        raise OSError("read-only file system")

    monkeypatch.setattr(follow.shutil, "copy2", refuse)
    report = site.follow()
    assert site.container["image"] == IMAGE_NEW and site.env_tag == TAG_OLD
    assert any(f"QUEST_TAG={TAG_NEW}" in line and "руками" in line for line in warnings(report))


# --- мелкие правила -------------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("current", "expected"),
    [
        ("dev-0123abc-amd64", "dev-89def01-amd64"),
        ("dev-0123abc", "dev-89def01"),
        ("test-0123abc-amd64", "test-89def01-amd64"),
        ("0123abc-arm64", "89def01-arm64"),
        ("stable", None),
        ("dev-amd64", None),
        ("stable-20261220", None),
        ("dev-0123abcd-amd64", None),
        ("", None),
    ],
)
def test_tag_for_another_commit_keeps_the_shape(current: str, expected) -> None:
    assert follow.tag_for_commit(current, COMMIT_NEW) == expected


def test_env_file_reader_takes_plain_quoted_and_exported_values(tmp_path: Path) -> None:
    path = tmp_path / "site.env"
    path.write_text("# c\n\nA=1\nexport B='two words'\nC=\"x=y\"\nbroken line\n", encoding="utf-8")
    assert follow.read_env_file(path) == {"A": "1", "B": "two words", "C": "x=y"}


@pytest.mark.parametrize(
    "argv",
    [
        [],
        ["follow"],
        ["follow", "--commit", "89def01"],
        ["follow", "--commit", "xyz", "--headset-sessions", "0"],
        ["follow", "--commit", "89def01", "--headset-sessions", "many"],
        ["restart"],
    ],
)
def test_bad_arguments_are_code_2(argv, capsys) -> None:
    assert follow.main(argv) == 2
    capsys.readouterr()


def test_a_crash_inside_the_step_is_a_warning_and_code_0(monkeypatch, capsys) -> None:
    def boom(self, commit, sessions):
        raise RuntimeError("docker ушёл")

    monkeypatch.setattr(follow.ConsoleFollow, "follow", boom)
    assert follow.main(["follow", "--commit", COMMIT_NEW, "--headset-sessions", "0"]) == 0
    out = capsys.readouterr().out
    assert out.startswith("::warning") and "docker ушёл" in out


# --- скрипт и настоящий стек площадки говорят об одном --------------------------------------------------------------


def test_names_in_the_script_are_the_names_of_the_real_site_stack() -> None:
    compose = yaml.safe_load((REPO_ROOT / "docker" / "site" / follow.COMPOSE_FILE).read_text(encoding="utf-8"))
    console = compose["services"][follow.SERVICE]
    assert console["container_name"] == follow.CONTAINER
    assert "${QUEST_TAG" in console["image"], "тег образа консоли задаёт QUEST_TAG — его шаг и меняет"
    assert "curl" in " ".join(console["healthcheck"]["test"]), "в образе консоли есть curl — им шаг читает /healthz"
    assert f"WS_PORT=${{QUEST_WS_PORT:-{follow.DEFAULT_WS_PORT}}}" in console["environment"]
    # Тома консоли из клона стека — относительные пути compose-файла: по ним шаг сверяет файлы с коммитом.
    for volume in console.get("volumes", []):
        source = volume.split(":", 1)[0]
        if source.startswith("."):
            assert (REPO_ROOT / "docker" / "site" / source).resolve().is_relative_to(REPO_ROOT / "docker"), volume
    runbook = (REPO_ROOT / "docs" / "runbooks" / "quest-site-probe.md").read_text(encoding="utf-8")
    assert f"docker compose -p {follow.COMPOSE_PROJECT} -f {follow.COMPOSE_FILE}" in runbook
